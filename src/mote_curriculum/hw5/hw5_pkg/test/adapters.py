#!/usr/bin/env python3
"""Regression checks for supplied support, independent of a ROS master."""
import unittest
from types import SimpleNamespace

import numpy as np

from hw5_pkg.map_geometry import world_to_map, map_to_world, collides, endpoint_diagnostic, allow_start_clearance
from hw5_pkg.motion_model import KinematicCarMotionModel
from hw5_pkg.paths import generate, place, tracking_window


def map_info(angle=0.0):
    return SimpleNamespace(
        resolution=0.1,
        origin=SimpleNamespace(
            position=SimpleNamespace(x=-2.0, y=-2.0),
            orientation=SimpleNamespace(x=0.0, y=0.0,
                                        z=np.sin(angle/2), w=np.cos(angle/2))))


class AdapterTests(unittest.TestCase):
    def test_start_clearance_exception_is_local_and_preserves_obstacles(self):
        info = map_info()
        grid = np.zeros((20, 20), dtype=int)
        grid[:, 0] = 100
        grid[10, 2] = -1
        free = grid == 0
        free[:, :4] = False
        original = free.copy()
        start = [-1.85, -0.95, 0.]
        relaxed = allow_start_clearance(start, grid, free, info, 0.25)
        self.assertFalse(collides([start], relaxed, info)[0])
        self.assertFalse(relaxed[:, 0].any())
        self.assertFalse(relaxed[10, 2])
        self.assertFalse(relaxed[0, 1])
        self.assertTrue(relaxed[10, 4])
        np.testing.assert_array_equal(free, original)

    def test_occupied_start_does_not_relax_clearance(self):
        info = map_info()
        grid = np.zeros((20, 20), dtype=int)
        grid[:, 0] = 100
        free = grid == 0
        free[:, :4] = False
        relaxed = allow_start_clearance([-1.95, -0.95, 0.], grid, free, info, 0.25)
        np.testing.assert_array_equal(relaxed, free)

    def test_wave_centerline_follows_initial_heading(self):
        path = generate('wave', wave_length=2., amplitude=0.2, cycles=2)
        for heading in (0., np.pi/2, -0.7):
            start = np.array([2., 3., heading])
            placed = place(path, start, align_tangent=False)
            delta = placed[:, :2] - start[:2]
            forward = np.array([np.cos(heading), np.sin(heading)])
            left = np.array([-np.sin(heading), np.cos(heading)])
            np.testing.assert_allclose(delta @ forward, path[:, 0], atol=1e-12)
            np.testing.assert_allclose(delta @ left, path[:, 1], atol=1e-12)
            np.testing.assert_allclose(placed[:, 2], path[:, 2] + heading)
            np.testing.assert_allclose(placed[0, :2], start[:2])

    def test_wave_and_line_lengths_are_independent(self):
        dimensions = dict(wave_length=1.5, line_length=2.25)
        wave = generate('wave', **dimensions)
        line = generate('line', **dimensions)
        self.assertAlmostEqual(wave[-1, 0], 1.5)
        self.assertAlmostEqual(line[-1, 0], 2.25)
        np.testing.assert_allclose(generate('wave', **dict(dimensions, line_length=3.)), wave)
        np.testing.assert_allclose(generate('line', **dict(dimensions, wave_length=3.)), line)
        np.testing.assert_allclose(generate('line', length=9., **dimensions), line)
        for shape, field in [('wave', 'wave_length'), ('line', 'line_length')]:
            for value in (0., -1., np.nan, np.inf):
                with self.assertRaises(ValueError):
                    generate(shape, **dict(dimensions, **{field: value}))

    def test_left_turn_straights_are_independent_of_wave_length(self):
        dimensions = dict(length=1., radius=0.32, amplitude=0.15,
                          cycles=1.5, spacing=0.025,
                          left_turn_before=0.6, left_turn_after=0.15)
        turn = generate('left_turn', **dimensions)
        np.testing.assert_allclose(turn[0], [0., 0., 0.])
        np.testing.assert_allclose(turn[-1], [0.92, 0.47, np.pi/2])
        np.testing.assert_allclose(generate('left_turn', **dict(dimensions, length=2.)), turn)
        wave = generate('wave', **dimensions)
        np.testing.assert_allclose(generate('wave', **dict(dimensions,
            left_turn_before=0.2, left_turn_after=0.4)), wave)
        for field in ('left_turn_before', 'left_turn_after'):
            for value in (-1., 0., float('nan')):
                with self.assertRaises(ValueError):
                    generate('left_turn', **dict(dimensions, **{field: value}))

    def test_track_dimensions_straight_start_and_semicircles(self):
        dimensions = dict(length=0.3, radius=0.32, amplitude=0.15,
                          cycles=1.5, spacing=0.025)
        path = generate('track', **dimensions)
        np.testing.assert_allclose(path[0], [0., 0., 0.])
        np.testing.assert_allclose(path[-1, :2], path[0, :2])
        np.testing.assert_allclose(path[:, :2].min(axis=0), [-0.25, 0.], atol=0.001)
        np.testing.assert_allclose(path[:, :2].max(axis=0), [1.15, 0.5], atol=0.001)
        first = path[path[:, 2] == 0]
        np.testing.assert_allclose(first[:, 1], 0.)
        self.assertAlmostEqual(first[-1, 0], 0.9)
        right = path[(path[:, 2] > 0) & (path[:, 2] < np.pi), :2]
        left = path[path[:, 2] > np.pi, :2]
        np.testing.assert_allclose(np.linalg.norm(right - [0.9, 0.25], axis=1), 0.25)
        np.testing.assert_allclose(np.linalg.norm(left - [0., 0.25], axis=1), 0.25)
        steps = np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1)
        self.assertTrue((steps > 0).all())
        self.assertLessEqual(steps.max(), 0.025 + 1e-12)
        # Sampled chords approximate the continuous arcs within one millimeter.
        self.assertAlmostEqual(steps.sum(), 1.8 + 0.5*np.pi, delta=0.001)
        np.testing.assert_allclose(generate('circle', **dimensions), path)

    def test_endpoint_diagnostics_distinguish_start_clearance_and_goal(self):
        grid = np.zeros((40, 40), dtype=int)
        free = np.ones_like(grid, dtype=bool)
        free[20, 20] = False
        start = endpoint_diagnostic('AMCL start', [0.01, 0.01, 0.], grid, free, map_info())
        goal = endpoint_diagnostic('goal', [0.5, 0.5, 0.], grid, free, map_info())
        self.assertIn('insufficient footprint clearance', start)
        self.assertIn('footprint-clear', goal)
        grid[20, 20] = -1
        self.assertIn('unknown', endpoint_diagnostic('start', [0.01, 0.01, 0.], grid, free, map_info()))
        grid[20, 20] = 100
        self.assertIn('occupied', endpoint_diagnostic('start', [0.01, 0.01, 0.], grid, free, map_info()))
        self.assertIn('outside map bounds', endpoint_diagnostic('start', [-3., 0., 0.], grid, free, map_info()))

    def test_rotated_map_round_trip_including_integer_input(self):
        info = map_info(0.7)
        poses = np.array([[1, 2, 0], [4, -1, 1]])
        pixels = world_to_map(poses, info)
        np.testing.assert_allclose(map_to_world(pixels, info), poses[:, :2])
        np.testing.assert_allclose(pixels[:, 2], poses[:, 2] - 0.7)

    def test_model_matches_hardware_twist(self):
        length, dt, velocity, alpha = 0.25, 0.1, 0.15, 0.5
        state = np.array([[1., 2., 0.7]])
        model = KinematicCarMotionModel(length)
        changes = model.compute_changes(state, np.array([[velocity, alpha]]), dt)[0]
        omega = velocity*np.tan(alpha)/length
        expected = [velocity/omega*(np.sin(0.7+omega*dt)-np.sin(0.7)),
                    velocity/omega*(np.cos(0.7)-np.cos(0.7+omega*dt)), omega*dt]
        np.testing.assert_allclose(changes, expected)
        np.testing.assert_allclose(model.compute_changes(
            np.zeros((1, 3)), np.array([[velocity, 0.]]), dt), [[velocity*dt, 0., 0.]])

    def test_shapes_align_first_tangent_and_preserve_geometry(self):
        for shape in ('wave', 'track', 'circle', 'left_turn', 'line'):
            path = generate(shape, length=1.5, radius=0.5, amplitude=0.15, cycles=1.5, spacing=0.025)
            placed = place(path, [2., 3., 1.2])
            np.testing.assert_allclose(placed[0], [2., 3., 1.2], atol=1e-12)
            np.testing.assert_allclose(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1),
                                       np.linalg.norm(np.diff(placed[:, :2], axis=0), axis=1))
            self.assertTrue(np.isfinite(placed).all())

    def test_circle_window_excludes_finish_at_start(self):
        circle = generate('track', length=1.5, radius=0.5, amplitude=0.15, cycles=1.5, spacing=0.025)
        np.testing.assert_allclose(circle[-1, :2], circle[0, :2], atol=1e-12)
        window = tracking_window(circle, 0, 0.3)
        self.assertLess(len(window), len(circle)//2)
        self.assertGreater(np.linalg.norm(window[-1, :2]-window[0, :2]), 0.1)
        self.assertEqual(len(tracking_window(circle, len(circle)-2, 0.3)), 2)

    def test_occupied_and_outside_cells_are_blocked(self):
        free = np.ones((40, 40), dtype=bool)
        free[20, 20] = False
        poses = np.array([[0.01, 0.01, 0.], [-2.001, 0., 0.],
                          [2., 0., 0.], [0.5, 0.5, 0.]])
        np.testing.assert_array_equal(collides(poses, free, map_info()), [True, True, True, False])


if __name__ == '__main__':
    unittest.main()
