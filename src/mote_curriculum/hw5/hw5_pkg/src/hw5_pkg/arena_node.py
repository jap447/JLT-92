"""Provided ROS integration. All control laws are student implementations."""
import threading
import copy
import numpy as np
import rospy
import tf
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped, Vector3
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import Float64, Time
from std_srvs.srv import Trigger, TriggerResponse, Empty
from hw5_pkg.pure_pursuit import pure_pursuit
from hw5_pkg.pid import PIDController
from hw5_pkg.mpc import ModelPredictiveController
from hw5_pkg import map_geometry as geometry
from hw5_pkg.paths import generate, place, densify, tracking_window


class ArenaMPC(ModelPredictiveController):
    """Use a conservative footprint in the provided collision helper only."""
    def check_collisions_in_map(self, poses):
        return geometry.collides(poses, self.permissible_region, self.map_info)


class ArenaNode:
    endpoint_tolerance = 0.12
    extrapolation_distance = 0.0

    def __init__(self):
        self.lock = threading.RLock()
        self.kind = rospy.get_param('~controller', 'pure_pursuit')
        self.shape = rospy.get_param('~path', 'rrt')
        self.localization = rospy.get_param('~localization', 'amcl')
        if self.localization not in ('amcl', 'particle_filter'):
            raise ValueError('localization must be amcl or particle_filter')
        self.fixed_line = None
        if self.kind == 'mpc' and self.shape == 'line':
            anchor = rospy.get_param('~mpc_line_origin', None)
            if anchor is not None:
                self.fixed_line = np.asarray(anchor, dtype=float)
                if self.fixed_line.shape != (3,) or not np.isfinite(self.fixed_line).all():
                    raise ValueError('mpc_line_origin must be finite [x, y, yaw] in map')
        if self.kind not in ('pure_pursuit', 'pid', 'mpc'):
            raise ValueError('Unknown controller')
        self.speed = float(rospy.get_param('~speed', 0.15))
        self.length = float(rospy.get_param('~car_length', 0.25))
        self.max_angular = float(rospy.get_param('~max_angular_speed', 0.8))
        self.max_alpha = float(rospy.get_param('~max_steering_angle', 0.6))
        self.timeout = float(rospy.get_param('~localization_timeout', 5.0))
        self.frequency = float(rospy.get_param('~frequency', 20.0))
        self.lookahead = float(rospy.get_param('~lookahead', 0.3))
        if not np.isfinite([self.speed, self.length, self.max_alpha, self.max_angular, self.frequency, self.timeout, self.lookahead]).all() or not (self.speed > 0 and self.length > 0 and 0 < self.max_alpha < np.pi/2 and self.frequency > 0 and self.max_angular > 0 and self.timeout > 0 and 0 < self.lookahead < 1.0):
            raise ValueError('Invalid hardware control parameters')
        # if self.kind == 'mpc' and self.speed*np.tan(self.max_alpha)/self.length > self.max_angular:
        #     raise ValueError('MPC speed/steering limits exceed max angular speed; reduce speed or steering range')
        self.tf = tf.TransformListener()
        self.map = self.free = self.path = self.controller = None
        self.active = False
        self.cursor = 0
        self.amcl_stamp = rospy.Time(0)
        self.initial_stamp = rospy.Time(0)
        self.trace = Path()
        self.trace.header.frame_id = 'map'
        self.cmd = rospy.Publisher('/diff_drive_controller/cmd_vel', Twist, queue_size=1)
        self.reference_pub = rospy.Publisher('~reference_path', Path, queue_size=1, latch=True)
        self.actual_pub = rospy.Publisher('~actual_path', Path, queue_size=1, latch=True)
        self.error_pub = rospy.Publisher('~tracking_error', Float64, queue_size=1)
        self.cross_track_pub = rospy.Publisher('~cross_track_error', Float64, queue_size=1)
        self.planning_map_pub = rospy.Publisher('~planning_map', OccupancyGrid, queue_size=1, latch=True)
        self.pid_gains_pub = rospy.Publisher('~pid_gains', Vector3, queue_size=1, latch=True)
        if self.kind == 'pid':
            gains = rospy.get_param('~pid')
            self.pid_gains_pub.publish(Vector3(x=gains['kp'], y=gains['ki'], z=gains['kd']))
        rospy.Subscriber('~set_pid_gains', Vector3, self.on_pid_gains, queue_size=1)
        self.mpc_params_pub = rospy.Publisher('~mpc_params', Vector3, queue_size=1, latch=True)
        if self.kind == 'mpc':
            params = rospy.get_param('~mpc')
            self.mpc_params_pub.publish(Vector3(x=params['K'], y=params['T'], z=0.0))
        rospy.Subscriber('~set_mpc_params', Vector3, self.on_mpc_params, queue_size=1)
        rospy.Subscriber('/map', OccupancyGrid, self.on_map, queue_size=1)
        if self.localization == 'amcl':
            rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, self.on_amcl, queue_size=1)
        else:
            rospy.Subscriber('/particle_filter/update_stamp', Time, self.on_particle_filter_update, queue_size=1)
        rospy.Subscriber('/initialpose', PoseWithCovarianceStamped, self.on_initial, queue_size=1)
        rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.on_goal, queue_size=1)
        rospy.Service('~start', Trigger, self.start)
        rospy.Service('~stop', Trigger, self.stop)
        rospy.on_shutdown(self.halt)
        self.timer = rospy.Timer(rospy.Duration(1/self.frequency), self.tick)
        # AMCL normally publishes after motion thresholds. Ask it to process
        # scans while stationary too, so inspecting a preview does not expire
        # localization. This does not change the robot's initial pose.
        if self.localization == 'amcl':
            self.localization_timer = rospy.Timer(rospy.Duration(1.0), self.refresh_localization)

    def refresh_localization(self, _):
        try:
            rospy.ServiceProxy('/request_nomotion_update', Empty)()
        except rospy.ServiceException:
            rospy.logwarn_throttle(5.0, 'Waiting for AMCL no-motion update service')

    def on_pid_gains(self, msg):
        """Provided live tuning interface: x=kp, y=ki, z=kd."""
        values = np.array([msg.x, msg.y, msg.z], dtype=float)
        if self.kind != 'pid':
            rospy.logwarn('PID gain update ignored: launch controller:=pid')
            return
        if not np.isfinite(values).all() or (values < 0).any():
            rospy.logwarn('PID gains must be finite and nonnegative; update ignored')
            return
        with self.lock:
            gains = dict(zip(('kp', 'ki', 'kd'), map(float, values)))
            rospy.set_param('~pid', gains)
            if self.controller is not None:
                with self.controller.state_lock:
                    for name, value in gains.items():
                        setattr(self.controller, name, value)
                    # Avoid applying a new integral gain to accumulated old error.
                    self.controller.error_sum = 0.0
            self.pid_gains_pub.publish(Vector3(x=msg.x, y=msg.y, z=msg.z))
            rospy.loginfo('PID gains applied: kp=%g ki=%g kd=%g (integral reset)', *values)

    def make_mpc(self, params):
        """Construct fresh arrays through the student's MPC initialization."""
        return ArenaMPC(
            frequency=self.frequency, finish_threshold=0.1, exceed_threshold=1.0,
            distance_lookahead=self.lookahead, min_speed=0.03,
            car_length=self.length, car_width=0.2,
            min_alpha=-self.max_alpha, max_alpha=self.max_alpha,
            kinematics_params={}, permissible_region=self.free,
            map_info=self.map.info, **params)

    def on_mpc_params(self, msg):
        """Live tuning: x=K (samples), y=T (states), z unused; cost weights come from config."""
        if self.kind != 'mpc':
            rospy.logwarn('MPC update ignored: launch controller:=mpc')
            return
        values = np.array([msg.x, msg.y], dtype=float)
        if not np.isfinite(values).all() or (values < 2).any() or (values != np.floor(values)).any():
            rospy.logwarn('MPC K and T must be finite whole numbers >= 2; update ignored')
            return
        with self.lock:
            try:
                params = dict(rospy.get_param('~mpc'))
                params.update(K=int(msg.x), T=int(msg.y))
                # Build before committing, leaving the old controller intact
                # if allocation or student initialization fails.
                replacement = self.make_mpc(params) if self.controller is not None else None
                rospy.set_param('~mpc', params)
            except Exception as exc:
                rospy.logerr('MPC update rejected: %s', exc)
                return
            if replacement is not None:
                self.controller = replacement
            self.mpc_params_pub.publish(Vector3(x=params['K'], y=params['T'], z=0.0))
            rospy.loginfo('MPC parameters applied: K=%d T=%d collision_w=%g (error_w=%g)',
                          params['K'], params['T'], params['collision_w'], params['error_w'])

    def halt(self):
        self.active = False
        self.cmd.publish(Twist())

    def stop(self, _):
        with self.lock:
            self.halt()
        return TriggerResponse(True, 'Stopped. Publish a new initial pose or goal before the next trial.')

    def on_amcl(self, msg):
        if msg.header.frame_id == 'map':
            self.amcl_stamp = msg.header.stamp

    def on_particle_filter_update(self, msg):
        self.amcl_stamp = msg.data

    def on_map(self, msg):
        if msg.header.frame_id != 'map':
            rospy.logerr('HW5 expects the occupancy grid in map')
            return
        with self.lock:
            self.halt()
            self.path = self.controller = self.free = None
            self.map = msg
            radius = float(rospy.get_param('~footprint_radius', 0.12))
            if not np.isfinite(radius) or radius <= 0 or msg.info.resolution <= 0:
                raise ValueError('Map resolution and footprint radius must be positive')
            grid = np.asarray(msg.data).reshape(msg.info.height, msg.info.width)
            self.free = geometry.free_centers(grid, msg.info.resolution, radius)
            planning_map = copy.deepcopy(msg)
            planning_map.data = np.where(self.free, 0, 100).ravel().tolist()
            self.planning_map_pub.publish(planning_map)
            rospy.loginfo('HW5 map: %dx%d, resolution %.4f m/cell; raw free cells %d, footprint-clear cells %d; footprint radius %.3f m',
                          msg.info.width, msg.info.height, msg.info.resolution,
                          np.count_nonzero(grid == 0), np.count_nonzero(self.free), radius)
            if not self.free.any():
                rospy.logerr('No footprint-clear space remains. Check map scale, occupied/unknown cells and the measured footprint_radius in config/controllers.yaml.')
            if self.fixed_line is not None:
                self.preview_reference(self.fixed_line)

    def preview_reference(self, origin):
        try:
            self.set_path(place(generate(self.shape, **rospy.get_param('~path_dimensions', {})),
                                origin, align_tangent=self.shape != 'wave'))
        except Exception as exc:
            rospy.logerr('Path preview failed: %s', exc)

    def pose(self):
        now = rospy.Time.now()
        initial_stamp, localization_stamp = self.initial_stamp, self.amcl_stamp
        localization_age = (now-localization_stamp).to_sec()
        reason = None
        if initial_stamp == rospy.Time(0):
            reason = 'controller has not accepted a map-frame initial pose'
        elif localization_stamp == rospy.Time(0):
            reason = 'controller has not received a localization update'
        elif localization_stamp < initial_stamp:
            reason = 'latest localization update predates the selected initial pose'
        elif localization_age > self.timeout:
            reason = 'latest localization update exceeds localization_timeout'
        if reason is not None:
            # raise ValueError(
            #     'Waiting for fresh localization: {}; source={}; now={:.6f}; '
            #     'initial={:.6f}; localization={:.6f}; age={:.3f}s; timeout={:.3f}s'.format(
            #         reason, self.localization, now.to_sec(), initial_stamp.to_sec(),
            #         localization_stamp.to_sec(), localization_age, self.timeout))
            print(f"WARNING: {reason}")
        stamp = self.tf.getLatestCommonTime('map', 'base_link')
        age = (now-stamp).to_sec()
        if age > 1.0:
            rospy.logwarn_throttle(5.0, 'Stale map to base_link transform: age={:.3f}s; continuing with latest available pose'.format(age))
        p,q = self.tf.lookupTransform('map','base_link',rospy.Time(0))
        return np.array([p[0],p[1],tf.transformations.euler_from_quaternion(q)[2]])

    def on_initial(self, msg):
        rospy.loginfo("Initial pose callback entered; path=%s", self.shape)
        with self.lock:
            rospy.loginfo("Initial pose lock acquired")
            self.halt()
            self.path = None
            print('Recieved initial pose: {}'.format(msg.pose.pose))
            if msg.header.frame_id != 'map':
                rospy.logwarn('Select the initial pose in the map frame')
                return
            # AMCL stamps its estimate with the scan time, which can precede
            # callback receipt. Compare against the published initial-pose time.
            self.initial_stamp = msg.header.stamp if msg.header.stamp != rospy.Time(0) else rospy.Time.now()
            if self.shape == 'rrt':
                rospy.loginfo('After %s converges, publish a map-frame goal to preview the HW4 RRT path',
                              'AMCL' if self.localization == 'amcl' else 'the particle filter')
                return
            p = msg.pose.pose
            start = [p.position.x,p.position.y,geometry.yaw(p.orientation)]
            self.preview_reference(self.fixed_line if self.fixed_line is not None else start)

    def on_goal(self, msg):
        if self.shape != 'rrt':
            return
        with self.lock:
            self.halt()
            self.path = None
            try:
                print('Recieved goal: {}'.format(msg.pose))
                if self.map is None or msg.header.frame_id != 'map':
                    raise ValueError('Need a map and a map-frame goal')
                start = self.pose()
                goal = [msg.pose.position.x,msg.pose.position.y,0]
                # Import the student's HW4 implementation; no planner is copied.
                from planning.problems import R2Problem
                from planning.search import RRTPlanner
                pixels = geometry.world_to_map(np.array([start,goal]), self.map.info)[:, :2]
                grid = np.asarray(self.map.data).reshape(self.free.shape)
                planning_free = geometry.allow_start_clearance(
                    start, grid, self.free, self.map.info,
                    float(rospy.get_param('~footprint_radius', 0.12)))
                problem = R2Problem(planning_free, check_resolution=0.5)
                if not problem.check_state_validity(pixels).all() or geometry.collides([goal], self.free, self.map.info)[0]:
                    details = [geometry.endpoint_diagnostic(label, pose, grid, self.free, self.map.info)
                               for label, pose in [('localized start', start), ('goal', goal)]]
                    raise ValueError('; '.join(details) + '. Inspect /hw5_control/planning_map. '
                                     'The start comes from live localization/TF, not directly from the initial-pose click.')
                if geometry.collides([start], self.free, self.map.info)[0]:
                    rospy.logwarn('Start is inside footprint clearance margin; allowing a local RRT departure through free map cells')
                planner = RRTPlanner(problem,planning_free,bias=0.1,eta=1.0,max_iter=10000,show_tree=False)
                result = planner.Plan(pixels[0],pixels[1])
                if result is None or len(result) < 2:
                    raise ValueError('RRT did not produce a traversable path')
                self.set_path(densify(geometry.map_to_world(result,self.map.info)))
            except Exception as exc:
                rospy.logerr('RRT preview failed: %s', exc)

    def set_path(self, path):
        if len(path) < 3 or not np.isfinite(path).all():
            raise ValueError('Path must have at least three finite poses')
        if np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1).sum() < 0.3 - 1e-9:
            raise ValueError('Path must be at least 0.3 m long')
        self.path = path
        self.cursor = 0
        self.controller = None
        self.trace.poses = []
        self.actual_pub.publish(self.trace)
        self.reference_pub.publish(self.path_message(path))
        rospy.loginfo('Path preview ready. Check the path in Foxglove, then call /hw5_control/start.')

    @staticmethod
    def path_message(path):
        message = Path()
        message.header.frame_id = 'map'
        message.header.stamp = rospy.Time.now()
        for x,y,heading in path:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x,pose.pose.position.y = x,y
            q = tf.transformations.quaternion_from_euler(0,0,heading)
            pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w = q
            message.poses.append(pose)
        return message

    def start(self, _):
        with self.lock:
            try:
                self.halt()
                if self.map is None or self.path is None:
                    raise ValueError('Map and a previewed path are required')
                # AMCL publishes poses after motion updates; request a fresh
                # estimate after a long stationary preview before arming.
                if self.localization == 'amcl' and (rospy.Time.now()-self.amcl_stamp).to_sec() > 1.0:
                    rospy.wait_for_service('/request_nomotion_update', timeout=2.0)
                    requested = rospy.Time.now()
                    rospy.ServiceProxy('/request_nomotion_update', Empty)()
                    deadline = requested + rospy.Duration(3.0)
                    while self.amcl_stamp < requested and rospy.Time.now() < deadline:
                        rospy.sleep(0.05)
                pose = self.pose()
                if self.fixed_line is None and np.linalg.norm(pose[:2]-self.path[0,:2]) > 0.3:
                    raise ValueError('Place and localize the robot at the beginning of the previewed path')
                grid = np.asarray(self.map.data).reshape(self.free.shape)
                if geometry.collides([pose], grid == 0, self.map.info)[0]:
                    raise ValueError('Robot start center must be in a known free map cell')
                if geometry.collides([pose], self.free, self.map.info)[0]:
                    rospy.logwarn('Robot starts inside footprint clearance margin; allowing start')
                # if self.kind != 'mpc' and geometry.collides(self.path,self.free,self.map.info).any():
                #     raise ValueError('Path intersects inflated obstacles; adjust its placement or dimensions')
                # if geometry.collides(np.array([pose]),self.free,self.map.info)[0]:
                #     raise ValueError('Robot starts too close to an obstacle')
                # if geometry.collides(self.path[[-1]],self.free,self.map.info)[0]:
                #     raise ValueError('Path endpoint must be in footprint-clear free space')
                self.cursor = 0
                if self.fixed_line is not None:
                    self.cursor = min(int(np.argmin(np.linalg.norm(self.path[:,:2]-pose[:2], axis=1))), len(self.path)-2)
                self.trace.poses = []
                self.controller = None
                base = dict(frequency=self.frequency,finish_threshold=0.1,exceed_threshold=1.0,distance_lookahead=self.lookahead,min_speed=0.03)
                if self.kind == 'pure_pursuit':
                    self.extrapolation_distance = float(rospy.get_param('~extrapolation_distance', 0.0))
                    if not np.isfinite(self.extrapolation_distance) or self.extrapolation_distance < 0:
                        raise ValueError('extrapolation_distance must be finite and nonnegative')
                elif self.kind == 'pid':
                    segments = np.diff(self.path[:, :2], axis=0)
                    distinct = np.flatnonzero(np.linalg.norm(segments, axis=1) > 1e-6)
                    if not len(distinct):
                        raise ValueError('PID needs a path segment with a direction')
                    dx, dy = segments[distinct[0]]
                    self.pid_start_heading = np.arctan2(dy, dx)
                    self.controller = PIDController(**base,**rospy.get_param('~pid'))
                elif self.kind == 'mpc':
                    params = rospy.get_param('~mpc')
                    if int(params['T']) < 2 or int(params['K']) < 2:
                        raise ValueError('MPC needs T >= 2 and K >= 2')
                    if not (np.isfinite([params['error_w'], params['collision_w']]).all()
                            and params['error_w'] > 0 and params['collision_w'] > 0):
                        raise ValueError('MPC needs finite error_w > 0 and collision_w > 0 '
                                         '(check the supplied weights in config/controllers.yaml)')
                    self.controller = self.make_mpc(params)
                self.active = True
                return TriggerResponse(True,'Following the previewed path with '+self.kind)
            except Exception as exc:
                return TriggerResponse(False,str(exc))

    def reached_endpoint(self, pose):
        return self.cursor >= len(self.path)-5 and np.linalg.norm(pose[:2]-self.path[-1,:2]) < self.endpoint_tolerance

    def pursuit_speed(self, pose):
        return self.speed

    def pursuit_targets(self, pose, remaining):
        xy = remaining[:, :2]
        if self.extrapolation_distance == 0 or self.cursor + len(xy) != len(self.path):
            return xy
        goal = xy[-1]
        offset = goal - pose[:2]
        tolerance = self.endpoint_tolerance
        if np.linalg.norm(offset) > tolerance + self.extrapolation_distance:
            return xy
        # Use the final incoming tangent, even when the local window is a single point.
        segments = np.diff(self.path[:, :2], axis=0)
        lengths = np.linalg.norm(segments, axis=1)
        distinct = np.flatnonzero(lengths > 1e-6)
        if not len(distinct):
            return xy
        i = distinct[-1]
        direction = segments[i] / lengths[i]
        along = offset @ direction
        if along <= 0 or np.linalg.norm(offset - along * direction) >= tolerance:
            return xy
        # Only use a virtual target while approaching through the waypoint corridor.
        # Sample through the tip so a wall beyond the waypoint limits the extension.
        step = self.map.info.resolution / 2
        extent = min(self.extrapolation_distance, np.hypot(*self.free.shape) * self.map.info.resolution)
        distances = np.linspace(0, extent, int(np.ceil(extent / step)) + 1)
        points = goal + distances[:, None] * direction
        blocked = np.flatnonzero(geometry.collides(points, self.free, self.map.info))
        last = blocked[0] - 1 if len(blocked) else len(points) - 1
        if last <= 0:
            return xy
        tip = points[last]
        count = int(np.ceil(np.linalg.norm(tip - pose[:2]) / step)) + 1
        if geometry.collides(np.linspace(pose[:2], tip, count), self.free, self.map.info).any():
            return xy
        return tip[None, :]

    def tick(self, _):
        with self.lock:
            if not self.active:
                # halt() sends the stop command; stay silent so manual teleop
                # can control the robot while no autonomous trial is active.
                return
            try:
                pose = self.pose()
                # if geometry.collides(pose[None,:],self.free,self.map.info)[0]:
                #     raise ValueError('Current robot footprint entered an obstacle region')
                # Bound search to a local forward window: never jump across a
                # circle, a wave crossing, or straight through an obstacle.
                nearby = tracking_window(self.path, self.cursor, self.lookahead)
                self.cursor += np.argmin(np.linalg.norm(nearby[:,:2]-pose[:2],axis=1))
                if self.fixed_line is not None:
                    self.cursor = min(self.cursor, len(self.path)-2)
                if self.reached_endpoint(pose):
                    self.halt()
                    return
                remaining = tracking_window(self.path, self.cursor, self.lookahead)
                if len(remaining) < 1:
                    self.halt()
                    return
                # if self.fixed_line is None and np.min(np.linalg.norm(remaining[:40,:2]-pose[:2],axis=1)) > 1.0:
                #     raise ValueError('Tracking error exceeded one meter')
                aligning = self.kind == 'pid' and self.pid_start_heading is not None
                if aligning:
                    delta = self.pid_start_heading - pose[2]
                    heading_error = np.arctan2(np.sin(delta), np.cos(delta))
                    if abs(heading_error) <= np.deg2rad(20):
                        self.pid_start_heading = None
                        aligning = False
                if aligning:
                    reference = remaining[0]
                    velocity = 0.0
                    omega = np.clip(heading_error, -self.max_angular, self.max_angular)
                elif self.kind == 'pure_pursuit':
                    reference = remaining[0]
                    c,s = np.cos(pose[2]),np.sin(pose[2])
                    body = (self.pursuit_targets(pose, remaining)-pose[:2]) @ np.array([[c,-s],[s,c]])
                    # Preserve turning states across path updates.
                    if self.controller is None:
                        self.controller = pure_pursuit(body, align_on_start=True)
                    else:
                        self.controller.set_path(body)
                    control = self.controller
                    control.linear_vel = self.pursuit_speed(pose)
                    control.lookahead = self.lookahead
                    control.turn_around_speed = self.max_angular
                    # This controller sees a local window. The full-path arrival
                    # check above owns the stop and marks tracking inactive.
                    velocity,omega = control.get_control(stop_at_endpoint=False)
                else:
                    path_xytv = np.column_stack((remaining,np.full(len(remaining),self.speed)))
                    index = self.controller.get_reference_index(pose,path_xytv,self.controller.distance_lookahead)
                    reference = path_xytv[index]
                    error = self.controller.get_error(pose,reference)
                    velocity,alpha = self.controller.get_control(pose,reference,error)
                    if self.kind == 'mpc' and (abs(alpha) > self.max_alpha+1e-9 or abs(velocity) > self.speed+1e-9):
                        raise ValueError('MPC returned a control outside the configured rollout limits')
                    alpha = np.clip(alpha,-self.max_alpha,self.max_alpha)
                    omega = velocity*np.tan(alpha)/self.length
                    # if self.kind == 'mpc':
                        # Do not replace the selected action. Stop if its first
                        # predicted step enters an occupied footprint region.
                        # next_pose = pose + self.controller.motion_model.compute_changes(pose[None,:],np.array([[velocity,alpha]]),1/self.frequency)[0]
                        # if geometry.collides(next_pose[None,:],self.free,self.map.info)[0]:
                        #     grid = np.asarray(self.map.data).reshape(self.free.shape)
                        #     detail = geometry.endpoint_diagnostic('Predicted next pose', next_pose, grid, self.free, self.map.info)
                            # raise ValueError('Selected MPC action would enter an obstacle: ' + detail)
                if not np.isfinite([velocity,omega]).all():
                    raise ValueError('Student controller returned non-finite values')
                scale = max(1, abs(velocity)/self.speed, abs(omega)/self.max_angular)
                message = Twist()
                message.linear.x,message.angular.z = velocity/scale,omega/scale
                self.cmd.publish(message)
                self.trace.header.stamp = rospy.Time.now()
                self.trace.poses.extend(self.path_message([pose]).poses)
                self.actual_pub.publish(self.trace)
                self.error_pub.publish(float(np.min(np.linalg.norm(self.path[:,:2]-pose[:2],axis=1))))
                # Signed displacement in the reference's lateral direction:
                # positive is left of its heading, negative is right.
                delta = pose[:2] - reference[:2]
                cross_track = -np.sin(reference[2])*delta[0] + np.cos(reference[2])*delta[1]
                self.cross_track_pub.publish(float(cross_track))
            except Exception as exc:
                self.halt()
                rospy.logerr('Controller stopped: %s',exc)


def main():
    rospy.init_node('hw5_control')
    ArenaNode()
    rospy.spin()