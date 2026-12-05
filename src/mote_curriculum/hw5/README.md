# HW 5: Control

## Summary

In this assignment, you will:

1. Implement geometric pure pursuit and follow an RRT path in the arena.
2. Implement PID feedback and tune it on a wave and a left-turn path.
3. Implement model predictive control (MPC) and follow a line while avoiding mapped obstacles.
4. Document four arena trials with YouTube videos and explain your PID and MPC tuning decisions.

## Set up

As a reminder, you are required to include a Generative AI statement at the end of your homework, explaining whether and how you used generative AI. For this homework, **you must include any prompts you used as well**. Please make sure to include this statement, as failure to do so will result in a 10% deduction from your homework grade

Place the entire `hw5/` folder alongside `hw1/` through `hw4/` under `src/mote_curriculum/`. The assignment folders and their ROS packages should be arranged as follows when open in your container:

```text
/catkin_ws/src/mote_curriculum/
├── hw1/
│   └── package.xml
├── hw2/
│   └── hw2_pkg/
├── hw3/
│   └── hw3_pkg/
├── hw4/
│   └── planning/
└── hw5/
    └── hw5_pkg/
```

When you open foxglove, make sure to use the `foxglove/mote_hw5_layout.json`.


## Section 0: Before You Start

Unlike the previous assignments, **the subsections in this section 0 are not graded. They just provide additional information and context for the assignment**, including a robot part swap if your tailrunner is preventing smooth driving, directions on how to set up your own map to work on this outside of the arena, and the controller parameters that you will tune in later sections.
> <details> 
> <summary><h2 style="display: inline; margin: 0; border-bottom: none; padding-bottom: 0;">If your tailrunner or motor causes your robot to not drive smoothly:</h2></summary> 
>
> If your robot has a **black 3D-printed tail runner**, its rough underside may drag or catch on the floor and interfere with this homework. Or, if you have a shoddy motor, you robot may not be able to drive straight or turn smoothly, which will also interfere with this homework. If either happens, **post on Ed or come to office hours** so we can help and potentially supply a replacement.
>
> </details>

<br>

> <details> 
> <summary><h2 style="display: inline; margin: 0; border-bottom: none; padding-bottom: 0;">If you want to practice outside the arena or make your own map:</h2></summary> 
>
>You may make a map of your own space using **SLAM** (Simultaneous Localization and Mapping) to practice outside the arena. SLAM estimates the robot's pose **while building a map** from sensor measurements, such as lidar scans and odometry. 
>
>You can use a ROS Noetic SLAM package such as [GMapping](https://index.ros.org/p/gmapping/) and drive slowly through the space to generate your map. While driving, make sure the map is built correctly and that the robot is localized (you can always restart the node a couple times if it completely fails).
>
>> **Tips:** Drive slowly, avoid sharp turns, and drive around in loops - the map may correct itself if you continually drive.
>
>To run SLAM, run the following command in a terminal:
>```bash
>roslaunch mote_demos gmapping_slam.launch
>```
>
>Then in foxglove, open up HW5's `mote_hw5_layout.json` layout and set the 3D display frame to `map` and fixed frame to Root frame. Show `/map`, `/scan`, and `/tf`. Drive the robot around the space using the joystick until you have a good map.
>
>Once you're satisfied, **WHILE THE gmapping_slam NODE IS STILL RUNNING** save the map using the following command in a new terminal:
>```bash
>roscd hw5_pkg
>rosrun map_server map_saver -f maps/<map_name>
>```
>This should save a YAML file and map image (.pgm file). If you stop the gmapping_slam node before you save, you will lose the map and have to start over.
>
> <figure>
>  <img src="images/a_quicky_slam_in_gates.gif" alt="Example SLAM map of a room" width="800"/>
> <figcaption> Example Quick Beginning of SLAM in Homework 3 Arena (you should be more patient than I am in this gif for a good map) </figcaption>
> </figure>
>
> You can now change the `map_file` parameter in `config/controllers.yaml` to point to your new map.
>
>You may run the PID and pure pursuit trials in your new map, but **the MPC trial must take place in the arena**.
>
> However, if you do want to practice MPC outside of the arena, the planned path for MPC is a line that is fixed in the arena's map coordinates. For practice on another map, you may have to change the line origin, orientaion, and length. You can change these parameters (`mpc_line_origin` and `line_length`) in `config/controllers.yaml`. Restore the assignment configuration for the graded arena trial.
>
>You can also change the `footprint_radius` parameter in `config/controllers.yaml` to make the robot's footprint smaller for testing in a tight space. However, **the final submission must use the assignment's footprint radius**. This parameter is used to inflate the map's occupied regions for collision checking to make sure it has more clearance to avoid walls.
>
>**Expect to retune your parameters when you return to the lab, and again on carpet for the final project.** Floor friction, tail-runner drag, wheel slip, and available clearance change robot behavior. 
> </details>

<br>

> <details> 
> <summary><h2 style="display: inline; margin: 0; border-bottom: none; padding-bottom: 0;">If you want to use your HW3 particle filter instead of AMCL:</h2></summary>
>
> Before using your HW3 particle filter, run the dependency setup script **inside the development container**:
>
> ```bash
> bash "$(rospack find hw5_pkg)/scripts/setup_env.sh"
> ```
>
> This copies the HW3 setup procedure for NumPy and SciPy and also installs `networkx==2.8.8` for the HW4 planner used by HW5. Run it again after rebuilding the container if those dependencies are no longer installed.
>
> HW5 uses AMCL for localization by default. To use your own completed HW3 particle filter, append `localization:=particle_filter` to your `control.launch` command. For example:
>
> ```bash
> roslaunch hw5_pkg control.launch controller:=pure_pursuit path:=rrt localization:=particle_filter
> ```
>
> You can append the same argument to the PID and MPC launch commands. The HW5 launch starts your HW3 particle-filter node for you. Publish the robot's actual initial pose in Foxglove as usual, and wait for the lidar scans to align with the map before starting the controller. Your particle filter now supplies the localization used to follow the path, so errors in its estimate will affect tracking.
>
> To switch back, stop the launch and relaunch with `localization:=amcl`, or omit the argument to use the default.
>
> </details>

<br>

> <details>
> <summary><h2 style="display: inline; margin: 0; border-bottom: none; padding-bottom: 0;">If you want to learn more about the controller parameters:</h2></summary> 
>
>The parameters for the controllers are defined in `config/controllers.yaml`. The following table summarizes their meaning and effect. You shouldn't need to change these parameters for the assignment (unless otherwise stated), but you may want to tune them for your own experiments. 
>
>| Parameter | Applies to | Meaning and effect |
>| --- | --- | --- |
>| `frequency` | All | Requested hardware control-loop rate in Hz. MPC's prediction timestep is separately fixed at 0.1 s. **Do not change** |
>| `speed` | All | Requested forward speed in m/s. |
>| `lookahead` | All | Distance used to select a forward path target in meters. |
>| `car_length` | PID, MPC | Wheelbase length. Converts steering angle to angular velocity through `omega = v*tan(alpha)/car_length`. **do not change** |
>| `footprint_radius` | Planning and MPC collision geometry | Tolerance around walls for planning and obstacle avoidance to avoid crashing. in meters. |
>| `max_angular_speed` | All | Maximum angular-speed magnitude in rad/s. Pure pursuit also uses it as its turn-in-place rate. |
>| `max_steering_angle` | PID, MPC | PID output is clipped to turning the robot at this angle. MPC samples within plus or minus this angle evenly spaced with K samples. |
>| `localization_timeout` | All | Maximum allowed age of the AMCL pose in seconds. **do not change** |

## Section 1: Geometric Pure Pursuit (30 points)

### How pure pursuit works

<figure>
  <img src="images/purePursuitDiagram.png" alt="Pure pursuit geometry" width="800"/>
  <figcaption>Pure pursuit geometry: the robot follows a circle with radius R tangent to its heading that passes through the lookahead point (in this case travelling at a constant velocity)</figcaption>
</figure>

Pure pursuit selects a point ahead on the reference path and follows a circle tangent to the robot's forward direction that passes through that point. Recomputing from the measured pose provides feedback as the robot moves. Here, it follows the RRT path.

For a lookahead point `(x_L, y_L)` expressed in the robot's body frame,  you will need to derive the signed circle radius and angular velocity.

Positive and negative radius indicate opposite turning directions. The provided wrapper handles targets behind the robot by turning in place.

### Q1.1: Compute the turning radius (5 points)

Remember that in pure pursuit, we follow a circle that passes through the lookahead point and is tangent to the robot's forward direction. The turning radius is the distance from the robot to the center of that circle. For a straight line, this may be infinity, which is handled by the provided wrapper.

Complete `compute_radius` in [pure_pursuit.py](hw5_pkg/src/hw5_pkg/pure_pursuit.py), at the **Q1.1** markers. Use the lookahead point in the robot's body frame as the robot's next goal, to compute the signed turning radius. 

```bash
roscd hw5_pkg
python3 -m unittest discover -s test -p pure_pursuit_tests.py -k test_curve_radius -v
```

This command runs only the three Q1.1 radius tests. 

<details>
<summary>Rubric (5 pts)</summary>

- **5 pts:** Pass all three `test_curve_radius_*` cases (straight, signed curve, and zig-zag geometry).

</details>

### Q1.2: Compute the angular velocity (5 points)
In this implementation, the robot's forward velocity is constant. The angular velocity is determined by the turning radius and the forward speed.

Complete the angular-velocity calculation in `get_control` in [pure_pursuit.py](hw5_pkg/src/hw5_pkg/pure_pursuit.py), at the **Q1.2** markers. Convert the desired forward velocity and signed radius into angular velocity. Preserve the provided target selection, stopping, and turn-in-place behavior.

```bash
roscd hw5_pkg
python3 -m unittest discover -s test -p pure_pursuit_tests.py -k test_control -v
```
After completing both questions, all pure-pursuit tests should pass.

<details>
<summary>Rubric (5 pts)</summary>

- **5 pts:** Pass both `test_control_*` cases, covering straight and curved motion, signed radii, and different forward speeds.

</details>

### Q1.3: Follow an RRT path in the arena (20 points)

> Make sure `max_angular_speed` in `config/controllers.yaml` is equal to 2 for this section, or your robot may turn too fast and ~~violenty spin~~ dance in place. If your robot still oscillates when close to the goal, you may want to decrease this.

As always, open the provided Foxglove layout `mote_hw5_layout.json` and set the 3D display frame to `map` and fixed frame to Root frame. Show `/map`, `/scan`, and `/tf`.

> **Note: What are the gray squares on the map?**
> <img src="images/purePursuitSolosGojo.png" alt="Gray squares on the map" width="800"/>
> 
> The gray squares are the inflated footprint of the robot. Because our robot has width, we can't just model the room using thin walls, we need some clearance from the walls, represented by the gray squares with their width set by `footprint_radius` inside of `controllers.yaml`. The RRT planner uses this inflated footprint to avoid collisions with walls and obstacles. The actual robot is smaller than the gray squares, so it can fit through tighter spaces than the RRT path may suggest. For the final project, you may want to reduce the footprint radius to fit through tighter spaces, but for this assignment, use the provided value.

```bash
roslaunch hw5_pkg control.launch controller:=pure_pursuit path:=rrt 
```

Publish the initial pose, wait for scan/map alignment, then publish a map-frame goal in another clear part of the arena. Your HW4 RRT will generate a path. 

Start the trial by running the following command in a new terminal 
``` 
rosservice call /hw5_control/start "{}"
``` 
If you need to stop the robot, you can run:
``` 
rosservice call /hw5_control/stop "{}"
``` 

**Submit a YouTube link to a video of your final trial in your writeup.** The video must include both the **Foxglove view of the robot following the reference path** (with the reference and actual paths visible) and the **physical robot following that path**. Make the video public or unlisted so course staff can view it. Here is an example of a [good submission video](https://youtu.be/wDtbB_qheyY).

Your robot will oscillate when it is close to the goal. Why does this occur? **Include your answer in the writeup.**

> <h3>Common problems</h3>
> 
> <details>
> <summary>Foxglove will not publish or display the RRT path</summary>
> 
> Refresh the Foxglove tab, reconnect to the robot, and publish the initial pose and goal again. Wait for the pose to settle before publishing the goal.
> 
> </details>
> 
> <details>
> <summary>Stale base_link transform warning</summary>
> 
> Try stopping the launch and restarting Docker. On Windows, try these steps:
> 
> 1. Stop your ROS launches and quit Docker Desktop.
> 2. Open **Settings → Time & language → Date & time**, then click **Sync now**.
> 3. In a Windows terminal, run `wsl --shutdown`. This stops all running WSL distributions.
> 4. Restart Docker Desktop, reopen the development container, and relaunch the controller.
> 
> </details>
> 
> <details>
> <summary>TF_REPEATED_DATA warnings</summary>
> 
> You may see `TF_REPEATED_DATA` warnings about a redundant timestamp for `odom` with parent `map`. These indicate duplicate transform timestamps and can be ignored if localization and tracking continue normally. If the pose freezes or transforms become stale, use the troubleshooting steps above.
> 
> </details>
> 
> <details>
> <summary>Bot Stopped in Middle of Moving</summary>
> 
> Sometimes, the robot will stop moving in the middle of a trial. This is usually because the robot's pose estimate has become stale/ROS' time stamps became desynced with your computer's. If this happens, stop the trial, republish the initial pose, and restart the trial.
> 
> </details>
> 
> <details>
> <summary>Error When publishing goal</summary>
> 
> Sometimes, you may see the following error when publishing a goal:
> ```
> [ERROR] [1795044827.271379]: RRT preview failed: localized start at map (-2.768, 0.578) m, cell (432, 211): footprint-clear; goal at map (-1.950, 0.034) m, cell (448, 200): free center cell, but insufficient footprint clearance from obstacles, unknown cells or map boundary. Inspect /hw5_control/planning_map. The start comes from live localization/TF, not directly from the initial-pose click.
> ```
> This occurs when the goal is too close to a wall or obstacle and the robot's footprint cannot fit. Move the goal further away from walls and obstacles, then republish it.
> 
> </details>


<figure>
  <img src="images/purePursuitImageZoomedOut.jpg" alt="Example arena RRT reference and executed pure-pursuit trajectory with lidar returns" width="800"/>
  <figcaption>Example pure-pursuit trial: reference and executed trajectory over the arena map</figcaption>
</figure>

<details>
<summary>Rubric (20 pts)</summary>

- **15 pts:** The submitted YouTube video shows both the Foxglove trajectory and the physical robot following the planned route without contacting obstacles.
- **5 pts:** Include an explanation of why the robot oscillates when it is close to the goal.

</details>

## Section 2: PID Path Following (60 points)

### Q2.1: Reference selection (5 points)

As the robot travels along the path, the immediate goal waypoint keeps changing. In pure pursuit, we calculated the target point for you. In PID, you will select the reference point. In this case, the reference is the next waypoint along the path that is at least `lookahead` distance away. 

In [controller.py](hw5_pkg/src/hw5_pkg/controller.py), complete `BaseController.get_reference_index` (code marker **Q2.1**). Again, we want to find the next further waypoint along the path that is at least `lookahead` distance away. Use the last point if none qualifies.

Run only the reference-selection tests for this question:

```bash
roscd hw5_pkg
python3 -m unittest discover -s test -p controller.py -k test_get_reference_index -v
```

<details>
<summary>Rubric (5 pts)</summary>

- **5 pts:** Pass all three `test_get_reference_index*` cases (on-path, near-path, and dense-path).

</details>

### Q2.2: Coordinate-frame error (5 points)

For PID in this assignment, we care about the along-track error and the cross-track error. We can express this error as the distance from our reference point to the robot's position in the reference point's frame as shown in the figure below:

<figure>
  <img src="images/PIDErrorDiagram.png" alt="Reference frame for PID error" width="800"/>
  <figcaption>The along track error is equal to the distance from the car's pose along the x axis of the lookahead point, and same for cross track error and the lookahead point's y-axis.</figcaption>
</figure>

In [controller.py](hw5_pkg/src/hw5_pkg/controller.py), complete `compute_position_in_frame` (marker **Q2.2**). Again, we want to caluclate the position of the robot in the frame of our reference point (where forwards is tangent to the path towards the goal).

Run only the coordinate-frame test for this question:

```bash
roscd hw5_pkg
python3 -m unittest discover -s test -p controller.py -k test_compute_position_in_frame -v
```

<details>
<summary>Rubric (5 pts)</summary>

- **5 pts:** Pass `test_compute_position_in_frame`.

</details>

### Q2.3: Implement PID feedback (10 points)

A proportional-integral-derivative controller combines present error, accumulated error, and the rate of change of error:

$$u(t)=-\left(K_p e(t)+K_i\int_0^t e(\tau)\,d\tau+K_d\frac{de(t)}{dt}\right).$$

Here, `e` is cross-track error defined as current position minus reference position, expressed in the reference frame. The negative sign steers against that error. The proportional term corrects present displacement; integral action addresses steady state offset; derivative action responds to the rate of changing error and can reduce oscillation by slowing down the error change. 

For this implementation, the output is the virtual steering angle:

$$\alpha=-K_p e_{ct}-K_i I-K_d v\sin(\theta-\theta_{ref}),
\qquad I\approx\sum_k e_{ct,k}\,\frac{1}{f}.$$

> **Note: Hold up. For the derivative term, why don't we just take the difference of the cross-track error between time steps?**
>
> When we switch to a new reference point, the cross-track error can jump discontinuously. If we just take the difference of cross-track errors, then once we jump to a new point that is far away, the derivative term will be huge and cause a large steering correction. Instead, if we actually compute the derivative of the robot's position in the reference frame, then we can get a smooth derivative term that is not affected by the reference point position switching. The error would still jump due to the heading angle difference, but this is minimal compared to the discontinuity that would be caused by the jump in position.
> 
> <details> 
> <summary>If you want to know how to derive the derivative term:</summary>
> 
> consider the robot's forward velocity `v` and the angle between the robot's heading and the reference frame. The component of the robot's velocity that is perpendicular to the reference frame is `v*sin(theta - theta_ref)`, which gives us the rate at which the cross-track error is changing.

<br>

The provided `get_error` calls your coordinate transform. Ignore along-track error in the steering law. Complete `PIDController.get_control` in [pid.py](hw5_pkg/src/hw5_pkg/pid.py), marker **Q2.3**, returning `[v, alpha]` with the reference velocity unchanged. Use the supplied accumulator and configured frequency.

```bash
roscd hw5_pkg
python3 test/pid.py
```

> **Note 2: what is the reference point's velocity?**
> 
> In this assignment for simplicity, we set the forward velocity to a constant value.

<details>
<summary>Rubric (10 pts)</summary>

- **2 pts:** Pass `test_get_error`.
- **2 pts each:** Pass `test_get_control_p`, `test_get_control_d`, `test_get_control_pd`, and `test_get_control_pid`.

</details>

### Q2.4: Tune the wave and left turn (40 points)

Before testing PID, check the recommended **`max_angular_speed` and `max_steering_angle`** values in `config/controllers.yaml`. These limits change how a steering correction reaches the wheels by limiting how fast we turn and what our goal angle can be. The values change whether you're running PID or MPC, so make sure to use the correct values.

Next, you will tune the PID gains for two paths: a wave and a left turn. But first, you will need to adjust the gains in Foxglove.

The provided foxglove layout includes a publish panel for the topic `/hw5_control/set_pid_gains`. You can publish a JSON message to change the PID gains while the controller is running. The message format is:

```json
{"x": 2.0, "y": 0.0, "z": 0.0}
```

Here `x=kp`, `y=ki`, and `z=kd`. An accepted update resets the integral accumulator and applies to subsequent control updates, including a currently running trial. Relaunching reloads the values from `controllers.yaml`, so save your final gains there.

> **Note: What are the error graphs in the foxglove layout?**
> 
> The graph shows "tracking error" and "cross track error" in the goal's reference frame. The "tracking error" is the straight line distance from the current position to the reference point. The "cross track error" is the perpendicular distance from the reference point to the car. You can use these graphs to help tune your PID gains. 

The paths you will follow are a wave and a left turn. You can run them with the following commands:

```bash
roslaunch hw5_pkg control.launch controller:=pid path:=left_turn
```

```bash
roslaunch hw5_pkg control.launch controller:=pid path:=wave
```
**Run one path at a time.** Place the robot in a clear arena region and publish its initial pose to generate the preview of the path. Make sure the paths don't crash into a wall.

<figure>
  <img src="images/riding_the_wave.gif" alt="Example PID wave reference placement" width="800"/>
  <figcaption>Placing a wave in the arena (this is cutting it a bit close to the walls)</figcaption>
</figure>

To make the robot actually execute the path, after publishing the initial pose and waiting for the lidar to align with the map, in a separate terminal run:

```bash
rosservice call /hw5_control/start "{}"
```

You should tune the PID gains such that your single set of PID gains is able to follow **both paths** fairly well. Below are example screenshots of good wave and left turn paths.

<figure>
  <img src="images/wavey_pid.png" alt="Example PID wave reference and executed trajectory" width="800"/>
  <figcaption>Example wave tracking. Compare the reference and actual path; discuss deviations rather than hiding them.</figcaption>
</figure>

<figure>
  <img src="images/pid_left_turn_example.png" alt="Example PID left-turn reference and executed trajectory" width="800"/>
  <figcaption>Example left-turn trial in the arena.</figcaption>
</figure>

Upload a video for each path to YouTube and include the links in your writeup. Again, the video must show both the Foxglove view of the robot following the reference path and the physical robot following that path. Make the video public or unlisted so course staff can view it. Make sure you also take screenshots of the tracking-error and cross-track-error graphs for both your final wave trial and your final left-turn trial.

Also include a table of your final PID gains and an explanation of how you tuned them. **Embed screenshots of the Foxglove tracking-error and cross-track-error graphs for both your final wave trial and your final left-turn trial in the Q2.4 writeup.** Label each screenshot with its path.

> <h3>Common problems</h3>
>
> <details>
> <summary>If you cannot generate a wave or left-turn path after publishing an initial pose</summary>
>
> Stop the current `control.launch`, then start the Foxglove bridge separately in one terminal:
>
> ```bash
> roslaunch mote_viz viz.launch
> ```
>
> Connect Foxglove and load the HW5 layout. Keep the bridge running, then launch the PID controller in a second terminal:
>
> ```bash
> roslaunch hw5_pkg control.launch controller:=pid path:=wave start_foxglove:=false
> ```
>
> For the left-turn path, replace `path:=wave` with `path:=left_turn`. Publish the initial pose again to generate the path preview.
>
> </details>

<details>
<summary>Rubric (40 pts)</summary>

- **15 pts:** The submitted wave video shows both the Foxglove trajectory and the physical robot following the planned route without contacting obstacles.
- **15 pts:** The submitted left-turn video shows both the Foxglove trajectory and the physical robot following the planned route without contacting obstacles.
- **10 pts:** The writeup includes a table of final PID gains, an explanation of how you tuned them, and screenshots of the tracking-error and cross-track-error graphs for both final trials.

</details>

## Section 3: Model Predictive Control (45 points)

### How MPC works

PID computes a correction from current tracking error. MPC predicts candidate future motions and scores their outcomes. Each update starts from the latest measured pose, evaluates a horizon of motion, executes only the first action of the best candidate, and repeats. This is called a **receding horizon**.

The current assignment samples candidate `[velocity, steering angle]`. Each candidate keeps one steering angle over its prediction, and all candidates use the same constant reference speed. The supplied bicycle model predicts the equivalent Mote motion with `omega = v*tan(alpha)/car_length`.

> **Note: Why are we using a bicycle model instead of a differential-drive model?**
>
> The bicycle model fits how we defined what we sample for MPC (velocity and steering angle). The differential-drive model is more accurate for the Mote, but it would require us to sample left and right wheel velocities (or velocity and angular velocity) instead. The bicycle model is simpler to implement, and it is sufficient for this assignment and the final project since we always want to move forwards. But if you want to implement a more accurate MPC controller for your final project, you may want to consider using a differential-drive model instead since that enables turning in place and reverse motion.

The cost combines endpoint distance and collisions:

$$J_k=w_e\|p_{k,T-1}-p_{ref}\|_2+w_c\sum_{t=0}^{T-1}\mathbf{1}[p_{k,t}\text{ is in collision}].$$

The first term encourages approaching the target, the second penalizes predicted states in blocked regions.

<figure>
  <img src="images/mpc_diagram.png" alt="MPC diagram" width="800"/>
  <figcaption>Model predictive control: `K` candidate controls are sampled, rollouts are predicted based on the time horizon `T`, and the best candidate is selected for execution. In this case, the green one is the best rollout since we penalize obstacles and distance from the goal.</figcaption>
</figure>

### Q3.1: Sample candidate controls (4 points)
To choose the best control sequence, we first need to generate candidate sequences. Each candidate is a constant steering angle over the prediction horizon, and all candidates use the same reference speed.

Complete `sample_controls` in [mpc.py](hw5_pkg/src/hw5_pkg/mpc.py), at the **Q3.1** marker. Return `(K, T-1, 2)`. Evenly sample steering angles from `min_alpha` to `max_alpha`, repeating each over its sequence. Leave the velocity slot for the provided reference-speed assignment.

```bash
roscd hw5_pkg
python3 -m unittest discover -s test -p mpc.py -k test_sample_controls -v
```

<details>
<summary>Rubric (4 pts)</summary>

- **4 pts:** Pass `test_sample_controls`.

</details>

### Q3.2: Predict candidate rollouts (4 points)
After generating candidate controls, we need to predict the resulting robot states. The provided `motion_model.compute_changes` computes the change in pose for a given control (`[v, alpha]`) and timestep. We will use it to predict the next state from the current state.

Complete `get_rollout` in [mpc.py](hw5_pkg/src/hw5_pkg/mpc.py), at the **Q3.2** marker. Return `(K, T, 3)` for `[x,y,heading]`. Initialize every rollout with the current pose, then call the provided `motion_model.compute_changes`. Iterate through time while vectorizing across candidates.

```bash
roscd hw5_pkg
python3 -m unittest discover -s test -p mpc.py -k test_get_rollout -v
```

<details>
<summary>Rubric (4 pts)</summary>

- **4 pts:** Pass `test_get_rollout`.

</details>

### Q3.3: Score distance and collisions (8 points)
After predicting the rollouts, we need to score each candidate according to our cost function. 

Complete `compute_distance_cost` and `compute_collision_cost` in [mpc.py](hw5_pkg/src/hw5_pkg/mpc.py), at the **Q3.3** markers. Return one cost per candidate. Use final-position distance weighted by `error_w`, and the number of colliding states weighted by `collision_w`. Preserve the provided cost combiner.

```bash
roscd hw5_pkg
python3 -m unittest discover -s test -p mpc.py -k cost -v
```

<details>
<summary>Rubric (8 pts)</summary>

- **4 pts:** Pass `test_distance_cost` and `test_rollout_cost` (2 pts each).
- **4 pts:** Pass `test_collision_cost_no_obstacle` and `test_collision_cost_obstacle` (2 pts each).

</details>

### Q3.4: Select and execute the best action (4 points)
Finally, we need to select the best candidate and return its first control action.

Complete `get_control` in [mpc.py](hw5_pkg/src/hw5_pkg/mpc.py), at the **Q3.4** markers:

1. Roll out `self.sampled_controls` from `pose` with `self.get_rollout`.
2. Score the rollouts with `self.compute_rollout_cost` (or add `self.compute_distance_cost` and `self.compute_collision_cost` yourself).
3. Return the first `[v, alpha]` of the minimum-cost sequence.

After completing Q3.1–Q3.4, run the full MPC suite and the controller integration tests:

```bash
roscd hw5_pkg
python3 test/test_mpc_control.py
```

<details>
<summary>Rubric (4 pts)</summary>

- **4 pts:** Correct minimum-cost first-action selection in `get_control`, assessed by `test/test_mpc_control.py`. The selection tests check rollout/cost inputs, minimum-cost selection, the first action, ties, and recomputation for a changed reference; the adapter tests check runtime integration.

</details>

### Q3.5: Follow the arena line and avoid obstacles (25 points)

> First, set the MPC recommendations for angular-speed and steering limits using the comments in `config/controllers.yaml`. Set `K` and `T` under `mpc:` to whole numbers at least 2. The cost weights are provided: `error_w: 1.0` and `collision_w: 10000.0`; keep these values for the assignment.

Run the MPC controller on the arena line:

```bash
roslaunch hw5_pkg control.launch controller:=mpc path:=line
```

The arena line is fixed in the map; publishing an initial pose localizes the robot without repositioning the line. Place and localize the robot near the start, facing along the line. The path is meant to go through obstacles, the desired result is an actual trajectory that detours around them and returns toward the line.

You can start the trial by running the following command in a new terminal:

```
rosservice call /hw5_control/start "{}"
```

As in the PID and pure pursuit section, you can stop the robot with:

```
rosservice call /hw5_control/stop "{}"
```

You can also tune `K` and `T` in Foxglove with the `/hw5_control/set_mpc_params` topic in the publish panel. You have to change the topic name in the publish panel from `/hw5_control/set_pid_gains` to `/hw5_control/set_mpc_params` before publishing. You can do this by clicking the gear icon in the publish panel, then changing the topic name.

<img src="images/adjustigMPCGains.png" alt="Foxglove publish panel for MPC parameters" width="800"/>

 The message format is:

```json
{"x": 11, "y": 20, "z": 0}
```
Here `x=K`, `y=T`, and `z` is unused. Both `K` and `T` must be whole numbers at least 2. Relaunching reloads the values from `controllers.yaml`, so save your final `K` and `T` there.

> To change the topic name in foxglove, click the gear icon in the publish panel, then change the topic name to `/hw5_control/set_mpc_params`.

As before, submit a YouTube video of your final trial in your writeup. The video must include both the **Foxglove view of the robot following the reference path** (with the reference and actual paths visible) and the **physical robot following that path**. Make the video public or unlisted so course staff can view it.

Compare prediction horizons and sample counts while keeping the initial pose and speed consistent. The prediction step is 0.1 s, so `T` states span `(T-1)*0.1` seconds. In your writeup, discuss the tradeoffs between longer horizons as well as having more samples. Also discuss the balance between target attraction and collision penalties. 

<figure>
  <img src="images/woahMPCGoatedAF.png" alt="Example MPC detour around arena obstacles, with a straight reference line and curved actual trajectory" width="800"/>
  <figcaption>Example MPC trial: the green reference crosses obstacles while the red executed trajectory takes a detour.</figcaption>
</figure>

<details>
<summary>Rubric (25 pts)</summary>

- **15 pts:** The submitted trajectory demonstrates progress along the line with an obstacle-avoiding detour and no contact with mapped obstacles.
- **5 pts:** Explanation justifies tuning, discusses horizon/sample-count tradeoffs.
- **5 pts:** Explanation discusses the balance between target attraction and collision penalties.

</details>

## Deliverables

Label your answers by question number in [writeup/writeup.md](writeup/writeup.md) and include your group members’ names and NetIDs. For each of the four arena trials, link a public or unlisted YouTube video showing both the physical robot and the Foxglove view with the reference and actual paths visible.

1. **(5 pts)** Q1.1: Complete `compute_radius` and pass the three `test_curve_radius_*` cases.
2. **(5 pts)** Q1.2: Complete the pure pursuit angular velocity calculation in `get_control` and pass both `test_control_*` cases.
3. **(15 pts)** Q1.3: Link the video of the robot following the planned RRT path without contacting obstacles.
4. **(5 pts)** Q1.3: Explain why the robot oscillates when it is close to the goal.
5. **(5 pts)** Q2.1: Complete `get_reference_index` and pass the three reference selection tests.
6. **(5 pts)** Q2.2: Complete `compute_position_in_frame` and pass its coordinate transform test.
7. **(10 pts)** Q2.3: Complete the PID feedback law and pass the error and four control tests in `test/pid.py`.
8. **(15 pts)** Q2.4: Link the PID wave video showing the robot following the path without contacting obstacles.
9. **(15 pts)** Q2.4: Link the PID left-turn video showing the robot following the path without contacting obstacles.
10. **(10 pts)** Q2.4: Give a table of the final PID gains used for both paths, explain how you tuned them, and embed screenshots of the tracking-error and cross-track-error graphs for both final trials.
11. **(4 pts)** Q3.1: Complete `sample_controls` and pass its sampling test.
12. **(4 pts)** Q3.2: Complete `get_rollout` and pass its rollout test.
13. **(8 pts)** Q3.3: Implement the rollout costs and pass the distance, total cost, and two collision tests.
14. **(4 pts)** Q3.4: Return the first action of a minimum-cost sequence in `get_control` and pass `test/test_mpc_control.py`.
15. **(15 pts)** Q3.5: Link the MPC arena video showing progress along the fixed line and a detour around mapped obstacles without contact.
16. **(5 pts)** Q3.5: Justify your MPC tuning and explain the tradeoffs you observed when varying prediction horizon and sample count.
17. **(5 pts)** Q3.5: Explain how the supplied cost weights balance target attraction against collision penalties.
18. **(-8/0 pts)** Answer AI usage question
19. **(0 pts)** Completed `writeup/writeup.md` time spent and feedback.

**Total: 135 points** (30 pure pursuit, 60 PID, 45 MPC). Test paths are relative to `hw5_pkg/`. In the writeup, state whether your group used generative AI. If you did, include the prompts you used, describe how you used the responses, and explain how you checked your work. Record time spent and feedback.

## Submission

Submit one ZIP file containing the complete `hw5/` folder to Gradescope. Include your completed controller code, the configuration used for the final trials, and the complete [writeup/](writeup/) directory.

From the directory containing `hw5/`, create the ZIP:

```bash
cd /catkin_ws/src/mote_curriculum
zip -r hw5.zip hw5/
```

Inspect the archive and confirm that its paths start with `hw5/`:

```bash
unzip -l hw5.zip
```

### Adding images to the writeup

Save any supporting images in `hw5/writeup/` and embed them in `writeup.md` using relative links:

```markdown
![Description of the trial](image-name.png)
```

Open the writeup and verify that your images render and all four video links are viewable by course staff. Submit once per group and add all group members on Gradescope.

Bye! ~\(≧▽≦)/~
