# Final Project: Rescue Cathy

## Summary

It is the year 2050, and autonomous ground vehicles (AGVs) are now used in hospitals. Cathy is a dying patient present in the emergency room. All the doctors are busy, so no one can come to rescue Cathy within the next 150 seconds. Tragically, she will die without medicine in 90 seconds. You are driving the AGV to get the medicine and bring it to Cathy. Can you combine all of your Foundations of Robotics knowledge and save Cathy?

In this assignment, you will:

1. Implement functions to execute a planned route.
2. Record a sequence of waypoints on the Cathy map in Foxglove.
3. Use a localizer (from HW3), planner (from HW4), and controller (from HW5), then run the rescue in the arena.
4. Document the physical trial and explain how your route and tuning affected the outcome.


## Setup

As a reminder, you are required to include a Generative AI statement at the end of your homework, explaining whether and how you used generative AI. For this homework, **you must include any prompts you used as well**. Please make sure to include this statement, as failure to do so will result in a 10% deduction from your homework grade

Open the development container with your completed homework packages and `car_final_project`.

Place the entire `final_project/` folder alongside `hw1/` through `hw5/` under `src/mote_curriculum/`. The assignment folders and their ROS packages should be arranged as follows when open in the container:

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
├── hw5/
│   └── hw5_pkg/
└── final_project/
    ├── car_final_project/
```

When you open foxglove, make sure to use the `foxglove/mote_final_layout.json`.

## Section 0: Before You Start

<figure>
  <img src="images/full_arena.jpg" alt="Cathy map with rooms labeled" width="500"/>
  <img src="images/labeledArena.png" alt="Cathy map with rooms labeled" width="500"/>
  <figcaption>Arena Map</figcaption>
</figure>

The locations of A, B, C, and O (Cathy) are in [rooms.yaml](car_final_project/config/rooms.yaml). Their centers are in meters in the Cathy map frame. A visit counts when the **localized robot center comes within 0.25 m** of the room center. Consecutive detections of the same room count once.

| Room | What happens when the robot enters |
| --- | --- |
| A | Pick up medicine worth 15 seconds of life. |
| B | Call the doctor, extending Cathy's life by 20 seconds. |
| C | Pick up a shot worth 25 seconds of life. |
| O | Deliver all carried medicine if the robot finishes the sequence here. |

Cathy survives if the robot finishes at O, the mission takes **90 seconds or less**, and her life after delivery is **at least** the doctor's arrival time (150 seconds). You must end at O to deliver medicine. Each room counts **at most twice** and cannot count twice in a row. The initial placement at O is the departure. For example, C, B, A, then O gives Cathy 90 + 25 + 20 + 15 = **150 seconds of life**. The doctor arrives at 150 seconds, so this route succeeds if completed within 90 seconds.

> <details>
> <summary><h2 style="display: inline; margin: 0; border-bottom: none; padding-bottom: 0;">If you want to tune your HW3 particle filter:</h2></summary>
>
> Follow the HW3 particle filter setup in [HW5, Section 0](../hw5/README.md). Set `localization:=particle_filter` when launching the rescue. Tune the motion noise, lidar noise, and initial particle spread in [particle_filter.yaml](car_final_project/config/particle_filter.yaml). Set the initial pose in Foxglove and check that the laser scan aligns with the walls on the map.
>
> </details>

<br>

> <details>
> <summary><h2 style="display: inline; margin: 0; border-bottom: none; padding-bottom: 0;">If you want to learn more about the controller parameters:</h2></summary>
>
> Edit the final project's [controllers.yaml](car_final_project/config/controllers.yaml) for your arena trials.
>
> | Parameter | Applies to | Meaning and effect |
> | --- | --- | --- |
> | `speed`, `lookahead` | All controllers | Forward speed in m/s and distance used to select a reference point in meters. |
> | `footprint_radius` | Planning and MPC | Clearance used to construct the map of permitted robot centers. Display `/security_bot/planning_map` to inspect it. |
> | `waypoint_tolerance` | All controllers | Maximum Euclidean distance from a waypoint for arrival. Room credit uses the separate 0.25 m radius. |
> | `kp`, `ki`, `kd` | PID | Gains for tracking the planned path. |
> | `K`, `T`, `error_w`, `collision_w` | MPC | Number of control samples, number of rollout states, tracking cost weight, and collision cost weight. |
> | `extrapolation_distance`, `slowdown_distance`, `min_approach_speed` | Pure pursuit | Adjust the final steering target and approach speed. The stop check still uses the recorded waypoint. |
>
> </details>

## Section 1: Waypoint Following

### Q1.1: Check whether the goal has been reached

Complete the marked calculation in `SecurityBot.is_goal_reached` in [security_bot.py](car_final_project/src/car_final_project/security_bot.py). Use the robot and goal positions in the map frame to compute their Euclidean distance. Waypoints have no required facing angle. Check your implementation with the following test:

```bash
roscd car_final_project
python3 test/security_bot.py
```

<details>
<summary>Rubric (10 pts)</summary>

- **10 pts:** Implement `SecurityBot.is_goal_reached` and pass the waypoint arrival tests in `test/security_bot.py`. A waypoint is reached when the robot's XY distance to the goal is at or below `waypoint_tolerance`, regardless of heading.

</details>

### Q1.2: Send the planned path to the controller

Complete the marked section of `send_path` in [planner_ros.py](car_final_project/src/car_final_project/planner_ros.py). Convert the ordered planner states into a map-frame `nav_msgs/Path`, pass it and the requested speed to the controller, and return the controller result. The mission uses this method for each planned leg.


Check your implementation with the following test:

```bash
roscd car_final_project
python3 test/planner_ros.py
```

<details>
<summary>Rubric (10 pts)</summary>

- **10 pts:** Implement `send_path` and pass `test/planner_ros.py`. Send the controller one map-frame `nav_msgs/Path` that preserves the planned positions and headings in order, supply the set speed, and return the controller's result.

</details>

## Section 2: Running the Rescue

You are now ready to plan and tune the rescue route. **Sign up for demo time** if you have not done so (see the assignment EdPost). During your time, you will have 30 minutes to run **3 trials**. 

Your **efficiency score** = `Cathy's life / mission time`

**The majority of points will be awarded for saving Cathy**. 10 points on your assignment will be based on your efficiency score. Optimize your path and parameters to try to get the best efficiency score you can! 

We will post a leaderboard for the class! 


**Book arena time and tune your parameters and paths before demos begin!!** You are expected to just run your already tuned and set paths during your demo time. If you want to try riskier paths during your demo, we recommend using a reliable path and parameters that save Cathy for your first trial.

### Create a path and record the waypoints

The path you run is set in [sequence.json](car_final_project/scripts/sequence.json). **All trials will start at Cathy facing into the arena as shown below**. You must end the path at Cathy or she will not get the medicine she needs to survive!

<figure>
  <img src="images/robot_start_pose.jpg" alt="Cathy start position" width="600"/>
  <figcaption>Security Bot's starting position in the arena</figcaption>
</figure>

Room coordinates are in [rooms.yaml](car_final_project/config/rooms.yaml) for reference. You can make the path by manually editing [sequence.json](car_final_project/scripts/sequence.json) or by clicking points on the map by following the steps below:

Launch the recorder inside the container:

```bash
roslaunch car_final_project set_waypoints.launch
```

In Foxglove, set the fixed frame to `map` and display `/security_bot/planning_map` to see where the robot center has clearance with the configured footprint radius. Select **Publish Point** (`/clicked_point`), and click once for each destination in travel order. Add intermediate waypoints where needed. Each click writes an `[x, y]` pair in meters to [sequence.json](car_final_project/scripts/sequence.json). Stop the recorder with Ctrl+C when finished.

<figure>
  <img src="images/setting_waypoints.gif" alt="Foxglove waypoint recording" width="600"/>
  <figcaption>Click waypoints in Foxglove to record a path</figcaption>
</figure>

**The first click of a new recording overwrites an existing waypoint JSON file with the same name.** To keep two routes, rename your old `sequence.json` before clicking a new waypoint. 

Place the final waypoint close to O's center and in footprint-clear space. You can manually add [Cathy's room](car_final_project/config/rooms.yaml) to the end of a path by editing [sequence.json](car_final_project/scripts/sequence.json). With a waypoint tolerance of 0.12 m, placing the waypoint within 0.13 m of O's center ensures that any accepted arrival is also within the 0.25 m room radius.


### Run the rescue in the arena

Again, your demo will start with Cathy between your wheels. Execute the planned sequence by doing the following:

Choose one option from each row:

| Launch argument | Choices |
| --- | --- |
| `localization` | `amcl` or `particle_filter` (HW3) |
| `planner` | `astar` , `rrt` (both from HW4), or `direct` (straight segment)  |
| `controller` | `pure_pursuit`, `pid`, or `mpc` (all from HW5) |

For example, run the following for AMCL, A*, and pure pursuit:

```bash
roslaunch car_final_project start_bot.launch localization:=amcl planner:=astar controller:=pure_pursuit
```

1. In Foxglove, use **2D Pose Estimate** on `/initialpose` to set the robot's actual starting position and heading. Confirm that the scan aligns with the Cathy map.
2. Display `/security_bot/reference_path` and `/security_bot/actual_path`. For direct planning, choose waypoints with a clear straight segment between each pair.
3. Start the mission from a second terminal:

   ```bash
   rosservice call /security_bot/start "{}"
   ```

4. To stop the robot during a run, from another terminal, call the following:

   ```bash
   rosservice call /security_bot/stop "{}"
   ```
Note that rerunning start will restart the sequence.

### Evaluate

**Open [output.txt](car_final_project/submission/output.txt)** after the run to see the room visit order, elapsed time, Cathy's life, doctor time, and survival result. Efficiency is Cathy's final life divided by elapsed mission time. If the sequence does not end with O, Cathy will be marked as dead.

Tune the parameters in controllers.yaml, your waypoints, and your choice for localization, planning, and control to save Cathy and get the highest efficiency you can! Your best efficiency from your 3 live demo trials will be taken.


## ANSWER AI QUESTIONS IN WRITEUP

Keep track of your AI usage throughout the assignment in [`writeup.md`](car_final_project/writeup/writeup.md)


## Deliverables

1. **(10 pts)** Q1.1: Implement `is_goal_reached` and pass `python3 test/security_bot.py`
2. **(10 pts)** Q1.2: Implement `send_path` and pass `python3 test/planner_ros.py`
3. **(30 pts)** Cathy lives during the demo
4. **(10 pts)** Graded based on efficiency
5. **(-6/0 pts)** Answer the AI usage question
6. **(0 pts)** Completed `writeup/writeup.md` time spent and feedback.

## Submission

Place your writeup, supporting images, and project package inside `final_project/`. From the directory containing `final_project/`, create the ZIP:

```bash
cd /catkin_ws/src/mote_curriculum
zip -r final_project.zip final_project/
```

Inspect the archive and confirm that its paths start with `final_project/`:

```bash
unzip -l final_project.zip
```

You have completed the final assignment in Foundations of Robotics! Congratulations on being the first official class to do all these assignments with real robots! Thank you for working through bugs and giving us feedback. We hope this class influenced your robotics journey in someway, shape, or form (hopefully for the better).

For the last time, bye! ☆*:.｡. o(≧▽≦)o .｡.:*☆ 
