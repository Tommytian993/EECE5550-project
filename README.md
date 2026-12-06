# Orchard ROS 2 Basics

A basic ROS 2 Lyrical workspace.

## Build

```bash
cd ~/orchard_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select orchard_basics --symlink-install
source install/setup.bash
```

In each new terminal:

```bash
source /opt/ros/lyrical/setup.bash
source ~/orchard_ws/install/setup.bash
```

## Run

Publisher and subscriber (Ctrl+C to stop):

```bash
ros2 launch orchard_basics status.launch.py
```

Readiness server and client (separate terminals):

```bash
ros2 run orchard_basics readiness_server
```

```bash
ros2 run orchard_basics readiness_client
```

## Test

From the workspace root:

```bash
colcon test --packages-select orchard_basics
colcon test-result --verbose
```

## Orchard navigation

Install Nav2 once:

```bash
sudo apt-get install ros-lyrical-navigation2 ros-lyrical-nav2-bringup
```

Build and launch:

```bash
cd ~/orchard_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select orchard_sim --symlink-install
source install/setup.bash
env -u GTK_PATH ros2 launch orchard_sim navigation.launch.py
```

In RViz, use **Nav2 Goal** to select a free position and drag its heading.
The initial pose assumes a fresh simulation at `(0, 0, 0)`.
Use **2D Pose Estimate** to correct it if needed. Stop other simulation or
localization launches before starting this one.

Headless mode: `ros2 launch orchard_sim navigation.launch.py gui:=false rviz:=false`.

Navigation uses `orchard_navigation.yaml`, derived from the six SDF tree
collisions in world coordinates. Regenerate it when the scene changes.
The original SLAM map remains available as `orchard.yaml`.
The 2D lidar excludes the ground visual using SDF visibility masks to prevent
small chassis pitch from creating floor obstacles in the planar costmap.

## Patrol

With `navigation.launch.py` running, source the workspace in another terminal and run:

```bash
ros2 run orchard_sim patrol
```

The three goals in `patrol_points.yaml` run in file order. A rejected, failed,
or timed-out goal stops the patrol. Keep RViz goal controls idle during the patrol.

To group points by row and alternate travel direction:

```bash
ros2 run orchard_sim patrol --ros-args -p route_strategy:=row
```

Rows run in the order they first appear in the YAML file. The first row with
multiple points runs from low to high map `x`, and later rows alternate.
A row with a single point keeps the next row's direction unchanged.

To measure planned path lengths, keep the robot stationary with Nav2 running:

```bash
ros2 run orchard_sim patrol --ros-args -p plan_only:=true
```

The command prints distances from the robot to each point and between every
ordered pair of points. Distances are in meters along the Nav2 path. Routes
that the planner cannot reach are labeled `unreachable`.

To choose an order by Nav2 path distance and run it:

```bash
ros2 run orchard_sim patrol --ros-args -p route_strategy:=optimized
```

The optimizer compares nearest neighbor and row order, then tries reversing
segments with 2-opt. It checks every leg in its travel direction and
finishes at the last waypoint. Add `-p plan_only:=true` to print the route
and distances without moving the robot.

Each driven run appends one record to `~/.ros/orchard_patrol/results.jsonl`.
The record contains the strategy, route, completed points, outcome, distance
from `/odom`, and elapsed simulation and wall time. Execution timing starts
with the first goal. Route selection time for the optimized strategy is saved
separately. Use `-p results_file:=/path/to/results.jsonl` to select a file.
For a comparison, start each strategy from the same simulated pose.

## Level 3 obstacle demo

Start a fresh simulation with a named Gazebo partition:

```bash
env -u GTK_PATH ros2 launch orchard_sim navigation.launch.py rviz:=false gz_partition:=orchard_level3
```

After Nav2 is active, send a goal along the center aisle in another sourced
terminal:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 6.0, y: 0.0}, orientation: {w: 1.0}}}}'
```

While the robot is still near the start, run this in a third sourced terminal:

```bash
GZ_PARTITION=orchard_level3 ros2 run ros_gz_sim create -world orchard \
  -file "$(ros2 pkg prefix --share orchard_sim)/models/obstacle_0/model.sdf" \
  -name level3_blocker -x 2.7 -y 0 -z 0.5
```

The box enters the lidar scan and the costmaps. Watch the robot detour in
Gazebo and look for the action result. Restart the simulation to repeat.

## Level 3 patrol recovery

Enable task replanning during a drive with:

```bash
ros2 run orchard_sim patrol --ros-args -p replan_on_failure:=true
```

After an aborted goal or a confirmed timeout cancellation, the patrol skips
that waypoint for the rest of this run and replans the remaining points from
the current pose. If no complete route is available, it can visit a reachable
point and check the remaining points again. If nothing is reachable, it stops.
The JSONL record lists skipped points, unreachable points and replanned routes.
An incomplete patrol is recorded as `partial` and exits with a nonzero status.

To reproduce the blocked-waypoint test, start a fresh simulation with
`gz_partition:=orchard_level3`, then use this patrol command:

```bash
ros2 run orchard_sim patrol --ros-args -p replan_on_failure:=true \
  -p waypoints_file:="$(ros2 pkg prefix --share orchard_sim)/config/level3_replan_points.yaml" \
  -p goal_timeout_sec:=70.0
```

In a third sourced terminal, set the model path before starting the patrol:

```bash
box="$(ros2 pkg prefix --share orchard_sim)/models/obstacle_0/model.sdf"
```

When the patrol prints `entry ... SUCCEEDED`, spawn the box using the
Gazebo service:

```bash
GZ_PARTITION=orchard_level3 gz service -s /world/orchard/create \
  --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 \
  --req "sdf_filename: \"$box\" name: \"level3_blocker\" pose: {position: {x: 2.7 z: 0.5} orientation: {w: 1}}"
```

The second waypoint is inside the box, near the face seen by the lidar.
For a baseline comparison, restart the simulation and use the same target
file and box position with `replan_on_failure:=false`.
