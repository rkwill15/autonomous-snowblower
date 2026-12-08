# SnowBot: autonomous sidewalk snowblower (ROS 2 Jazzy / Gazebo Harmonic)

The robot plows the **left** lane of a sidewalk while avoiding obstacles, drives back down
the plowed path to the start, turns, and plows the **right** lane.

```
PASS_1 (left lane) -> RETURN (back along the plowed path) -> TURN_SPIN -> TURN_SHIFT -> PASS_2 (right lane) -> DONE
```

## Build

Delete any old `build/ install/ log/` first. An old `install/` predates the
`sidewalk_*.sdf` worlds and `slam_toolbox.yaml`, and launch files read their config and
worlds from `install/`, not `src/`. Rebuild after every change to a config, world or launch file.

```bash
cd ~/autonomous-snowblower
rm -rf build install log
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Needs (apt): `ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox
ros-jazzy-robot-localization ros-jazzy-ros-gz ros-jazzy-xacro`.

## Run (three terminals, each with `source install/setup.bash`)

```bash
# 1. Simulator: pick a world
ros2 launch navigation snowbot_sim.launch.py world:=empty        # clear sidewalk
ros2 launch navigation snowbot_sim.launch.py world:=obstacles    # bollard + bin on the sidewalk

# 2. Nav2 (use_sim_time now defaults to true; use_sim_time:=false is for the real robot)
ros2 launch navigation navigation.launch.py

# 3. Mission (start it once terminal 2 says the Nav2 nodes are active)
ros2 run navigation waypoint_follower                                  # asks for feet
ros2 run navigation waypoint_follower --ros-args -p distance_ft:=25    # no prompt
```

Coordinates used everywhere below are the `odom` frame: the origin is where the robot spawned,
+x runs down the sidewalk, +y is the robot's left. The left curb is at y = +0.85, the right
curb at y = -1.35 (a 2.2 m sidewalk). There are about 15 m (about 49 ft) of sidewalk ahead of
the start line, so keep `distance_ft` under about 45.

`world:=obstacles` adds a bollard (0.24 m wide) at x = 3.7 m, 0.75 m right of the start line,
and a 0.36 m bin at x = 7.0 m that sticks into the left lane (y from +0.12 to +0.48). To get
past the bin the robot has to move right to about y = -0.6.

## Mission parameters

`ros2 run navigation waypoint_follower --ros-args -p name:=value`

| parameter | default | meaning |
|---|---|---|
| `distance_ft` | 0 | length to clear; 0 asks on the terminal |
| `lane_left_y` | 0.0 | odom y of the left lane (the start line) |
| `lane_right_y` | -0.50 | odom y of the right lane |
| `node_spacing_m` | 1.0 | spacing of the lane nodes sent to Nav2 |
| `max_retries` | 2 | re-sends of a leg that Nav2 rejects or fails before the mission aborts |
| `log_csv` | `~/snowblower_mission_log.csv` | diagnostics log (see below) |

The default lanes keep the robot's side about 0.43 m from each curb. The two auger swaths
(0.64 m wide) overlap by 0.14 m and leave roughly 0.5 m unplowed beside each curb. Move the
lanes outward with the two `lane_*_y` parameters if you want less.

## Reading `~/snowblower_mission_log.csv`

One row every 0.5 s: `wall_s, sim_s, state, x, y, yaw_deg, lane_y, lane_err_m, pass_dist_m,
map_odom_x, map_odom_y, map_odom_yaw_deg, sensed_left_curb_b, sensed_right_curb_b`.

* `lane_err_m` is how far the robot is from the lane it should be in. A healthy pass stays
  within a few centimetres.
* `map_odom_*` is the SLAM correction. Goals are sent in `odom` but Nav2 plans in `map`, so
  if `lane_err_m` grows **while `map_odom_y` / `map_odom_yaw_deg` change**, SLAM drift is
  moving the goals. If `lane_err_m` grows while they stay put, look at odometry/IMU (yaw drifting)
  or the controller and the physics.
* `sensed_*_curb_b` is the camera's distance to each curb from the robot centre. `y + sensed_left_curb_b`
  should stay near 0.85. It is coarse (off by up to about 0.15 m when the robot is close to the
  left curb), so use it for trends only.

When the robot still veers, send back the CSV and the Nav2 terminal lines containing
`Collision ahead`, `Failed to make progress`, `spin`, `backup` or `Aborting`. Also run
`ros2 param get /controller_server use_sim_time`, which must print `True`.

## What changed and why

**`waypoint_follower.py` (rewritten).**
The old mission re-sent a *rolling* goal a fixed distance ahead of the robot every second, so
Nav2 could never arrive at any node. Pass 1 ended on an odometer estimate, a failed Nav2 result
counted as arriving during the return, and the left lane was recomputed from the depth camera
on every update. That estimate is biased (see the perception change below), and in my
emulation it slowly pulled the lane about 0.2 m to the left with nothing pulling it back.
The new mission uses fixed lanes. Each pass is one `NavigateThroughPoses` goal through nodes
every 1 m that ends at a real end node, and the pass ends on Nav2's own `SUCCEEDED`
(with a 0.35 m fallback). Rejected or failed legs are retried up to `max_retries` times, then
the mission aborts. The return replays the recorded breadcrumbs backwards with `FollowPath`.
The U-turn is a spin followed by a shift to the right lane. The map is saved after pass 1.
The old LiDAR lane-shifting (`select_adaptive_lane_y`) is gone; obstacle avoidance now comes
from the Nav2 costmaps re-planning between the lane nodes.

**`nav2_params.yaml`.**
Both costmaps had `inflation_radius: 0.42`, equal to the robot's inscribed radius, so there was
no cost gradient outside the footprint. In my A* model the planned path passed the bin with
about 5 cm of nominal margin, and a check with the real rectangular footprint showed it
overlapping the bin. Both are now `inflation_radius: 0.70`, `cost_scaling_factor: 3.0`, which
leaves about 0.2 m between the robot's side and the bin in the same model.

**`navigation.launch.py`.**
`use_sim_time` was hard-coded to `False`, so Nav2 ran on wall time against a Gazebo clock. It
is now a launch argument that defaults to `true`. The extra `ekf_filter_node` is gone: it
never matched the node name in `ekf.yaml` (`ekf_filter_node_odom`), so it ran with no
parameters next to the real EKF from `snowbot_sim.launch.py`. Use `launch_ekf:=true` only if
you run this file without the sim launch.

**`pointcloud_filter_node.py`.**
Curb points ignored the camera's +0.08 m sideways mount offset. They also sat in the curb's
"shadow": the first ground the camera can see beyond a curb is about 17 cm outside the left
curb and 32 cm outside the right one. Together the old code put the curb obstacles 9 cm too
far out on the left and 40 cm too far out on the right. The node now adds the offset and slides
each drop-off point up along its camera ray onto the sidewalk plane (the `project_to_slab`
parameter turns this off, and `curb_height` is 0.12 m). In the depth-camera model the curb
obstacles land within about 2 cm of the real edges when the robot is on its lane.

## What is and isn't verified

I had no ROS or Gazebo here, so none of this has run in Gazebo. The mission logic ran against
a fake Nav2: four scenarios (nominal, a yaw-biased robot, rejected goals, a mid-pass failure)
all finish in `DONE`. The perception and inflation numbers come from a ray-cast depth camera
and an A* costmap model.

I did **not** reproduce a large veer. The original code only crept about 0.2 m left in
emulation. Candidates that need your machine to confirm or rule out:

1. `use_sim_time` mismatch (`ros2 param get /controller_server use_sim_time`).
2. In the obstacle world, a collision-check failure followed by Nav2's recovery behaviour, which
   spins counter-clockwise (left). Look for `spin` in the Nav2 terminal.
3. SLAM `map -> odom` drift (`map_odom_*` columns).
4. Physics: the auger resting on the slab edge tilts the robot nose-down, which changes the
   camera view and may add yaw drag.
5. EKF / IMU yaw drift (`yaw_deg` column).

Follow-ups left alone: a custom behaviour tree that backs up instead of spinning left, and
re-adding obstacle-driven lane shifting if you want it.
