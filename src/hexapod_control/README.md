# hexapod_control

Two things, one shared coordinate system:

1. **Shortest obstacle-avoiding path** on the map the hexacopter generates (`planner_node`, for the hexapod *or* the drone).
2. **Hexapod controller** that makes the gait node (`cmd_vel_fixed_heading.py`) follow a path or walk to a coordinate (`controller_node`).

ROS-free cores: `visibility_planner.py`, `controller_core.py`, `coords.py`, `map_io.py` (numpy + OpenCV only).

## Coordinate system (`coords.py`)
`map` frame = Gazebo world frame, ENU: +x forward, +y left, +z up, yaw CCW from +x. The drone spawns at the origin so its odometry already is `map`.
Hexapod odometry is converted with `map_T_odom` (`odom_x`, `odom_y`, `odom_yaw` params) if `/odom` is relative to its spawn pose.
Occupancy grids use the mapper's convention: -1 unknown / 0 free / 100 occupied, row = y, col = x, `origin` = lower-left *corner* of cell (0,0).
`HEXAPOD` (radius 0.33 + margin 0.07 m) and `DRONE` (0.35 m, z = 2 m) profiles set how much obstacles are inflated.

## Planner
raw map -> inflate by robot footprint -> obstacle corner nodes (`contour`: convex corners of the outline, exact; `hull`: convex-hull vertices) -> visibility graph (edges checked on the inflated grid, so always collision-free) -> A* (Euclidean heuristic). Output: the bends only, start to goal.
On your world: 4.5 % shorter than 8-connected grid A* (142.7 m vs 149.5 m over the 14 victims), ~35 ms per query.
Unknown cells are blocked; a start/goal inside an inflated obstacle is snapped to the nearest free cell (logged); unreachable goals return `ok=False`.

## Controller
Pure pursuit on the path (resampled every 5 cm, corners kept) + heading control: it turns on the spot if the heading error is > 40°, then walks facing the carrot; tapers to the goal; commands stay inside the gait node limits (vx 0.15, vy 0.10, wz 0.8) and are published at 20 Hz (the gait node times out after 0.5 s). Stale odometry -> zero command.

**Gait node command frame must match `cmd_frame`:** gait menu `1 body` <-> `cmd_frame:=body` (default); gait menu `0 world` <-> `cmd_frame:=gait_world` (start the controller before the robot turns).

## Use
```bash
cp -r hexapod_control ~/Skyhound/src/ && cd ~/Skyhound && colcon build --packages-select hexapod_control && source install/setup.bash
ros2 launch hexapod_control hexapod_control.launch.py cmd_frame:=body                    # /map from the drone mission
ros2 launch hexapod_control hexapod_control.launch.py map_file:=$HOME/hexacopter_map.yaml  # or the saved map
ros2 topic pub --once /hexa/goal geometry_msgs/msg/PoseStamped "{pose: {position: {x: 14.0, y: -1.0}}}"   # plan + walk
ros2 topic pub --once /hexa/plan_victims std_msgs/msg/Empty "{}"           # tour through /victims and home
ros2 topic pub --once /hexa/goto geometry_msgs/msg/PoseStamped "{pose: {position: {x: 2.0, y: 0.0}}}"    # straight line, no planning
ros2 topic pub --once /hexa/cancel std_msgs/msg/Empty "{}"
```
Topics: planner `/map`,`/odom`,`/hexa/goal`,`/victims` -> `/hexa/path`,`/hexa/inflated_map`,`/hexa/plan/markers`; controller `/hexa/path`,`/hexa/goto`,`/odom` -> `/cmd_vel`,`/hexa/goal_reached`.
For the drone: `ros2 run hexapod_control planner_node --ros-args -p robot:=drone -p odom_topic:=/model/X4/odometry -p inflate:=false -r /map:=/map_inflated` (path poses carry z = 2 m).

## Without ROS
```bash
python3 -m hexapod_control.sdf_to_map hexacopter.sdf ~/hexacopter_map     # ground-truth map from the world file
python3 -m hexapod_control.offline_demo --map ~/hexacopter_map.yaml --victims ~/hexacopter_map_victims.json --out demo.png
python3 -m pytest test
```
`gait_model.py` is a kinematic stand-in for the gait node (limits, slew, latency, drift), not a leg physics model.

## Gait nodes (moved here from hexa_description)
```bash
pip install rich                      # the gait menu / teleop UI
ros2 run hexapod_control cmd_vel_gait # omnidirectional gait on /cmd_vel   (menu: 1 = body frame)
ros2 run hexapod_control pretty_teleop
```
Also: `cmd_vel_gait_debug`, `gait_forward[_closed]`, `gait_ripple[_closed]`, `gait_sideways[_closed]`. Running the .py files directly still works.
