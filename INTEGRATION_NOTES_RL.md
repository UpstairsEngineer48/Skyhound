# Note for the next AI: make the hexapod follow the drone's map with the RL policy

## Goal
In `skyhound_mission.launch.py` the drone sweeps and maps, then the hexapod walks a planned tour of the victims. Today the walking is done by the hand-written gait node `cmd_vel_gait` (`cmd_vel_fixed_heading.py`). Replace it by the RL policy node **`rl_gait`**. Everything upstream (map, planner, controller) stays.

## Data flow (existing)
`wp` (drone sweep) -> `mapper` + `victim_detector` -> latched `/sweep/done`, `/mapping/final`, `/victims/final` -> `wait_sweep_done` exits -> `release_hexapod` spawns the hexapod (`spawn_hexa.launch.py`, world `multicopter`) and starts: `hexa_odom_bridge` (`/odom`), the gait node, `hexa_planner` (`planner_node`: visibility-graph shortest path on `/map`, publishes `/hexa/path`), `hexa_controller` (`controller_node`: pure pursuit, publishes **`/cmd_vel`** Twist at 20 Hz and `/hexa/goal_reached`), `hexa_autostart` (publishes `/hexa/plan_victims` after odometry is up).
The gait node is the only thing that must change: it consumes `/cmd_vel` and publishes `JointTrajectory` on `/hexapod_joint_trajectory_controller/joint_trajectory`.

## The RL node (`hexapod_control/rl_gait.py`, `ros2 run hexapod_control rl_gait`)
- In: `/imu` (orientation + gyro), `/joint_states` (18 joints named `hexa_Joint{1..6}_{1..3}`), `/cmd_vel`. Out: one JointTrajectory point per step (absolute positions, radians) on the topic above.
- Policy: MLP 63-54-42-30-18, ELU, linear output; files in `src/hexapod_control/policies/` (found automatically via the package share dir; override with `-p policy_base:=/abs/path/hexa_policy`, no extension).
- Observation (63) = gyro*0.25, projected gravity (from the IMU quaternion), cmd*[2,2,0.25], joint pos, joint vel*0.05, previous scaled action. Target = clip(default_pose(all zeros) + 0.2*action, joint limits). Step period 0.016 s.
- **Commands are in the BODY frame** and are clipped to vx 0.4, vy 0.4, wz 0.8. Linear commands below 0.02 m/s norm are zeroed (stand), and a command older than 0.5 s becomes zero. There is no yaw-hold and no "world" frame mode.
- Starts only after `/imu` and all 18 joint states arrived, moves to the all-zero stand pose over 2 s, then walks. It logs every 3 s: `real-time factor | policy steps per sim s (want 62.5) | imu Hz | joint_states Hz | mean tracking err`.
- `pace:=wall` (default) is the old wall-clock timer, identical to the version tested in the sandbox. `pace:=sim` (opt-in, jitter suspected, UNVERIFIED) steps once per 16 ms of simulated time using the IMU stamp, so no `/clock` bridge is needed. It needs the IMU at 100 Hz, and because IMU stamps are 10 ms apart the steps are 10 or 20 ms apart instead of an even 16 ms, which the policy was not trained for. A better fix is a ROS sim-time timer (`use_sim_time` + bridged `/clock`).

## What was changed (DONE in `skyhound_sim/launch/skyhound_mission.launch.py`)
- Launch arg `gait:=1|tripod`, `2|ripple`, `3|rl`; **default is rl**. Invalid values fall back to rl with a log line.
- rl: starts a `/clock` bridge (`ros_gz_bridge`, `rl_clock_bridge:=false` to skip it) and `rl_gait` 10 s after the spawn with `use_sim_time:=true`; the controller gets `cmd_frame=body`. tripod/ripple: the old `cmd_vel_gait` and `cmd_frame=gait_world`, exactly as before.
- rl options: `rl_speed` (speed limiter, 1.0 = off), `rl_debug`, `rl_yaw_hold` and `rl_track_hold` (both false in the mission: the pure-pursuit controller already closes the loop on `/odom`, and the holds would fight its small corrections). `hold_idle` (stand still at zero command) stays on.
- Controller speed limits are still the yaml's `v_max 0.12`, `w_max 0.6` (old gait limits). The policy was tested to 0.3, so they can be raised in `hexapod_control.yaml` once a full run works.
- Drone sweep speed cap in `hexacopter_control/wp.py`: 0.8 -> 1.1 m/s (images corrupt at 1.2 and 1.5).
- Not run in Gazebo: the launch logic was only exercised with stubs (right nodes and `cmd_frame` for every gait value).

## Verify (in this order)
1. Build with the one-time steps in `HEXAPOD_TUNING_CHANGES.md` and confirm the gain log line says 0.5.
2. Alone, without the mission: `ros2 run hexapod_control rl_gait`, then `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"` (a space after every colon; `-r 10` because commands expire after 0.5 s). Expect steps per sim s about 62.5, imu about 100 Hz, forward about 0.2 to 0.25 m/s, turn `{angular: {z: 0.5}}` about 0.5 rad/s.
2b. Standing check: projected gravity should read about (0, 0, -1) with the robot flat. If not, the IMU frame is rotated relative to the base and the gravity term needs a rotation.
3. Then the full `skyhound_mission.launch.py gait:=rl`: the hexapod should leave the spawn point toward the first victim, turn in place for large heading errors, and report `/hexa/goal_reached`.

## Known risks and open questions
- Velocity cap is 5 rad/s and effort 20 Nm in the URDFs, both are my choices from a sandbox investigation and the cap is untested in Gazebo. Ask the club senior who wrote the URDF whether 2 rad/s is a real servo limit; if it is, retrain with the cap (`hexa_env.py` in MuJoCo) instead.
- Policy was trained on flat ground (flat and uneven versions exist); the combined world's drone/hexapod physics is 1 ms and real-time factor 1.0, but with drone cameras the real factor can fall below 1. That is why pacing is by sim time.
- Remaining sim-to-sim gap after the tuning is small (open-loop replay 92 to 98 % of MuJoCo speed). Contact differences (full STL collision meshes in Gazebo, foot spheres in MuJoCo) are the next suspect, then retraining with randomized actuator gain, damping and latency.
- Re-validate any model change on a throw-away copy first: `bash hexa_sandbox_run.sh` (env knobs `GAIN`, `VEL_LIMIT`, `EFF_LIMIT`, `IMU_RATE`, `PATCH_PLUGIN`) copies the workspace, tests it headless and deletes the copy.

## Axis convention
The owner observed that `/cmd_vel` linear.x makes the hexapod walk along its visual SIDE and linear.y along its visual forward/back (MuJoCo vs Gazebo model axes). The policy's command frame is the base frame that `/odom` and `/imu` use (the straight-line hold, which assumes that, worked), so in `cmd_frame=body` the controller and the policy already agree: the robot simply "forward-walks" along the odom heading, whatever it looks like. No remap is believed to be needed. **Check on the first mission run:** if the hexapod walks 90 degrees off the planned path, the frames differ and the command needs a 90-degree rotation (sign by testing).

## Extra rl_gait features added after the first tests (all `--ros-args -p name:=value`)
`speed_scale` (default 1.0), `yaw_hold` (on), `yaw_kp`, `yaw_max`, `track_hold` (on; cross-track PI correction from `/odom`, `track_kp` 0.8, `track_ki` 0.3, `track_max` 0.1 m/s), `hold_idle` (on; holds the stand pose at zero command), `debug` (prints the cross-track error and correction once per second). Turn `track_hold` off inside the mission if the pure-pursuit controller and the hold fight each other.

## Update: speed, RViz markers, victim overlay (not run in Gazebo)
- **Why the hexapod was slow.** The controller capped the walk at `v_max 0.12` m/s plus `gait_max_vx 0.15 / gait_max_vy 0.10` (limits of the OLD hand-written gait; see `controller_node.py`). The RL policy is trained to 0.4 and Gazebo walks about 20 % above the command (0.3 -> ~0.37), so the policy was being asked for under a third of what it can do. Planned tour in `skyhound_world.sdf`: 14 victims + home = 50.8 m (`offline_demo --sdf ... --start 4.1 0`). At 0.12 that is about 6 min of SIM time; wall time is that divided by the real-time factor.
- **Now:** launch arg `v_max` (default 0.30, rl gait only; tripod/ripple keep 0.12 / 0.15 / 0.10), yaml `v_max 0.30`, `gait_max_vx/vy 0.4`. Try `v_max:=0.25` first if the walk looks unstable, 0.35 to push. `rl_speed` still multiplies on top (keep it 1.0).
- **Real-time factor** is the second multiplier. `rl_gait` logs it every 3 s ("real-time factor ..."); Gazebo's bottom bar shows it too. `despawn_drone:=true` (opt-in, UNTESTED) removes `X4` via `/world/multicopter/remove` 5 s after the hexapod is released (ignored with `drone_follows:=true`). Not tried: 2 ms physics step, box collisions (`hexapod_rl.urdf.xacro`) instead of full STL meshes; both change the dynamics the policy was tuned on.
- **RViz markers:** new node `robot_markers` (hexacopter_control, `markers:=false` to skip) publishes `/viz/robots`: drone = cyan disc, hexapod = magenta disc (dark ring so they show on the white map), each with an arrow along its velocity, longer when faster, capped (drone 1.0 m, hexapod 0.8 m), no arrow when hovering/standing. Params: `*_arrow_gain/min/max`, `*_rgb`, `labels`. The old `/drone/pose` and `/odom` arrow displays are disabled in `skyhound.rviz` (nothing published `/drone/pose` in the default mission: only `follower` does).
- **Victim overlay** (`/debug/victims`, `hexa_common.draw_victims`): square (param `box_colour`, default red) around every plate and a big black chip with the detected colour in capitals plus a swatch. `detect_blobs(..., boxes=True)` returns the bounding box as a 5th element; the default call is unchanged.
- After pulling these in: `colcon build --symlink-install --packages-select hexacopter_control skyhound_sim hexapod_control` (a new entry point needs a rebuild), then `source install/setup.bash`.
