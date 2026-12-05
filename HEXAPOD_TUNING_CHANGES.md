# Hexapod tuning: what differs from the "normal" hexapod

**Baseline** = the hexapod workspace `~/hexapod_ws` (`hexa_description` + `hexa_simulation`) that `hexa_sandbox_run.sh` copies and tests. Skyhound's `hexa_description` is the same model.
**Goal** = make the Gazebo hexapod behave like the MuJoCo robot the RL policy (`hexa_policy.npz/.json`) was trained on. Measured in the sandbox, forward speed went from about 28 % of MuJoCo (turn 0 rad/s) to about 105 % (turn 106 %).

## One-time steps for this workspace
```bash
python3 tools/apply_hexa_tuning.py        # ALREADY APPLIED in this zip (URDF limits, IMU rate, launch env, policy files). Safe to re-run.
bash tools/setup_patched_plugin.sh        # NOT applied: needs github.com. Clones + patches gz_ros2_control INTO src/ (gain 0.1 -> 0.5)
colcon build --symlink-install && source install/setup.bash
```
Without the second step the gain stays at 0.1 and the legs are about 3x too slow. Check after every launch: the log must contain `The position_proportional_gain has been set to: 0.5` (also `ros2 param get /gz_ros2_control position_proportional_gain`).
Undo the plugin: `rm -rf src/gz_ros2_control_patched` and rebuild. Undo everything else: use the original Skyhound.zip.

## The changes
| # | Change | Normal hexapod | Tuned | Where | Status |
|---|---|---|---|---|---|
| 1 | Plugin position gain | 0.1 (apt `gz_ros2_control` 0.7.21; yaml cannot change it, the node reads it before the yaml loads) | **0.5** | `tools/setup_patched_plugin.sh` builds humble `gz_ros2_control` (commit fdd7ab9) in `src/gz_ros2_control_patched`, `constexpr double default_gain` 0.1 -> 0.5 | Tested in sandbox (log line 0.5, plugin loaded from the temp build) |
| 2 | Joint velocity limit | 2 rad/s on all 18 joints | **5 rad/s** | `<limit velocity>` in `hexapod.urdf.xacro`, `hexapod_rl.urdf.xacro`, `hexapod.urdf` | Sandbox tested at **10**, NOT at 5 (see notes) |
| 3 | Joint effort limit | 5 Nm | **20 Nm** | same `<limit effort>` tags | Sandbox tested at 20 only with gain 0.3 |
| 4 | IMU update rate | 50 Hz (`hexapod.urdf.xacro`; the RL xacro already had 100) | **100 Hz** | IMU `<sensor>` in `hexapod.urdf.xacro` | Tested |
| 5 | Simulation-time pacing | policy stepped by wall-clock timer | steps once per 16 ms of **sim** time (IMU stamp) | new `hexapod_control/rl_gait.py` (`pace:=wall` is the DEFAULT = the tested timer; `pace:=sim` is an opt-in, see below) | `sim` mode offline-tested only; suspected of causing jitter (steps arrive 10/20 ms apart), so it is off by default |
| 6 | RL policy files | `~/hexa_policy.npz/.json` | `src/hexapod_control/policies/` (installed to `share/hexapod_control/policies/`; `rl_gait` finds them by default) | `setup.py` data_files + `tools/apply_hexa_tuning.py` | Files identical to the ones used in all sandbox runs |
| 7 | Plugin path | n/a | patched plugin's `lib` first on `IGN_GAZEBO_SYSTEM_PLUGIN_PATH` | `skyhound_sim/launch/sim.launch.py` (Gazebo server is started there) | Not run; sandbox set the same variable |
| 8 | Docs/notes | | this file, `INTEGRATION_NOTES_RL.md`, note in `controller.yaml` | | |

Unchanged on purpose: controller_manager `update_rate` 100 Hz, trajectory controller (position interface), no joint damping/friction, collisions (full STL meshes in `hexapod.urdf.xacro`, boxes in the RL xacro), physics 1 ms / real-time factor 1.0 in `skyhound_world.sdf`.

## Sandbox-only (never part of the model, re-create with `hexa_sandbox_run.sh` if you want them)
Temporary copy of the workspace, headless Gazebo (`ign gazebo -s`), temporary `/clock` bridge, restoring the Gazebo mesh paths for the copy, report collection (`hexa_report_*.tar.gz`). Env knobs of the sandbox script and their permanent equivalents: `GAIN`=#1, `VEL_LIMIT`=#2, `EFF_LIMIT`=#3, `IMU_RATE`=#4, `PATCH_PLUGIN`=#1.

## Measured in the sandbox (plugin gain 0.5, velocity limit 10, effort 5, flat `world.sdf`, 1 run each)
| Command | Gazebo | MuJoCo |
|---|---|---|
| forward 0.2 m/s | 0.232 m/s | 0.213 |
| forward 0.3 m/s | 0.371 m/s | 0.353 |
| turn 0.5 rad/s | 0.547 rad/s | 0.517 |

Earlier steps of the same investigation: gain 0.1 gave 28 %; a faster controller rate and effort-interface PD both made things worse; raising the velocity cap removed the straight 2 rad/s ramp; gain 0.3 gave about 78 %; effort 20 Nm fixed joints 2 and 3 in the step test (87 % and 84 % -> 100 %) without changing walking speed.

## Things to know before trusting this
- **Velocity 5 is untested.** In the MuJoCo rollouts the policy exceeds 5 rad/s in 0.07 % of samples at a 0.3 command and never at 0.2 or at the 0.5 turn (peak 5.3 rad/s), so 5 should barely clip it. The original 2 rad/s throttles it badly (policy is above 2 rad/s in 11 to 26 % of samples). Who set 2 and why is unknown (the xacro comment says "conservative defaults"). If it is the real servo limit, retrain with that cap in MuJoCo instead of raising it.
- **Effort 20 was a diagnostic**, not a need: walking speed did not change with it. MuJoCo trained with 5 Nm. If the real servos cannot give 20 Nm, set it back (`EFF_LIMIT=5 python3 tools/apply_hexa_tuning.py`).
- **Earlier "simulation-time pacing" was not actually active** in the sandbox runs: the `rl_gait.py` used there paced by a wall-clock timer (it ignored `-p sim_time:=true`). The results are valid because the real-time factor was 0.98 to 0.99, but with the drone and cameras running the factor may drop. The new `pace:=sim` mode fixes that; check the status line `policy steps per sim s` (want about 62.5).
- Everything was measured on the standalone hexapod world, not the combined Skyhound world.

## Mission integration and drone (added later)
- `skyhound_mission.launch.py`: `gait:=1|2|3` = tripod | ripple | rl, default **rl**; rl options `rl_speed` (limiter, 1.0 = off), `rl_debug`, `rl_yaw_hold`, `rl_track_hold`, `rl_clock_bridge`. Details in `INTEGRATION_NOTES_RL.md`.
- `rl_gait.py` now also has: stand-still hold, `speed_scale`, heading hold, straight-line (cross-track PI) hold, `debug`. In the standalone test with all of them on, the hexapod walked straight.
- Drone sweep speed cap 0.8 -> 1.1 m/s in `hexacopter_control/wp.py`.
- Velocity 5 / effort 20 / gain 0.5 together have now been run (standalone world, GUI, real-time factor 0.55 to 0.8) and walk well. The full mission with the RL gait has NOT been run yet.
