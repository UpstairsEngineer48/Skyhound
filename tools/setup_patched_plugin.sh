#!/usr/bin/env bash
# Clones gz_ros2_control (humble) INTO THIS WORKSPACE (src/gz_ros2_control_patched) and sets the plugin's default
# position_proportional_gain 0.1 -> GAIN (0.5). Nothing is installed system-wide: no apt, no sudo, no pip.
# Why: in the apt plugin (ros-humble-gz-ros2-control 0.7.21) the gain is read before controller.yaml is loaded, so it is stuck at 0.1.
# Tested commit: fdd7ab9 (humble, 2026-11-20). Usage: bash tools/setup_patched_plugin.sh      (GAIN=0.4 bash ... to change it)
set -eu
WS=${WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}
GAIN=${GAIN:-0.5}
PIN=${PIN:-fdd7ab9}
CL=$WS/src/gz_ros2_control_patched
command -v git >/dev/null||{ echo "git not found";exit 1;}
[ -d "$WS/src/hexa_description" ]||{ echo "not a Skyhound workspace: $WS";exit 1;}
[ -e "$CL" ]&&{ echo "$CL already exists. Delete it (rm -rf) to redo the setup.";exit 1;}
echo "[plugin] cloning ros-controls/gz_ros2_control (humble) into $CL"
GIT_TERMINAL_PROMPT=0 timeout 300 git clone -q -b humble https://github.com/ros-controls/gz_ros2_control "$CL"
if git -C "$CL" checkout -q "$PIN" 2>/dev/null;then echo "[plugin] pinned to tested commit $PIN"
else echo "[plugin] WARNING: tested commit $PIN not found, using humble tip $(git -C "$CL" log -1 --format=%h)";fi
for d in "$CL"/*/;do [ "$(basename "$d")" = gz_ros2_control ]||touch "$d/COLCON_IGNORE";done
[ -d "$CL/gz_ros2_control/src" ]||{ echo "gz_ros2_control package not found in the clone";exit 1;}
sed -i -E "/proportional_gain|default_gain/s/\b0\.1\b/$GAIN/" "$CL"/gz_ros2_control/src/*.cpp
[ -n "$(git -C "$CL" diff --stat)" ]||{ echo "[plugin] ERROR: no default 0.1 found, nothing patched";git -C "$CL" grep -n "default_gain";exit 1;}
echo "[plugin] patch applied:";git -C "$CL" diff -U0|grep '^[+-][^+-]'
echo "[plugin] next: cd $WS && colcon build --symlink-install && source install/setup.bash"
echo "[plugin] check after launch: the log line 'position_proportional_gain has been set to: $GAIN' must appear"
echo "[plugin] undo: rm -rf $CL  (then rebuild)"
