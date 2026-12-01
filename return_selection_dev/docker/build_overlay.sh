#!/usr/bin/env bash
# Run inside the teammate Docker environment. No pip/apt install or hardware startup.
set -eo pipefail
TASK_PROJECT_ROOT="${1:?project root is required}"
TASK_OVERLAY_ROOT="$TASK_PROJECT_ROOT/ros_ws"
source /opt/ros/jazzy/setup.bash
python3 -c 'import pymodbus; assert pymodbus.__version__ == "3.16.2", pymodbus.__version__'
mkdir -p "$TASK_OVERLAY_ROOT/src"
cp -R "$TASK_PROJECT_ROOT/ws_cobot2/src/lockerbot_interfaces" "$TASK_OVERLAY_ROOT/src/"
cp -R "$TASK_PROJECT_ROOT/ws_dsr/src/doosan-robot2/dsr_msgs2" "$TASK_OVERLAY_ROOT/src/"
cp -R "$TASK_PROJECT_ROOT/ws_dsr/src/onrobot-ros2/onrobot_rg_msgs" "$TASK_OVERLAY_ROOT/src/"
cp -R "$TASK_PROJECT_ROOT/ws_dsr/src/onrobot-ros2/onrobot_rg_control" "$TASK_OVERLAY_ROOT/src/"
cp -R "$TASK_PROJECT_ROOT/return_selection_dev" "$TASK_OVERLAY_ROOT/src/lockerbot_return_selection"
python3 - "$TASK_OVERLAY_ROOT/src/dsr_msgs2" <<'PY'
from pathlib import Path
import sys
package=Path(sys.argv[1])
services=("GetCurrentTcp","GetRobotState","CheckMotion","GetCurrentPose","Fkin","Ikin","GetCurrentPosj","GetSolutionSpace","MoveJoint","GetCurrentToolFlangePosx", "MoveLine","MoveStop","GetToolDigitalInput","GetCtrlBoxDigitalInput","GetCtrlBoxDigitalOutput","SetCtrlBoxDigitalOutput")
lines=["cmake_minimum_required(VERSION 3.8)","project(dsr_msgs2)",
       "find_package(ament_cmake REQUIRED)","find_package(rosidl_default_generators REQUIRED)",
       "rosidl_generate_interfaces(${PROJECT_NAME}"]
for name in services:
    assert (package/"srv"/(name+".srv")).is_file()
    lines.append('  "srv/'+name+'.srv"')
lines += [")","ament_export_dependencies(rosidl_default_runtime)","ament_package()"]
(package/"CMakeLists.txt").write_text("\n".join(lines)+"\n")
PY
cd "$TASK_OVERLAY_ROOT"
colcon --log-base "$TASK_OVERLAY_ROOT/log" build \
  --base-paths "$TASK_OVERLAY_ROOT/src" --build-base "$TASK_OVERLAY_ROOT/build" \
  --install-base "$TASK_OVERLAY_ROOT/install" \
  --packages-select lockerbot_interfaces dsr_msgs2 onrobot_rg_msgs onrobot_rg_control lockerbot_return_selection \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
cat > "$TASK_PROJECT_ROOT/setup.bash" <<'SETUP'
# Source this AFTER any existing robot workspace; creates no node or connection.
source /opt/ros/jazzy/setup.bash
source /opt/lockerbot/ros_ws/install/setup.bash
export PYTHONPATH="/opt/lockerbot/ws_cobot2/src/lockerbot_storage:${PYTHONPATH:-}"
SETUP
