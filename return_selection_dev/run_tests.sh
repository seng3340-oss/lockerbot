#!/usr/bin/env bash
# Build products, logs and copied ROS sources stay under a disposable /tmp folder.
set -eo pipefail
TASK_DEV_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$TASK_DEV_ROOT${PYTHONPATH:+:$PYTHONPATH}"
TASK_REFERENCE_ROOT="$(python3 "$TASK_DEV_ROOT/lockerbot_return_selection/reference.py")"

case "${1:-}" in
  "")
    python3 -m unittest discover -s "$TASK_DEV_ROOT/tests" -v
    ;;
  --ros)
    TASK_TEST_ROOT="$(mktemp -d /tmp/lockerbot-return-ros-XXXXXX)"
    trap 'rm -rf -- "$TASK_TEST_ROOT"' EXIT
    mkdir -p "$TASK_TEST_ROOT/src"
    cp -R -- "$TASK_REFERENCE_ROOT/ws_cobot2/src/lockerbot_interfaces" "$TASK_TEST_ROOT/src/"
    cp -R -- "$TASK_REFERENCE_ROOT/ws_dsr/src/doosan-robot2/dsr_msgs2" "$TASK_TEST_ROOT/src/"
    cp -R -- "$TASK_REFERENCE_ROOT/ws_dsr/src/onrobot-ros2/onrobot_rg_msgs" "$TASK_TEST_ROOT/src/"
    cp -R -- "$TASK_REFERENCE_ROOT/ws_dsr/src/onrobot-ros2/onrobot_rg_control" "$TASK_TEST_ROOT/src/"
    mkdir -p "$TASK_TEST_ROOT/src/lockerbot_return_selection"
    cp -R -- "$TASK_DEV_ROOT/lockerbot_return_selection" "$TASK_DEV_ROOT/resource" \
      "$TASK_DEV_ROOT/setup.py" "$TASK_DEV_ROOT/setup.cfg" "$TASK_DEV_ROOT/package.xml" \
      "$TASK_TEST_ROOT/src/lockerbot_return_selection/"
    # Generate only the required dsr services used by our adapter. This changes
    # the disposable /tmp COPY's build list, never the reference package/files.
    python3 - "$TASK_TEST_ROOT/src/dsr_msgs2" <<'PY'
from pathlib import Path
import sys
package = Path(sys.argv[1])
services = ("GetCurrentTcp", "GetRobotState", "CheckMotion", "GetCurrentPose",
            "Fkin", "Ikin", "GetCurrentPosj", "GetSolutionSpace", "MoveJoint", "GetCurrentToolFlangePosx",
            "MoveLine", "MoveStop", "GetToolDigitalInput", "GetCtrlBoxDigitalInput", "GetCtrlBoxDigitalOutput", "SetCtrlBoxDigitalOutput",
            "GetToolForce")
for name in services:
    assert (package / "srv" / (name + ".srv")).is_file()
lines = ["cmake_minimum_required(VERSION 3.8)", "project(dsr_msgs2)",
         "find_package(ament_cmake REQUIRED)", "find_package(rosidl_default_generators REQUIRED)",
         "rosidl_generate_interfaces(${PROJECT_NAME}"]
lines += ['  "srv/' + name + '.srv"' for name in services]
lines += [")", "ament_export_dependencies(rosidl_default_runtime)", "ament_package()"]
(package / "CMakeLists.txt").write_text("\n".join(lines) + "\n")
PY
    source /opt/ros/jazzy/setup.bash
    # This environment has Fast DDS installed; the inherited Cyclone RMW may be absent.
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    # Integration uses local, uniquely named fake services only.
    unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    export ROS_LOG_DIR="$TASK_TEST_ROOT/ros-log"
    (
      cd -- "$TASK_TEST_ROOT"
      colcon --log-base "$TASK_TEST_ROOT/log" build \
        --base-paths "$TASK_TEST_ROOT/src" --build-base "$TASK_TEST_ROOT/build" \
        --install-base "$TASK_TEST_ROOT/install" --packages-select lockerbot_interfaces dsr_msgs2 onrobot_rg_msgs onrobot_rg_control lockerbot_return_selection \
        --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
    )
    source "$TASK_TEST_ROOT/install/setup.bash"
    ros2 pkg executables lockerbot_return_selection
    python3 "$TASK_DEV_ROOT/tests/run_ros_tests.py"
    ;;
  *)
    echo '사용법: bash run_tests.sh [--ros]' >&2
    exit 2
    ;;
esac
