#!/usr/bin/env bash
# Gazebo-only teaching scene. Use --headless to validate without opening a desktop window.
set -eo pipefail
case "${1:-}" in
  ""|--headless) ;;
  *) echo "Usage: bash $0 [--headless]" >&2; exit 2 ;;
esac
source /opt/ros/humble/setup.bash
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
export ROS_DOMAIN_ID="${TBD6_TEACH_ROS_DOMAIN:-87}" ROS_LOCALHOST_ONLY=1
port=${TBD6_TEACH_GAZEBO_PORT:-11452}
export GAZEBO_MASTER_URI="http://127.0.0.1:$port"
if [[ ${1:-} != --headless ]]; then
  if [[ -z ${XAUTHORITY:-} ]]; then
    session_auth=$(systemctl --user show-environment 2>/dev/null | sed -n 's/^XAUTHORITY=//p')
    if [[ -n $session_auth ]]; then export XAUTHORITY="$session_auth"; fi
  fi
  export DISPLAY="${DISPLAY:-:0}"
fi
OUT=$(mktemp -d "${TMPDIR:-/tmp}/tbd6-teach.XXXXXX")
PIDS=()
MOVEIT_GROUP=""
cleanup() {
  if [[ -n "$MOVEIT_GROUP" ]]; then kill -TERM -- "-$MOVEIT_GROUP" 2>/dev/null || true; fi
  if (( ${#PIDS[@]} )); then
    kill "${PIDS[@]}" 2>/dev/null || true
    sleep 1
    if [[ -n "$MOVEIT_GROUP" ]]; then kill -KILL -- "-$MOVEIT_GROUP" 2>/dev/null || true; fi
    kill -KILL "${PIDS[@]}" 2>/dev/null || true
    wait "${PIDS[@]}" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
python3 - "$port" <<'PYPORT'
import socket
import sys
with socket.socket() as probe:
    probe.settimeout(0.5)
    port = int(sys.argv[1])
    if probe.connect_ex(("127.0.0.1", port)) == 0:
        raise SystemExit(f"Teaching Gazebo already running on port {port}")
PYPORT
echo "Logs: $OUT"
mode=${TBD6_TEACH_MODE:-sliders}
model_args=()
controllers=(arm_teach_controller)
if [[ "$mode" == moveit ]]; then
  model_args=(--moveit)
  controllers=(left_teach_controller right_teach_controller)
fi
python3 "$ROOT/scripts/internal/gz_teach_model.py" "$ROOT" "$OUT" "${model_args[@]}" > "$OUT/layout.txt"
valve_x=$(sed -n 's/^VALVE_X=//p' "$OUT/layout.txt")
base_z=$(sed -n 's/^BASE_Z=//p' "$OUT/layout.txt")
test -n "$valve_x" && test -n "$base_z"
gzserver "$OUT/teaching.world" \
  -slibgazebo_ros_init.so -slibgazebo_ros_factory.so >"$OUT/gzserver.log" 2>&1 &
PIDS+=("$!")
/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher --ros-args \
  -p robot_description:="$(cat "$OUT/tbd6_display.urdf")" \
  -p use_sim_time:=true >"$OUT/state.log" 2>&1 &
PIDS+=("$!")
spawn() {
  local name=$1
  shift
  timeout 34 ros2 run gazebo_ros spawn_entity.py -file "$OUT/$name.sdf" \
    -entity "$name" -timeout 25 "$@" >"$OUT/spawn-$name.log" 2>&1 || {
    cat "$OUT/spawn-$name.log" >&2
    return 1
  }
}
spawn table
spawn tbd6 -z "$base_z"
spawn valve -x "$valve_x" -Y 1.5707963267948966
for controller in joint_state_broadcaster "${controllers[@]}" gripper_controller; do
  timeout 30 ros2 run controller_manager spawner "$controller" --controller-manager-timeout 22 \
    >"$OUT/$controller.log" 2>&1 || { cat "$OUT/$controller.log" >&2; exit 1; }
done
# 臂关节归零：让启动姿态和「规划复位到零位」的目标完全一致
python3 - <<'PYZERO' >"$OUT/arm-zero.log" 2>&1 || true
import time
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

PAIRS = [
    ("left_teach_controller", [f"left_j{i}" for i in range(1, 7)]),
    ("right_teach_controller", [f"right_j{i}" for i in range(1, 7)]),
    ("arm_teach_controller", [f"{s}_j{i}" for s in ("left", "right") for i in range(1, 7)]),
]

rclpy.init()
node = rclpy.create_node("arm_initial_zero")
for controller, joints in PAIRS:
    client = ActionClient(node, FollowJointTrajectory, "/" + controller + "/follow_joint_trajectory")
    if not client.wait_for_server(timeout_sec=4):
        continue
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(joints)
    point = JointTrajectoryPoint()
    point.positions = [0.0] * len(joints)
    point.time_from_start = Duration(sec=2, nanosec=0)
    goal.trajectory.points = [point]
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future, timeout_sec=8)
    handle = future.result()
    if handle and handle.accepted:
        rclpy.spin_until_future_complete(node, handle.get_result_async(), timeout_sec=20)
    print(controller, "accepted" if handle and handle.accepted else "skipped")
node.destroy_node()
rclpy.shutdown()
PYZERO
# 夹爪初始张开：等控制器 action 就绪后走 follow_joint_trajectory
python3 - "$OUT/tbd6_display.urdf" <<'PYGRIP' >"$OUT/gripper-open.log" 2>&1 || true
import time
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
rclpy.init()
node = rclpy.create_node("gripper_initial_open")
client = ActionClient(node, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
if not client.wait_for_server(timeout_sec=15):
    print("夹爪 action 未就绪，跳过初始张开")
else:
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = ["left_finger_1_slide", "left_finger_2_slide",
                                   "right_finger_1_slide", "right_finger_2_slide"]
    point = JointTrajectoryPoint()
    point.positions = [0.01, 0.01, 0.01, 0.01]
    point.time_from_start = Duration(sec=1, nanosec=0)
    goal.trajectory.points = [point]
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10)
    handle = future.result()
    print("夹爪张开目标已发出" if handle and handle.accepted else "夹爪张开被拒绝")
    if handle and handle.accepted:
        rclpy.spin_until_future_complete(node, handle.get_result_async(), timeout_sec=20)
node.destroy_node()
rclpy.shutdown()
PYGRIP
if [[ ${1:-} != --headless ]]; then
  gzclient >"$OUT/gzclient.log" 2>&1 &
  PIDS+=("$!")
fi
if [[ "$mode" == moveit ]]; then
  python3 "$ROOT/scripts/internal/gz_teach_grasp.py" >"$OUT/grasp.log" 2>&1 &
  PIDS+=("$!")
  cfg="$ROOT/tbd6_moveit_config"
  export TBD6_MOVEIT_TEACH=1 TBD6_MOVEIT_URDF="$OUT/tbd6_display.urdf"
  setsid ros2 launch "$cfg/tbd6_move_group.launch.py" >"$OUT/move-group.log" 2>&1 &
  MOVEIT_GROUP=$!
  PIDS+=("$MOVEIT_GROUP")
  python3 "$ROOT/scripts/internal/gz_teach_scene.py" "$OUT" "$ROOT/out/teach-trajectory" >"$OUT/planning-scene.log" 2>&1 &
  scene_pid=$!
  PIDS+=("$scene_pid")
  for ((i=0;i<70;i++)); do
    [[ -f "$OUT/moveit-ready" ]] && break
    kill -0 "$scene_pid" 2>/dev/null || break
    sleep .5
  done
  if [[ ! -f "$OUT/moveit-ready" ]]; then
    tail -30 "$OUT/move-group.log" >&2
    cat "$OUT/planning-scene.log" >&2
    exit 1
  fi
  if [[ ${1:-} != --headless ]]; then
    /opt/ros/humble/lib/rviz2/rviz2 -d "$cfg/moveit.rviz" --ros-args       --params-file "$cfg/rviz_params.yaml" -p use_sim_time:=true       -p robot_description:="$(cat "$OUT/tbd6_display.urdf")"       -p robot_description_semantic:="$(cat "$cfg/tbd6.srdf")" >"$OUT/rviz.log" 2>&1 &
    PIDS+=("$!")
  fi
echo "MoveIt teaching scene ready (ROS domain $ROS_DOMAIN_ID)."
else
  python3 "$ROOT/scripts/internal/gz_teach_bridge.py" "$OUT/tbd6_display.urdf" >"$OUT/bridge.log" 2>&1 &
  PIDS+=("$!")
  if [[ ${1:-} != --headless ]]; then
    /opt/ros/humble/lib/joint_state_publisher_gui/joint_state_publisher_gui       --ros-args -p robot_description:="$(cat "$OUT/tbd6_display.urdf")"       -r joint_states:=/teach_slider_states >"$OUT/slider.log" 2>&1 &
    PIDS+=("$!")
  fi
echo "Joint-slider teaching ready (ROS domain $ROS_DOMAIN_ID)."
fi
wait -n "${PIDS[@]}"