#!/usr/bin/env bash
set -euo pipefail

WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$WORKSPACE_DIR"

as_ros_bool() {
  case "$1" in
    1|true|TRUE|True|yes|YES|on|ON) printf "true" ;;
    0|false|FALSE|False|no|NO|off|OFF) printf "false" ;;
    *) printf "%s" "$1" ;;
  esac
}

SEED="${SEED:-}"
FLOOR_COUNT="${FLOOR_COUNT:-3}"
ROOMS_PER_FLOOR="${ROOMS_PER_FLOOR:-4}"
BUILDING_WIDTH="${BUILDING_WIDTH:-20.0}"
BUILDING_LENGTH="${BUILDING_LENGTH:-36.0}"
DANGER_COUNT="${DANGER_COUNT:-3:6}"
DISTRACTOR_COUNT="${DISTRACTOR_COUNT:-4:8}"
# 默认同时启动 gzserver 和 Gazebo 图形客户端。
# 需要无界面运行时可使用 GUI=false ./auto.sh。
GUI="${GUI:-true}"
PAUSED="${PAUSED:-true}"
AUTO_UNPAUSE="$(as_ros_bool "${AUTO_UNPAUSE:-1}")"
AUTO_UNPAUSE_DELAY="${AUTO_UNPAUSE_DELAY:-6}"
START_CONTROLLER="${START_CONTROLLER:-1}"
START_VIRTUAL_JOY="${START_VIRTUAL_JOY:-0}"
CONTROLLER_FOREGROUND="${CONTROLLER_FOREGROUND:-1}"
# 默认启动自研 Frontier + NBV 自主探索：启动后自动生成并发布探索目标。
# 如需临时切换为 RViz 手工定点导航，可显式设置这两个变量为 false。
NAVIGATION_MODE="${NAVIGATION_MODE:-auto}"
case "$NAVIGATION_MODE" in
  auto|manual) ;;
  *)
    echo "未知 NAVIGATION_MODE=$NAVIGATION_MODE，允许 auto 或 manual。" >&2
    exit 2
    ;;
esac
# 一键启动恢复使用经过验证的 junior_ctrl/RL 键盘控制器。地形 QP 控制器
# 保留在代码中，但必须显式设置 CONTROL_BACKEND=terrain_qp 才会启动，
# 避免两个控制器同时向同一组关节发送命令。
CONTROL_BACKEND="${CONTROL_BACKEND:-legacy_rl}"
ENABLE_TERRAIN_KEYBOARD="$(as_ros_bool "${ENABLE_TERRAIN_KEYBOARD:-0}")"
START_BUILDING_CONTROL="${START_BUILDING_CONTROL:-1}"
ENABLE_SENSOR_DATA_DEFAULT="${ENABLE_SENSORS:-1}"
ENABLE_SENSOR_DATA="$(as_ros_bool "${ENABLE_SENSOR_DATA:-$ENABLE_SENSOR_DATA_DEFAULT}")"
ENABLE_LIVOX="$(as_ros_bool "${ENABLE_LIVOX:-$ENABLE_SENSOR_DATA}")"
ENABLE_LIVOX_IMU="$(as_ros_bool "${ENABLE_LIVOX_IMU:-$ENABLE_LIVOX}")"
ENABLE_REALSENSE_INPUT="${ENABLE_REALSENSE:-${ENABLE_DEPTH_CAMERA:-$ENABLE_SENSOR_DATA}}"
ENABLE_REALSENSE="$(as_ros_bool "$ENABLE_REALSENSE_INPUT")"
ENABLE_FRONT_CAMERA="$(as_ros_bool "${ENABLE_FRONT_CAMERA:-0}")"
ENABLE_VISION_INPUT="${ENABLE_VISION:-$ENABLE_REALSENSE}"
ENABLE_VISION="$(as_ros_bool "$ENABLE_VISION_INPUT")"
# YOLO 节点使用独立的 GPU Python 环境，避免把 CUDA 版 PyTorch 混入
# ROS 系统 Python。模型默认随 competition_vision 功能包分发。
VISION_PYTHON="${VISION_PYTHON:-/home/robot/miniconda3/envs/torch5060/bin/python}"
VISION_MODEL_PATH="${VISION_MODEL_PATH:-$WORKSPACE_DIR/src/competition_vision/models/best.pt}"
VISION_INPUT_TOPIC="${VISION_INPUT_TOPIC:-/real_sense/rgb/image_raw}"
VISION_ANNOTATED_TOPIC="${VISION_ANNOTATED_TOPIC:-/yolo/annotated}"
VISION_DETECTIONS_TOPIC="${VISION_DETECTIONS_TOPIC:-/yolo/detections}"
VISION_CONF_THRESHOLD="${VISION_CONF_THRESHOLD:-0.50}"
VISION_DEVICE="${VISION_DEVICE:-0}"
ENABLE_REFEREE_ODOM="$(as_ros_bool "${ENABLE_REFEREE_ODOM:-1}")"
ENABLE_GROUND_TRUTH="$(as_ros_bool "${ENABLE_GROUND_TRUTH:-1}")"
if [ "$CONTROL_BACKEND" = "terrain_qp" ]; then
  DEFAULT_FOOT_CONTACT_SENSOR=1
else
  DEFAULT_FOOT_CONTACT_SENSOR=0
fi
ENABLE_FOOT_CONTACT_SENSOR="$(as_ros_bool "${ENABLE_FOOT_CONTACT_SENSOR:-$DEFAULT_FOOT_CONTACT_SENSOR}")"
ENABLE_FOOT_FORCE_VISUAL="$(as_ros_bool "${ENABLE_FOOT_FORCE_VISUAL:-0}")"
ENABLE_JOY_NODE="$(as_ros_bool "${ENABLE_JOY_NODE:-0}")"
ENABLE_POINTCLOUD_CONVERTER="$(as_ros_bool "${ENABLE_POINTCLOUD_CONVERTER:-$ENABLE_LIVOX}")"
POINTCLOUD_USE_GROUND_TRUTH_ODOM="$(as_ros_bool "${POINTCLOUD_USE_GROUND_TRUTH_ODOM:-1}")"
ENABLE_SLAM="$(as_ros_bool "${ENABLE_SLAM:-1}")"
ENABLE_SCAN_NAVIGATION="$(as_ros_bool "${ENABLE_SCAN_NAVIGATION:-1}")"
SCAN_SHADOW_MODE="$(as_ros_bool "${SCAN_SHADOW_MODE:-0}")"
if [ "$NAVIGATION_MODE" = "auto" ] &&
   [ "$ENABLE_SLAM" = "true" ] &&
   [ "$ENABLE_SCAN_NAVIGATION" = "true" ]; then
  AUTO_ENTER_CMD_VEL="true"
else
  AUTO_ENTER_CMD_VEL="false"
fi
ENABLE_FRONTIER_EXPLORATION="$(as_ros_bool "${ENABLE_FRONTIER_EXPLORATION:-1}")"
# 默认把 NBV 评价结果交给目标仲裁器；设置为 false 可保留探索可视化但不驱动机器人。
PUBLISH_EXPLORATION_GOALS="$(as_ros_bool "${PUBLISH_EXPLORATION_GOALS:-1}")"
if [ "$ENABLE_FRONTIER_EXPLORATION" = "true" ] &&
   [ "$AUTO_ENTER_CMD_VEL" != "true" ]; then
  echo "自主探索需要 SCAN 局部导航链路，当前配置下自动关闭 Frontier。" >&2
  ENABLE_FRONTIER_EXPLORATION="false"
fi
# 自主探索启动后先导航到主入口门内的固定点，再释放给NBV；目标直接
# 交给 SCAN，不直接向 /cmd_vel 发送开环速度。
ENABLE_STARTUP_ENTRY_GOAL="$(as_ros_bool "${ENABLE_STARTUP_ENTRY_GOAL:-1}")"
ENABLE_RVIZ="$(as_ros_bool "${ENABLE_RVIZ:-$ENABLE_SLAM}")"
# 拓扑地图只订阅SLAM栅格并发布区域/门可视化，不向探索或导航发目标。
ENABLE_TOPOLOGY_MAP="$(as_ros_bool "${ENABLE_TOPOLOGY_MAP:-$ENABLE_SLAM}")"
# 一键启动默认使用 Gazebo 真值位姿校正 Fast-LIO 点云；如需回到原始
# Fast-LIO 位姿链路，可显式设置 MAPPING_TRUTH_MODE=off。
MAPPING_TRUTH_MODE="${MAPPING_TRUTH_MODE:-fastlio_cloud}"
case "$MAPPING_TRUTH_MODE" in
  off|fastlio_cloud) ;;
  *)
    echo "未知 MAPPING_TRUTH_MODE=$MAPPING_TRUTH_MODE，允许 off 或 fastlio_cloud。" >&2
    exit 2
    ;;
esac
if [ "$MAPPING_TRUTH_MODE" = "fastlio_cloud" ]; then
  COMPETITION_NAV_ODOMETRY_TOPIC="/competition_slam/truth/odometry"
else
  COMPETITION_NAV_ODOMETRY_TOPIC="/competition_slam/fastlio/odometry"
fi
export MAPPING_TRUTH_MODE
export COMPETITION_NAV_ODOMETRY_TOPIC
export ENABLE_SCAN_NAVIGATION
export ENABLE_FRONTIER_EXPLORATION
export PUBLISH_EXPLORATION_GOALS
export ENABLE_STARTUP_ENTRY_GOAL
export SCAN_SHADOW_MODE
export NAVIGATION_MODE
# 真值建图节点只发布校正后的里程计和点云，不重复发布 map -> odom 或
# odom -> base；真值模式保留 state_from_gazebo 作为这两条 TF 的唯一来源。
if [ "$ENABLE_SLAM" = "true" ] && [ "$MAPPING_TRUTH_MODE" = "fastlio_cloud" ]; then
  # 真值模式需要 Gazebo 的 /Odometry_gazebo 服务节点；它只发布真值话题
  # 和真值 odom->base，真值地图节点本身不再重复发布 TF。
  GAZEBO_REFEREE_ODOM="true"
elif [ "$ENABLE_SLAM" = "true" ]; then
  GAZEBO_REFEREE_ODOM="false"
else
  GAZEBO_REFEREE_ODOM="$ENABLE_REFEREE_ODOM"
fi
WRITE_GENERATED_TRUTH_COPY="$(as_ros_bool "${WRITE_GENERATED_TRUTH_COPY:-1}")"
UNITREE_CTRL_DT="${UNITREE_CTRL_DT:-0.002}"
UNITREE_LOG_WAIT_WARNINGS="$(as_ros_bool "${UNITREE_LOG_WAIT_WARNINGS:-0}")"
# Limit only the LibTorch policy process, not Gazebo.  A modest default keeps
# CPU capacity available for Gazebo physics, Livox ray casting and Fast-LIO.
# Override before launch, for example: UNITREE_TORCH_THREADS=2 ./auto.sh
UNITREE_TORCH_THREADS="${UNITREE_TORCH_THREADS:-4}"
ROBOT_SPAWN_TIMEOUT="${ROBOT_SPAWN_TIMEOUT:-120}"
CONTROLLER_SPAWNER_TIMEOUT="${CONTROLLER_SPAWNER_TIMEOUT:-180}"
# Gazebo can spend several seconds in a sensor/render update while servicing
# XML-RPC.  A two-second client timeout turns a healthy controller list into
# a false "0 running" result, so leave enough room for a busy simulation.
CONTROLLER_QUERY_TIMEOUT="${CONTROLLER_QUERY_TIMEOUT:-10}"
DOOR_CONTROL_WAIT_TIMEOUT="${DOOR_CONTROL_WAIT_TIMEOUT:-30}"
DOOR_CONTROL_CALL_TIMEOUT="${DOOR_CONTROL_CALL_TIMEOUT:-10}"
GAZEBO_PHYSICS_MAX_STEP_SIZE="${GAZEBO_PHYSICS_MAX_STEP_SIZE:-0.002}"
GAZEBO_PHYSICS_REAL_TIME_UPDATE_RATE="${GAZEBO_PHYSICS_REAL_TIME_UPDATE_RATE:-500}"
GAZEBO_PHYSICS_ODE_ITERS="${GAZEBO_PHYSICS_ODE_ITERS:-40}"
GAZEBO_PHYSICS_CONTACT_MAX_CORRECTING_VEL="${GAZEBO_PHYSICS_CONTACT_MAX_CORRECTING_VEL:-5.0}"
ROBOT_X="${ROBOT_X:-0.0}"
ROBOT_Y="${ROBOT_Y:--3.2}"
ROBOT_Z="${ROBOT_Z:-0.6}"
ROBOT_YAW="${ROBOT_YAW:-1.5708}"

SLAM_PID=""
SLAM_CONVERTER_PID=""
RVIZ_PID=""
VISION_PID=""
TERRAIN_KEYBOARD_PID=""
JOY_TO_CMD_VEL_PID=""
TERRAIN_CONTROLLER_PID=""
FLOOR_STATE_MACHINE_PID=""
TOPOLOGY_PID=""

cleanup_slam() {
  if [ -n "$TOPOLOGY_PID" ]; then
    kill "$TOPOLOGY_PID" 2>/dev/null || true
    wait "$TOPOLOGY_PID" 2>/dev/null || true
  fi
  if [ -n "$TERRAIN_CONTROLLER_PID" ]; then
    kill "$TERRAIN_CONTROLLER_PID" 2>/dev/null || true
    wait "$TERRAIN_CONTROLLER_PID" 2>/dev/null || true
  fi
  if [ -n "$TERRAIN_KEYBOARD_PID" ]; then
    kill "$TERRAIN_KEYBOARD_PID" 2>/dev/null || true
    wait "$TERRAIN_KEYBOARD_PID" 2>/dev/null || true
  fi
  if [ -n "$JOY_TO_CMD_VEL_PID" ]; then
    kill "$JOY_TO_CMD_VEL_PID" 2>/dev/null || true
    wait "$JOY_TO_CMD_VEL_PID" 2>/dev/null || true
  fi
  if [ -n "$RVIZ_PID" ]; then
    kill "$RVIZ_PID" 2>/dev/null || true
    wait "$RVIZ_PID" 2>/dev/null || true
  fi
  if [ -n "$VISION_PID" ]; then
    kill "$VISION_PID" 2>/dev/null || true
    wait "$VISION_PID" 2>/dev/null || true
  fi
  if [ -n "$SLAM_PID" ]; then
    kill "$SLAM_PID" 2>/dev/null || true
    wait "$SLAM_PID" 2>/dev/null || true
  fi
  if [ -n "$SLAM_CONVERTER_PID" ]; then
    kill "$SLAM_CONVERTER_PID" 2>/dev/null || true
    wait "$SLAM_CONVERTER_PID" 2>/dev/null || true
  fi
  if [ -n "$FLOOR_STATE_MACHINE_PID" ]; then
    kill "$FLOOR_STATE_MACHINE_PID" 2>/dev/null || true
    wait "$FLOOR_STATE_MACHINE_PID" 2>/dev/null || true
  fi
}

trap cleanup_slam EXIT
trap 'cleanup_slam; exit 130' INT TERM

# Wait for all Gazebo ROS controllers to enter the "running" state.
# The controller_manager must be alive by the time this is called.
wait_for_controllers_running() {
  local timeout="${1:-60}"
  local deadline=$((SECONDS + timeout))
  local expected=13   # 1 joint_state_controller + 12 leg joint controllers

  echo "Waiting for all $expected controllers to be 'running'..."
  while [ "$SECONDS" -lt "$deadline" ]; do
    local result
    if ! result=$(timeout --foreground "${CONTROLLER_QUERY_TIMEOUT}s" \
        rosservice call "/a1_gazebo/controller_manager/list_controllers" "{}" 2>/dev/null); then
      echo "  Controller status query timed out after ${CONTROLLER_QUERY_TIMEOUT}s; retrying..." >&2
      sleep 0.5
      continue
    fi
    if [ -n "$result" ]; then
      local running_count
      # rosservice serializes string fields as state: "running".
      running_count=$(echo "$result" | grep -Ec 'state:[[:space:]]*"?running"?' 2>/dev/null || true)
      local stopped_count
      stopped_count=$(echo "$result" | grep -Ec 'state:[[:space:]]*"?stopped"?' 2>/dev/null || true)
      echo "  Controllers: $running_count running, $stopped_count stopped (need $expected)"
      if [ "$running_count" -ge "$expected" ]; then
        echo "All $running_count controllers are running."
        return 0
      fi
    fi
    sleep 0.5
  done

  echo "WARNING: Timed out after ${timeout}s waiting for controllers." >&2
  echo "Proceeding; junior_ctrl/Gazebo startup will continue." >&2
  return 0
}

# Waiting for the controller_manager service registration is safe while
# Gazebo is paused.  Calling list_controllers itself can block until physics
# is running, so it must not be used as the pre-controller startup gate.
wait_for_controller_manager_services() {
  local timeout="${1:-$CONTROLLER_SPAWNER_TIMEOUT}"
  local deadline=$((SECONDS + timeout))
  while [ "$SECONDS" -lt "$deadline" ]; do
    # The spawner's first RPC is load_controller.  Checking that exact
    # endpoint avoids proceeding on a partially registered manager.
    if rosservice list 2>/dev/null | grep -q '^/a1_gazebo/controller_manager/load_controller$'; then
      echo "Controller manager services are registered."
      return 0
    fi
    sleep 0.25
  done
  echo "WARNING: Controller manager service was not registered after ${timeout}s." >&2
  echo "Proceeding to start junior_ctrl; Gazebo will still be unpaused by the startup flow." >&2
  return 0
}

# Unpause Gazebo physics after a short settle delay.
# Called AFTER controllers are running AND junior_ctrl has started,
# so the controller has time to send initial stand commands before
# physics begins computing.
do_unpause_physics() {
  if [ "$AUTO_UNPAUSE" != "true" ]; then
    return
  fi

  local delay="${1:-$AUTO_UNPAUSE_DELAY}"
  echo "Unpausing Gazebo physics in ${delay}s (giving junior_ctrl time to initialise)..."
  sleep "$delay"
  for _ in $(seq 1 40); do
    if rosservice list 2>/dev/null | grep -q '^/gazebo/unpause_physics$'; then
      rosservice call /gazebo/unpause_physics >/dev/null 2>&1 || true
      echo "Gazebo physics unpaused."
      return 0
    fi
    sleep 0.25
  done
  echo "WARNING: Could not unpause Gazebo physics — /gazebo/unpause_physics not found." >&2
  return 1
}

# Start the policy controller with a bounded CPU thread pool.  These variables
# are passed only to junior_ctrl, so they cannot reduce Gazebo's own workers.
run_junior_ctrl() {
  echo "RL inference CPU thread limit: ${UNITREE_TORCH_THREADS}."
  OMP_NUM_THREADS="$UNITREE_TORCH_THREADS" \
  MKL_NUM_THREADS="$UNITREE_TORCH_THREADS" \
  OPENBLAS_NUM_THREADS="$UNITREE_TORCH_THREADS" \
    rosrun competition_slam controller_autopilot.py \
      --controller "$WORKSPACE_DIR/devel/lib/unitree_guide/junior_ctrl" \
      --auto-enter-rl "$ENABLE_SLAM" \
      --auto-enter-cmd-vel "$AUTO_ENTER_CMD_VEL"
}

run_terrain_controller() {
  echo "启动地形感知控制器：轻量质心 MPC + GRF-QP + WBC-lite。"
  roslaunch competition_control terrain_qp_controller.launch \
    auto_step:=true shadow_mode:="${TERRAIN_CONTROL_SHADOW:-false}" \
    control_rate:="${TERRAIN_CONTROL_RATE:-500}"
}

run_terrain_keyboard() {
  if [ "$ENABLE_TERRAIN_KEYBOARD" != "true" ]; then
    echo "Terrain keyboard input disabled (ENABLE_TERRAIN_KEYBOARD=$ENABLE_TERRAIN_KEYBOARD)."
    return 0
  fi
  echo "启动混合键盘控制：W/S 前后、A/D 横移、J/L 转向、空格停止。"
  rosrun competition_control joy_to_cmd_vel.py \
    > "$WORKSPACE_DIR/logs/terrain_cmd_vel.log" 2>&1 &
  JOY_TO_CMD_VEL_PID=$!
  echo "$JOY_TO_CMD_VEL_PID" > "$WORKSPACE_DIR/logs/terrain_cmd_vel.pid"
}

run_terrain_keyboard_foreground() {
  if [ "$ENABLE_TERRAIN_KEYBOARD" != "true" ]; then
    return 0
  fi
  # keyboard_teleop 必须继承当前终端 stdin；放到后台会触发 termios
  # "Inappropriate ioctl for device"，导致用户输入全部丢失。
  rosrun unitree_guide keyboard_teleop.py
}

run_controller() {
  case "$CONTROL_BACKEND" in
    terrain_qp) run_terrain_controller ;;
    legacy_rl) run_junior_ctrl ;;
    *)
      echo "未知 CONTROL_BACKEND=$CONTROL_BACKEND，允许 terrain_qp 或 legacy_rl。" >&2
      return 2
      ;;
  esac
}

# In autonomous navigation the RL controller is part of the safety-critical
# execution chain, not an optional terminal UI.  If junior_ctrl exits while
# Gazebo is still alive, leaving the mapping/planning stack running produces a
# deceptive state where /cmd_vel has valid commands but no subscribers.  Keep
# restarting the controller in auto mode; manual mode preserves the historical
# "quit controller, keep Gazebo for inspection" behaviour.
run_controller_supervised() {
  local restart_delay="${CONTROLLER_RESTART_DELAY:-2}"
  local exit_code=0
  while kill -0 "$LAUNCH_PID" 2>/dev/null; do
    set +e
    run_controller
    exit_code=$?
    set -e
    if [ "$AUTO_ENTER_CMD_VEL" != "true" ] ||
       ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
      return "$exit_code"
    fi
    echo "WARNING: $CONTROL_BACKEND controller exited with code $exit_code; restarting in ${restart_delay}s." >&2
    sleep "$restart_delay"
  done
  return "$exit_code"
}

wait_for_robot_spawn() {
  local timeout="$ROBOT_SPAWN_TIMEOUT"
  local deadline=$((SECONDS + timeout))
  while [ "$SECONDS" -lt "$deadline" ]; do
    if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
      echo "roslaunch exited during startup. Last log lines:" >&2
      tail -n 80 "$WORKSPACE_DIR/logs/competition_gazebo.log" >&2
      exit 1
    fi
    if timeout 1s rosservice call /gazebo/get_model_state "{model_name: 'a1_gazebo', relative_entity_name: 'world'}" 2>/dev/null | grep -q "success: True"; then
      return
    fi
    if grep -a -q "Successfully spawned entity" "$WORKSPACE_DIR/logs/competition_gazebo.log" 2>/dev/null; then
      return
    fi
    if grep -a -E -q "Spawn service failed|Service call failed" "$WORKSPACE_DIR/logs/competition_gazebo.log" 2>/dev/null; then
      echo "Robot spawn failed. Last log lines:" >&2
      tail -n 80 "$WORKSPACE_DIR/logs/competition_gazebo.log" >&2
      exit 1
    fi
    sleep 0.2
  done

  echo "Timed out waiting for robot spawn. Last log lines:" >&2
  tail -n 80 "$WORKSPACE_DIR/logs/competition_gazebo.log" >&2
  exit 1
}

echo "Terminating previous Gazebo, launch, controller, and optional joystick processes..."
pkill -f "roslaunch unitree_guide multi_floor_gazeboSim.launch" 2>/dev/null || true
pkill -f "building_generator_classic_control" 2>/dev/null || true
pkill -f "competition_floor_state_machine" 2>/dev/null || true
pkill -f "gzserver|gzclient|gazebo" 2>/dev/null || true
pkill -f "competition_slam controller_autopilot.py" 2>/dev/null || true
pkill -f "junior_ctrl" 2>/dev/null || true
pkill -f "terrain_qp_controller_node" 2>/dev/null || true
pkill -f "joy_to_cmd_vel.py" 2>/dev/null || true
pkill -f "unitree_guide keyboard_teleop.py" 2>/dev/null || true
pkill -f "virtual_joy.py" 2>/dev/null || true
pkill -f "roslaunch competition_slam mapping.launch" 2>/dev/null || true
pkill -f "competition_slam start_mapping_when_stable.py" 2>/dev/null || true
pkill -f "unitree_guide pointcloud2livox.py" 2>/dev/null || true
pkill -f "roslaunch competition_vision danger_detector.launch" 2>/dev/null || true
pkill -f "roslaunch competition_exploration explore.launch" 2>/dev/null || true
pkill -f "roslaunch competition_topology topology.launch" 2>/dev/null || true
pkill -f "$WORKSPACE_DIR/devel/lib/competition_topology/topology_map_node" 2>/dev/null || true
# 探索和导航节点均可能在 roslaunch 父进程异常退出后成为孤儿。若旧的
# Frontier/NBV/goal dispatcher 仍在发布，下一次启动会同时存在两套目标
# 所有者，表现为目标跳变、旧路径复活或机器人无故回头。
pkill -f "$WORKSPACE_DIR/devel/lib/competition_exploration/frontier_explorer_node" 2>/dev/null || true
pkill -f "$WORKSPACE_DIR/devel/lib/competition_exploration/exploration_region_fsm_node" 2>/dev/null || true
# 兼容清理历史构建中可能残留的旧COMMON候选改写节点；新系统不会再启动它。
pkill -f "$WORKSPACE_DIR/devel/lib/competition_exploration/common_boundary_policy_node" 2>/dev/null || true
pkill -f "$WORKSPACE_DIR/devel/lib/competition_exploration/common_segmented_boundary_node" 2>/dev/null || true
pkill -f "$WORKSPACE_DIR/devel/lib/competition_exploration/path_utility_evaluator_node" 2>/dev/null || true
pkill -f "$WORKSPACE_DIR/devel/lib/competition_exploration/exploration_goal_dispatcher_node" 2>/dev/null || true
pkill -f "$WORKSPACE_DIR/devel/lib/competition_vision/danger_detector.py" 2>/dev/null || true
pkill -f "scan_planner_node|scan_closed_loop_controller" 2>/dev/null || true
pkill -f "scan_sensor_adapter|scan_cmd_vel_relay|navigation_recovery" 2>/dev/null || true
pkill -f "/opt/ros/noetic/lib/costmap_2d/costmap_2d_node" 2>/dev/null || true
# roslaunch 的子进程可能在父进程退出后短暂遗留。只清理本工作区及本项目
# RViz 配置对应的进程，避免旧 TF、旧地图混入下一次一键启动。
pkill -f "$WORKSPACE_DIR/devel/lib/competition_slam" 2>/dev/null || true
pkill -f "$WORKSPACE_DIR/devel/lib/fast_lio/fastlio_mapping" 2>/dev/null || true
pkill -f "$WORKSPACE_DIR/src/competition_slam/config/competition_mapping.rviz" 2>/dev/null || true

echo "Sourcing ROS environment..."
source /opt/ros/noetic/setup.bash
# 长驻 rosmaster 可能仍保存已退出进程的注册信息；在启动新节点前移除这些
# 不可达条目，防止同名节点启动时互相触发 shutdown。
yes | rosnode cleanup >/dev/null 2>&1 || true
if [ ! -f "$WORKSPACE_DIR/devel/setup.bash" ]; then
  echo "Missing $WORKSPACE_DIR/devel/setup.bash. Run catkin_make in this workspace before starting the simulation." >&2
  exit 1
fi
source "$WORKSPACE_DIR/devel/setup.bash"
export ROS_PACKAGE_PATH="$WORKSPACE_DIR/src:${ROS_PACKAGE_PATH:-}"
export CMAKE_PREFIX_PATH="$WORKSPACE_DIR/devel:${CMAKE_PREFIX_PATH:-}"
export PYTHONPATH="$WORKSPACE_DIR/src/building_generator_classic:$WORKSPACE_DIR/src/building_generator_core:${PYTHONPATH:-}"

GENERATOR_SCRIPT="$WORKSPACE_DIR/src/building_obstacles/scripts/generate_competition_scene.py"
BUILDING_CONTROL_SCRIPT="$WORKSPACE_DIR/src/building_generator_classic/scripts/building_generator_classic_control"
UNITREE_GAZEBO_MODELS="$WORKSPACE_DIR/src/unitree_guide/unitree_ros/unitree_gazebo/models"
SCENE_OUTPUT_DIR="$WORKSPACE_DIR/generated_building"
RESULTS_DIR="$WORKSPACE_DIR/results"
mkdir -p "$SCENE_OUTPUT_DIR" "$RESULTS_DIR" "$WORKSPACE_DIR/logs"

echo "Generating competition scene..."
GENERATOR_ARGS=(
  --output-dir "$SCENE_OUTPUT_DIR"
  --results-dir "$RESULTS_DIR"
  --floor-count "$FLOOR_COUNT"
  --rooms-per-floor "$ROOMS_PER_FLOOR"
  --width "$BUILDING_WIDTH"
  --length "$BUILDING_LENGTH"
  --danger-count "$DANGER_COUNT"
  --distractor-count "$DISTRACTOR_COUNT"
  --robot-x "$ROBOT_X"
  --robot-y "$ROBOT_Y"
  --robot-z "$ROBOT_Z"
  --robot-yaw "$ROBOT_YAW"
)
if [ -n "$SEED" ]; then
  GENERATOR_ARGS+=(--seed "$SEED")
fi
GENERATOR_ARGS+=(--physics-max-step-size "$GAZEBO_PHYSICS_MAX_STEP_SIZE")
GENERATOR_ARGS+=(--physics-real-time-update-rate "$GAZEBO_PHYSICS_REAL_TIME_UPDATE_RATE")
GENERATOR_ARGS+=(--physics-ode-iters "$GAZEBO_PHYSICS_ODE_ITERS")
GENERATOR_ARGS+=(--physics-contact-max-correcting-vel "$GAZEBO_PHYSICS_CONTACT_MAX_CORRECTING_VEL")
if [ "$WRITE_GENERATED_TRUTH_COPY" = "false" ]; then
  GENERATOR_ARGS+=(--no-generated-truth-copy)
fi
python3 "$GENERATOR_SCRIPT" "${GENERATOR_ARGS[@]}" \
  > "$SCENE_OUTPUT_DIR/scene_manifest.stdout.json"

export BUILDING_WORLD_FILE="$SCENE_OUTPUT_DIR/competition_scene.world"
export COMPETITION_ROBOT_X="$ROBOT_X"
export COMPETITION_ROBOT_Y="$ROBOT_Y"
export COMPETITION_ROBOT_Z="$ROBOT_Z"
export COMPETITION_ROBOT_YAW="$ROBOT_YAW"
# odom 原点的 z 就是出生 base 高度；一楼世界地面 z=0，因此它在
# odom 中的高度为 -ROBOT_Z。高度滤波必须使用这个固定楼层基准。
COMPETITION_FLOOR_Z_IN_ODOM="$(python3 -c \
  'import sys; print("{:.9g}".format(-float(sys.argv[1])))' "$ROBOT_Z")"
export COMPETITION_FLOOR_Z_IN_ODOM
export UNITREE_CTRL_DT
export UNITREE_LOG_WAIT_WARNINGS
export CONTROLLER_SPAWNER_TIMEOUT
# GAZEBO_MODEL_PATH must contain model roots, not the generated scene files
# themselves.  Pointing it at SCENE_OUTPUT_DIR makes Gazebo scan JSON/world
# files and the models/ directory as if each were a model, producing missing
# model.config warnings and slowing GUI startup.
export GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH:-}:$SCENE_OUTPUT_DIR/models:$UNITREE_GAZEBO_MODELS"
export GAZEBO_PLUGIN_PATH="$WORKSPACE_DIR/devel/lib:${GAZEBO_PLUGIN_PATH:-}"

echo "=========================================="
echo "Competition scene is ready"
echo "  Workspace: $WORKSPACE_DIR"
echo "  World:   $BUILDING_WORLD_FILE"
echo "  Truth:   $RESULTS_DIR/danger_truth.json"
echo "  Manifest:$SCENE_OUTPUT_DIR/scene_manifest.json"
echo "  Result:  $RESULTS_DIR/detected_danger.json"
echo "  Robot pose: x=$ROBOT_X y=$ROBOT_Y z=$ROBOT_Z yaw=$ROBOT_YAW"
echo "  Sensor data default: $ENABLE_SENSOR_DATA"
echo "  Livox lidar: $ENABLE_LIVOX"
echo "  Livox IMU: $ENABLE_LIVOX_IMU"
echo "  RealSense depth camera: $ENABLE_REALSENSE"
echo "  Front RGB camera: $ENABLE_FRONT_CAMERA"
echo "  YOLO vision detector: $ENABLE_VISION"
echo "  Vision Python: $VISION_PYTHON"
echo "  Vision model: $VISION_MODEL_PATH"
echo "  Vision input: $VISION_INPUT_TOPIC"
echo "  PointCloud2 converter: $ENABLE_POINTCLOUD_CONVERTER"
echo "  Fast-LIO 3D SLAM: $ENABLE_SLAM"
echo "  Truth mapping mode: $MAPPING_TRUTH_MODE"
echo "  Navigation odometry: $COMPETITION_NAV_ODOMETRY_TOPIC"
echo "  RViz mapping view: $ENABLE_RVIZ"
echo "  Topological region map: $ENABLE_TOPOLOGY_MAP"
echo "  Ground truth topics: $ENABLE_GROUND_TRUTH"
echo "  Referee odom: $GAZEBO_REFEREE_ODOM (真值模式提供出生 odom TF)"
echo "  Foot contact sensors: $ENABLE_FOOT_CONTACT_SENSOR"
echo "  Control backend: $CONTROL_BACKEND"
echo "  Foot force visual: $ENABLE_FOOT_FORCE_VISUAL"
echo "  Gazebo starts paused: $PAUSED"
echo "  Auto unpause: $AUTO_UNPAUSE after ${AUTO_UNPAUSE_DELAY}s"
echo "  Unitree wait warnings: $UNITREE_LOG_WAIT_WARNINGS"
echo "  Robot spawn timeout: ${ROBOT_SPAWN_TIMEOUT}s"
echo "  Controller spawner timeout: ${CONTROLLER_SPAWNER_TIMEOUT}s"
echo "  Gazebo physics: max_step=$GAZEBO_PHYSICS_MAX_STEP_SIZE update_rate=$GAZEBO_PHYSICS_REAL_TIME_UPDATE_RATE ode_iters=$GAZEBO_PHYSICS_ODE_ITERS"
echo "  Gazebo plugin path: $GAZEBO_PLUGIN_PATH"
echo "  SCAN local planner: $ENABLE_SCAN_NAVIGATION (shadow=$SCAN_SHADOW_MODE)"
echo "  Navigation startup mode: $NAVIGATION_MODE (auto_cmd_vel=$AUTO_ENTER_CMD_VEL)"
echo "  Frontier autonomous exploration: $ENABLE_FRONTIER_EXPLORATION (publish_goals=$PUBLISH_EXPLORATION_GOALS)"
echo "  Startup entry goal: $ENABLE_STARTUP_ENTRY_GOAL (map: x=0.0, y=0.0)"
echo "=========================================="

if [ "$ENABLE_SLAM" = "true" ]; then
  if [ "$ENABLE_LIVOX" != "true" ] || [ "$ENABLE_LIVOX_IMU" != "true" ]; then
    echo "SLAM 已启用，但 Livox 雷达或雷达 IMU 被禁用。请启用传感器，或使用 ENABLE_SLAM=0。" >&2
    exit 1
  fi
  if [ "$ENABLE_POINTCLOUD_CONVERTER" != "true" ]; then
    echo "SLAM 已启用，但点云转换器被禁用。请启用转换器，或使用 ENABLE_SLAM=0。" >&2
    exit 1
  fi
  # 原 launch 文件把盲区固定为 0.5 m。SLAM 模式下由本脚本单独启动
  # 0.1 m 转换器，因此禁止 launch 内部重复启动同名节点。
  GAZEBO_POINTCLOUD_CONVERTER="false"
else
  GAZEBO_POINTCLOUD_CONVERTER="$ENABLE_POINTCLOUD_CONVERTER"
fi

if [ "$START_VIRTUAL_JOY" = "1" ]; then
  echo "Starting virtual joystick. This may require uinput permissions."
  rosrun unitree_guide virtual_joy.py > "$WORKSPACE_DIR/logs/virtual_joy.log" 2>&1 &
  echo $! > "$WORKSPACE_DIR/logs/virtual_joy.pid"
fi

echo "Launching Gazebo, Unitree A1 model, sensors, and ROS interfaces..."
roslaunch unitree_guide multi_floor_gazeboSim.launch \
  gui:="$GUI" \
  paused:="$PAUSED" \
  user_debug:=False \
  rname:=a1 \
  robot_x:="$ROBOT_X" \
  robot_y:="$ROBOT_Y" \
  robot_z:="$ROBOT_Z" \
  robot_yaw:="$ROBOT_YAW" \
  controller_spawner_timeout:="$CONTROLLER_SPAWNER_TIMEOUT" \
  enable_sensor_data:="$ENABLE_SENSOR_DATA" \
  enable_livox:="$ENABLE_LIVOX" \
  enable_livox_imu:="$ENABLE_LIVOX_IMU" \
  enable_realsense:="$ENABLE_REALSENSE" \
  enable_front_camera:="$ENABLE_FRONT_CAMERA" \
  enable_referee_odom:="$GAZEBO_REFEREE_ODOM" \
  enable_ground_truth:="$ENABLE_GROUND_TRUTH" \
  enable_foot_contact_sensor:="$ENABLE_FOOT_CONTACT_SENSOR" \
  enable_foot_force_visual:="$ENABLE_FOOT_FORCE_VISUAL" \
  enable_joy_node:="$ENABLE_JOY_NODE" \
  enable_pointcloud_converter:="$GAZEBO_POINTCLOUD_CONVERTER" \
  pointcloud_use_ground_truth_odom:="$POINTCLOUD_USE_GROUND_TRUTH_ODOM" \
  > "$WORKSPACE_DIR/logs/competition_gazebo.log" 2>&1 &
LAUNCH_PID=$!
echo "$LAUNCH_PID" > "$WORKSPACE_DIR/logs/competition_gazebo.pid"
wait_for_robot_spawn

if [ "$ENABLE_VISION" = "true" ]; then
  if [ "$ENABLE_REALSENSE" != "true" ]; then
    echo "视觉节点已启用，但 RealSense 未启用，无法订阅 $VISION_INPUT_TOPIC。" >&2
    exit 1
  fi
  if [ ! -x "$VISION_PYTHON" ]; then
    echo "视觉 Python 不存在或不可执行：$VISION_PYTHON" >&2
    echo "可用 VISION_PYTHON=/实际/python路径 覆盖。" >&2
    exit 1
  fi
  if [ ! -f "$VISION_MODEL_PATH" ]; then
    echo "YOLO 模型不存在：$VISION_MODEL_PATH" >&2
    echo "可用 VISION_MODEL_PATH=/实际/best.pt 覆盖。" >&2
    exit 1
  fi
  echo "启动 YOLO 视觉检测节点……"
  roslaunch competition_vision danger_detector.launch \
    yolo_python:="$VISION_PYTHON" \
    model_path:="$VISION_MODEL_PATH" \
    input_topic:="$VISION_INPUT_TOPIC" \
    annotated_topic:="$VISION_ANNOTATED_TOPIC" \
    detections_topic:="$VISION_DETECTIONS_TOPIC" \
    conf_threshold:="$VISION_CONF_THRESHOLD" \
    device:="$VISION_DEVICE" \
    > "$WORKSPACE_DIR/logs/competition_vision.log" 2>&1 &
  VISION_PID=$!
  echo "$VISION_PID" > "$WORKSPACE_DIR/logs/competition_vision.pid"
  sleep 2
  if ! kill -0 "$VISION_PID" 2>/dev/null; then
    echo "视觉节点启动失败，日志如下：" >&2
    tail -n 100 "$WORKSPACE_DIR/logs/competition_vision.log" >&2 || true
    exit 1
  fi
  echo "视觉节点已启动：$VISION_ANNOTATED_TOPIC，检测结果：$VISION_DETECTIONS_TOPIC"
fi

if [ "$ENABLE_RVIZ" = "true" ]; then
  ENABLE_RVIZ="$ENABLE_RVIZ" \
    "$WORKSPACE_DIR/src/competition_slam/scripts/start_rviz.sh" \
    "$WORKSPACE_DIR" \
    "$WORKSPACE_DIR/src/competition_slam/config/competition_mapping.rviz"
  if [ -f "$WORKSPACE_DIR/logs/competition_rviz.pid" ]; then
    RVIZ_PID="$(cat "$WORKSPACE_DIR/logs/competition_rviz.pid")"
  fi
fi

if [ "$ENABLE_SLAM" = "true" ]; then
  echo "Starting raw Livox conversion (minimum range 0.1 m, no ground-truth odometry)..."
  rosrun unitree_guide pointcloud2livox.py \
    _laser_blind:=0.1 \
    _min_angle:=-90 \
    _max_angle:=90 \
    _use_ground_truth_odom:=false \
    > "$WORKSPACE_DIR/logs/competition_livox_converter.log" 2>&1 &
  SLAM_CONVERTER_PID=$!
  echo "$SLAM_CONVERTER_PID" > "$WORKSPACE_DIR/logs/competition_livox_converter.pid"

  if [ "$AUTO_ENTER_CMD_VEL" = "true" ]; then
    echo "机器人将自动站立；地图和 SCAN 局部导航就绪后自动进入自主导航模式（RL /cmd_vel，等效按键 6）。"
  else
    echo "机器人将自动站立；站稳后启动 Fast-LIO 和二维全局栅格。当前为手动控制模式。"
  fi
  rosrun competition_slam start_mapping_when_stable.py \
    > "$WORKSPACE_DIR/logs/competition_slam.log" 2>&1 &
  SLAM_PID=$!
  echo "$SLAM_PID" > "$WORKSPACE_DIR/logs/competition_slam.pid"

  # Gazebo 此时仍暂停；门控进程会使用仿真时间等待站姿完成，再用同一
  # PID exec 启动 mapping.launch。这里只检查两个后台进程没有立即退出。
  sleep 1
  if ! kill -0 "$SLAM_CONVERTER_PID" 2>/dev/null; then
    echo "Livox 转换器启动失败，日志如下：" >&2
    tail -n 80 "$WORKSPACE_DIR/logs/competition_livox_converter.log" >&2
    exit 1
  fi
  if ! kill -0 "$SLAM_PID" 2>/dev/null; then
    echo "SLAM 启动失败，日志如下：" >&2
    tail -n 120 "$WORKSPACE_DIR/logs/competition_slam.log" >&2
    exit 1
  fi
fi

if [ "$ENABLE_TOPOLOGY_MAP" = "true" ]; then
  if [ "$ENABLE_SLAM" != "true" ]; then
    echo "拓扑地图已启用，但SLAM未启用，无法获得全局栅格地图。" >&2
    exit 1
  fi
  echo "启动门/窄通道拓扑地图与区域可视化……"
  roslaunch competition_topology topology.launch \
    > "$WORKSPACE_DIR/logs/competition_topology.log" 2>&1 &
  TOPOLOGY_PID=$!
  echo "$TOPOLOGY_PID" > "$WORKSPACE_DIR/logs/competition_topology.pid"
  sleep 1
  if ! kill -0 "$TOPOLOGY_PID" 2>/dev/null; then
    echo "拓扑地图节点启动失败，日志如下：" >&2
    tail -n 100 "$WORKSPACE_DIR/logs/competition_topology.log" >&2 || true
    exit 1
  fi
fi

if [ "$START_BUILDING_CONTROL" = "1" ]; then
  echo "Starting building door/elevator control service..."
  python3 "$BUILDING_CONTROL_SCRIPT" \
    --door-config "$SCENE_OUTPUT_DIR/door_config.yaml" \
    --elevator-config "$SCENE_OUTPUT_DIR/elevator_config.yaml" \
    > "$WORKSPACE_DIR/logs/building_control.log" 2>&1 &
  echo $! > "$WORKSPACE_DIR/logs/building_control.pid"
  echo "等待门控服务，并自动打开主入口门……"
  if ! DOOR_CONTROL_CALL_TIMEOUT="$DOOR_CONTROL_CALL_TIMEOUT" \
      "$WORKSPACE_DIR/src/competition_slam/scripts/open_main_entrance.sh" \
      "$DOOR_CONTROL_WAIT_TIMEOUT"; then
    echo "楼栋控制服务日志：" >&2
    tail -n 80 "$WORKSPACE_DIR/logs/building_control.log" >&2 || true
    exit 1
  fi
fi

if [ "$ENABLE_SLAM" = "true" ] && [ "$START_BUILDING_CONTROL" = "1" ]; then
  echo "启动电梯楼层状态机：只依据 /get_elevator_state 切换二、三楼建图。"
  roslaunch competition_floor_state_machine floor_state_machine.launch \
    > "$WORKSPACE_DIR/logs/competition_floor_state_machine.log" 2>&1 &
  FLOOR_STATE_MACHINE_PID=$!
  echo "$FLOOR_STATE_MACHINE_PID" > "$WORKSPACE_DIR/logs/competition_floor_state_machine.pid"
  sleep 1
  if ! kill -0 "$FLOOR_STATE_MACHINE_PID" 2>/dev/null; then
    echo "楼层状态机启动失败，日志如下：" >&2
    tail -n 80 "$WORKSPACE_DIR/logs/competition_floor_state_machine.log" >&2 || true
    exit 1
  fi
fi

if [ "$START_CONTROLLER" = "1" ]; then
  # Gazebo starts paused. Only wait for service registration here; the selected
  # controller initializes before do_unpause_physics releases simulation time.
  wait_for_controller_manager_services

  if [ "$CONTROLLER_FOREGROUND" = "1" ]; then
    echo "Starting $CONTROL_BACKEND controller in the foreground."
    echo "UNITREE_CTRL_DT=$UNITREE_CTRL_DT seconds."
    if [ "$CONTROL_BACKEND" = "legacy_rl" ]; then
      if [ "$AUTO_ENTER_CMD_VEL" = "true" ]; then
        echo "启动后将自动进入自主导航模式（RL /cmd_vel）；无需按 4 或 6。"
        echo "调试时可按 8 复位；设置 NAVIGATION_MODE=manual 后恢复键盘模式。"
      else
        echo "手动模式：2 = 站立，4 = RL 键盘行走，6 = RL /cmd_vel 导航，8 = 复位。"
        echo "RL 键盘模式：W/S 前后，A/D 横移，J/L 转向，空格停止。"
      fi
    else
      echo "地形控制器接收 /cmd_vel；检测到台阶后自动接近并逐腿跨越出生点 8 cm 台阶。"
      if [ "$ENABLE_TERRAIN_KEYBOARD" = "true" ]; then
        run_terrain_keyboard
        run_terrain_controller \
          > "$WORKSPACE_DIR/logs/terrain_qp.log" 2>&1 &
        TERRAIN_CONTROLLER_PID=$!
        echo "$TERRAIN_CONTROLLER_PID" > "$WORKSPACE_DIR/logs/terrain_qp.pid"
      else
        run_terrain_controller &
        TERRAIN_CONTROLLER_PID=$!
      fi
      # 当前终端专用于键盘，退出 q/Ctrl-C 后由 cleanup 关闭地形控制器。
      do_unpause_physics &
      run_terrain_keyboard_foreground || true
      echo "地形键盘控制已退出，保留 Gazebo 供检查。"
      wait "$LAUNCH_PID"
      exit 0
    fi
    # 先启动 junior_ctrl，再异步解除 Gazebo 暂停。autopilot 需要看到
    # /clock 前进后才会自动发送 2，并在地图/导航就绪后发送 6；若不解除
    # 暂停会形成启动死锁。
    do_unpause_physics &
    if [ "$AUTO_ENTER_CMD_VEL" = "true" ]; then
      run_controller_supervised || true
    else
      run_controller || true
    fi
    echo "$CONTROL_BACKEND exited; keeping Gazebo running for inspection. Press Ctrl-C to stop this script."
    wait "$LAUNCH_PID"
    exit 0
  else
    echo "Starting $CONTROL_BACKEND controller in the background."
    echo "UNITREE_CTRL_DT=$UNITREE_CTRL_DT seconds."
    if [ "$CONTROL_BACKEND" = "terrain_qp" ]; then
      run_terrain_keyboard
    fi
    run_controller \
      > "$WORKSPACE_DIR/logs/${CONTROL_BACKEND}.log" 2>&1 &
    if [ "$CONTROL_BACKEND" = "terrain_qp" ]; then
      TERRAIN_CONTROLLER_PID=$!
    fi
    echo $! > "$WORKSPACE_DIR/logs/${CONTROL_BACKEND}.pid"
    # Give the selected controller a moment to initialise, then unpause.
    do_unpause_physics
    wait_for_controllers_running 60
  fi
else
  # No controller — just unpause so the robot settles under its own weight.
  do_unpause_physics 1
fi

echo "Simulation startup command completed."
echo "Controller backend: $CONTROL_BACKEND"
wait "$LAUNCH_PID"
