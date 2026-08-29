#!/usr/bin/env bash
set -euo pipefail

WORKSPACE_DIR="${1:?缺少工作空间路径}"
RVIZ_CONFIG="${2:?缺少 RViz 配置路径}"
ENABLE_RVIZ="${ENABLE_RVIZ:-true}"
RVIZ_START_CHECK_DELAY="${RVIZ_START_CHECK_DELAY:-1}"
LOG_DIR="$WORKSPACE_DIR/logs"
LOG_PATH="$LOG_DIR/competition_rviz.log"
PID_PATH="$LOG_DIR/competition_rviz.pid"

# PID 文件只描述本次启动结果。先移除旧文件，避免调用者把过期 PID
# 当成本次 RViz 所有权并终止无关进程。
rm -f "$PID_PATH"

if [ "$ENABLE_RVIZ" != "true" ]; then
  exit 0
fi

if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  echo "[WARN] 未检测到图形显示环境，跳过 RViz；Gazebo 和建图继续运行。" >&2
  exit 0
fi

if ! command -v rviz >/dev/null 2>&1; then
  echo "[WARN] 未找到 rviz 命令，跳过可视化；Gazebo 和建图继续运行。" >&2
  exit 0
fi

if [ ! -f "$RVIZ_CONFIG" ]; then
  echo "[WARN] RViz 配置不存在：$RVIZ_CONFIG；Gazebo 和建图继续运行。" >&2
  exit 0
fi

mkdir -p "$LOG_DIR"
rviz -d "$RVIZ_CONFIG" > "$LOG_PATH" 2>&1 &
rviz_pid=$!
printf '%s\n' "$rviz_pid" > "$PID_PATH"

sleep "$RVIZ_START_CHECK_DELAY"
if ! kill -0 "$rviz_pid" 2>/dev/null; then
  echo "[WARN] RViz 启动后立即退出；Gazebo 和建图继续运行。日志如下：" >&2
  tail -n 60 "$LOG_PATH" >&2 || true
  rm -f "$PID_PATH"
  exit 0
fi

echo "RViz 已启动，配置：$RVIZ_CONFIG"
