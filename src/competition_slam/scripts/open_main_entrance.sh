#!/usr/bin/env bash
set -euo pipefail

SERVICE_WAIT_TIMEOUT="${1:-30}"
DOOR_CONTROL_CALL_TIMEOUT="${DOOR_CONTROL_CALL_TIMEOUT:-10}"
SERVICE_NAME="/set_door_state"
REQUEST="{door_id: 'main_entrance', open: true}"

deadline=$((SECONDS + SERVICE_WAIT_TIMEOUT))
while [ "$SECONDS" -lt "$deadline" ]; do
  if rosservice list 2>/dev/null | grep -Fxq "$SERVICE_NAME"; then
    break
  fi
  sleep 0.25
done

if ! rosservice list 2>/dev/null | grep -Fxq "$SERVICE_NAME"; then
  echo "主入口门自动打开失败：等待 ${SERVICE_NAME} 超时（${SERVICE_WAIT_TIMEOUT}s）。" >&2
  exit 1
fi

if ! response=$(timeout --foreground "${DOOR_CONTROL_CALL_TIMEOUT}s" \
    rosservice call "$SERVICE_NAME" "$REQUEST" 2>&1); then
  echo "主入口门自动打开失败：服务调用失败或超时。" >&2
  echo "$response" >&2
  exit 1
fi

if ! grep -Eq '^accepted:[[:space:]]*True$' <<<"$response" ||
   ! grep -Eq '^state:[[:space:]]*"?open"?$' <<<"$response"; then
  echo "主入口门自动打开失败：门控服务未确认 open 状态。" >&2
  echo "$response" >&2
  exit 1
fi

echo "主入口门已自动打开（main_entrance）。"
