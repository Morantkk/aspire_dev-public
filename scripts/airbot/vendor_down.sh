#!/bin/bash

echo "=== Stopping Airbot Arms ==="
echo ""

# 查找所有 airbot 相关容器
CONTAINERS=$(docker ps --format '{{.Names}}' | grep '^airbot_')

if [ -z "$CONTAINERS" ]; then
    echo "No running airbot containers found."
    exit 0
fi

echo "Found running containers:"
echo "$CONTAINERS" | sed 's/^/  - /'
echo ""

read -p "Stop all these containers? [Y/n] " -n 1 -r
echo ""

if [[ $REPLY =~ ^[Nn]$ ]]; then
    echo "Cancelled."
    exit 0
fi

echo "Stopping containers (triggering safe shutdown)..."
for CONTAINER in $CONTAINERS; do
    echo "  Sending SIGINT to fsm_node in ${CONTAINER}..."
    # 查找真正的 fsm_node 进程（匹配完整路径）
    FSM_PID=$(docker exec "${CONTAINER}" pgrep -f "/fsm/lib/fsm/fsm_node")
    if [ -n "$FSM_PID" ]; then
        docker exec "${CONTAINER}" kill -INT "$FSM_PID" > /dev/null 2>&1
        echo "  Triggered safe shutdown (PID: $FSM_PID)"
    else
        echo "  ⚠ fsm_node process not found, using docker kill"
        docker kill -s SIGINT "${CONTAINER}" > /dev/null 2>&1
    fi

    # 等待容器优雅退出（最多10秒）
    echo "  Waiting for safe shutdown (up to 10s)..."
    timeout 10 docker wait "${CONTAINER}" > /dev/null 2>&1
    WAIT_STATUS=$?

    # 检查退出状态
    if [ $WAIT_STATUS -eq 0 ]; then
        echo "  ✓ ${CONTAINER} stopped safely"
    elif docker ps --format '{{.Names}}' | grep -q "^${CONTAINER}$"; then
        echo "  ⚠ Timeout (10s), forcing stop..."
        docker stop -t 5 "${CONTAINER}" > /dev/null 2>&1
    fi
done

echo ""
echo "✓ All airbot containers stopped"
