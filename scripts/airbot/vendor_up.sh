#!/bin/bash
VERSION=5.1.6
IMAGE=${IMAGE:-"registry.cn-shanghai.aliyuncs.com/discover-robotics/airbot-runtime:"$VERSION}
LAUNCH_TIME=$(date +"%Y%m%d-%H%M%S")
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

# 解析所有 -i 参数
CAN_INTERFACES=()
while [[ $# -gt 0 ]]; do
    case $1 in
        -i)
            if [ -z "$2" ]; then
                echo "Error: -i requires a CAN interface argument"
                exit 1
            fi
            CAN_INTERFACES+=("$2")
            shift 2
            ;;
        *)
            echo "Unknown option: $1"
            echo "Usage: $0 -i <can_interface> [-i <can_interface> ...]"
            echo "Example: $0 -i can0"
            echo "Example: $0 -i can0 -i can1"
            exit 1
            ;;
    esac
done

# 检查是否有 CAN 接口
if [ ${#CAN_INTERFACES[@]} -eq 0 ]; then
    echo "Error: No CAN interface specified"
    echo "Usage: $0 -i <can_interface> [-i <can_interface> ...]"
    echo "Example: $0 -i can0"
    echo "Example: $0 -i can0 -i can1"
    exit 1
fi

# ==================== 单臂模式 ====================
if [ ${#CAN_INTERFACES[@]} -eq 1 ]; then
    CAN_IF=${CAN_INTERFACES[0]}
    echo "=== Starting Single Airbot Arm ==="
    echo "CAN Interface: ${CAN_IF}"
    echo "Time: ${LAUNCH_TIME}"
    echo ""

    LOG_DIR="${HOME}/.logs/airbot_logs/${LAUNCH_TIME}"
    mkdir -p "${LOG_DIR}"

    docker run -it --rm --network=host \
      -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
      -e CYCLONEDDS_URI=file:///root/cyclonedds.xml \
      -e ROS_DOMAIN_ID=199 \
      -v "${SCRIPT_DIR}/cyclonedds.xml:/root/cyclonedds.xml" \
      -v /dev/shm:/dev/shm \
      -v "${LOG_DIR}:/userdata" \
      "${IMAGE}" ros2 run fsm fsm_node -i ${CAN_IF}

    exit 0
fi

# ==================== 多臂模式 ====================
echo "=== Starting Multiple Airbot Arms ==="
echo "Time: ${LAUNCH_TIME}"
echo "CAN Interfaces: ${CAN_INTERFACES[@]}"
echo ""

LOG_BASE="${HOME}/.logs/airbot_logs/${LAUNCH_TIME}"
CONTAINER_NAMES=()

# 优雅停止函数（发送 SIGINT 触发安全退出流程）
stop_all_arms() {
    echo ""
    echo "Stopping all arms (triggering safe shutdown)..."
    for CONTAINER_NAME in "${CONTAINER_NAMES[@]}"; do
        if docker ps --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
            echo "  Sending SIGINT to fsm_node in ${CONTAINER_NAME}..."
            # 查找真正的 fsm_node 进程（匹配完整路径）
            FSM_PID=$(docker exec "${CONTAINER_NAME}" pgrep -f "/fsm/lib/fsm/fsm_node")
            if [ -n "$FSM_PID" ]; then
                docker exec "${CONTAINER_NAME}" kill -INT "$FSM_PID" > /dev/null 2>&1
                echo "  Triggered safe shutdown (PID: $FSM_PID)"
            else
                echo "  ⚠ fsm_node process not found, using docker kill"
                docker kill -s SIGINT "${CONTAINER_NAME}" > /dev/null 2>&1
            fi

            # 等待容器优雅退出（最多10秒）
            echo "  Waiting for safe shutdown (up to 10s)..."
            timeout 10 docker wait "${CONTAINER_NAME}" > /dev/null 2>&1
            local WAIT_STATUS=$?

            # 检查退出状态
            if [ $WAIT_STATUS -eq 0 ]; then
                echo "  ✓ ${CONTAINER_NAME} stopped safely"
            elif docker ps --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
                echo "  ⚠ Timeout (10s), forcing stop..."
                docker stop -t 5 "${CONTAINER_NAME}" > /dev/null 2>&1
            fi
        fi
    done
    echo "✓ All arms stopped"
    exit 0
}

# 设置信号捕获
trap stop_all_arms INT TERM

# 启动函数
start_arm() {
    local CAN_IF=$1
    local LOG_DIR="${LOG_BASE}/${CAN_IF}"
    mkdir -p "${LOG_DIR}"

    local CONTAINER_NAME="airbot_${CAN_IF}_${LAUNCH_TIME}"
    CONTAINER_NAMES+=("${CONTAINER_NAME}")

    docker run -d --rm --network=host \
      --init \
      --name "${CONTAINER_NAME}" \
      -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
      -e CYCLONEDDS_URI=file:///root/cyclonedds.xml \
      -e ROS_DOMAIN_ID=199 \
      -v "${SCRIPT_DIR}/cyclonedds.xml:/root/cyclonedds.xml" \
      -v /dev/shm:/dev/shm \
      -v "${LOG_DIR}:/userdata" \
      "${IMAGE}" ros2 run fsm fsm_node -i ${CAN_IF}

    echo "✓ Started arm on ${CAN_IF} (container: ${CONTAINER_NAME})"
}

# 启动所有机械臂
for CAN_IF in "${CAN_INTERFACES[@]}"; do
    start_arm "${CAN_IF}"
done

echo ""
echo "✓ All arms started (${#CAN_INTERFACES[@]} arms)"
echo ""
echo "Logs: ${LOG_BASE}"
echo ""

# 询问是否前台监控
read -t 5 -p "Monitor in foreground? (y/N, auto-skip in 5s) " -n 1 -r
echo ""

if [[ $REPLY =~ ^[Yy]$ ]]; then
    echo "Monitoring logs (Ctrl+C to stop all arms)..."
    echo ""

    # 并行显示所有容器日志
    for CONTAINER_NAME in "${CONTAINER_NAMES[@]}"; do
        CAN_IF=$(echo ${CONTAINER_NAME} | cut -d'_' -f2)
        docker logs -f "${CONTAINER_NAME}" 2>&1 | sed "s/^/[${CAN_IF}] /" &
    done

    # 等待用户中断
    wait
else
    echo "Running in background."
    echo ""
    echo "Management commands:"
    echo "  View containers: docker ps | grep airbot"
    echo "  Stop all (safe): pixi run -e ros vendor-down"
    echo ""
    echo "Container names:"
    for CONTAINER_NAME in "${CONTAINER_NAMES[@]}"; do
        echo "  - ${CONTAINER_NAME}"
    done
    echo ""
    echo "⚠ Note: Use 'pixi run -e ros vendor-down' for safe shutdown."
    echo "   Direct 'docker stop' will not trigger the safety exit procedure."
    echo ""
fi
