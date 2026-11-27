#!/bin/bash
# Start the AIRBOT vendor runtime (fsm_node), one container per CAN interface.
#
#   vendor_up.sh                   every CAN interface that is UP
#   vendor_up.sh -i can0 -i can1   only the named interfaces
#
# CAN interface names follow USB enumeration order and can change across
# reboots. An arm is identified by its serial number, which is its ROS 2
# namespace; this script prints which serial came up on which interface.
# Left and right are set by airbot.namespaces in the station profile.
VERSION=5.1.6
IMAGE=${IMAGE:-"registry.cn-shanghai.aliyuncs.com/discover-robotics/airbot-runtime:"$VERSION}
LAUNCH_TIME=$(date +"%Y%m%d-%H%M%S")
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# Seconds to wait for each arm to announce its namespace.
NAMESPACE_TIMEOUT_S=${NAMESPACE_TIMEOUT_S:-30}

fail() {
    echo "Error: $*" >&2
    exit 1
}

usage() {
    echo "Usage: $0 [-i <can_interface> ...]"
    echo "Without -i, every CAN interface that is UP is used."
}

# 解析所有 -i 参数
CAN_INTERFACES=()
while [[ $# -gt 0 ]]; do
    case $1 in
        -i)
            [ -n "$2" ] || { usage; fail "-i requires a CAN interface argument"; }
            CAN_INTERFACES+=("$2")
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            usage
            fail "unknown option: $1"
            ;;
    esac
done

# ==================== 启动前检查 ====================
# Docker must be usable without sudo. A user added to the docker group gets
# the permission only in sessions started after that.
if ! DOCKER_ERROR=$(docker info 2>&1 >/dev/null); then
    if grep -qi "permission denied" <<<"$DOCKER_ERROR"; then
        fail "no permission to use docker. Your user must be in the 'docker' group" \
            "(sudo usermod -aG docker \$USER), and the group applies only after you" \
            "log out and back in (or reboot)."
    fi
    fail "docker is not usable: ${DOCKER_ERROR}"
fi

# One owner: a second runtime would answer on the same namespaces.
RUNNING=$(docker ps --format '{{.Names}}' | grep '^airbot_')
if [ -n "$RUNNING" ]; then
    fail "the vendor runtime is already running:"$'\n'"${RUNNING}"$'\n'"Stop it first: pixi run -e ros2 vendor-down"
fi

if [ ${#CAN_INTERFACES[@]} -eq 0 ]; then
    mapfile -t CAN_INTERFACES < <(ip -br link show type can | awk '$2 == "UP" {print $1}')
    [ ${#CAN_INTERFACES[@]} -gt 0 ] || fail "no CAN interface is UP (ip -br link show type can)"
fi
for CAN_IF in "${CAN_INTERFACES[@]}"; do
    STATE=$(ip -br link show "$CAN_IF" 2>/dev/null | awk '{print $2}')
    [ -n "$STATE" ] || fail "CAN interface ${CAN_IF} does not exist (ip -br link show type can)"
    [ "$STATE" = "UP" ] || fail "CAN interface ${CAN_IF} is ${STATE}, not UP"
done

# ==================== 启动 ====================
echo "=== Starting Airbot Arms ==="
echo "Time: ${LAUNCH_TIME}"
echo "CAN Interfaces: ${CAN_INTERFACES[*]}"
echo ""

LOG_BASE="${HOME}/.logs/airbot_logs/${LAUNCH_TIME}"
CONTAINER_NAMES=()
declare -A ARM_CAN

# 优雅停止函数（发送 SIGINT 触发安全退出流程）
stop_all_arms() {
    local EXIT_CODE=${1:-0}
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
    exit "$EXIT_CODE"
}

# 设置信号捕获
trap 'stop_all_arms 0' INT TERM

# 启动函数：失败时返回非零，不打印成功
start_arm() {
    local CAN_IF=$1
    local LOG_DIR="${LOG_BASE}/${CAN_IF}"
    mkdir -p "${LOG_DIR}"

    local CONTAINER_NAME="airbot_${CAN_IF}_${LAUNCH_TIME}"

    if ! docker run -d --rm --init --name "${CONTAINER_NAME}" --network=host \
        -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
        -e CYCLONEDDS_URI=file:///root/cyclonedds.xml \
        -e ROS_DOMAIN_ID=199 \
        -v "${SCRIPT_DIR}/cyclonedds.xml:/root/cyclonedds.xml" \
        -v /dev/shm:/dev/shm \
        -v "${LOG_DIR}:/userdata" \
        "${IMAGE}" ros2 run fsm fsm_node -i "${CAN_IF}" > /dev/null; then
        echo "✗ Failed to start arm on ${CAN_IF}" >&2
        return 1
    fi
    CONTAINER_NAMES+=("${CONTAINER_NAME}")
    ARM_CAN[$CONTAINER_NAME]=$CAN_IF
    echo "✓ Started container on ${CAN_IF}: ${CONTAINER_NAME}"
}

# 启动所有机械臂；任何一个失败就安全停止已启动的
for CAN_IF in "${CAN_INTERFACES[@]}"; do
    start_arm "${CAN_IF}" || stop_all_arms 1
done

# 等待每条臂报出它的命名空间（= 机械臂序列号）
echo ""
echo "Waiting for each arm to report its serial (up to ${NAMESPACE_TIMEOUT_S}s)..."
declare -A ARM_SERIAL
DEADLINE=$((SECONDS + NAMESPACE_TIMEOUT_S))
while :; do
    MISSING=0
    for CONTAINER_NAME in "${CONTAINER_NAMES[@]}"; do
        [ -n "${ARM_SERIAL[$CONTAINER_NAME]}" ] && continue
        if ! docker ps --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
            echo "✗ ${CONTAINER_NAME} exited. Its last log lines:" >&2
            docker logs --tail 20 "${CONTAINER_NAME}" 2>&1 | sed 's/^/    /' >&2
            stop_all_arms 1
        fi
        SERIAL=$(docker logs "${CONTAINER_NAME}" 2>&1 | grep -oE '\[[A-Za-z0-9_]+\.fsm\]' | head -n 1 | sed -E 's/^\[(.*)\.fsm\]$/\1/')
        if [ -n "$SERIAL" ]; then
            ARM_SERIAL[$CONTAINER_NAME]=$SERIAL
        else
            MISSING=1
        fi
    done
    [ $MISSING -eq 0 ] && break
    if [ $SECONDS -ge $DEADLINE ]; then
        echo "✗ Not every arm reported its serial within ${NAMESPACE_TIMEOUT_S}s." >&2
        echo "  Check the logs under ${LOG_BASE} and: docker logs <container>" >&2
        stop_all_arms 1
    fi
    sleep 1
done

echo ""
echo "✓ All arms started (${#CONTAINER_NAMES[@]} arms)"
echo ""
echo "Arms (serial = ROS namespace):"
for CONTAINER_NAME in "${CONTAINER_NAMES[@]}"; do
    echo "  ${ARM_CAN[$CONTAINER_NAME]} -> /${ARM_SERIAL[$CONTAINER_NAME]}"
done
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
        docker logs -f "${CONTAINER_NAME}" 2>&1 | sed "s/^/[${ARM_CAN[$CONTAINER_NAME]}] /" &
    done

    # 等待用户中断
    wait
else
    echo "Running in background."
    echo ""
    echo "Management commands:"
    echo "  View containers: docker ps | grep airbot"
    echo "  Stop all (safe): pixi run -e ros2 vendor-down"
    echo ""
    echo "⚠ Note: Use 'pixi run -e ros2 vendor-down' for safe shutdown."
    echo "   Direct 'docker stop' will not trigger the safety exit procedure."
    echo ""
fi
