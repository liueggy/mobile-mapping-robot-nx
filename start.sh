#!/bin/bash

# ============================================================
# Unitree A2 导航系统一键启动脚本
#
# 启动：
#   1. Livox MID360 雷达驱动
#   2. unitree-b2-slam-web 后端
#   3. unitree-b2-slam-web 前端
#
# ROS2 工作空间：
#   /home/unitree/lsu_ws
# ============================================================


# ===================== 基础路径 ==============================

WORKSPACE="/home/a/fastlio2_nav2"

BACKEND_DIR="$WORKSPACE/src/unitree-b2-slam-web/backend"
FRONTEND_DIR="$WORKSPACE/src/unitree-b2-slam-web/frontend"

LOG_DIR="/home/a/nav_logs"
PID_DIR="/home/a/.nav_pids"

ROS_SETUP="/opt/ros/humble/setup.bash"
WS_SETUP="$WORKSPACE/install/setup.bash"


# ===================== 创建目录 ==============================

mkdir -p "$LOG_DIR"
mkdir -p "$PID_DIR"


echo "================================================"
echo "       Unitree A2 导航系统一键启动"
echo "================================================"
echo ""


# ===================== 环境检查 ==============================

if [ ! -f "$ROS_SETUP" ]; then
    echo "[ERROR] ROS2 Humble 环境不存在："
    echo "$ROS_SETUP"
    exit 1
fi


if [ ! -f "$WS_SETUP" ]; then
    echo "[ERROR] 工作空间尚未编译或 setup.bash 不存在："
    echo "$WS_SETUP"
    exit 1
fi


if [ ! -d "$BACKEND_DIR" ]; then
    echo "[ERROR] 后端目录不存在："
    echo "$BACKEND_DIR"
    exit 1
fi


if [ ! -d "$FRONTEND_DIR" ]; then
    echo "[ERROR] 前端目录不存在："
    echo "$FRONTEND_DIR"
    exit 1
fi


# ============================================================
# 1. 启动 Livox MID360
# ============================================================

echo "[1/3] 正在启动 Livox MID360s 驱动..."


bash -c "
source $ROS_SETUP
source $WS_SETUP

exec ros2 launch livox_ros_driver2 msg_MID360s_launch.py
" > "$LOG_DIR/livox.log" 2>&1 &


LIVOX_PID=$!

echo "$LIVOX_PID" > "$PID_DIR/livox.pid"

echo "      Livox PID = $LIVOX_PID"


# 给雷达驱动一些初始化时间
sleep 6


# ============================================================
# 2. 启动 Web Backend
# ============================================================

echo "[2/3] 正在启动 Web Backend..."


bash -c "
source $ROS_SETUP
source $WS_SETUP

cd $BACKEND_DIR

source .venv/bin/activate

exec python3 main.py
" > "$LOG_DIR/backend.log" 2>&1 &


BACKEND_PID=$!

echo "$BACKEND_PID" > "$PID_DIR/backend.pid"

echo "      Backend PID = $BACKEND_PID"


# 给后端一些初始化时间
sleep 3


# ============================================================
# 3. 启动 Web Frontend
# ============================================================

echo "[3/3] 正在启动 Web Frontend..."


bash -c "
cd $FRONTEND_DIR

exec env VITE_API_BASE_URL=http://192.168.123.98:8000/api \
npm run dev -- --host 0.0.0.0
" > "$LOG_DIR/frontend.log" 2>&1 &


FRONTEND_PID=$!

echo "$FRONTEND_PID" > "$PID_DIR/frontend.pid"


# ============================================================
# 启动完成
# ============================================================

sleep 2

echo ""
echo "================================================"
echo "       Unitree A2 导航系统启动完成"
echo "================================================"
echo ""
echo "Livox MID360 : PID $LIVOX_PID"
echo "Backend      : PID $BACKEND_PID"
echo "Frontend     : PID $FRONTEND_PID"
echo ""
echo "日志目录："
echo "  $LOG_DIR"
echo ""
echo "查看 Livox 日志："
echo "  tail -f $LOG_DIR/livox.log"
echo ""
echo "查看 Backend 日志："
echo "  tail -f $LOG_DIR/backend.log"
echo ""
echo "查看 Frontend 日志："
echo "  tail -f $LOG_DIR/frontend.log"
echo ""
echo "================================================"
