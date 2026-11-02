#!/bin/bash

# ============================================================
# Unitree A2 导航系统一键关闭脚本
#
# 关闭顺序：
#   1. Web Frontend
#   2. Web Backend
#   3. Livox MID360
# ============================================================


PID_DIR="/home/a/.nav_pids"


echo "================================================"
echo "       Unitree A2 导航系统一键关闭"
echo "================================================"
echo ""


# ============================================================
# 通用关闭函数
# ============================================================

stop_process()
{
    NAME="$1"
    PID_FILE="$2"

    if [ ! -f "$PID_FILE" ]; then

        echo "[SKIP] $NAME：没有找到 PID 文件"
        return

    fi


    PID=$(cat "$PID_FILE")


    if kill -0 "$PID" 2>/dev/null; then

        echo "[STOP] 正在关闭 $NAME..."
        echo "       PID = $PID"

        # 首先正常结束进程
        kill "$PID" 2>/dev/null


        # 最多等待 5 秒
        for i in {1..5}
        do
            if ! kill -0 "$PID" 2>/dev/null; then
                break
            fi

            sleep 1
        done


        # 如果仍然没有退出
        if kill -0 "$PID" 2>/dev/null; then

            echo "[WARN] $NAME 未正常退出，执行强制关闭..."

            kill -9 "$PID" 2>/dev/null

        fi


        echo "[OK] $NAME 已关闭"

    else

        echo "[INFO] $NAME 已经停止"

    fi


    rm -f "$PID_FILE"

    echo ""
}


# ============================================================
# 按相反顺序关闭
# ============================================================

stop_process \
"Web Frontend" \
"$PID_DIR/frontend.pid"


stop_process \
"Web Backend" \
"$PID_DIR/backend.pid"


stop_process \
"Livox MID360" \
"$PID_DIR/livox.pid"


echo "================================================"
echo "       Unitree A2 导航系统已全部关闭"
echo "================================================"
