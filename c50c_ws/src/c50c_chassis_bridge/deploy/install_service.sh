#!/usr/bin/env bash
# Install a separate c50c-serial service using the permanent /dev/c50c_stm32 alias.
# Deliberately do NOT start/enable it until on-hardware tests are completed.
set -euo pipefail
WS="${1:-$HOME/c50c_ws}"
ROS_DISTRO="${2:-humble}"
CURRENT_USER="$(id -un)"
if [[ "$WS" == *"'"* || "$WS" == *" "* || "$ROS_DISTRO" != humble ]]; then
  echo '路径不能包含空格/单引号，当前预期 ROS 发行版为 humble。' >&2
  exit 2
fi
[[ -f "/opt/ros/$ROS_DISTRO/setup.bash" ]] || { echo '找不到 ROS 环境' >&2; exit 2; }
[[ -f "$WS/install/setup.bash" ]] || { echo "未编译工作空间: $WS" >&2; exit 2; }
sudo tee /etc/systemd/system/c50c-serial.service >/dev/null <<SERVICE
[Unit]
Description=C50C STM32 ROS 2 serial bridge (independent from nav-system)
After=systemd-udev-settle.service

[Service]
Type=simple
User=$CURRENT_USER
SupplementaryGroups=dialout
WorkingDirectory=$WS
Environment=PYTHONUNBUFFERED=1
Environment=ROS_DOMAIN_ID=0
ExecStart=/bin/bash -c 'source /opt/ros/$ROS_DISTRO/setup.bash && source $WS/install/setup.bash && exec ros2 run c50c_chassis_bridge c50c_bridge --ros-args -p port:=/dev/c50c_stm32 -p cmd_topic:=/c50c/cmd_vel'
Restart=on-failure
RestartSec=2
TimeoutStopSec=10

[Install]
WantedBy=multi-user.target
SERVICE
sudo systemctl daemon-reload
echo '已创建 c50c-serial.service（不会自动启动或启用）。固定串口为 /dev/c50c_stm32。'
echo '串口连好、绑定成功、现场验证安全后：sudo systemctl start c50c-serial'
echo '确认运行正常后设置开机自启：sudo systemctl enable c50c-serial'
