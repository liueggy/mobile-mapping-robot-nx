# C50C STM32：Jetson NX 独立串口桥（固定别名版）

适用于用户 `a` 的 Jetson NX、Ubuntu 22.04、ROS 2 Humble。

- 已有 `nav-system.service`、`/home/a/start.sh`、`/home/a/stop.sh` 完全不动。
- 独立工作空间 `~/c50c_ws`，独立 `c50c-serial.service`。
- **所有代码和服务统一使用 `/dev/c50c_stm32`，以后更换 USB 设备仅需重新绑定。**
- ROS 订阅 `/c50c/cmd_vel` (`geometry_msgs/msg/Twist`)，状态发布 `/c50c/bridge_status`，与宇树原 `/cmd_vel` 隔离。
- Web 原有「停止速度」按钮暂时只控制宇树桥，不会控制本节点。

## 上传

Windows PowerShell（换成你 NX 的实际 IP）：

```powershell
scp "$env:USERPROFILE\Downloads\c50c_ros2_bound_port.zip" a@192.168.123.98:~/
```

## 一次性部署（无串口可先编译）

```bash
sudo apt install -y unzip python3-serial python3-colcon-common-extensions
mkdir -p ~/c50c_ws/src
unzip ~/c50c_ros2_bound_port.zip -d ~/c50c_ws/src
source /opt/ros/humble/setup.bash
cd ~/c50c_ws
colcon build --symlink-install --packages-select c50c_chassis_bridge
source ~/c50c_ws/install/setup.bash
ros2 pkg executables c50c_chassis_bridge
```

## 串口连上后，只绑定一次

```bash
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
udevadm info --query=property --name=/dev/ttyUSB0 | grep -E 'ID_(VENDOR_ID|MODEL_ID|SERIAL_SHORT|PATH)='
sudo bash ~/c50c_ws/src/c50c_chassis_bridge/deploy/bind_serial.sh /dev/ttyUSB0
ls -l /dev/c50c_stm32
```

`/dev/ttyUSB0` 只是示例，换成实际 STM32 USB 串口设备。绑定脚本会创建持久化 udev 规则；优先用设备唯一序列号匹配，无唯一序列号时按物理 USB 端口绑定。重启仍有效；换 USB 串口设备则对新设备再次运行脚本。**不要在多个相同设备之间猜测选择**，先用 `udevadm info` 区分。

## 安全验证后运行

```bash
source /opt/ros/humble/setup.bash
source ~/c50c_ws/install/setup.bash
ros2 run c50c_chassis_bridge c50c_bridge
# 第二个终端：
ros2 topic echo /c50c/bridge_status
```

只有现场人员确认架空轮子、具备物理急停、STM32 回传 `ready=1` 后才能尝试低速命令。命令中不再需要串口参数。

## 独立开机服务

```bash
# 先退出手动节点并确认没有进程占用串口
cd ~/c50c_ws/src/c50c_chassis_bridge
bash deploy/install_service.sh
# 安全检查并验证成功后：
sudo systemctl start c50c-serial
sudo systemctl status c50c-serial
journalctl -u c50c-serial -f
sudo systemctl enable c50c-serial
```

更换 USB 转串口模块时：

```bash
# 请现场先停止底盘动作；仅影响独立桥，不影响原 nav-system。
sudo systemctl stop c50c-serial
sudo bash ~/c50c_ws/src/c50c_chassis_bridge/deploy/bind_serial.sh /dev/ttyUSB1
ls -l /dev/c50c_stm32
# 确认连接及现场安全后
sudo systemctl start c50c-serial
```

更换设备后**无需重新编译，无需编辑 Python、launch 或 service**。设备未插入时别名可能暂时不存在，这是正常的。规则仅固定设备名称，并不能证明 STM32 固件或通信协议正确；需要后续实机联调。
