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

## Web 输出联锁与新指令接口（本轮源码）
默认禁止运动；硬件ready不等于软件输出已放行。Web通过 /c50c/set_motion_enabled 控制UART3联锁，并回读 /c50c/motion_state 的结构化状态。恢复清旧命令，硬件未ready时拒绝恢复；停止写零失败也不会返回已确认停车。
桥不再订阅旧 /c50c/cmd_vel Twist。实际执行输入是 /c50c/gated_cmd_vel 的代次绑定JSON，只由配套relay生成。旧Twist话题现在仅作输出监测；不要直接向最终JSON话题手写指令。
必须将bridge、relay、Web按同一版本部署。新relay无非零缓存重放，代次变化后首个输入丢弃，此后要求新鲜连续上游速度。联锁状态默认false并在串口重连后保持人工禁止。
运行速度可能放行活动导航的新指令，不代表恢复暂停任务，也不影响蓝牙控制权。物理急停独立保留。

原cmd_topic/use_twist_stamped参数仅保留旧服务配置兼容；实际输入话题由gated_cmd_topic控制，数据格式始终为带代次JSON。


## ROS 2 升降和云台（UART3）

使用已烧录 v1.3 云台协议的 C50C。复用现有串口桥（115200、8N1），同一串口只运行一个桥接节点。

1. 调用 `/c50c/set_motion_enabled`（`std_srvs/srv/SetBool`，`true`）申请 UART3。
2. 调用 `/c50c/set_aux_control`（同类型，`true`）。桥接先发零帧，暂停行走。使用响应 JSON 的 `instance` 和 `generation`，并检查 `enabled`、`ready` 与 `aux_active`。
3. 向 `/c50c/aux_cmd`（`std_msgs/msg/String`）以 20 Hz 发布 JSON。每条包含上述 `instance`、整数 `generation`、`command` 和下表字段。

| command | 参数（整数） | 说明 |
| --- | --- | --- |
| lift | direction: -1 / 0 / 1 | 下降 / 停止 / 上升 |
| gimbal_position | angle_mrad: -2950..2950；speed_limit_crad_s: 0..120 | 绝对角度与限速，0 使用固件默认 0.5 rad/s |
| gimbal_velocity | velocity_mrad_s: -1200..1200 | 有符号角速度，0 停止 |
| stop | 无 | 输出零帧 |

升降与云台互斥。定角也需持续刷新。最后一条命令超过 150 ms，桥接恢复零帧并保持辅助模式。退出时发 `stop`，再调用 `set_aux_control(false)`。回到行走后使用新的 generation 发送指令。抢占、串口中断或就绪丢失后，重新申请和选择辅助模式，禁止重放旧指令。

UART3 当前没有实际升降位置和云台到位回传。规划端应独立限制升降通电时间，并将实测全程上升约 9.6 秒、下降约 9 秒作为开环估算。云台仍受固件角度限制。
