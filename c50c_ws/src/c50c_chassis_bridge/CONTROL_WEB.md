# 底盘网页控制与 NX 网关

同一页面支持蓝牙和 Jetson NX。网关只通过现有 ROS 底盘桥接收发，不打开第二个串口。
本文件是开发/部署说明，技术细节不放进遥控界面。

## 连接与部署

- 局域网入口：`http://192.168.31.50:8765/`，手机与 NX 在同一网络，在页面选择 Jetson NX。
- GitHub Pages 页面是 HTTPS。连接 NX 时必须填写浏览器信任证书对应的 `wss://域名:端口/ws`，不能用 `ws://192.168.31.50:8765/ws` 绕过混合内容保护。网关支持直接 TLS，也可放在已有 HTTPS 反向代理后；不要为此把底盘端口直接暴露到公网。
- HTTP 局域网控制入口不提供 Web Bluetooth；需要蓝牙时继续打开原 GitHub Pages HTTPS 入口。
- 从 Pages 连接私有网络是否允许，还取决于手机浏览器的局域网访问授权；开发检查通过不等于该手机已验证。

部署前安装系统运行依赖 `python3-aiohttp`，在正式工作区构建 `c50c_chassis_bridge`。
将网站 `tools/bluetooth_control.html` 同步到 `/home/a/c50c_ws/src/c50c_chassis_bridge/web/index.html`。
如修改页面位置，设置 `C50C_CONTROL_PAGE`。网关不在运行时从 GitHub 下载代码。

环境文件 `/home/a/.config/c50c-control-web.env`（权限 600，不入 Git）：

```ini
C50C_CONTROL_TOKEN=替换为至少16字符的随机口令
C50C_CONTROL_HOST=0.0.0.0
C50C_CONTROL_PORT=8765
C50C_CONTROL_ORIGINS=http://192.168.31.50:8765,http://localhost:8765,https://liueggy.github.io
```

服务启动强制要求非空口令，长度由部署方选择；地址变更时同步允许的 Origin，包含协议与端口，不包含路径。
可选 `C50C_CONTROL_TLS_CERT` 和 `C50C_CONTROL_TLS_KEY` 必须同时设置，证书需被访问设备信任。
TLS 或反向代理域名也应加入 `C50C_CONTROL_ORIGINS`。
服务参考文件 `nx_deploy_reference/systemd/c50c-control-web.service` 不会自动生效；部署及重启独立于源码修改。

## 控制权与停车

1. 网页建立 WebSocket，验证 Origin 和口令，只允许一个已认证客户端占用连接。
2. 点击申请控制调用 `/c50c/set_manual_control=true`，最多 2 秒只进行零速握手，拿到就绪响应后才接受新速度。
3. 若蓝牙仍持有控制权，NX 不强抢；先在手机释放控制，再申请 NX。
4. 手动控制期间导航速度被桥接隔离。Web“停止速度”或硬件状态改变造成禁止后，网关不会自动重新启用。
5. 网页松手发零速；250ms 无有效指令先发零停车，保留会话到 1.5 秒；只有新租约的新指令可继续。断连、长失联、遥测超过 500ms、禁用或代际变化会停车并请求释放串口。
6. 释放后停止串口心跳，不会用零速持续占住蓝牙控制权。释放动作失败时界面响应 `confirmed=false`，不能视为物理停车已确认。
7. 桥接默认不申请 UART 控制。导航恢复速度时执行最多 0.6 秒零速握手；未就绪返回失败，不发送非零速度。导航停止速度会停车并释放 UART。

这是软件控制及断连保护，不替代实体急停。当前改动只做离线/假 ROS 验证，实车仍需另行授权架空验证。

## WebSocket 接口

`GET /` 提供页面，`GET /health` 只读，`GET /ws` 是控制入口。
首消息 `{ "type":"auth", "token":"口令" }`，成功返回 `hello`。
`{"type":"claim"}` 成功返回 `{"type":"claimed","lease":"..."}`。

20Hz 指令示例：

```json
{"type":"cmd","seq":1,"vx":100,"wz":200,"lease":"server-issued-lease"}
```

- `vx` 单位 mm/s，范围 ±500；`wz` 单位 mrad/s，范围 ±800。拒绝非有限值、布尔值、超范围和重复/倒退序号。
- 每个会话序号重新开始。`claimed` 与 10Hz `telemetry` 提供 `lease`；只接受本机单调时钟签发后 250ms 内的 lease，拒绝 TCP 积压的过时命令。无需同步手机/NX 系统时钟。
- 新指令一次发布到 `/c50c/manual_cmd_vel`，带桥接返回的 instance/generation，转换为 m/s、rad/s；不保存并定期重放上次非零速度。
- `{"type":"release"}` 返回 `released` 与 `confirmed`；再次申请必须由用户操作。
- `telemetry` 包括 ready/owner/state/status/voltage_v/left_mps/right_mps/acc/gyro/fresh/enabled，传输/硬件未知时不能作为已就绪。
- `/c50c/motion_state` 的 1Hz 状态新鲜度上限 2.5 秒，真实遥测另外执行 0.5 秒新鲜度门限。

## 开发验证

```bash
python3 c50c_ws/tests/unit/test_control_gateway.py -v
```

未安装 aiohttp 时只运行纯状态测试，并明确跳过 HTTP/WebSocket 测试。
完整测试可在忽略目录的临时虚拟环境安装 aiohttp 再运行；测试使用假 ROS bridge，监听随机本机端口，不操作真实串口、运动话题或硬件服务。
参考 [aiohttp WebSocket 文档](https://docs.aiohttp.org/en/stable/web_reference.html#websocketresponse) 与 [测试工具](https://docs.aiohttp.org/en/stable/testing.html)。

## 手动速度与控制权排查（2026-11-02）
手动遥控最大线速度500 mm/s（0.5 m/s），页面初始滑块仍为150 mm/s，可主动调高。桥接manual_max_vx=0.5仅用于手动控制；导航max_vx和relay仍为0.15，角速度仍为0.4 rad/s。
短断流停车与会话释放分离：网关250ms先零速、桥接300ms停止非零输出，手动1.5秒无新指令才释放（握手等待仍为2.5秒）；遥测500ms失效仍禁用，切后台释放。网关现在分别报告COMMAND_TIMEOUT、TELEMETRY_STALE或CONTROL_STATE_CHANGED并写服务日志，不能仅凭“需重新申请”认定是哪种原因。
不申请网页手动控制时，ROS程序仍可在硬件ready且显式调用/c50c/set_motion_enabled=true成功后，经/cmd_vel→relay→带代次最终输入驱动；手动控制期间导航输入被隔离。旧/c50c/cmd_vel仅监测，任意串口直写程序可能争用设备，不推荐绕过桥接联锁。
改动需重启桥接及网关后生效，本轮不自动发送运动指令。

## 当前有效源码限速（2026-11-02更新）
| 模式 | 线速度上限 | 角速度上限 |
|---|---|---|
| Diff_Car导航与ROS relay | 150 mm/s | 500 mrad/s（0.5 rad/s） |
| 网页手动/蓝牙页面滑块 | 500 mm/s | 800 mrad/s（0.8 rad/s） |
网页初始滑块仍为150 mm/s和400 mrad/s，需主动调高。桥接max_wz=0.5、manual_max_wz=0.8分别限幅，导航不可借手动上限提速；旧A2/G1/Go2配置不跟随修改。早期记录中的0.4是历史值，以本表为当前源码配置。
本轮不放宽失联停车阈值，不自动重启服务；更高上限尚未实车验证。


## 控制权交接（2026-11-03）

- USB串口打开只表示可读写设备，不代表正在占有底盘。普通零速度帧会维持UART3控制权；release后停止控制心跳，仍读取遥测。
- NX网页短暂租约过期时不发送旧指令，也不清除仍按住的手势；收到新租约后才按当前输入发送。切后台、松手、遥测失效仍清除输入。不会在服务端重放上次非零速度。
- WebSocket发送允许至多500ms背压等待；超过后仍停车释放，避免无限积压。
- 导航完成/失败/取消的控制权交接使用`/c50c/release_navigation`条件消息，仅匹配当前instance/generation且不是手动模式时释放。中间节点到达及障碍等待不交接。迟到的旧导航结果不能关闭新的手动会话。
- NX与蓝牙不能同时持有运动控制权。网页“释放控制/断开”用于显式交给另一来源；不必关闭USB串口。
