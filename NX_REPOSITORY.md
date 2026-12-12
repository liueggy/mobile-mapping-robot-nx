# NX 三维测绘机器人代码
本仓库以 /home/a 为根，使用白名单。保留现有运行目录、服务和网络设置。

## 2026-12-12 进度与下一步

当前阶段为跨端联调。下一次开发从 [路线图 P0](nx_deploy_reference/ROADMAP.md) 开始，先验证 NX 能否独立完成一次可停止、可追溯的定点扫描。下方历史参数按各条记录日期理解。

| 模块与版本 | 已完成和验证范围 | 下一项待验 |
| --- | --- | --- |
| [C50C V4.3 固件](https://github.com/liueggy/c50c-diff-chassis/tree/07310ac) · Eggy | 差速双轮、编码器与使能拨片已实测。轮距实测 550 mm。USART3 接 NX，UART4 接 JDY-33，达妙走 CAN。蓝牙点动已实测。 | 核对实板版本。5° 点动与 CAN 有效绿灯在 Windows 本地，远端基线点动约 2.9°。 |
| [NX 桥接](c50c_ws/src/c50c_chassis_bridge/README.md) · 0c1c356 | 已接入升降、云台定角和速度控制，辅助模式独占串口输出。该版曾在 NX 通过 78 项离线测试。 | 核对运行服务是否加载新版，验证辅助控制切换、失联停车和蓝牙接管。 |
| [手柄](c50c_ws/scripts/gamepad_control.py) · 5de67b4 | 已上车试用，三档 0.2 / 0.3 / 0.4 m/s。按 20 Hz 目标发令，后台记录摇杆与下发值。6 项手柄测试通过。 | 补实测轮速对照。复核试车结束时的设备掉线和服务恢复。 |
| [Web 与导航](fastlio2_nav2/src/unitree-b2-slam-web/docs/WEB_DEV_RELEASE_CHECKLIST.md) | 建图、定位、拓扑、导航、诊断和点云预览已有软件验收记录，web_dev 已并入 main。 | 临时地图保存重开、真实重定位、单点及多点导航和停车距离仍需逐项验收。 |
| [Android](https://github.com/liueggy/Android_Control_App/tree/d29631b) · main | 蓝牙遥控、紧急接管、云台三档、升降估算和 3D 网格已实现。最新模型含伸缩内轴和套环，[签名构建通过](https://github.com/liueggy/Android_Control_App/actions/runs/48783802703)。 | 核对手机安装版本、点动实际角度、模型与实物方向及反馈失效提示。 |

**运行边界**　NX 上次同步到 main 的 5de67b4。本次 SSH 超时，当前运行版本待查。UART3 使用 115200、8N1，回传轮速、IMU、电压和控制权。蓝牙可读云台角度，UART3 尚缺云台角度。升降没有位置传感器，实测上行约 9.6 s、下行约 9 s，时间估算不能确认到位。云台仍有软件角度限制，连续跨圈尚未验证。

## 纳入范围
- c50c_ws/src：底盘 ROS 2 桥接。
- c50c_ws/scripts：速度转发。
- fastlio2_nav2/src：雷达、SLAM、导航、Web 源码、配置和测试。
- start.sh / stop.sh：当前启停脚本。
- nx_deploy_reference：部署配置快照和第三方版本。

## 日常管理
在原路径修改，在 /home/a 执行 git status、git diff，再 git add 具体文件、git commit -m 中文说明、git push。
顶层新文件默认忽略，获准源码目录下新文件可跟踪。提交前必须审查暂存内容，不使用 git add -f 绕过规则。
编译产物、前端依赖、虚拟环境、地图、日志和凭据不入库；地图需要另行备份。

## 重建说明
2026-11-02：Xavier NX / Ubuntu 22.04.5 / L4T R35.6.5 / ROS 2 Humble / Python 3.10.12。
分别使用 colcon 构建两个工作区。前端依赖使用 package-lock.json 与 npm ci；后端依据 requirements.txt 创建环境，需保留 ROS Python 可见性。
第三方依赖固定提交见 nx_deploy_reference/third_party_versions.json；尚未验证空白系统完整重建。
启动脚本保留 /home/a 绝对路径和 192.168.123.98 后端地址。

## 配置与来源
nx_deploy_reference 的 systemd / udev 文件是 /etc 的参考副本，不自动生效、不自动双向同步，修改实际配置后需更新副本。
保留第三方源码许可证和 README。导航源码导入前无可用 Git 历史，初始提交保存板上现状，不代表全部本人原创。
本次版本管理验证不等同于编译、雷达、SLAM、导航或实车功能测试。

## C50C 第一轮运动参数修复（2026-11-02）
- 选择 a2 profile 时：max_vx=0.15 m/s、max_wz=0.4 rad/s；max_vy/min_vy=0，allow_strafe=false。
- 最小线速度0.05 m/s、最小角速度0.10 rad/s；线速度起步脉冲0.15 m/s、角速度起步脉冲0.30 rad/s，各保留0.3 s时限。
- 车体长宽按实物550 x 550 mm设置为0.55 x 0.55 m。旋转中心、雷达相对车体外参、后向ROI与盲区尚未标定，不能据尺寸更新宣称全部停障覆盖有效。
- 差速精调通过改变朝向配合前进/后退修正位置，不发布横向速度；保留倒车能力。其他g1/go2 profile不在本轮车型参数修改范围内。
- C50C relay与桥接默认软件上限同步为0.15 m/s、0.4 rad/s；桥接仍拒绝超固件范围或非零其他轴，relay在裁剪前拒绝任意轴非有限数并清零整条指令。
- 桥接可通过max_vx/max_wz启动参数调整软件上限，但不得超过固件0.7 m/s、1.0 rad/s；正常relay仍使用其脚本上限，调参须保持链路一致。
- 本轮已在正式工作区重建导航包和底盘桥接包，用户执行服务重启后，实读桥接限速为0.15 m/s、0.4 rad/s；新导航二进制通过隔离输出话题验证尺寸和横移参数，未启动正常导航任务。以后修改仍需配套构建和重启，不能仅凭源码判断运行版本。
- 离线回归：python3 c50c_ws/tests/unit/test_motion_limits.py；C++控制器测试见unitree_topo_nav/test/test_segment_controller.cpp。

### 本轮验收边界
- 6项Python离线检查、15项C++控制器测试通过，正式工作区两个包构建通过。
- 用户确认驱动轮架空、车体固定、在旁操作；7项离地自动检查通过，前进/倒车/左右转向由编码器及用户现场观察确认；超限输入被限幅、横向输出为零，上游断流后约0.20至0.22秒输出归零。
- 物理开关实际关闭后ready=0；持续2秒发送0.08 m/s测试输入时轮速保持为零，关闭状态禁止驱动通过。
- 运动中关闭开关的瞬时停车响应时间未测量，地面负载、导航与障碍保护未验证。本轮结束已发零指令，未自动恢复物理开关。
- 详细原始记录保存在板端nx_agent_runs，不纳入源码Git；本节仅记录验证结论与边界。

## 第二轮：Web 到 C50C 的最终输出联锁（源码待部署）
- 默认 Web 运动后端为 c50c，仅可通过服务端环境变量 SLAM_WEB_MOTION_BACKEND=unitree 显式选择旧 Unitree 后端，浏览器不能任意选择。C50C 模式启动导航会关闭 Unitree bridge，仍保留 supervisor。
- 最终桥开机默认 motion_enabled=false。/c50c/set_motion_enabled（std_srvs/SetBool）停止时清目标并写零；串口不可用或立即写零失败时返回失败/未确认，禁止状态仍锁存。串口重连、物理使能变化不会解除人工禁止。
- 恢复必须硬件ready，恢复和重复恢复均清旧目标。持续运行的导航随后产生新速度，可能立即运动；这个按钮不是导航暂停/恢复，更不是物理急停。
- 最终串口桥的实际输入改为 /c50c/gated_cmd_vel（std_msgs/String 严格JSON：instance、generation、vx、wz）。旧 /c50c/cmd_vel Twist 保留为relay诊断输出，不再直接驱动串口；旧客户端需要通过relay，不能直接发Twist绕过联锁。
- relay订阅 /c50c/motion_state，仅放行启用且新鲜状态下的上游速度；每次代次变化清缓存，并丢弃深度1队列中首个可能遗留的回调。后续速度附当前进程instance及generation，桥拒绝旧代次/旧进程消息。
- relay不重复缓存非零速度，仅转发新输入；0.25秒断流后持续输出零。上游应持续发布（正常导航20Hz），单次非零输入不会长期保持。
- /c50c/motion_state 为独立结构化JSON，严格四键instance/generation/enabled/ready。Web同时确认服务响应和同实例/同代次的状态回读；超过2.5秒无新状态显示未知，禁止恢复，但允许请求停止。恢复响应/回读不确认会再请求禁止输出，不能将网络失败表述为已确认物理停车。
- 本联锁只控制UART3。蓝牙owner=4时不抢占其控制，不能声称Web能停止蓝牙运动；真正急停仍使用物理开关。
- 测试：13项假串口门控回归、5项relay回调回归、6项原限速回归、79项Web后端测试通过；私有ROS域/话题+假UART集成验证通过；前端TypeScript/Vite构建通过（保留原大chunk警告）。
- 未做本轮真实串口/车辆动作测试。下一步需在车轮架空、物理开关关闭时，协调部署bridge、relay与Web；旧新版本不能混作验收。先重启到默认禁止状态并核对，再单独授权验证按钮。不要直接停止/重启整个nav-system来“顺便”完成部署，以免启动其他组件。

## 测试与临时材料位置
- 底盘长期回归：c50c_ws/tests/unit 与 tests/integration，入口见 c50c_ws/tests/README.md。
- c50c_ws/scripts 只放实际运行工具；导航和Web已有模块测试保持原位，不做无收益的大搬迁。
- 一次性脚本、结果、报告与代码阅读输出按任务存入 nx_agent_runs，Git忽略；构建目录和备份保留原路径，索引见 nx_agent_runs/README.md。
- 隔离worktree保留，不自动删除未提交改动；它们是各任务快照，不应与当前主工作区双向混改。

## 独立 Diff_Car 配置与中文诊断（源码待部署）
- 内部ID为diff_car，界面显示Diff_Car。建图/定位/导航使用独立fastlio_diff_car、pgo_diff_car、localizer_diff_car、topo_nav_diff_car及bringup/runtime profile；默认入口不再借用A2/G1。原车型文件保留。
- Diff_Car继承本车已确认的0.15 m/s、0.4 rad/s、横移关闭、550 x 550 mm参数；定位、安全阈值和外参仍是待实测标定的起点，不因改名自动变成生产配置。
- Diff_Car拒绝启动Unitree运动桥，必须保留supervisor，服务端运动后端必须为c50c。C50C最终输出联锁仍需按前一轮配套部署。
- 界面显示启动请求记录、会话编号和配置文件；这些是实际发给launch的参数，不冒充已读取ROS运行值。进程未运行时明确标记。
- 操作反馈中文化，details保留original_notice、稳定诊断code、trace_id、排查建议与启动上下文；页面可展开排查详情。
- 停车TF错误保留外部总码兼容，同时输出STOPPED_TF细分原因、中文含义、已有观测和实际阈值；不把观察超时直接解释成真实跳变。状态机与安全阈值未因此放宽。
- 实时安全数据超过2.5秒标过期；停止后原安全事件归档为历史，后续回调不复活旧红色状态。打点仍要求新鲜健康的TRACKING质量，不能以清提示替代保护。
- Web日志默认落在~/nav_logs/operations，诊断日志diagnostics.jsonl使用5MiB轮转、3份备份，不再仅依赖/tmp；可用UNITREE_SLAM_LOG_DIR覆盖。诊断编号可在日志中检索。launch原始日志和诊断日志均不进入Git。
- 部署需安装相关包新增配置并重建安全/导航包、重新启动配套Web及底盘；本轮源码集成不自动部署或启动导航。

## 当前分模式速度上限（2026-11-02）
Diff_Car导航/ROS relay：0.15 m/s、0.5 rad/s；网页手动：0.5 m/s、0.8 rad/s。桥接按manual_active分别采用max_vx/max_wz与manual_max_vx/manual_max_wz，导航不能绕用手动上限。网页初始滑块仍为150 mm/s、400 mrad/s。原A2/G1/Go2参数不改。
手机重新申请原因现在细分为COMMAND_TIMEOUT（250ms有效指令中断）、TELEMETRY_STALE、CONTROL_STATE_CHANGED并写服务日志；后台页面主动释放仍保留。不凭现象断言唯一根因，不放宽失联保护。
本轮60项底盘回归、JS/Python语法和底盘包构建通过；未发送运动指令，更高上限尚未实车验证；未自动重启。前文0.4rad/s等内容属于历史记录，以本节为当前源码值。
