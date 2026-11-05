# Web 开发验收记录

## 基线 2026-11-05

- 分支web_dev，起点26ffe9a；开始前工作区干净。
- 三Agent源码审计已完成；CodeGraph同步19个文件。
- 导航Web5173/8000与手机遥控8765独立。
- 本记录只登记已执行的验证，不以计划替代结果。

| 阶段 | 状态 | 验证 | 限制 |
|---|---|---|---|
| 0 架构与计划 | 完成 | 实际源码、Git、运行入口只读核对 | 未做浏览器交互或实车试验 |
| 1 状态与轮询 | 软件验收通过 | 生产构建、定向ESLint、Hook/Provider行为、8项状态断言、58项后端回归通过 | 尚未浏览器交互/实车验收；后端未重启加载 |


## 阶段1证据（2026-11-05）

- 请求调度提交：1fe4b5f。实际转译Hook和Provider执行，验证慢请求串行、刷新复用、取消、StrictMode清理重建和旧结果隔离。
- 状态展示提交：a2ceb4a。8项断言覆盖锁定/未锁定、进程停止、失败色和状态过期。
- 诊断修复提交见相邻Git提交；实际_set_navigation_status按正常状态白名单分类，故障及未知状态不放宽。
- `npm run build`通过，TypeScript+Vite最终构建46.77秒；仅有大于500kB的bundle警告，留至阶段5性能工作处理。
- 定向ESLint通过：Context、live hook、api、runtimeStatus、NavigationTab、GlobalStatusIndicator。
- 后端：test_diagnostics/test_topology_runtime_state/test_ros_adapter_lifecycle/test_composite_runtime共58项通过；另test_motion_gate_state/test_navigation_goal_guard在本阶段检查通过。
- 只读GET /health正常，nav-system、c50c-serial、c50c-control-web active；没有发送控制请求、启停服务或修改地图。
- 构建不等于浏览器验收：本阶段未做截图/e2e/实车测试。前端源码由5173热更新；后端Python修改尚未重启加载。
- 下一阶段先建立独立预览/模拟数据边界，再推进导航工作流和布局；没有预览隔离前不大规模改UI或另起连接实车的后端。


## 阶段2 第一批验收（2026-11-05）

- 新增导航准备五步面板：地图、节点、定位、输出、任务；不把软件就绪当硬件实测结论。
- 发送前重新GET状态，校验定位/使能/任务互斥及运行地图匹配；网络失败不进入POST。
- 7场景工作流测试、定向ESLint、TypeScript和生产构建通过（49.79s，原大bundle警告保留）。
- 独立mock预览5174无proxy/上游/ROS，所有POST只改模拟内存，黄色模拟标记；现有8000健康检查正常。
- 电脑Chrome+Playwright实际打开导航页，保存idle/started/locked/unknown/ready/moving/failed全页截图；unknown已锁定但输出null、moving执行中均实测发送按钮disabled。
- ready选p1按钮enabled，实际点击仅产生`POST /api/nav/single MOCK ONLY`；浏览器console error 0。
- 本机证据：output/playwright/phase2-ready-send.png、phase2-unknown-confirmed.png、phase2-moving-confirmed.png等。截图为模拟数据，不是实车截图。
- 未执行绕过disabled的浏览器竞态注入，未验证网络状态刚变化的真实车辆行为；fresh GET handler已源码审查。
- 阶段2仍待局部loading、重复操作和更多错误恢复流程；尚未宣称整阶段全部完成。main未更改、未推送。


## 阶段2 第二批验收（2026-11-05，重启恢复后）

- 恢复时确认web_dev干净，HEAD b0815a6，前批提交和5174模拟进程均保留，未重复实施。
- 导航操作同步pending防重入；普通操作互斥，停止任务/停止速度独立去重且可在其他请求等待时使用。地图刷新、启动和发目标分别显示等待图标。
- 目标发送前GET等待期间点击停止会更新代次，旧目标不再进入POST；已发出的POST无法从前端撤销，不宣称解决服务端执行竞态。
- 导航页状态轮询改为完成后调度，隐藏/卸载取消；不再由地图预览或操作刷新后强制覆盖定位锁定结果。
- mock增加有限次数延迟/HTTP失败、请求记录及故障清空；停止速度切为locked，unknown保留锁定但输出未知。只重启5174模拟进程。
- TypeScript、定向ESLint、7场景工作流、Hook/Provider行为和8项状态断言通过；生产构建46.15s通过，原大bundle警告保留。
- 实际Chrome模拟验证：同步连续点击两次只收到1次目标POST；延迟4秒返回503后显示错误且按钮恢复；手动重试成功，无自动重试。
- 实际Chrome拦截发送前status响应：两个停止按钮均可用；点击停止速度后释放status，记录1次停止POST、0次目标POST。
- 本机证据：output/playwright/phase2-failure-recovery.png、phase2-pending-stop-available.png、phase2-stop-cancels-pending-goal.png；同目录两个check.js保留复现步骤。截图已目视核对等待和停止可用状态。
- 真实8000只读health仍healthy；没有发送真实控制命令、改用户地图或重启真实服务。main仍26ffe9a，未推送。
- 阶段2仍待完整模拟到达/取消/超时及业务拒绝链路和后续布局验收；本批不标记整阶段全部完成。


## 阶段2 第三批及软件验收（2026-11-05）

- 未知/暂停等任务状态不再默认显示成功，只有succeeded使用成功色，canceled补中文已取消。14项状态断言通过。
- 停止请求后不再强制清空节点/定位状态，实际运行状态由GET回读；HTTP200业务拒绝不误报节点停止。
- mock新增到达、取消、导航执行超时、目标拒绝；白名单校验场景；HTTP200 feedback=0注入不修改场景；started的检查返回未锁定；到达剩余距离0。
- Chrome实际验证到达绿色、取消/超时警告；目标拒绝后不进入活动任务、允许后续显式操作；停止拒绝后节点仍运行。
- Chrome实际验证未定位、断网时状态未更新且0次目标POST、连接恢复后正常更新、启动拒绝仍未运行。故障注入产生预期网络console error，不报告console零错误。
- 完整模拟UI链：idle→点击启动→填写位姿并发送重定位→锁定→恢复速度→选择p1→发送目标→执行中→停止→节点未运行。全部通过；全部请求均指向5174内存模拟。
- TypeScript和生产构建通过（最终构建见/tmp/web_phase2_terminal_build.log），定向ESLint通过；7项工作流与14项状态断言通过，mock语法检查通过。既有大bundle警告保留。
- 本机证据output/playwright/phase2-terminal-succeeded.png、phase2-terminal-canceled.png、phase2-terminal-timeout.png、phase2-goal-rejected.png、phase2-disconnected.png；对应terminal/disconnect/workflow-check.js保留复现。
- 阶段2软件流程验收通过，后续进入阶段3布局与移动端。限制：终态由模拟注入，未验证真实ROS执行；已发POST与停止的服务端并发顺序、快速切图旧预览回填仍未在本阶段解决，后者列入阶段4。未重启真实服务、未发送真实控制命令、未推送或合并main。


## 阶段3 基础布局与移动端验收（2026-11-05）

- 公共正文改系统中文无衬线，代码日志保留等宽；减少卡片阴影；按钮/图标按钮44px，尊重减少动态效果设置。
- 手机头部允许换行；页签移动端滚动按钮、tab/tabpanel关联、main/nav语义和可见键盘焦点；页签仍保活。页脚显示当前站点，去掉固定localhost和未经核验的真实ROS模式字样。
- 各功能页顶栏换行、防收缩溢出；导航地图高度380/500/660px，桌面选图/地图/定位三列，手机单列。
- 诊断详情默认折叠，长串断行；展开JSON总高度320px内滚动，保留原文/编号。实际注入长诊断验证高度319.99px，无横向溢出。
- 发现并修复模拟端/ros/odom返回空数组导致拓扑页读取pose异常；补齐里程计、轨迹和点云结构。不是实车数据。
- Chrome在1440、390、360px三个宽度逐页打开建图/导航/拓扑/复合拓扑/诊断，共15项检查，无文档横向溢出、最终pageerror为0。初轮模拟数据错误有明确修复，不将初轮失败算通过。
- Chrome验证切页后X=0.25及目标p1保留、方向键焦点可见、Enter切页和tabpanel关联；最终完整模拟导航UI流程复测通过。
- 全部修改文件定向ESLint、TypeScript、生产构建通过（46.37s）；14项状态断言和7项工作流断言通过；原大bundle警告留阶段5。
- 本机证据output/playwright/phase3-1440-navigation.png、phase3-390-navigation.png、phase3-360-navigation.png、phase3-390-mapping.png、phase3-390-topology.png、phase3-long-diagnostic.png；同目录responsive/accessibility/diagnostic-check.js保留复现。桌面和手机导航截图已目视检查。
- 只重启5174模拟进程；未启动第二个ROS后端、未改真实地图、未发送真实控制命令、未重启真实服务。main保持26ffe9a，未推送/合并。
- 阶段3基础布局软件验收通过；真实iOS Safari/安卓浏览器触控与现场导航仍未实测。下一阶段处理拓扑地图交互及快速切图旧响应隔离。


## 阶段4 拓扑与地图交互验收（2026-11-05）

- 导航预览和拓扑按所选地图/请求代次隔离，切图清空旧上下文，未就绪禁用编辑/发送。导航地图与运行地图不同有明确阻止原因；刷新可重试失败加载。
- 拓扑写操作同步防重入，写入期间锁定地图选择，隐藏再显示不解除锁；完成后重新回读。HTTP200 feedback=0报失败，不误清空或报成功。
- 端点/长度/速度检查，按端点和双向性去重；边列表显示↔/→，创建明确为双向。切图后起终点按当前节点集合重新校验，修复初轮浏览器发现的p0/p1残留。
- 删除点/边和清空确认含地图范围；批量连边部分失败后回读成功部分，显示已成功条数，无自动重试。
- 记录航点前fresh状态核对地图/定位；后端record_waypoint在切拓扑上下文前核对运行地图，并在TF查询后保存前二次检查。未知/不匹配拒绝，匹配仍可保存。Python源码未重启加载。
- mock增加demo_lab、demo_hall独立内存CRUD、位置控制和复位，全部写入只影响模拟内存。
- Chrome：延迟lab响应后切hall，最终只保留h0/h1且地图不匹配不能发目标；重复点击1次POST、按map_name隔离写入、切页重开回读、重复边0次POST、清空拒绝保留数据、取消删除0次DELETE、确认后删除通过。
- Chrome：已有点处间距保护、成功记录p2/p3、顺序连边第二条业务拒绝保留第一条并显示已成功1条、删除p2关联边同步消失、错误定位地图记录0次POST。
- Chrome：延迟写边期间切页再返回，地图选择保持锁定，完成后边正确回读；加载503禁用编辑、刷新恢复、自环禁用、零速度/反向重复0次POST。人为503产生预期console错误，不报告console零错误。
- 前端定向ESLint/TypeScript和生产构建通过（45.13s，既有大bundle警告保留）；mock node检查通过；后端使用现有.venv和ROS环境，test_diagnostics/test_topology_runtime_state/test_ros_adapter_lifecycle/test_composite_runtime共61项通过。初次系统python缺pydantic，切回现有.venv后通过，未安装依赖或改系统环境。
- 本机证据output/playwright/phase4-navigation-map-race.png、phase4-topology-refused-clear.png、phase4-partial-batch.png，最后一张已目视检查；同目录navigation-race/topology/waypoint/hidden-write/validation-check.js保留复现。确认框使CLI提前输出时，后续查询脚本最终PASS标记，未把提前输出当完成。
- 阶段4上述软件交互验收通过。未修改用户真实地图、未发送实车运动命令、未重启真实服务；8000只读health仍healthy。main仍26ffe9a，未推送/合并。
- 限制：浏览器用内存模拟，不能替代真实ROS/文件持久化/实车验收；后端地图检查不代表已建立所有并发操作的全局事务。下一阶段测量渲染与请求性能。


## 阶段5 性能优化与验收（2026-11-05）

- 三维场景按页签active和document.hidden暂停RAF；保留场景和视角，恢复时重新测量尺寸。四个调用点均传入active。
- Chrome固定40000点、每段3秒：所有三维页隐藏时GL绘制调用由96降为0；切回能继续绘制。五次导航/拓扑往返画布数量稳定3，原画布保留；模拟visibilitychange暂停/恢复通过。这不是FPS或完整堆内存泄漏证明，真实手机后台尚未验证。
- 预览共享缓存增加LRU，最多4张且总计600000点；版本失效和替换计数均覆盖。8张各200000点的固定数据：缓存持有点引用由1600000降为600000（保留3张）。这是引用计数，不是总RAM测量，当前场景可能另持数据。
- 只读PCD加载和JSONResponse构造放入线程，单并发限制；客户端取消不提前释放正在解析的槽位，排队取消不再启动解析。未增加ROS实例或进程worker。目录列表实测均值约2ms，未顺带修改。
- 离线500000点二进制PCD（6000106字节），采样200000点、响应5200223字节：原解析约1.32–1.53秒，原编码路径另约7.85–8.62秒；新解析及响应构造合计2.02–2.20秒。5ms心跳仍有约0.61–0.66秒最大间隔，不能宣称完全消除阻塞。
- 另测Python迭代编码心跳约0.13–0.14秒，但总耗时5.22–5.48秒，本批未采用。上述为离线函数/响应构造测量，不是生产HTTP端到端或实车结果。原始数据和测量脚本在/home/a/nx_agent_runs/web_phase5。
- 前端缓存测试、14项状态断言、7项导航工作流、轮询/Provider行为测试、TypeScript、修改文件ESLint通过；生产构建45.23秒通过，既有约1.19MB大bundle警告保留，尚未代码分包。
- 后端4项新测试及既有相关61项共65项通过，覆盖取消、异常后释放和真实小PCD响应内容一致性。恢复后首次未加载ROS环境出现nav_msgs缺失，加载现有ROS环境后全部通过，未安装依赖。
- 浏览器脚本及前后绘制日志保存在本机output/playwright/phase5-*。恢复时5174模拟服务退出，只重启该离线服务；未重启真实后端，因此本批及阶段4的Python改动尚未部署生效。
- 阶段5本批优化完成；内存字节/完整泄漏、真实HTTP延迟、移动端后台、大bundle拆分仍为限制或后续项，不标为已验证。下一阶段进行综合软件验收，硬件验收另按现场条件执行。未推送或合并main。

- 恢复后Chrome完整模拟流程复测通过：启动→重定位锁定→恢复输出→选择p1→执行中→停止；所有控制请求仅发送至5174。独立提交37e2cf8（渲染）、f655b8e（缓存）、adb9404（后端预览）。


## 阶段6综合软件验收（2026-11-05）

后端108项、底盘73项、隔离域假UART双段集成通过；浏览器故障恢复、快速切图、三种宽度五页15项复测通过；最终构建49.44秒通过。真实后端只读/health为healthy。未改业务源码、未重启真实服务或发送物理运动指令。详细命令、独立审查边界、部署限制和现场待验顺序见WEB_DEV_RELEASE_CHECKLIST.md。软件验收完成，实车验收未执行，阶段6整体尚未完成，不自动推送或合并main。


## 开发分支部署（2026-11-05，用户明确授权）

- 部署源码9a5bfb5；重启前status为IDLE，建图/定位/导航均未运行，bridge_motion_enabled=false。
- sudo免密不可用，按原start.sh环境单独SIGTERM旧用户后端1311，确认退出后启动新后端3939，更新.nav_pids/backend.pid。沿用ROS及既有.venv，未修改systemd配置。旧PID和日志备份至nx_agent_runs/web_deploy_20261105。
- 前端5173继续使用现有Vite当前分支源码，页面刷新加载；未合并main。阶段4/5后端改动现已加载。后端/health、5173/api/status正常；nav-system及三个C50C服务均active，底盘输出仍禁止。
- 经5173代理读取真实已有地图（仅GET，不写文件）：预览100000点请求耗时1.787秒，JSON7175340字节；同时8次status请求最大0.801秒。仅此数据集/本机HTTP样本，不代表所有地图或手机网络结果。
- 未重启雷达/底盘服务，未发送运动指令；系统整套服务重启未执行。用户授权推送web_dev，不合并main。
