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
