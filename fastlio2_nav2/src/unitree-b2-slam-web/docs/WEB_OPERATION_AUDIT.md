# 页面操作与后端链路检查（2026-11-06）

## 正常操作顺序

| 页面 | 顺序与真实后端效果 | 成功判定 |
|---|---|---|
| 建图/地图 | 新建填写名称及diff_car→POST /mapping/start→start_mapping启动LIO/PGO；移动采集→POST /mapping/stop→stop_mapping保存并停止；刷新GET /maps | Feedback.feedback=1且目录/运行状态回读；不是HTTP200即成功 |
| 导航与重定位 | 选择匹配地图→POST /nav/start→start_navigation启动所属launch；选择初始位姿→POST /reloc/init→真实localizer服务；GET /reloc/check锁定；确认现场→POST /bridge/run；选择目标→fresh GET /status→POST /nav/single→同步拓扑服务→action | 启动仅代表launch运行；定位、底盘ready/输出、地图匹配、拓扑加载均需满足；目标接收不代表到达 |
| 导航停车 | POST /bridge/stop锁输出；POST /stop释放所属导航控制、取消goal并停止所属launch | 停止速度不取消任务；停止整套功能需等待进程退出及节点消失；残留不得报完成 |
| 拓扑编辑 | 选当前运行地图→遥控到点→POST /position/record-waypoint查询map→body并保存；选两点→POST /topo/edge；GET /topo/map回读 | 已有地图/定位核对、写防重入、重复边/间距检查、feedback拒绝处理；删除确认范围 |
| 复合拓扑 | 选两张不同地图及共同物理点→POST /composite-topologies生成；选保存项→GET详情和两PCD预览；选所属目标→fresh状态→POST /composite-topologies/{name}/navigate | loadedName必须匹配当前选择；旧预览不能回填；feedback失败不能更新为成功；停止输出不被加载等待禁用 |
| 诊断 | 自动/手动GET /status、/feedback、/position/current、/ros/odom、/ros/trajectory、/ros/viz-cloud；检查定位GET /reloc/check | 只读观察，check会更新后端定位判定；不启动导航；状态失败显示未知，历史check成功不能覆盖当前未锁定 |

接口以上均省略/api前缀；实际方法以main.py和ros_adapter.py为准。前端本地pending只阻止重复请求，不能撤销已经发出的POST。

## 本批修复

- f84ef35：三个process manager停止超时保留句柄和日志，支持重试并拒绝重复启动。
- 7be11bd：服务响应独立回调组，避免action回调等待导航锁时阻挡服务响应；stop_all持久记录待清理节点，连续停止仍残留会失败，消失才成功。不杀未知外部进程。
- 6a9ce48：建图选择/删除/启动检查业务反馈；预览代次隔离；同步写去重；停止独立pending。
- e4a0314：复合拓扑改共享状态轮询、预览归属和旧响应隔离、业务反馈校验、fresh状态检查及独立停止。
- 诊断：完成后调度轮询、刷新singleflight、隐藏响应代次隔离、状态未知与当前锁定优先、防重复检查。

## 验证与边界

- 后端全部113项通过，包括停止超时、连续残留停止、服务回调组契约。回调组测试不等于真实ROS并发死锁复现。
- 前端修改文件ESLint、TypeScript通过，生产构建64秒通过（大bundle警告保留）。
- Chrome5174离线模拟：拒绝建图保持抽屉；复合共同点延迟加载时停止输出可用；诊断页打开正常。未覆盖全部复合CRUD/跨地图实车action。
- 未重启真实后端、未发送真实运动/建图/地图写入。本批后端改动尚未加载；前端5173 Vite可能通过HMR即时加载源码，不能把分支当运行环境隔离。
- 尚待：真实停止子进程及DDS消失复测、拓扑同步服务并发验证、复合全流程故障注入、真实地图持久化、导航端到端验收。
- main仍存在部分async路由同步等待ROS/进程，可能阻塞HTTP事件循环；不能仅改成线程而忽略共享状态并发，作为下一批后端请求调度事项。本批未宣称解决此问题。
- 浏览器核显满载/实时点云主线程处理仍属独立性能问题，本批不宣称修复浏览器卡死。

## 原始审计矩阵（修复前问题清单）

# 非导航页面按钮与后端审计
只读源码审查，未发送POST，未改源码。

| 页面操作顺序 | API | main→ros_adapter | 回读/问题 |
|---|---|---|---|
| 建图新建→填写名称/profile→启动 | POST mapping/start | main169→start_mapping1172 | loadMappingStatus+loadMaps；feedback=0仍关闭抽屉且reset实时图 |
| 建图停止保存 | POST mapping/stop | main181→stop_mapping1252 | 状态+目录回读；与其他写操作共用loading，等待启动期间停止被禁用 |
| 地图预览 | GET maps/name/preview | main108→PreviewLoader | Mapping157无代次/取消，A慢B快会旧响应覆盖B |
| 选择用于导航 | POST maps/select | main121→select_map992 | Mapping172未检查feedback即更新selectedMapName，无状态回读 |
| 删除地图 | DELETE maps/name | main128→delete_map1018 | Mapping186未检查feedback即清预览/缓存；卡片按钮未disabled loading |
| 拓扑选图→记录位置→选点→添加边 | GET topo/map；POST position/record-waypoint、topo/edge | record_waypoint1702/add_edge1518 | 既有pendingRef、代次、feedback验证已存在；本轮未发现同类明显缺陷 |
| 复合选两地图共同点→生成 | POST composite-topologies | main152→create_composite_topology2346 | Composite200未检查Feedback，失败notice当普通提示，仍选名称 |
| 复合选择保存项 | GET composite/name及两preview | main142→get_composite_topology | Composite162无代次隔离，慢A回填覆盖B，选中名B但实际目标属A |
| 复合发目标 | POST composite/name/navigate | main162→start_composite_navigation | Composite239不核对已加载composite与selected名字；只有loading/target/stale门控，没有fresh状态检查 |
| 复合删除 | DELETE composite/name | main157→delete_composite_topology2363 | Composite224拒绝仍清选择，feedback未检查 |
| 复合恢复/停止输出 | POST bridge/run或stop | 后端联锁 | Composite252与所有操作共用loading，双按钮均被loading禁用，长预览期间无法停止输出 |

高优先：Composite132-145独立setInterval轮询会重叠，无Abort，失败保留旧status且不标stale。151-160两地图拓扑异步无代次，旧共同点可回填。162-186复合预览同样竞态。Mapping157-170预览竞态。上述不是后端消失，而是前端选择上下文与响应不一致。
复合页所有写操作仅setLoading，没有同步ref锁；同一tick重复触发可重复POST。Mapping同类。
后端main这些async路由直接同步调用ROS adapter，可能阻塞事件循环；需要主Agent结合executor/生命周期统一修复，不能仅增加超时。
