# 独立离线预览

```bash
cd /home/a/fastlio2_nav2/src/unitree-b2-slam-web/frontend
npm run build
node tools/mock-preview.mjs
```

访问 http://192.168.31.50:5174 。这是dist快照，不是5173正式服务，也不连接8000/ROS。所有API（含POST）仅改变内存模拟数据，重启即丢失。页面黄色条明确标识模拟模式。

通过 `/__scenario?name=ready` 切换模拟状态，支持idle/started/locked/unknown/ready/moving/failed，再等待轮询刷新。场景状态对同一预览进程的所有浏览器共享，只用于开发验收；不要作为生产服务。

真实导航仍须核对定位、输出和安全条件；模拟导航成功不等于实车验证。

故障验证（只影响此离线进程）：

- `/__fault?path=/api/nav/single&delay_ms=5000&status=503&count=1`：接下来一次匹配路径请求延迟5秒并返回503；不执行模拟状态变更。
- `/__fault?path=/api/nav/single&delay_ms=5000&status=200&count=1`：延迟成功，用于验证重复点击。
- `/__requests`：最近1000次API请求的方法、路径和时间；`/__requests?clear=1` 清空。
- 故障按路径匹配，次数在接收请求时扣除；延迟0至30000毫秒，次数1至20，HTTP状态200至599。重启清空故障和记录。

终态场景另支持 succeeded（到达）、canceled（取消）、timeout（failed状态并显示超时）、rejected（发送目标返回HTTP200但feedback=0）。未知场景返回400。nav/stop沿用真实stop_all含义，模拟关闭节点进入idle，不等同仅取消目标。

`/__fault?path=/api/nav/single&feedback=0&count=1` 注入一次业务拒绝，HTTP200且不改变场景；`/__fault?clear=1` 清空未消费故障。started场景检查定位返回未锁定，不自动跳过重定位。

第四阶段：`/__reset` 重置两张地图的内存拓扑与位置；`/__position?x=3&y=0` 设置模拟记录位置。demo_lab含p0/p1及一条双向边，demo_hall含h0/h1无边。拓扑增删、清空、记录仅存内存，重开GET保留至重置或进程重启；请求记录包含map_name。
