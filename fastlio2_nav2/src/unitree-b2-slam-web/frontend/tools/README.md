# 独立离线预览

```bash
cd /home/a/fastlio2_nav2/src/unitree-b2-slam-web/frontend
npm run build
node tools/mock-preview.mjs
```

访问 http://192.168.31.50:5174 。这是dist快照，不是5173正式服务，也不连接8000/ROS。所有API（含POST）仅改变内存模拟数据，重启即丢失。页面黄色条明确标识模拟模式。

通过 `/__scenario?name=ready` 切换模拟状态，支持idle/started/locked/unknown/ready/moving/failed，再等待轮询刷新。场景状态对同一预览进程的所有浏览器共享，只用于开发验收；不要作为生产服务。

真实导航仍须核对定位、输出和安全条件；模拟导航成功不等于实车验证。
