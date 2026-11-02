# NX 三维测绘机器人代码
本仓库以 /home/a 为根，使用白名单。保留现有运行目录、服务和网络设置。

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
