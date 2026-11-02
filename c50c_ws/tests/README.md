# 底盘回归测试
这里保留能够防止实际缺陷复发的测试。运行脚本放在 ../scripts，临时诊断和实车试验不放在这里。

## unit：不启动ROS、不连接硬件
- test_motion_limits.py：限速、非法数值、配置及车体尺寸。
- test_motion_gate.py：最终输出联锁，使用生产方法及假串口。
- test_relay_no_replay.py：转发回调、断流停车、旧输入屏障。

从仓库根执行：
~~~bash
python3 -m unittest discover -s c50c_ws/tests/unit -p 'test_*.py'
~~~
需要现有Python环境及PyYAML，不需要启动任何底盘服务。

## integration：ROS通信，仍使用假UART
test_motion_gate_ros.py使用私有话题和假串口，不打开物理串口，不启动正常导航。
~~~bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1 python3 c50c_ws/tests/integration/test_motion_gate_ros.py
~~~
该测试必须显式执行，不与普通unit发现混在一起。ROS域应避免与其他测试冲突。

## 管理原则
优先给已有测试文件增加有价值的回归场景；不为每次改动新增脚本。真实车轮运动、急停、导航和传感器验证使用 nx_agent_runs/任务ID/tools 中的临时工具，必须单独授权和确认现场条件。日志/构建产物不提交Git。假UART和离线测试通过不代表实车通过。
