# pgo

`pgo` 消费 FAST-LIO2 的机体系点云和里程计，提取关键帧，维护 GTSAM 位姿图，执行位置与
Scan Context 回环候选搜索，并用 ICP 验证回环约束。该包同时提供地图保存和 2D PGM 生成服务。

## 启动

```bash
ros2 launch pgo pgo_g1.launch.py
ros2 launch pgo pgo_go2.launch.py
ros2 launch pgo pgo_a2.launch.py
ros2 launch pgo pgo_diff_car.launch.py
```

前三个 launch 分别加载 `config/pgo_g1.yaml`、`config/pgo_go2.yaml` 和
`config/pgo_a2.yaml`。也可以通过 `pgo_config_file` 选择 `pgo/config` 下的其他配置文件。
A2 launch 当前默认 `use_sim_time=false`，直接连接真实 MID360 时不再依赖 `/clock`；只有仿真或
回放明确提供仿真时钟时才传 `use_sim_time:=true`。

## 回环检测模式

Diff_Car 的 `pgo_diff_car.launch.py` 默认加载 `config/pgo_diff_car.yaml`，使用模式 `1`。
室内重复布局容易让外观相似的远处点云通过匹配。该模式只在估计位置周围 2 m 内寻找历史关键帧，
再用 ICP 验证。长路线累计漂移超出搜索半径时可能漏检，扩大范围前应使用对应场地录包复测。
启动日志应显示 `loop_detection_mode=1`，接受的回环应标为 `position_only`。

A2、G1 和 Go2 的模式示例如下。

```yaml
loop_detection_mode: 3
```

| 值 | 行为 |
| --- | --- |
| `0` | 禁用回环候选搜索和 ICP 回环约束。关键帧、相邻里程计约束、普通位姿图更新和地图保存继续运行。 |
| `1` | 只使用原有全局位置估计，在 `loop_search_radius` 内搜索历史关键帧，再用 ICP 验证。适合漂移较小的小场景。 |
| `2` | 只使用 Scan Context 召回历史关键帧，使用 yaw hint 初始化 ICP；不生成位置半径候选。 |
| `3` | 位置与 Scan Context 两路独立执行 ICP，并交叉比较通过目标。同一或相近目标优先接受；两路都通过但目标冲突时拒绝本轮。 |

旧 YAML 仍兼容 `enable_loop_closure`：`false` 映射为模式 `0`，`true` 映射为模式 `1`，启动时会
打印弃用警告。若两个字段同时存在，以 `loop_detection_mode` 为准。非法模式会拒绝启动。

模式语义在 2026-08-26 有不兼容变化：旧模式 `2` 是位置与 Scan Context 并集，新模式 `2` 是
Scan Context-only。A2/G1/Go2 默认 YAML 已改为模式 `3`。

该参数只从 PGO YAML 读取，没有额外的 launch、Web 或动态参数入口；修改后需要重启 PGO。

## 修改逻辑

原方案只按当前优化位置做半径搜索。大场景存在累计漂移时，即使机器人已经回到真实旧地点，当前
估计位置也可能与旧关键帧相差十几米，候选在 ICP 之前就被 `loop_search_radius` 漏掉。

模式 `2/3` 增加的是候选召回路径，不替换现有 PGO、关键帧或 ICP：

```text
FAST-LIO2 /fastlio2/body_cloud + /fastlio2/lio_odom
  -> 原有 PGO 关键帧 KeyPoseWithCloud
  -> 直接用该关键帧 body_cloud 生成 Scan Context
  -> ring key 预筛历史关键帧；每25个关键帧做一次全历史兜底比较
  -> 按 sector cosine 旋转匹配并按历史段聚类，得到候选和 yaw hint
  -> 模式2仅验证 Scan Context 候选
  -> 模式3与位置候选分别执行原有 PCL ICP
  -> 模式3比较两路通过目标是否为同一或相近历史子图
  -> 只有 ICP 收敛且 fitness <= loop_score_tresh 才写入 GTSAM 回环因子
```

实现直接复用每个 PGO 关键帧已有的 `KeyPoseWithCloud::body_cloud`，它来自 FAST-LIO2 去畸变后的
`/fastlio2/body_cloud`。第一版不再累积相邻关键帧，也不新建独立 Scan Context 关键帧，避免额外的
缓存、同步和调参。描述子仍只由单个关键帧生成：起点关键帧只有一帧可用，如果查询描述子改成固定
5 帧累计，会让“起点单帧参考”和“终点5帧查询”不对称，反而可能损害最终返回起点时的召回。

模式 `3` 先沿位置候选执行 ICP，找到首个通过项后仍会继续验证 Scan Context 候选，位置结果不再
提前结束本轮。两路都通过时，目标 ID 差不超过 `loop_submap_half_range`，或两个目标优化位姿距离
不超过 `loop_search_radius`，视为同一局部子图；如果所有通过目标都不满足这两个条件，本轮记录
`source_disagreement` 并拒绝，不写回环因子，也不启动冷却时间。

只有一条路径通过 ICP 时仍允许回环。位置路径通过后直接比较当前描述子与该位置目标描述子，不经过
ring-key top-K 预筛，交叉阈值为 `min(2 * scan_context_distance_threshold, 1.0)`，默认 `0.30`。
Scan Context 路径通过后会反向检查其目标是否与任一原始位置候选相同或相近。交叉结果只作证据，
不会替代 ICP，也不会把 `loop_score_tresh` 放宽到两倍。

内部固定使用 `20 rings x 60 sectors`。描述子距离采用标准的逐 sector cosine 平均：旋转枚举时，
只统计参考和查询两侧都非空的 sector，并要求至少 3 个共同有效 sector。相比整张矩阵一次 cosine，
该方法对当前帧遮挡或只有部分视野更稳健，但稀疏场景的区分度可能下降，因此最终仍必须通过 ICP。

常规搜索先按 ring key 取最多 200 个历史关键帧，再做完整描述子比较；每逢关键帧 ID 为 25 的倍数，
会跳过 top-K 截断，对全部时间和 ID 间隔合格的历史描述子做一次穷举兜底。通过描述子阈值的结果按
关键帧 ID 聚类：与已选目标相差不超过 16 帧的候选视为同一历史子图，最终最多返回 5 个不同历史段。
这避免同一段连续关键帧占满 5 个名额，使其他可能的真实地点没有机会进入 ICP。这些内部策略不暴露
到 YAML，减少实机调参项。

ICP 仍先使用当前单个关键帧作为 source，与原逻辑一致。若该次 ICP 未通过，则自动以“当前关键帧
+ 前 4 个关键帧”的 5 帧 source 子图重试同一逻辑候选；只有聚合结果通过，或聚合结果虽拒绝但
收敛分数优于单帧结果时，才替换诊断结果和最终变换。这样处理返回旧地点时当前单帧被动态物体、
近距离遮挡或视角裁切影响的问题，同时避免每个候选无条件执行两次 ICP。

两类候选在 ICP 前还必须满足时间差大于 `loop_time_tresh`、关键帧 ID 差大于
`loop_submap_half_range`。后者用于排除 `996->995`、`3801->3797` 一类相邻关键帧伪回环。

## Scan Context 参数

模式 `2/3` 只使用两个描述子参数：

```yaml
scan_context_max_radius: 40.0
scan_context_distance_threshold: 0.15
```

- `scan_context_max_radius`：描述子采用的水平最大半径，单位米。MID360 室内先保持 `40.0`。
- `scan_context_distance_threshold`：描述子候选阈值，越小越严格。候选仍必须通过 ICP。

已有参数继续负责最终几何验证：

- `loop_time_tresh`：排除时间上过近的历史关键帧，两种候选共用。
- `loop_score_tresh`：ICP fitness 接受门限，是写入回环约束前的最终门。
- `loop_submap_half_range`、`submap_resolution`：控制历史 ICP 子图范围和分辨率。
- `min_loop_detect_duration`：控制已接受回环后的最小再次检测间隔。

`scan_context_distance_threshold` 和 `loop_score_tresh` 虽然都可能配置为 `0.15`，含义不同：前者是
描述子距离，后者是 ICP fitness。两者都是越小越严格，不能互相替代。

初次现场测试不要同时修改多个参数。若出现错误地点候选或误闭环，先把
`scan_context_distance_threshold` 从 `0.15` 逐步降低到 `0.12` 或 `0.10`；不要先放宽
`loop_score_tresh`。若始终没有 Scan Context 候选，再结合日志小幅提高描述子阈值。

## 日志判读

启动时应看到：

```text
[Config] loop_detection_mode=3 (0=off, 1=position, 2=scan_context, 3=hybrid).
[Config] Scan Context uses existing keyframe body_cloud: ...
         primary_threshold=0.150, hybrid_cross_threshold=0.300,
         icp_threshold=0.150.
```

回环搜索未接受时会按关键帧周期或实际 ICP 活动打印：

```text
[Loop] REJECT reason=... current=... position_candidates=... scan_candidates=...
       scan_eligible=... scan_compared=... scan_threshold_matches=...
       scan_clustered=... exhaustive=... icp_attempts=... icp_alignments=...
       best_scan_id=... best_scan_distance=... attempts=[...].
```

- `scan_eligible`：通过时间差和关键帧 ID 间隔检查、可参与 Scan Context 的历史描述子总数。
- `scan_compared`：本轮真正执行完整描述子比较的数量；常规最多 200，`exhaustive=true` 时应等于
  `scan_eligible`。
- `scan_threshold_matches`：完整描述子距离通过 `scan_context_distance_threshold` 的原始数量。
- `scan_clustered` / `scan_candidates`：按 16 帧历史段去重后，实际进入候选合并的数量，最多 5。
- `icp_attempts`：尝试的逻辑候选数；`icp_alignments`：真实 PCL ICP 执行次数。若单帧失败后触发
  5 帧 source 重试，后者会大于前者。
- `scan_candidates>0` 且 `icp_attempts>0`：已经跨位置漂移召回候选，正在由 ICP 做最终验证。
- `attempts` 中 `p` 表示位置候选，`s` 表示 Scan Context 候选；包含 rank、target ID、ID/时间/位姿
  间隔、Scan Context 距离、yaw、单帧 ICP 结果、是否重试/采用聚合 source、最终 ICP 和
  pass/reject。
- `best_icp_score=-1`：候选 ICP 没有得到有限且收敛的 fitness。
- `best_icp_score` 有值但未接受：ICP 收敛，但得分高于 `loop_score_tresh`。

`reason` 用于定位拒绝阶段：

- `no_eligible_history`：没有满足时间差和 ID 间隔的历史关键帧。
- `descriptor_threshold`：已比较全部合格历史，但没有描述子通过阈值。
- `prefilter_or_descriptor_threshold`：常规 top-200 内没有通过项，真实目标可能在预筛之外，也可能确实
  未通过描述子阈值；等待最近一次 `exhaustive=true` 日志可进一步区分。
- `no_candidates` / `candidate_not_attempted`：候选为空或仲裁流程没有实际执行候选。
- `icp_not_converged` / `icp_score`：ICP 未收敛，或收敛但 fitness 超阈值。
- `arbitration_no_accept`：存在通过 ICP 的尝试，但最终仲裁未接受；双源冲突会单独记录
  `source_disagreement`。

普通拒绝在每 25 个关键帧输出一次，或本轮实际执行过 ICP 时立即输出；冷却跳过也每 25 个关键帧
输出一次。重要拒绝证据不再依赖 ROS clock throttle，因此真实 MID360 没有 `/clock` 时也不会长期
看不到搜索诊断。

接受回环时会打印：

```text
[Loop] ACCEPT decision=hybrid_agree current=... target=... icp_score=...
```

- `position_only`：只有位置 ICP 通过，Scan Context 没有提供交叉支持。
- `position_cross_supported`：只有位置 ICP 通过，指定目标描述子通过默认 `0.30` 交叉阈值。
- `scan_context_only`：只有 Scan Context ICP 通过；大累计漂移时这是预期结果。
- `hybrid_agree`：两条路径均通过 ICP，且命中同一或相近历史子图。
- `source_disagreement`：两条路径均通过 ICP，但所有通过目标均冲突，本轮拒绝且不进入冷却。

## MID360 无 rosbag 实机验证

本验证不要求 rosbag，也不需要录制 Livox `CustomMsg`。只启动驱动、FAST-LIO2、PGO 和 RViz，使用
遥控或人工搬运完成路线；不要启动拓扑导航、safety supervisor 或速度 bridge。

1. 构建并加载当前代码：

```bash
cd /home/lsu/lsu_ws/fastlio_nav2_unitree_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select pgo --symlink-install
source install/setup.bash
```

2. 确认目标机器对应的 `pgo_a2/g1/go2.yaml` 使用模式 `3`，先保持默认描述子参数：

```yaml
loop_detection_mode: 3
scan_context_max_radius: 40.0
scan_context_distance_threshold: 0.15
```

3. 按机器人型号启动。launch 默认同时启动对应 FAST-LIO2；如果驱动需要独立启动，先按机器现有
流程启动 MID360 驱动：

```bash
ros2 launch pgo pgo_g1.launch.py
# 或
ros2 launch pgo pgo_go2.launch.py
# 或 A2 实机
ros2 launch pgo pgo_a2.launch.py
```

4. 另开终端确认 PGO 的两个输入持续更新：

```bash
source /opt/ros/humble/setup.bash
source /home/lsu/lsu_ws/fastlio_nav2_unitree_ws/install/setup.bash
ros2 topic hz /fastlio2/body_cloud
ros2 topic hz /fastlio2/lio_odom
```

5. 用遥控低速走一条足够长的闭合路线。建议先离开起点 50～100 m，经过若干转弯后从不同朝向
回到起点附近并停留 10～20 秒，使累计漂移有机会超过 `loop_search_radius=2.0m`。不要只在起点附近
小范围绕圈，否则无法证明 Scan Context 解决了位置候选漏检。

6. 观察终端日志。大漂移时的目标证据是返回旧地点出现 `position_candidates=0`、
`scan_candidates>0`，随后出现 `[Loop] ACCEPT decision=scan_context_only ...`；小漂移时可能出现
`decision=hybrid_agree`。RViz 中检查 `/pgo/loop_markers` 的绿色回环连线、
`/fastlio2/lio_path` 以及地图是否向正确方向收敛，不能只看一条 ACCEPT 日志。

7. 做两次对照实验：模式 `1` 只测位置路径，模式 `2` 只测 Scan Context 路径。若模式 `1` 因累计
漂移没有位置候选，而模式 `2` 能召回并通过 ICP，再回到默认模式 `3` 检查交叉仲裁日志。

现场应记录启动配置、ACCEPT 前后的完整 `[Loop]` 日志、RViz 截图、是否连接到正确旧地点，以及地图
是否出现错误拉扯或跳变。真实 MID360 通过前，不把合成测试结果当作实机验收。

## 上游参考

- Scan Context 官方实现与论文代码：<https://github.com/gisbi-kim/scancontext_tro>
- Scan Context 与 LIO-SAM 的双候选示例：<https://github.com/gisbi-kim/SC-LIO-SAM>
- Scan Context 与 FAST-LIO2 的开源集成参考：<https://github.com/gisbi-kim/FAST_LIO_SLAM>

当前 `pgo` 实现按 Scan Context 的公开算法结构独立编写，并复用本项目现有 PCL/Eigen 依赖，没有
直接复制上述仓库源码或引入其额外依赖。采用上游代码到其他项目时仍需自行核对对应仓库许可证。

## 服务

```text
/pgo/save_maps
/pgo/generate_pgm
```

`/pgo/save_maps` 保存当前关键帧和全局地图；`/pgo/generate_pgm` 可从已有 PCD 单独生成 2D 地图。

## 自动化测试

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select pgo --cmake-args -DBUILD_TESTING=ON
build/pgo/test_loop_closure_policy
build/pgo/test_scan_context
build/pgo/test_scan_context_loop_integration
```

当前聚焦测试共 26 项：策略测试 11 项、Scan Context 测试 6 项、集成测试 9 项。除模式
`0/1/2/3`、大位置漂移召回、双路一致/冲突仲裁外，还覆盖旋转 yaw hint、部分 sector 遮挡、连续候选
聚类、真实目标落在 ring-key top-200 之外时由穷举找回、每 25 关键帧穷举、冷却诊断字段、逻辑候选
与真实 ICP 次数区分，以及单帧 ICP 失败后由 5 关键帧 source 重试成功。
这些测试只验证算法链路，不替代 MID360 现场点云、动态物体、重复结构和真实漂移条件下的验收。
