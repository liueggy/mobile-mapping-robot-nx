# NX 项目协作约定

## 范围与职责
本项目级规则用于三维测绘机器人 NX 代码和当前 Windows 项目中涉及 NX 的工作，不替代全局约定。NX 仓库根恰好是 /home/a，其他家目录内容不属于项目。
主 Agent 负责需求、架构、接口、拆解、整合和最终验收。可独立全权完成任务，不强制委派；大量独立阅读、局部实现和审查优先考虑板载 OpenCode。简单任务直接完成，避免调度成本超过收益。
原生子 Agent 仍可用于有收益的独立任务，避免多个系统重复阅读或同时修改同一文件。
用户授权内必要可逆步骤直接执行。委派不扩大授权。只读、源码修改、部署、车辆控制分开处理。未获当前任务授权不提交、推送、改系统配置、重启服务、烧录或发送运动指令。

## NX 多终端与断线恢复
- 需要同时查看日志、编译、测试或跨 SSH 连接继续长任务时，优先在 NX 上用 tmux。按任务命名会话，分窗口处理各项工作，简单查询可直接用 SSH。
- 先用 `ssh nxt 'tmux ls'` 查看会话。将 `nx-demo` 换成本任务的唯一名称，使用 `ssh -t nxt 'tmux new-session -A -s nx-demo -c /home/a'` 创建或重连自己的会话。使用 worktree 时指定实际工作目录。
- 在 tmux 中按 `Ctrl+b` 后按 `c` 新建窗口，按 `w` 选择窗口，按 `d` 暂离。重连后先核对工作目录、任务状态和日志，避免重复启动进程。
- 暂离后任务可能继续占用 NX 资源。结束时停止本次临时订阅和监控，只关闭自己已完成的窗口或会话，保留用户会话。多窗口仍遵守原有并发和设备使用限制。

## OpenCode 实测与使用
2026-11-02 实测 v2.2.5，路径 /home/a/.npm-global/bin/opencode；非交互 SSH 使用绝对路径。提供商 ID 为 commandcode。
优先模型：
- 检索、阅读、小任务：commandcode/deepseek/deepseek-v4.1-flash
- 交叉审查：commandcode/z-ai/glm-5.3-flash
- 复杂任务候选：commandcode/deepseek/deepseek-v4-pro、commandcode/zai-org/GLM-5.3
模型清单不等于实测可用；必要时先 opencode models，再小任务验证。错误或限流切换另一优先模型，仍失败则主 Agent 接管。
调用方式：opencode run --model MODEL --agent AGENT --format json "任务"。
--model 支持 provider/model#variant；仅在确认模型支持时指定 variant，不能臆造思考深度参数。通过任务拆分、验收和复核控制复杂度，不要求模型输出思维链。
独立任务用新会话；关联任务记录 JSON 返回 session ID，再 --session ID 继续，不盲用 --continue 接入用户最近会话。
默认复用现有后台服务；不改全局提供商、凭据、MCP 或默认模型。--standalone 独立凭据与行为须先核实。不默认使用 --auto，不绕过明确拒绝的权限。
模型在提供商侧推理，不是 NX 本地运行大模型；调用会消耗对应提供商额度。

## 委派合同
每次指定目标、工作目录、角色、可读写文件、禁止事项、接口约束、验收条件；告知其他协作者正在工作，不能撤销他人修改。
- nx-reader：只读调查，结论附路径和行号。
- nx-worker：仅编辑分配范围，按接口实现并做针对性验证。
- nx-reviewer：独立只读检查实际 diff、回归风险和验证证据。
默认串行；独立任务可先并发最多 2 个，按 NX 资源和限流调整。重型 colcon 构建不并发。
实现任务优先隔离 Git worktree，放到 /home/a/nx_agent_worktrees/（默认忽略）。存在用户未提交改动时不能假定 HEAD 是正确基线，应明确复制或纳入所需改动。运行源码可能随服务自动重启而生效，不自动部署或重启。

## 上下文和汇报
先 git status，保留现有改动。先 CodeGraph 定位，再按需读源码；索引不替代实际文件和 ROS 数据流。
CodeGraph 路径 /home/a/.npm-global/bin/codegraph；主索引 /home/a/.codegraph；按需 sync。worktree 使用其自身状态，不能误用主索引结果。
任务及报告放 /home/a/nx_agent_runs/任务ID/（默认忽略）。不读写无关凭据，不回传 .ssh、.config/gh 或提供商认证数据；只提供完成任务必要内容。
汇报固定包含：结论、证据（路径:行号）、改动文件、验证命令及结果、未解决事项与风险。无改动或未验证必须明确。
主 Agent 检查实际差异及必要验证，不以 Agent 自述代替验收；复用已有报告，避免重复全量阅读。

## 仓库和设备
/home/a 仓库白名单管理 c50c_ws/src、c50c_ws/scripts、fastlio2_nav2/src、start.sh、stop.sh、nx_deploy_reference 与项目协作配置。不使用 git add -f 绕过规则。
地图、日志、依赖和编译产物不入库；地图另行备份。/etc 配置副本不会自动生效或同步。
已有 c50c-serial、c50c-relay、nav-system 服务，不重复占用串口或启动相同节点。
编译、静态检查、离线测试和实车验证分别报告，不能相互替代。

## 本次配置验证（2026-11-02）
已用 opencode debug agents 确认三个 nx-* Agent 的模型和权限加载正确。
实测通过 ssh -tt 分配 PTY 后，nx-reader（DeepSeek）与 nx-reviewer（GLM）均成功返回指定结果；nx-reader 成功调用 read 工具读取指定源码并汇报。nx-worker 的 Pro 模型目前只验证了配置加载，未验证写任务。
无 PTY 的两次后台调用在 90 秒内无输出，独立模式 50 秒也无输出。远程调用优先使用 ssh -tt，显式 cd 到任务目录，并设置外层 timeout；JSON 结果可能带 CRLF，应由主 Agent/脚本过滤 type=text 与终止事件，不重复把工具返回的整段源码塞回主上下文。
实际调用形式：ssh -tt nx 'cd /home/a && timeout 120 /home/a/.npm-global/bin/opencode run --agent nx-reader --format json "任务"'
超时不等于后台会话取消；记录 session ID，必要时核实会话状态，避免超时后立刻重试造成重复编辑。测试会话 ID 应以实际返回为准，不使用旧会话继续新任务。
本次 DeepSeek 读码报告正确指出缺少有限值校验，但错误声称 NaN 会原样通过；主 Agent 的离线函数测试已确认它变为 +0.7。此例说明模型报告需要核验，关键数值与安全行为不能凭文字推断验收。
权限约束不等于完整 OS 沙箱；worker 文件责任范围仍靠任务合同和实际 diff 检查。只读角色不运行 Shell，Git/CodeGraph 输出可由主 Agent采集必要片段提供。
本文件在 /home/a，可能被其下其他工程继承；只有 NX 项目任务应用其中模型、设备和仓库规则。worktree 使用前显式核对/携带本规则及 agent 配置；不要假定所有工具自动跨 worktree 加载。
## 测试和临时材料管理
- 底盘正式回归放 c50c_ws/tests/unit 与 tests/integration；scripts 只保留运行工具。导航/Web沿用各模块现有测试布局。
- 优先扩展已有测试文件，仅对实际风险增加回归，不为每次改动生成独立脚本。普通单元检查与需要ROS的假硬件集成检查分开执行。
- 一次性诊断、真实车辆验证工具放 nx_agent_runs/任务ID/tools；结果、日志和报告放 results，阅读上下文放 context，均不入Git。
- 真实车辆测试不混入自动单元检查；每次仍须明确授权和确认现场条件。
- 不随意移动含绝对路径/链接的构建目录，不清理有未提交改动的worktree。归档不删除历史材料；改路径时同步文档并保留迁移索引。