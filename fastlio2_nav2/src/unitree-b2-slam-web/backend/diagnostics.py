"""Chinese operator messages with stable codes and retained technical evidence."""
import logging
from logging.handlers import RotatingFileHandler
import json
from pathlib import Path
import re

FAULTS = {
    "SAFETY_LOCALIZATION_JUMP": ("全局定位发生危险修正", "核对map→odom修正及观测阈值；重新定位前确认地图和初始位姿。"),
    "SAFETY_ODOM_FAULT": ("局部里程计异常", "核对LIO点云/IMU、时间戳及odom→body连续性。"),
    "STOPPED_TF_OBSERVATION_TIMEOUT": ("停车观察超时", "检查是否仍在等待障碍清除、路径几何或定位恢复；这不等同于实际位姿跳变。"),
    "STOPPED_TF_SAMPLE_STALE": ("停车期间TF样本过期", "核对TF时间戳、输入频率和处理延迟。"),
    "STOPPED_TF_NON_MONOTONIC_STAMP": ("TF时间戳回退或不递增", "检查传感器与主机时间、重复发布者及节点重启。"),
    "SAFETY_STOPPED_TF_FAULT": ("停车观察未通过", "查看细分原因和观测值，区分超时、数据过期与真实运动越限。"),
    "SAFETY_LOCALIZATION_DISCONTINUITY": ("位姿连续性或停车观察保护触发", "该总码不一定表示真实跳变；请查看具体reason和阈值。"),
    "SAFETY_TF_STALE": ("无法取得新鲜且一致的位姿", "检查map→odom→body、时间戳及重复TF发布者。"),
    "SAFETY_LOCALIZATION_QUALITY_LOST": ("定位质量丢失", "核对定位质量细分原因；消除原因后重新定位，勿直接关闭保护。"),
    "SAFETY_LOCALIZATION_QUALITY_SUSPECT": ("定位质量暂不稳定", "保持停车，观察新鲜定位质量及恢复条件。"),
    "SAFETY_OBSTACLE_BLOCKED": ("检测到障碍，停车等待", "确认障碍区域、车体外参和现场障碍，不要为绕过停车盲目放宽阈值。"),
    "SAFETY_OBSTACLE_SENSOR_INVALID": ("障碍检测数据不可用", "检查点云话题、frame、布局和新鲜度。"),
    "SAFETY_COMMAND_TIMEOUT": ("导航速度指令超时", "核对导航节点是否运行及速度发布频率。"),
    "SAFETY_ROUTE_CONTEXT_STALE": ("路径上下文缺失或过期", "核对导航路段、route_id与segment_index。"),
    "SAFETY_REQUIRED_INPUT_UNAVAILABLE": ("导航必需输入不可用", "查看TF、质量和传感器输入的具体缺失原因。"),
}
RULES = [
    ("Stop mapping before", "FLOW_MAPPING_ACTIVE", "请先停止并确认保存建图，再切换当前功能。", "不要用停止导航代替保存建图。"),
    ("Stop relocalization before", "FLOW_LOCALIZER_ACTIVE", "请先关闭已有重定位流程。", "避免两个localizer同时发布TF。"),
    ("Stop navigation before", "FLOW_NAVIGATION_ACTIVE", "请先停止当前导航流程。", "确认当前任务已结束后再操作。"),
    ("Start navigation launch before", "NAV_NOT_STARTED", "请先启动拓扑导航节点。", "启动节点后还需完成重定位检查，再发送目标。"),
    ("Run relocalization init", "RELOCALIZATION_REQUIRED", "请先发送初始位姿并检查重定位锁定。", "确认选中地图与实际启动地图一致。"),
    ("Relocalization is still aligning", "RELOCALIZATION_ALIGNING", "重定位仍在配准中，请稍后检查。", "若持续未完成，查看输入准备度和ICP匹配原因。"),
    ("Relocalization locked", "RELOCALIZATION_LOCKED", "重定位已锁定。", "继续核对实时质量和地图对齐。"),
    ("Relocalization request rejected", "RELOCALIZATION_REJECTED", "重定位请求被拒绝。", "查看原始原因中的输入组数、数据时效或地图路径。"),
    ("Relocalization request sent", "RELOCALIZATION_REQUESTED", "初始位姿请求已发送，尚不代表定位成功。", "等待配准后点击检查锁定。"),
    ("Relocalization map not found", "MAP_NOT_FOUND", "找不到重定位地图。", "核对所选地图目录与PCD路径。"),
    ("Navigation map PCD not found", "MAP_NOT_FOUND", "找不到导航PCD地图。", "确认地图已保存成功，检查详情中的路径。"),
    ("A navigation goal is already running", "NAV_GOAL_BUSY", "已有导航目标正在执行。", "等待完成、暂停或停止原任务后再发送。"),
    ("External localizer mode requires", "LOCALIZER_COUNT_INVALID", "连接终端定位需要且只能有一个localizer。", "检查重复节点，并确认终端定位确实已启动。"),
    ("External localizer mode cannot attach", "LOCALIZER_OWNER_CONFLICT", "Web定位与终端定位管理模式冲突。", "先停止Web拥有的定位进程，或使用Web管理模式。"),
    ("Topology action server", "NAV_ACTION_UNAVAILABLE", "拓扑导航接口尚不可用。", "检查实际配置、导航启动日志及节点是否退出。"),
    ("Waypoint localization verification failed", "WAYPOINT_SAFETY_REJECTED", "当前安全证据不允许记录航点。", "核对实时质量和连续性，历史故障不能当作当前状态。"),
    ("Failed to confirm motion output", "MOTION_GATE_UNCONFIRMED", "底盘输出联锁状态未确认。", "保持物理禁止，检查桥接服务和状态回读；不要认定已停车或已恢复。"),
    ("Motion output enabled", "MOTION_ENABLED", "底盘输出禁止已解除，新导航指令可能立即使车运动。", "这不是恢复已暂停的导航任务。"),
    ("Motion output inhibited", "MOTION_INHIBITED", "底盘输出已禁止，旧速度已清除。", "UART3联锁不代替物理急停或蓝牙停车。"),
    ("Mapping target changed", "MAPPING_TARGET_CHANGED", "建图会话已变化，未执行保存或停止。", "刷新状态并核对当前会话和地图名。"),
    ("Mapping save failed", "MAPPING_SAVE_FAILED", "保存未通过检查，未发送停止指令。", "核对剩余空间和建图数据，确认仍在建图后可重试。"),
    ("Mapping stop failed", "MAPPING_STOP_FAILED", "地图已保存，尚未确认建图进程退出。", "查看当前任务状态及日志。"),
    ("Invalid mapping save target", "MAPPING_INVALID_TARGET", "无法使用该建图目录。", "请使用新的地图名，并检查目录权限。"),
    ("Mapping launch started", "MAPPING_STARTED", "建图流程已启动。", "确认点云/里程计有效，并在结束时检查保存结果。"),
    ("Mapping launch stopped", "MAPPING_STOPPED", "建图流程已停止，请核对保存结果。", "保存失败时应查看原始信息和地图文件。"),
    ("Topological navigation launch started", "NAV_NODES_STARTED", "导航节点已启动，需先完成重定位再发送目标。", "启动成功不代表定位和运动条件已满足。"),
    ("NavigateToNode sent", "NAV_GOAL_SENT", "导航目标已发送，等待执行结果。", "请求发送不代表目标已接受或已到达。"),
    ("Navigation paused", "NAV_PAUSED", "当前导航已请求暂停。", "恢复会重新发送保存的目标。"),
    ("Stop command received", "OPERATION_STOPPED", "已请求停止任务并清零速度。", "查看各进程停止结果；这不等同于物理急停验证。"),
]


def explain_notice(success, raw):
    raw = str(raw)
    # The structured result is authoritative: broad failure prefixes such as
    # "Waypoint " must not turn a successful operation into a rejection.
    if success and "SAFETY_" not in raw:
        success_rules = [
            ("Waypoint ", "WAYPOINT_RECORDED", "航点已记录。", "节点位置及自动连边信息见原始详情。"),
            ("Topology navigation goal accepted", "NAV_GOAL_ACCEPTED", "导航目标已接受。", "等待实际执行结果，尚不代表已到达。"),
            ("Topology navigation feedback updated", "NAV_PROGRESS", "导航执行状态已更新。", "以当前任务状态、距离和安全状态判断运行情况。"),
            ("Topology navigation finished", "NAV_SUCCEEDED", "导航任务已完成。", "核对实际停车位置与朝向。"),
            ("Topology waypoint finished", "NAV_WAYPOINT_REACHED", "当前路点已完成，继续后续目标。", "多点任务尚未全部结束。"),
        ]
        for prefix, code, message, hint in success_rules:
            if raw.startswith(prefix):
                return {"code": code, "message": message, "hint": hint}
    for prefix, code, message, hint in RULES:
        if raw.startswith(prefix):
            return {"code": code, "message": message, "hint": hint}
    extra_rules = [
        ("Existing ", "ROS_NODE_CONFLICT", "检测到已有ROS节点，当前操作被拒绝。", "查看原始信息中的节点名，避免重复启动。"),
        ("Navigation already owns localizer", "LOCALIZER_OWNED_BY_NAV", "导航流程已经管理定位节点。", "请在导航页完成重定位，不要另启一个localizer。"),
        ("Failed to start ", "PROCESS_START_FAILED", "功能进程启动失败。", "按实际配置和log_path检查文件、依赖及启动日志。"),
        ("Failed to lookup TF", "TF_LOOKUP_FAILED", "无法读取机器人位姿。", "检查map→odom→body及时间戳，勿以页面旧位置代替实时位姿。"),
        ("Cannot confirm map->body", "TF_LOOKUP_FAILED", "发送目标前无法确认地图位姿。", "请核对定位锁定与实时TF。"),
        ("Finish relocalization lock", "RELOCALIZATION_REQUIRED", "请先完成重定位并确认地图位姿。", "不要直接以候选点替代已定位的实车位置。"),
        ("Failed to sync topology", "TOPOLOGY_SYNC_FAILED", "运行中的导航节点未能加载当前拓扑。", "检查地图绑定、JSON文件和拓扑服务。"),
        ("Waypoint ", "WAYPOINT_REJECTED", "航点操作未完成。", "核对航点名称、距离及原始原因。"),
    ]
    for prefix, code, message, hint in extra_rules:
        if raw.startswith(prefix) and not success:
            return {"code": code, "message": message, "hint": hint}
    for code in FAULTS:
        if code in raw:
            diagnostic = explain_safety(code, raw)
            return {"code": diagnostic["code"], "message": diagnostic["title"],
                    "hint": diagnostic["hint"]}
    if re.search("[\\u4e00-\\u9fff]", raw):
        return {"code": "OPERATION_OK" if success else "OPERATION_FAILED",
                "message": raw, "hint": "" if success else "根据原始原因、实际配置及诊断编号排查。"}
    if success:
        return {"code": "OPERATION_OK", "message": "操作已完成。", "hint": "名称、文件路径及执行细节见原始信息。"}
    return {"code": "OPERATION_FAILED", "message": "操作未完成。", "hint": "查看原始原因与日志；不要仅通过放宽安全阈值重试。"}


def explain_safety(code, reason):
    for candidate in FAULTS:
        if candidate in reason:
            title,hint=FAULTS[candidate]
            return {"code":candidate,"title":title,"hint":hint,"raw_reason":reason}
    title,hint=FAULTS.get(code,("安全保护已触发","保留故障码和原始原因，按实际配置检查。"))
    return {"code":code,"title":title,"hint":hint,"raw_reason":reason}


def diagnostic_logger(directory):
    directory=Path(directory)
    directory.mkdir(parents=True,exist_ok=True)
    logger=logging.getLogger("nx.operations."+str(directory.resolve()))
    if not logger.handlers:
        handler=RotatingFileHandler(directory/"diagnostics.jsonl",maxBytes=5*1024*1024,
                                   backupCount=3,encoding="utf-8")
        handler.setFormatter(logging.Formatter("%(message)s"))
        logger.addHandler(handler)
        logger.setLevel(logging.INFO)
        logger.propagate=False
    return logger


def original_notice(feedback):
    return (feedback.details or {}).get("original_notice", feedback.notice)
