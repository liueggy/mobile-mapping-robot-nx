import DiagnosticDetails from '../DiagnosticDetails';
import { navigationBlockReason } from '../../utils/navigationWorkflow';
import { navigationSummary } from '../../utils/runtimeStatus';
import { DEFAULT_ROBOT_PROFILE, ROBOT_PROFILES, profileLabel, stateLabel, evidenceLabel } from '../../utils/diagnostics';
import { useCallback, useEffect, useRef, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  CardActionArea,
  CardContent,
  Chip,
  CircularProgress,
  FormControl,
  IconButton,
  InputLabel,
  MenuItem,
  Select,
  Stack,
  TextField,
  ToggleButton,
  ToggleButtonGroup,
  Tooltip,
  Typography,
} from '@mui/material';
import CheckCircleIcon from '@mui/icons-material/CheckCircle';
import MyLocationIcon from '@mui/icons-material/MyLocation';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import PlayCircleIcon from '@mui/icons-material/PlayCircle';
import RefreshIcon from '@mui/icons-material/Refresh';
import StopIcon from '@mui/icons-material/Stop';
import StopCircleIcon from '@mui/icons-material/StopCircle';
import { bridgeAPI, mapsAPI, navigationAPI, relocalizationAPI, statusAPI, topologyAPI } from '../../services/api';
import { getCachedPreview, setCachedPreview } from '../../services/mapPreviewCache';
import type { Edge, Feedback, MapInfo, Node, Odometry, SystemStatus, VizCloud } from '../../types';
import { SystemState } from '../../types';
import { useLiveRosView } from '../../hooks/useLiveRosView';
import PointCloud3DView, {
  type PointCloud3DViewHandle,
  type RelocalizationPose,
} from '../VisualizationTab/PointCloud3DView';

function bodyYaw(odometry: Odometry | null): number {
  if (!odometry) return 0;
  const q = odometry.pose.pose.orientation;
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

interface NavigationFeedbackDetails {
  pid?: number;
  log_path?: string;
  localizer_pid?: number | null;
  localizer_log_path?: string | null;
  map_name?: string;
  map_path?: string;
  topology_path?: string | null;
  valid?: boolean;
}

function formatBytes(value: number) {
  if (value < 1024) { return `${value} B`; }
  const mb = value / 1024 / 1024;
  return `${mb.toFixed(mb >= 10 ? 0 : 1)} MB`;
}

function safetySeverity(state?: string): 'success' | 'info' | 'warning' | 'error' {
  if (state === 'FAULT_LOCKED') { return 'error'; }
  if (state === 'PROTECTIVE_STOP' || state === 'RECOVERING') { return 'warning'; }
  if (state === 'NORMAL') { return 'success'; }
  return 'info';
}



interface NavigationTabProps {
  active?: boolean;
}

export default function NavigationTab({ active = true }: NavigationTabProps) {
  const viewerRef = useRef<PointCloud3DViewHandle | null>(null);
  const lastLoadedMapRef = useRef('');
  const [maps, setMaps] = useState<MapInfo[]>([]);
  const [selectedMapName, setSelectedMapName] = useState('');
  const [previewRefresh, setPreviewRefresh] = useState(0);
  const [previewMapName, setPreviewMapName] = useState('');
  const [previewCloud, setPreviewCloud] = useState<VizCloud | null>(null);
  const [robotProfile, setRobotProfile] = useState(DEFAULT_ROBOT_PROFILE);
  const [selectedPose, setSelectedPose] = useState<RelocalizationPose | null>(null);
  const [relocalizationMode, setRelocalizationMode] = useState(false);
  const [localizerMode, setLocalizerMode] = useState<'managed' | 'external'>('managed');
  const [navigationStarted, setNavigationStarted] = useState(false);
  const [relocalizationLocked, setRelocalizationLocked] = useState(false);
  const [topologyNodes, setTopologyNodes] = useState<Node[]>([]);
  const [topologyEdges, setTopologyEdges] = useState<Edge[]>([]);
  const [selectedTargetNode, setSelectedTargetNode] = useState('');
  const [backendStatus, setBackendStatus] = useState<SystemStatus | null>(null);
  const operationEpoch = useRef(0);
  const pendingRef = useRef(new Set<string>());
  const [pending, setPending] = useState<string[]>([]);
  const loading = pending.some((key) => key !== 'stop' && key !== 'stopMotion');
  const beginOperation = useCallback((key: string) => {
    const urgent = key === 'stop' || key === 'stopMotion';
    if (pendingRef.current.has(key) || (!urgent && pendingRef.current.size > 0)) { return false; }
    if (urgent) { operationEpoch.current += 1; }
    pendingRef.current.add(key);
    setPending([...pendingRef.current]);
    return true;
  }, []);
  const endOperation = useCallback((key: string) => {
    pendingRef.current.delete(key);
    setPending([...pendingRef.current]);
  }, []);
  const [previewLoading, setPreviewLoading] = useState(false);
  const [feedback, setFeedback] = useState<Feedback | null>(null);
  const [error, setError] = useState<string | null>(null);
  const feedbackDetails = feedback?.details as NavigationFeedbackDetails | undefined;
  const selectedMap = maps.find((entry) => entry.name === selectedMapName) ?? null;
  const selectedMapModifiedAt = selectedMap?.modified_at;
  const mapContextReady = previewMapName === selectedMapName && !previewLoading;
  const canSelectTargetNode = navigationStarted && relocalizationLocked && mapContextReady;
  const navigationStatus = backendStatus?.navigation_status ?? null;
  const currentNavigationSummary = navigationSummary(backendStatus);
  const navigationSafety = backendStatus?.navigation_safety ?? null;
  const latestSafetyEvent = backendStatus?.latest_safety_event ?? null;
  const bridgeMotionEnabled = backendStatus?.bridge_motion_enabled ?? null;
  const navigationVisualSession = backendStatus?.navigation_visual_session;
  const navigationVisualSessionId = navigationVisualSession?.active
    ? navigationVisualSession.active_id ?? null
    : null;
  const liveView = useLiveRosView(active && navigationVisualSessionId !== null, 700, navigationVisualSessionId);
  const bodyPoseReady = liveView.odometry?.display_frame === 'map'
    && liveView.odometry.map_coordinate_ready === true;

  const applyBackendStatus = useCallback((status: SystemStatus) => {
    setBackendStatus(status);
    if (status.localizer_mode === 'managed' || status.localizer_mode === 'external') {
      setLocalizerMode(status.localizer_mode);
    }
    const backendNavigationStarted = status.navigation_running !== undefined
      ? status.navigation_running
      : Boolean(status.state === SystemState.NAVIGATION_NODE_OPEN || status.state === SystemState.NAVIGATION);
    if (status.active_robot_profile) { setRobotProfile(status.active_robot_profile); }
    setNavigationStarted(backendNavigationStarted);
    const locked = Boolean(status.localization_locked);
    setRelocalizationLocked(locked);
    if (!backendNavigationStarted || !locked) {
      setSelectedTargetNode('');
    }
  }, []);

  const refreshBackendStatus = useCallback(async () => {
    const response = await statusAPI.getStatus();
    applyBackendStatus(response.data);
    return response.data;
  }, [applyBackendStatus]);

  const updateRelocalizationPose = (field: keyof RelocalizationPose, rawValue: string) => {
    if (field === 'z' && rawValue.trim() === '') {
      setSelectedPose((current) => current ? { ...current, z: undefined } : current);
      return;
    }
    const value = Number(rawValue);
    if (!Number.isFinite(value)) {
      return;
    }
    setSelectedPose((current) => ({
      x: current?.x ?? 0,
      y: current?.y ?? 0,
      z: current?.z,
      yaw: current?.yaw ?? 0,
      [field]: value,
    }));
  };

  const loadMaps = useCallback(async () => {
    if (!beginOperation('maps')) { return; }
    setError(null);
    try {
      const [mapsResponse, statusResponse] = await Promise.all([
        mapsAPI.list(),
        statusAPI.getStatus(),
      ]);
      setMaps(mapsResponse.data);
      applyBackendStatus(statusResponse.data);
      const backendMapName = statusResponse.data.active_navigation_map_name || statusResponse.data.selected_map_name || '';
      setSelectedMapName((current) => {
        if (current && mapsResponse.data.some((entry) => entry.name === current)) { return current; }
        if (backendMapName && mapsResponse.data.some((entry) => entry.name === backendMapName)) {
          return backendMapName;
        }
        return mapsResponse.data[0]?.name || '';
      });
    } catch (err) {
      setError(err instanceof Error ? err.message : '地图列表加载失败');
    } finally {
      endOperation('maps');
    }
  }, [applyBackendStatus, beginOperation, endOperation]);

  const loadPreview = useCallback(async (mapName: string, modifiedAt: number | undefined, isCurrent: () => boolean) => {
    if (!mapName) { return; }
    setPreviewLoading(true);
    setError(null);
    try {
      let preview = getCachedPreview(mapName, modifiedAt);
      const topologyResponse = await topologyAPI.getMap(mapName);
      if (!isCurrent()) { return; }
      if (!preview) {
        const previewResponse = await mapsAPI.preview(mapName, 200000);
        if (!isCurrent()) { return; }
        preview = previewResponse.data;
        setCachedPreview(mapName, preview, modifiedAt);
      }
      if (!isCurrent()) { return; }
      lastLoadedMapRef.current = `${mapName}:${modifiedAt}`;
      setPreviewMapName(mapName);
      setPreviewCloud(preview);
      setTopologyNodes(topologyResponse.data.nodes);
      setTopologyEdges(topologyResponse.data.edges);
      setSelectedTargetNode((target) => topologyResponse.data.nodes.some((node) => node.name === target) ? target : '');
      window.setTimeout(() => { if (isCurrent()) { viewerRef.current?.resetView(); } }, 0);
    } catch (err) {
      if (!isCurrent()) { return; }
      lastLoadedMapRef.current = '';
      setPreviewMapName('');
      setError(err instanceof Error ? err.message : '地图预览加载失败');
      setPreviewCloud(null);
      setTopologyNodes([]);
      setTopologyEdges([]);
      setSelectedTargetNode('');
    } finally {
      if (isCurrent()) { setPreviewLoading(false); }
    }
  }, []);

  useEffect(() => {
    if (!active) { return; }
    loadMaps();
  }, [active, loadMaps]);

  useEffect(() => {
    if (!active) { return; }
    let cancelled = false;
    let timer: number | undefined;
    const controller = new AbortController();
    const poll = async () => {
      try {
        const response = await statusAPI.getStatus(controller.signal);
        if (!cancelled) { applyBackendStatus(response.data); }
      } catch { /* 下一轮重新读取，不回填已清理请求。 */ }
      if (!cancelled) { timer = window.setTimeout(poll, 1500); }
    };
    void poll();
    return () => {
      cancelled = true;
      controller.abort();
      if (timer !== undefined) { window.clearTimeout(timer); }
    };
  }, [active, applyBackendStatus]);

  // 导航已启动但尚未锁定时，自动轮询 /reloc/check，把后端 state 同步到 LOCALIZATION_COMPLETE。
  // 大图 ICP 对齐耗时较长，这里替代“一直手动点检查锁定”，锁定后自动停止轮询。
  useEffect(() => {
    if (!active || !navigationStarted || relocalizationLocked) {
      return;
    }
    let cancelled = false;
    let timer: number | undefined;
    const poll = async () => {
      if (cancelled) {
        return;
      }
      try {
        const response = await relocalizationAPI.check();
        if (cancelled) {
          return;
        }
        if (response.data.feedback === 1) {
          setFeedback(response.data);
          setRelocalizationLocked(true);
          await refreshBackendStatus();
          return;
        }
      } catch {
        // 单次轮询失败静默忽略，下一轮继续重试。
      }
      if (!cancelled) {
        timer = window.setTimeout(poll, 2000);
      }
    };
    timer = window.setTimeout(poll, 800);
    return () => {
      cancelled = true;
      if (timer !== undefined) {
        window.clearTimeout(timer);
      }
    };
  }, [active, navigationStarted, relocalizationLocked, refreshBackendStatus]);

  useEffect(() => {
    if (!active || !selectedMapName || selectedMapModifiedAt === undefined) { return; }
    let current = true;
    const mapVersion = `${selectedMapName}:${selectedMapModifiedAt}`;
    if (lastLoadedMapRef.current !== mapVersion) {
      setPreviewMapName('');
      setPreviewCloud(null);
      setTopologyNodes([]);
      setTopologyEdges([]);
      setSelectedTargetNode('');
    }
    void loadPreview(selectedMapName, selectedMapModifiedAt, () => current);
    return () => { current = false; };
  }, [active, loadPreview, previewRefresh, selectedMapModifiedAt, selectedMapName]);

  const handleSelectMap = (map: MapInfo) => {
    const isSameMap = selectedMapName === map.name;
    if (isSameMap) {
      return;
    }
    operationEpoch.current += 1;
    setPreviewMapName('');
    setPreviewCloud(null);
    setTopologyNodes([]);
    setTopologyEdges([]);
    setSelectedMapName(map.name);
    setSelectedPose(null);
    setNavigationStarted(false);
    setRelocalizationLocked(false);
    setSelectedTargetNode('');
    liveView.reset();
  };

  const handleStartNavigation = async () => {
    if (!selectedMap) {
      setError('请先选择地图');
      return;
    }
    if (!beginOperation('start')) { return; }
    setError(null);
    try {
      const response = await navigationAPI.start({
        map_name: selectedMap.name,
        robot_profile: robotProfile,
        localizer_mode: localizerMode,
        start_g1_bridge: robotProfile !== 'diff_car',
        use_sim_time: false,
      });
      setFeedback(response.data);
      await refreshBackendStatus();
      setSelectedTargetNode('');
    } catch (err) {
      setError(err instanceof Error ? err.message : '导航启动失败');
    } finally {
      endOperation('start');
    }
  };

  const handleSendRelocalization = async () => {
    if (!selectedMap || !selectedPose) {
      setError('请先选择地图和初始位姿');
      return;
    }
    if (!beginOperation('relocalize')) { return; }
    setError(null);
    try {
      const response = await relocalizationAPI.init({
        pcdmap_index: [],
        map_name: selectedMap.name,
        x: selectedPose.x,
        y: selectedPose.y,
        z: selectedPose.z,
        yaw: selectedPose.yaw,
      });
      setFeedback(response.data);
      await refreshBackendStatus();
      setSelectedTargetNode('');
    } catch (err) {
      setError(err instanceof Error ? err.message : '重定位请求失败');
    } finally {
      endOperation('relocalize');
    }
  };

  const handleCheckRelocalization = async () => {
    if (!beginOperation('check')) { return; }
    setError(null);
    try {
      const response = await relocalizationAPI.check();
      const locked = response.data.feedback === 1;
      setRelocalizationLocked(locked);
      if (locked) {
        setFeedback(response.data);
      } else {
        // 未锁定只是“仍在 ICP 对齐中”，不算失败；避免刷出误导性的“重定位失败”。
        setFeedback({ ...response.data, notice: 'ICP 仍在对齐中，请稍候再检查。' });
      }
      await refreshBackendStatus();
      if (!locked) {
        setSelectedTargetNode('');
      }
    } catch (err) {
      setSelectedTargetNode('');
      setError(err instanceof Error ? err.message : '重定位检查失败');
    } finally {
      endOperation('check');
    }
  };

  const handleStop = async () => {
    if (!beginOperation('stop')) { return; }
    setError(null);
    try {
      const response = await navigationAPI.stop();
      setFeedback(response.data);
      await refreshBackendStatus();
      setSelectedTargetNode('');
    } catch (err) {
      setError(err instanceof Error ? err.message : '停止失败');
    } finally {
      endOperation('stop');
    }
  };

  const handleStopBridgeMotion = async () => {
    if (!beginOperation('stopMotion')) { return; }
    setError(null);
    try {
      const response = await bridgeAPI.stop();
      setFeedback(response.data);
      await refreshBackendStatus();
    } catch (err) {
      setError(err instanceof Error ? err.message : '停止速度失败');
    } finally {
      endOperation('stopMotion');
    }
  };

  const handleRunBridgeMotion = async () => {
    if (!beginOperation('runMotion')) { return; }
    setError(null);
    try {
      const response = await bridgeAPI.run();
      setFeedback(response.data);
      await refreshBackendStatus();
    } catch (err) {
      setError(err instanceof Error ? err.message : '恢复速度失败');
    } finally {
      endOperation('runMotion');
    }
  };

  const handleNavigateSelectedNode = async () => {
    if (!selectedTargetNode) {
      setError('请先选择一个目标拓扑点');
      return;
    }
    if (!canSendGoals) {
      setError(goalBlockReason || '当前条件不允许发送目标');
      return;
    }
    if (!beginOperation('goal')) { return; }
    const epoch = operationEpoch.current;
    setError(null);
    try {
      const freshResponse = await statusAPI.getStatus();
      if (epoch !== operationEpoch.current) { return; }
      const fresh = freshResponse.data;
      applyBackendStatus(fresh);
      const reason = navigationBlockReason({
        mapSelected: Boolean(selectedMap), nodesRunning: fresh.navigation_running === true,
        localized: fresh.localization_locked === true,
        outputEnabled: fresh.bridge_motion_enabled ?? null,
        taskActive: fresh.navigation_status?.active === true,
      });
      if (reason) { setError(reason); return; }
      if (fresh.active_navigation_map_name !== selectedMapName) {
        setError('所选地图与当前运行地图不一致，请重新选择当前地图');
        return;
      }
      const response = await navigationAPI.single({ node_name: selectedTargetNode });
      setFeedback(response.data);
      await refreshBackendStatus();
    } catch (err) {
      setError(err instanceof Error ? err.message : '发送目标失败');
    } finally {
      endOperation('goal');
    }
  };

  const goalBlockReason = selectedMap && !mapContextReady
    ? '地图拓扑尚未加载完成，请稍候或刷新地图'
    : navigationStarted && backendStatus?.active_navigation_map_name !== selectedMapName
      ? '所选地图与运行地图不一致，请切回运行地图，或停止后重新启动所选地图'
      : navigationBlockReason({
    mapSelected: Boolean(selectedMap), nodesRunning: navigationStarted,
    localized: relocalizationLocked, outputEnabled: bridgeMotionEnabled,
    taskActive: navigationStatus?.active === true,
  });
  const canSendGoals = goalBlockReason === null;

  const handleSelectTargetNode = (nodeName: string) => {
    if (!canSelectTargetNode) {
      setError('请先完成重定位初始化并检查锁定，再选择目标拓扑点');
      return;
    }
    setSelectedTargetNode(nodeName);
  };

  return (
    <Box sx={{ minWidth: 0, overflowWrap: 'anywhere' }}>
      <Card variant="outlined" sx={{ mb: 2 }}>
        <CardContent>
          <Typography variant="subtitle1" sx={{ mb: 1 }}>导航准备</Typography>
          <Stack direction="row" spacing={1} useFlexGap flexWrap="wrap" sx={{ '& .MuiChip-root': { maxWidth: '100%', height: 'auto', minHeight: 32 }, '& .MuiChip-label': { whiteSpace: 'normal', py: 0.5, overflowWrap: 'anywhere' } }}>
            <Chip label={`1 地图：${selectedMap ? selectedMap.name : '未选择'}`} color={selectedMap ? 'success' : 'default'} variant="outlined" />
            <Chip label={`2 节点：${navigationStarted ? '运行中' : '未启动'}`} color={navigationStarted ? 'success' : 'default'} variant="outlined" />
            <Chip label={`3 定位：${relocalizationLocked ? '已锁定' : '待重定位'}`} color={relocalizationLocked ? 'success' : 'default'} variant="outlined" />
            <Chip label={`4 输出：${bridgeMotionEnabled === null ? '未知' : bridgeMotionEnabled ? '已恢复' : '已停止'}`} color={bridgeMotionEnabled === true ? 'success' : 'warning'} variant="outlined" />
            <Chip label={`5 任务：${navigationStatus?.active ? '执行中' : '无活动任务'}`} color={navigationStatus?.active ? 'info' : 'default'} variant="outlined" />
          </Stack>
          <Typography variant="body2" color="text.secondary" sx={{ mt: 1 }}>
            {goalBlockReason || '软件前置条件已满足；核对位置、朝向和通道后再发送目标。'}
          </Typography>
        </CardContent>
      </Card>
      <Stack direction={{ xs: 'column', md: 'row' }} justifyContent="space-between" alignItems={{ xs: 'stretch', md: 'center' }} spacing={2} sx={{ mb: 2 }}>
        <Typography
          variant="h5"
          sx={{ fontWeight: 600, letterSpacing: 0, borderBottom: '2px solid #2196f3', pb: 1 }}
        >
          拓扑导航与重定位
        </Typography>
        <Stack direction="row" spacing={1} useFlexGap flexWrap="wrap" sx={{ '& .MuiButton-root': { minHeight: 44, flex: { xs: '1 1 120px', sm: '0 0 auto' } } }}>
          <Tooltip title="刷新地图">
            <IconButton aria-label="刷新地图" onClick={() => { void loadMaps(); setPreviewRefresh((value) => value + 1); }} disabled={loading} sx={{ width: 44, height: 44 }}>
              {pending.includes('maps') ? <CircularProgress size={20} /> : <RefreshIcon />}
            </IconButton>
          </Tooltip>
          <Button variant="contained" startIcon={pending.includes('start') ? <CircularProgress size={18} /> : <PlayArrowIcon />} onClick={handleStartNavigation} disabled={pending.length > 0 || !selectedMap}>
            启动拓扑导航
          </Button>
          <Button
            variant="outlined"
            color="success"
            startIcon={<PlayCircleIcon />}
            onClick={handleRunBridgeMotion}
            disabled={pending.length > 0 || bridgeMotionEnabled !== false}
          >
            恢复速度
          </Button>
          <Button
            variant="contained"
            color="error"
            startIcon={<StopCircleIcon />}
            onClick={handleStopBridgeMotion}
            disabled={pending.includes('stopMotion')}
          >
            停止速度
          </Button>
          <Button variant="outlined" color="warning" startIcon={<StopIcon />} onClick={handleStop} disabled={pending.includes('stop')}>
            停止
          </Button>
        </Stack>
      </Stack>

      <Alert severity="info" sx={{ mb: 2 }}>
        停止速度只锁住所选底盘输出，不取消导航任务；恢复后新的导航指令可能立即使车运动。
        它不替代物理急停，也不控制蓝牙。状态未知时禁止恢复，但仍可请求停止。
      </Alert>

      <Stack direction={{ xs: 'column', sm: 'row' }} spacing={2} sx={{ mb: 2 }}>
        <ToggleButtonGroup
          exclusive
          size="small"
          value={localizerMode}
          onChange={(_event, value: 'managed' | 'external' | null) => {
            if (value) { setLocalizerMode(value); }
          }}
          disabled={pending.length > 0 || navigationStarted}
        >
          <ToggleButton value="managed">Web 启动定位</ToggleButton>
          <ToggleButton value="external">连接终端定位</ToggleButton>
        </ToggleButtonGroup>
        <FormControl size="small" sx={{ minWidth: 160 }}>
          <InputLabel>机器人配置</InputLabel>
          <Select
            label="机器人配置"
            value={robotProfile}
            onChange={(event) => setRobotProfile(event.target.value)}
            disabled={pending.length > 0 || navigationStarted}
          >
            {ROBOT_PROFILES.map((profile) => (
              <MenuItem key={profile.value} value={profile.value}>
                {profile.label}
              </MenuItem>
            ))}
          </Select>
        </FormControl>
      </Stack>

      {error && <Alert severity="error" sx={{ mb: 2 }}>{error}</Alert>}
      {bridgeMotionEnabled !== null && (
        <Alert severity={bridgeMotionEnabled ? 'info' : 'warning'} sx={{ mb: 2 }}>
          速度桥输出：{bridgeMotionEnabled ? '已恢复' : '已停止'}
        </Alert>
      )}
      {feedback && (
        <Alert
          severity={feedback.feedback === 1 ? 'success' : feedbackDetails?.valid === false ? 'info' : 'warning'}
          sx={{ mb: 2 }}
        >
          <Typography variant="caption" component="div">最近操作反馈</Typography>
          {feedback.notice}
          <DiagnosticDetails feedback={feedback} />
        </Alert>
      )}
      {navigationStatus && navigationStatus.state !== 'idle' && (
        <Alert severity={currentNavigationSummary.severity} sx={{ mb: 2 }}>
          <Stack direction="row" spacing={1} useFlexGap flexWrap="wrap" alignItems="center">
            <Chip size="small" label={currentNavigationSummary.label ?? stateLabel(navigationStatus.state)} />
            {navigationStatus.current_node && <Chip size="small" variant="outlined" label={`当前 ${navigationStatus.current_node}`} />}
            {navigationStatus.target_node && <Chip size="small" variant="outlined" label={`目标 ${navigationStatus.target_node}`} />}
            {typeof navigationStatus.distance_remaining === 'number' && (
              <Chip size="small" variant="outlined" label={`剩余 ${navigationStatus.distance_remaining.toFixed(2)}m`} />
            )}
            {typeof navigationStatus.obstacle_wait_count === 'number' && navigationStatus.obstacle_wait_count > 0 && (
              <Chip size="small" color="warning" label={`停障 ${navigationStatus.obstacle_wait_count}`} />
            )}
          </Stack>
        </Alert>
      )}
      {navigationStatus?.message && navigationStatus.state !== 'idle' && (
        <Typography variant="body2" sx={{ mb: 2, whiteSpace: 'pre-wrap', overflowWrap: 'anywhere' }}>
          当前任务：{currentNavigationSummary.message}
          {navigationStatus.state !== 'launch_started' && navigationStatus.diagnostic?.hint && <span> · 排查建议：{navigationStatus.diagnostic.hint}</span>}
          {navigationStatus.state !== 'launch_started' && navigationStatus.original_message && navigationStatus.original_message !== navigationStatus.message
            && <span style={{ display: 'block' }}>原始信息：{navigationStatus.original_message}</span>}
        </Typography>
      )}
      {backendStatus?.operation_context && (
        <Alert severity={backendStatus.active_robot_profile ? 'info' : 'warning'} sx={{ mb: 2 }}>
          启动记录配置：{profileLabel(backendStatus.operation_context.robot_profile)}
          {' · 会话 ' + backendStatus.operation_context.session_id}
          {!backendStatus.active_robot_profile && ' · 当前相关进程未运行'}
          <Typography variant="caption" component="div">
            配置来源为启动请求，不替代ROS实际参数核验。日志：{backendStatus.operation_context.log_path || '尚未生成'}
          </Typography>
          <details><summary>配置文件</summary>
            <Typography component="pre" variant="caption" sx={{ whiteSpace: 'pre-wrap' }}>
              {JSON.stringify(backendStatus.operation_context.config_files, null, 2)}
            </Typography>
          </details>
          {backendStatus.active_robot_profile && robotProfile !== backendStatus.active_robot_profile
            && <Typography variant="body2">当前选择尚未应用，正在运行的是 {profileLabel(backendStatus.active_robot_profile)}。</Typography>}
        </Alert>
      )}
      {backendStatus?.safety_data_state === 'stale' && (
        <Alert severity="warning" sx={{ mb: 2 }}>安全状态数据已过期，不能当作当前正常或当前硬锁；请检查安全节点和数据更新。</Alert>
      )}
      {backendStatus?.last_safety_record?.status && (
        <Alert severity="info" sx={{ mb: 2 }}>
          <details><summary>上次任务故障／安全记录（历史，不代表当前实时状态）</summary>
            <Typography variant="body2">{backendStatus.last_safety_record.status.fault_code || '无故障码'}</Typography>
            <Typography variant="body2" sx={{ overflowWrap: 'anywhere' }}>{backendStatus.last_safety_record.status.reason}</Typography>
          </details>
        </Alert>
      )}
      {navigationSafety && (
        <Alert severity={safetySeverity(navigationSafety.state)} sx={{ mb: 2 }}>
          <Stack spacing={1}>
            <Stack direction="row" spacing={1} useFlexGap flexWrap="wrap" alignItems="center">
              <Chip size="small" label={`安全状态：${stateLabel(navigationSafety.state)}`} />
              <Chip size="small" variant="outlined" label={`阶段：${stateLabel(navigationSafety.phase)}`} />
              <Chip size="small" variant="outlined" label={`路径 ${navigationSafety.route_id}`} />
              <Chip size="small" variant="outlined" label={`路段 ${navigationSafety.segment_index}`} />
              {navigationSafety.diagnostic?.title && <Chip size="small" label={navigationSafety.diagnostic.title} />}
              {navigationSafety.fault_code && (
                <Chip size="small" color="error" label={navigationSafety.fault_code} />
              )}
            </Stack>
            <Stack direction="row" spacing={0.75} useFlexGap flexWrap="wrap">
              {(['Q', 'C', 'G', 'P', 'O', 'H'] as const).map((key) => (
                <Chip key={key} size="small" variant="outlined" label={`${evidenceLabel[key]}：${stateLabel(navigationSafety.evidence[key])}`} />
              ))}
            </Stack>
            {navigationSafety.diagnostic?.hint && <Typography variant="body2">
              排查建议：{navigationSafety.diagnostic.hint}
            </Typography>}
            {(navigationSafety.reason || latestSafetyEvent) && (
              <Typography variant="caption" color="text.secondary">
                {navigationSafety.reason || '暂无具体原因'}
                {latestSafetyEvent ? ` · 事件编号 ${latestSafetyEvent.event_id}` : ''}
              </Typography>
            )}
          </Stack>
        </Alert>
      )}
      {navigationVisualSession && (
        <Alert severity={navigationVisualSession.active ? 'info' : 'success'} sx={{ mb: 2 }}>
          导航实时可视化：{navigationVisualSession.active
            ? `会话 ${navigationVisualSession.active_id}，仅显示本次任务后的实时轨迹与点云`
            : '当前无任务，实时轨迹与点云已清空'}
        </Alert>
      )}

      <Box
        sx={{
          display: 'grid',
          gridTemplateColumns: { xs: 'minmax(0, 1fr)', lg: '260px minmax(0, 1fr) 300px' },
          '& > *': { minWidth: 0 },
          gap: 2,
        }}
      >
        <Stack spacing={1.5}>
          {maps.map((map) => (
            <Card
              key={map.name}
              variant={map.name === selectedMapName ? 'elevation' : 'outlined'}
              sx={{ borderColor: map.name === selectedMapName ? 'primary.main' : undefined }}
            >
              <CardActionArea onClick={() => handleSelectMap(map)}>
                <CardContent>
                  <Stack direction="row" justifyContent="space-between" alignItems="center" spacing={1}>
                    <Typography variant="subtitle1" noWrap>{map.name}</Typography>
                    <Chip size="small" label={formatBytes(map.size_bytes)} />
                  </Stack>
                  <Stack direction="row" spacing={0.75} useFlexGap flexWrap="wrap" sx={{ mt: 1 }}>
                    <Chip size="small" color={map.has_pcd ? 'success' : 'default'} label="PCD" />
                    <Chip size="small" color={map.has_topology ? 'success' : 'default'} label="拓扑" />
                  </Stack>
                </CardContent>
              </CardActionArea>
            </Card>
          ))}
          {!loading && maps.length === 0 && (
            <Card>
              <CardContent>
                <Typography color="text.secondary">暂无地图</Typography>
              </CardContent>
            </Card>
          )}
        </Stack>

        <Box sx={{ height: { xs: 380, sm: 500, lg: 660 }, minWidth: 0, backgroundColor: '#101418', overflow: 'hidden', position: 'relative' }}>
          <PointCloud3DView
            active={active}
            ref={viewerRef}
            odometry={navigationVisualSessionId !== null ? liveView.odometry : null}
            trajectory={navigationVisualSessionId !== null ? liveView.trajectory : null}
            worldCloud={navigationVisualSessionId !== null ? liveView.clouds?.world ?? null : null}
            bodyCloud={navigationVisualSessionId !== null ? liveView.clouds?.body ?? null : null}
            pcdMap={previewCloud}
            cloudResetKey={`${selectedMapName}-${navigationVisualSessionId ?? 'idle'}-${liveView.resetKey}`}
            requiredDisplayFrame="map"
            topologyNodes={topologyNodes}
            topologyEdges={topologyEdges}
            selectedTopologyNodeNames={canSelectTargetNode && selectedTargetNode ? [selectedTargetNode] : []}
            onTopologyNodeClick={handleSelectTargetNode}
            relocalizationMode={relocalizationMode}
            relocalizationPose={selectedPose}
            onRelocalizationPoseChange={setSelectedPose}
          />
          {previewLoading && (
            <Box
              sx={{
                position: 'absolute',
                inset: 0,
                display: 'grid',
                placeItems: 'center',
                backgroundColor: 'rgba(16, 20, 24, 0.55)',
              }}
            >
              <CircularProgress />
            </Box>
          )}
          {selectedMap && (
            <Box
              sx={{
                position: 'absolute',
                left: 12,
                bottom: 12,
                px: 1.25,
                py: 0.75,
                borderRadius: 1,
                bgcolor: 'rgba(6, 10, 14, 0.78)',
                fontFamily: 'monospace',
                fontSize: 12,
                maxWidth: 'calc(100% - 24px)',
                overflowWrap: 'anywhere',
              }}
            >
              <Box>{selectedMap.name}</Box>
              <Box>{previewCloud ? `${previewCloud.count.toLocaleString()} 点` : selectedMap.pcd_path}</Box>
              {bodyPoseReady && liveView.odometry ? (
                <Box sx={{ color: '#8ab4f8', mt: 0.5, fontSize: 11 }}>
                  <Box>
                    body x {liveView.odometry.pose.pose.position.x.toFixed(3)} /
                    y {liveView.odometry.pose.pose.position.y.toFixed(3)}
                  </Box>
                  <Box>
                    z {liveView.odometry.pose.pose.position.z.toFixed(3)} /
                    yaw {(bodyYaw(liveView.odometry) * 180 / Math.PI).toFixed(1)}°
                  </Box>
                </Box>
              ) : (
                <Box sx={{ color: '#9aa4ad', mt: 0.5, fontSize: 11 }}>
                  body 位姿等待 map TF
                </Box>
              )}
            </Box>
          )}
        </Box>

        <Stack spacing={1.5}>
          <Card>
            <CardContent>
              <Typography variant="h6" gutterBottom>定位</Typography>
              <Stack spacing={1.25}>
                <Button
                  variant={relocalizationMode ? 'contained' : 'outlined'}
                  color={relocalizationMode ? 'secondary' : 'primary'}
                  startIcon={<MyLocationIcon />}
                  onClick={() => setRelocalizationMode((value) => !value)}
                  disabled={!selectedMap || !previewCloud}
                >
                  {relocalizationMode ? '退出选点' : '选取初始位姿'}
                </Button>
                <Box
                  sx={{
                    display: 'grid',
                    gridTemplateColumns: 'minmax(0, 1fr) minmax(0, 1fr)',
                    gap: 1,
                  }}
                >
                  <TextField
                    label="X"
                    size="small"
                    type="number"
                    value={selectedPose?.x ?? ''}
                    onChange={(event) => updateRelocalizationPose('x', event.target.value)}
                    disabled={!selectedMap}
                    inputProps={{ step: 0.01 }}
                  />
                  <TextField
                    label="Y"
                    size="small"
                    type="number"
                    value={selectedPose?.y ?? ''}
                    onChange={(event) => updateRelocalizationPose('y', event.target.value)}
                    disabled={!selectedMap}
                    inputProps={{ step: 0.01 }}
                  />
                  <TextField
                    label="Z（可选）"
                    size="small"
                    type="number"
                    value={selectedPose?.z ?? ''}
                    onChange={(event) => updateRelocalizationPose('z', event.target.value)}
                    disabled={!selectedMap}
                    inputProps={{ step: 0.01 }}
                    helperText="留空沿用实时高度"
                  />
                  <TextField
                    label="Yaw"
                    size="small"
                    type="number"
                    value={selectedPose?.yaw ?? ''}
                    onChange={(event) => updateRelocalizationPose('yaw', event.target.value)}
                    disabled={!selectedMap}
                    inputProps={{ step: 0.01 }}
                  />
                </Box>
                <Button
                  variant="contained"
                  onClick={handleSendRelocalization}
                  disabled={pending.length > 0 || !navigationStarted || !selectedPose}
                >
                  发送重定位
                </Button>
                <Button variant="outlined" onClick={handleCheckRelocalization} disabled={pending.length > 0 || !navigationStarted}>
                  检查锁定
                </Button>
                <Chip
                  icon={relocalizationLocked ? <CheckCircleIcon /> : undefined}
                  color={relocalizationLocked ? 'success' : navigationStarted ? 'warning' : 'default'}
                  label={relocalizationLocked ? '定位已锁定' : navigationStarted ? '等待定位' : '未启动拓扑导航'}
                />
              </Stack>
            </CardContent>
          </Card>

          <Card>
            <CardContent>
              <Typography variant="h6" gutterBottom>目标节点调试</Typography>
              <Stack spacing={1.25}>
                <Stack direction="row" spacing={0.75} useFlexGap flexWrap="wrap">
                  <Chip size="small" label={`${topologyNodes.length} 个拓扑点`} />
                  <Chip size="small" label={`${topologyEdges.length} 条边`} variant="outlined" />
                </Stack>

                {topologyNodes.length === 0 ? (
                  <Alert severity="info">
                    当前地图还没有拓扑点。请先到“拓扑编辑”页面遥控到位后打点并连边。
                  </Alert>
                ) : (
                  <FormControl size="small" fullWidth>
                    <InputLabel>目标拓扑点</InputLabel>
                    <Select
                      label="目标拓扑点"
                      value={selectedTargetNode}
                      onChange={(event) => handleSelectTargetNode(event.target.value)}
                      disabled={!canSelectTargetNode}
                    >
                      {topologyNodes.map((node) => (
                        <MenuItem key={node.name} value={node.name}>
                          {node.name}
                        </MenuItem>
                      ))}
                    </Select>
                  </FormControl>
                )}

                {!navigationStarted && (
                  <Alert severity="warning">请先启动拓扑导航。</Alert>
                )}
                {navigationStarted && !relocalizationLocked && (
                  <Alert severity="warning">请先发送初始位姿，并检查重定位锁定。</Alert>
                )}

                <Button
                  variant="contained"
                  color="success"
                  startIcon={pending.includes('goal') ? <CircularProgress size={18} /> : <PlayArrowIcon />}
                  onClick={handleNavigateSelectedNode}
                  disabled={pending.length > 0 || !selectedTargetNode || !canSendGoals}
                >
                  发送到目标节点
                </Button>
                <Typography variant="caption" color="text.secondary">
                  {goalBlockReason || '首次选择较近目标，确认路线可通行并准备停车。'}
                </Typography>
              </Stack>
            </CardContent>
          </Card>

          {feedbackDetails?.log_path && (
            <Alert severity="info">
              {feedbackDetails.map_name || ''} topo={feedbackDetails.log_path}
              {feedbackDetails.localizer_log_path ? ` localizer=${feedbackDetails.localizer_log_path}` : ''}
              {feedbackDetails.topology_path ? ` topology=${feedbackDetails.topology_path}` : ''}
            </Alert>
          )}
        </Stack>
      </Box>
    </Box>
  );
}
