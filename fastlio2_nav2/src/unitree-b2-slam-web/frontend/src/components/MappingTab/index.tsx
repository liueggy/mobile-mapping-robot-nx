import DiagnosticDetails from '../DiagnosticDetails';
import { DEFAULT_ROBOT_PROFILE, ROBOT_PROFILES, profileLabel } from '../../utils/diagnostics';
import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  CardActionArea,
  CardContent,
  Chip,
  CircularProgress,
  Divider,
  Drawer,
  FormControl,
  FormControlLabel,
  IconButton,
  MenuItem,
  Select,
  Stack,
  Switch,
  TextField,
  Tooltip,
  Typography,
} from '@mui/material';
import AddIcon from '@mui/icons-material/Add';
import DeleteIcon from '@mui/icons-material/Delete';
import FolderIcon from '@mui/icons-material/Folder';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import RefreshIcon from '@mui/icons-material/Refresh';
import StopIcon from '@mui/icons-material/Stop';
import VisibilityIcon from '@mui/icons-material/Visibility';
import { mappingAPI, mapsAPI, statusAPI } from '../../services/api';
import type {
  Feedback,
  MapCatalogConfig,
  MapInfo,
  SystemStatus,
  VizCloud,
} from '../../types';
import { useLiveRosView } from '../../hooks/useLiveRosView';
import PointCloud3DView, { type PointCloud3DViewHandle } from '../VisualizationTab/PointCloud3DView';
import { clearAllCachedPreviews, clearCachedPreview } from '../../services/mapPreviewCache';

interface MappingFeedbackDetails {
  pid?: number;
  log_path?: string;
  map_name?: string;
  save_dir?: string;
  map_path?: string;
  save_success?: boolean;
  save_message?: string;
}

function defaultMapName() {
  return `map_${new Date().toISOString().slice(0, 19).replace(/[-:T]/g, '')}`;
}

function formatBytes(value: number) {
  if (value < 1024) { return `${value} B`; }
  const units = ['KB', 'MB', 'GB'];
  let size = value / 1024;
  let unit = units[0];
  for (let i = 1; i < units.length && size >= 1024; i += 1) {
    size /= 1024;
    unit = units[i];
  }
  return `${size.toFixed(size >= 10 ? 0 : 1)} ${unit}`;
}
function formatTime(value: number) {
  return new Date(value * 1000).toLocaleString();
}

interface MappingTabProps {
  active?: boolean;
}

export default function MappingTab({ active = true }: MappingTabProps) {
  const pendingRef = useRef(false);
  const stopPendingRef = useRef(false);
  const previewGeneration = useRef(0);
  const [writing, setWriting] = useState(false);
  const [stopping, setStopping] = useState(false);
  const beginWrite = () => {
    if (pendingRef.current || stopPendingRef.current) { return false; }
    pendingRef.current = true;
    setWriting(true);
    previewGeneration.current += 1;
    setPreviewLoading(false);
    return true;
  };
  const endWrite = () => { pendingRef.current = false; setWriting(false); };
  const viewerRef = useRef<PointCloud3DViewHandle | null>(null);
  const [maps, setMaps] = useState<MapInfo[]>([]);
  const [config, setConfig] = useState<MapCatalogConfig | null>(null);
  const [selectedMapName, setSelectedMapName] = useState<string>('');
  const [previewCloud, setPreviewCloud] = useState<VizCloud | null>(null);
  const [mappingStatus, setMappingStatus] = useState<SystemStatus | null>(null);
  const [loading, setLoading] = useState(false);
  const [previewLoading, setPreviewLoading] = useState(false);
  const [drawerOpen, setDrawerOpen] = useState(false);
  const [feedback, setFeedback] = useState<Feedback | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [mapName, setMapName] = useState(defaultMapName);
  const [saveRoot, setSaveRoot] = useState('');
  const [savePatches, setSavePatches] = useState(true);
  const [useLio, setUseLio] = useState(true);
  const profiles = ROBOT_PROFILES.map((item) => item.value);
  const [robotProfile, setRobotProfile] = useState<string>(DEFAULT_ROBOT_PROFILE);
  const mappingDetails = feedback?.details as MappingFeedbackDetails | undefined;

  const selectedMap = useMemo(
    () => maps.find((entry) => entry.name === selectedMapName) ?? null,
    [maps, selectedMapName]
  );
  const mappingRunning = Boolean(mappingStatus?.mapping_running);
  const session = mappingStatus?.operation_context;
  const stopSession = mappingRunning && mappingStatus?.mapping_guarded_stop &&
    session?.operation === 'mapping' ? session.session_id : undefined;
  const stopMap = mappingStatus?.last_map_name;
  const worldHealth = mappingStatus?.visualization_health?.world;
  const liveView = useLiveRosView(active && mappingRunning, 600);

  const finalSaveDir = useMemo(() => {
    const root = saveRoot || config?.map_root || '';
    return root && mapName ? `${root.replace(/\/$/, '')}/${mapName}` : '';
  }, [config?.map_root, mapName, saveRoot]);

  const loadMaps = useCallback(async () => {
    setLoading(true);
    setError(null);
    try {
      const [configRes, mapsRes] = await Promise.all([
        mapsAPI.getConfig(),
        mapsAPI.list(),
      ]);
      setConfig(configRes.data);
      setMaps(mapsRes.data);
      setSaveRoot((current) => current || configRes.data.map_root);
      setSelectedMapName((current) => current || mapsRes.data[0]?.name || '');
    } catch (err) {
      setError(err instanceof Error ? err.message : '地图列表加载失败');
    } finally {
      setLoading(false);
    }
  }, []);

  const loadMappingStatus = useCallback(async () => {
    try {
      const response = await statusAPI.getStatus();
      setMappingStatus(response.data);
    } catch {
      setMappingStatus(null);
    }
  }, []);

  useEffect(() => {
    if (!active) { return; }
    loadMaps();
    loadMappingStatus();
  }, [active, loadMappingStatus, loadMaps]);

  useEffect(() => {
    if (!active) { return; }
    const interval = window.setInterval(loadMappingStatus, 1500);
    return () => window.clearInterval(interval);
  }, [active, loadMappingStatus]);

  useEffect(() => {
    if (!previewCloud) { return; }
    const timer = window.setTimeout(() => viewerRef.current?.resetView(), 0);
    return () => window.clearTimeout(timer);
  }, [previewCloud]);

  useEffect(() => () => { previewGeneration.current += 1; }, [active]);

  const handlePreview = async (map: MapInfo) => {
    if (pendingRef.current || stopPendingRef.current) { return; }
    const generation = ++previewGeneration.current;
    setPreviewCloud(null);
    setSelectedMapName(map.name);
    setPreviewLoading(true);
    setError(null);
    try {
      const response = await mapsAPI.preview(map.name, 50000);
      if (generation === previewGeneration.current) { setPreviewCloud(response.data); }
    } catch (err) {
      if (generation === previewGeneration.current) {
        setError(err instanceof Error ? err.message : '地图预览加载失败');
        setPreviewCloud(null);
      }
    } finally {
      if (generation === previewGeneration.current) { setPreviewLoading(false); }
    }
  };

  const handleSelectForNavigation = async (map: MapInfo) => {
    if (!beginWrite()) { return; }
    setError(null);
    try {
      const response = await mapsAPI.select(map.name);
      setFeedback(response.data);
      if (response.data.feedback !== 1) { return; }
      setSelectedMapName(map.name);
    } catch (err) {
      setError(err instanceof Error ? err.message : '地图选择失败');
    } finally {
      endWrite();
    }
  };

  const handleDelete = async (map: MapInfo) => {
    const folderText = map.dir ? `\n目录：${map.dir}` : '';
    if (!window.confirm(`删除地图 ${map.name} 的整个文件夹？${folderText}`)) { return; }
    if (!beginWrite()) { return; }
    setError(null);
    try {
      const response = await mapsAPI.delete(map.name);
      setFeedback(response.data);
      if (response.data.feedback !== 1) { return; }
      clearCachedPreview(map.name);
      if (selectedMapName === map.name) {
        setSelectedMapName('');
        setPreviewCloud(null);
      }
      await loadMaps();
    } catch (err) {
      setError(err instanceof Error ? err.message : '地图删除失败');
    } finally {
      endWrite();
    }
  };

  const handleOpenCreate = () => {
    setMapName(defaultMapName());
    setSaveRoot(config?.map_root || saveRoot);
    setSavePatches(true);
    setUseLio(true);
    setDrawerOpen(true);
  };

  const handleStartMapping = async () => {
    if (!beginWrite()) { return; }
    setError(null);
    try {
      const response = await mappingAPI.start({
        pcdmap_index: [],
        map_name: mapName.trim() || undefined,
        save_root: saveRoot.trim() || config?.map_root || undefined,
        save_patches: savePatches,
        use_lio: useLio,
        frontend_visualization: true,
        rviz: false,
        lio_config_file: `fastlio_${robotProfile}.yaml`,
        robot_profile: robotProfile,
        pgo_config_file: `pgo_${robotProfile}.yaml`,
      });
      setFeedback(response.data);
      if (response.data.feedback !== 1) { return; }
      liveView.reset();
      setDrawerOpen(false);
      await loadMappingStatus();
      await loadMaps();
    } catch (err) {
      setError(err instanceof Error ? err.message : '建图启动失败');
    } finally {
      endWrite();
    }
  };

  const handleStopMapping = async () => {
    if (pendingRef.current || stopPendingRef.current || !stopSession || !stopMap) { return; }
    if (!window.confirm(`确认保存并停止建图「${stopMap}」？会话 ${stopSession}`)) { return; }
    stopPendingRef.current = true;
    setStopping(true);
    setError(null);
    try {
      const response = await mappingAPI.stop(stopSession, stopMap);
      setFeedback(response.data);
      if (response.data.feedback === 1) { clearAllCachedPreviews(); }
      await loadMappingStatus();
      await loadMaps();
    } catch (err) {
      setError(err instanceof Error ? err.message : '建图停止失败');
    } finally {
      stopPendingRef.current = false;
      setStopping(false);
    }
  };

  return (
    <Box sx={{ minWidth: 0, overflowWrap: 'anywhere' }}>
      <Stack direction={{ xs: 'column', sm: 'row' }} spacing={2} alignItems={{ xs: 'stretch', sm: 'center' }} justifyContent="space-between" sx={{ mb: 2 }}>
        <Typography
          variant="h5"
          sx={{ fontWeight: 600, letterSpacing: 0, borderBottom: '2px solid #2196f3', pb: 1 }}
        >
          地图管理
        </Typography>
        <Stack direction="row" spacing={1} useFlexGap flexWrap="wrap">
          <Tooltip title="刷新地图">
            <IconButton onClick={loadMaps} disabled={loading || writing || stopping}>
              {loading ? <CircularProgress size={20} /> : <RefreshIcon />}
            </IconButton>
          </Tooltip>
          <Button variant="outlined" startIcon={<StopIcon />} onClick={handleStopMapping} disabled={writing || stopping || !stopSession || !stopMap}>
            {stopping ? '正在保存…' : '保存并停止建图'}
          </Button>
          <Button variant="contained" startIcon={<AddIcon />} onClick={handleOpenCreate} disabled={loading || writing || stopping || mappingRunning || !mappingStatus?.mapping_guarded_stop}>
            新建地图
          </Button>
        </Stack>
      </Stack>

      {error && <Alert severity="error" sx={{ mb: 2 }}>{error}</Alert>}
      {feedback && (
        <Alert severity={feedback.feedback === 1 ? 'success' : 'warning'} sx={{ mb: 2 }}>
          {feedback.notice}
          <DiagnosticDetails feedback={feedback} />
        </Alert>
      )}
      {liveView.error && mappingRunning && (
        <Alert severity="warning" sx={{ mb: 2 }}>
          {liveView.error}
        </Alert>
      )}

      <Box
        sx={{
          display: 'grid',
          gridTemplateColumns: { xs: 'minmax(0, 1fr)', lg: '360px minmax(0, 1fr)' },
          '& > *': { minWidth: 0 },
          gap: 2,
          alignItems: 'stretch',
        }}
      >
        <Stack spacing={1.5}>
          <Card>
            <CardContent>
              <Typography variant="subtitle2" color="text.secondary">默认目录</Typography>
              <Typography variant="body2" sx={{ fontFamily: 'monospace', wordBreak: 'break-all' }}>
                {config?.map_root || '...'}
              </Typography>
            </CardContent>
          </Card>

          {maps.map((map) => (
            <Card
              key={map.name}
              variant={map.name === selectedMapName ? 'elevation' : 'outlined'}
              sx={{ borderColor: map.name === selectedMapName ? 'primary.main' : undefined }}
            >
              <CardActionArea disabled={writing || stopping} onClick={() => handlePreview(map)}>
                <CardContent>
                  <Stack direction="row" spacing={1} alignItems="center" justifyContent="space-between">
                    <Stack direction="row" spacing={1} alignItems="center" minWidth={0}>
                      <FolderIcon fontSize="small" color={map.name === selectedMapName ? 'primary' : 'disabled'} />
                      <Typography variant="subtitle1" noWrap>{map.name}</Typography>
                    </Stack>
                    <Chip size="small" label={formatBytes(map.size_bytes)} />
                  </Stack>
                  <Stack direction="row" spacing={0.75} useFlexGap flexWrap="wrap" sx={{ mt: 1 }}>
                    <Chip size="small" color={map.has_pcd ? 'success' : 'default'} label="PCD" />
                    <Chip size="small" color={map.has_yaml ? 'success' : 'default'} label="YAML" />
                    <Chip size="small" color={map.has_pgm ? 'success' : 'default'} label="PGM" />
                    {map.has_patches && <Chip size="small" label={`${map.patch_count} patches`} />}
                  </Stack>
                  <Typography variant="caption" color="text.secondary" sx={{ display: 'block', mt: 1 }}>
                    {formatTime(map.modified_at)}
                  </Typography>
                </CardContent>
              </CardActionArea>
              <Divider />
              <Stack direction="row" spacing={1} sx={{ p: 1 }}>
                <Button size="small" startIcon={<VisibilityIcon />} onClick={() => handlePreview(map)} disabled={writing || stopping} fullWidth>
                  预览
                </Button>
                <Button size="small" variant="outlined" onClick={() => handleSelectForNavigation(map)} disabled={writing || stopping} fullWidth>
                  用于导航
                </Button>
                <IconButton size="small" color="error" onClick={() => handleDelete(map)} disabled={writing || stopping}>
                  <DeleteIcon fontSize="small" />
                </IconButton>
              </Stack>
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

        <Box sx={{ minHeight: 620, backgroundColor: '#101418', overflow: 'hidden', position: 'relative' }}>
          <PointCloud3DView
            active={active}
            ref={viewerRef}
            odometry={mappingRunning ? liveView.odometry : null}
            trajectory={mappingRunning ? liveView.trajectory : null}
            worldCloud={mappingRunning ? liveView.clouds?.world ?? null : null}
            bodyCloud={mappingRunning ? liveView.clouds?.body ?? null : null}
            pcdMap={mappingRunning ? null : previewCloud}
            cloudResetKey={liveView.resetKey}
            relocalizationMode={false}
            relocalizationPose={null}
            onRelocalizationPoseChange={() => undefined}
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
          {mappingRunning && (
            <Box
              sx={{
                position: 'absolute',
                left: 12,
                top: 12,
                px: 1.25,
                py: 0.75,
                borderRadius: 1,
                bgcolor: 'rgba(6, 10, 14, 0.82)',
                fontFamily: 'monospace',
                fontSize: 12,
                maxWidth: 'calc(100% - 24px)',
              }}
            >
              <Stack direction="row" spacing={0.75} alignItems="center" flexWrap="wrap" useFlexGap>
                <Chip size="small" color="success" label="实时建图" />
                <Chip size="small" variant="outlined" label={`全局 ${liveView.clouds?.world.count ?? 0}`} />
                <Chip size="small" variant="outlined" label={`当前 ${liveView.clouds?.body.count ?? 0}`} />
                <Chip size="small" variant="outlined" label={`轨迹 ${liveView.trajectory?.count ?? 0}`} />
                <Chip
                  size="small"
                  color={!worldHealth?.received || worldHealth.transform_error ? 'warning' : 'success'}
                  label={
                    !worldHealth?.received
                      ? '世界点云未收到'
                      : worldHealth.transform_error
                        ? '世界点云 TF 失败'
                        : `世界点云已收到 ${worldHealth.point_count ?? 0}`
                  }
                />
              </Stack>
              <Box sx={{ mt: 0.75, color: 'text.secondary' }}>
                全局点云暗色稀疏显示，当前帧亮色显示
              </Box>
              <Box sx={{ color: 'text.secondary' }}>
                {liveView.clouds?.world.topic ?? '/fastlio2/viz_world_cloud'} / {liveView.clouds?.body.topic ?? '/fastlio2/viz_body_cloud'}
              </Box>
              {worldHealth && (
                <Box sx={{ color: 'text.secondary' }}>
                  frame: {worldHealth.source_frame ?? '-'} → {worldHealth.display_frame ?? '-'}
                  {worldHealth.transform_error ? `；${worldHealth.transform_error}` : ''}
                </Box>
              )}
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
              }}
            >
              <Box>{mappingRunning ? '建图实时视图' : selectedMap.name}</Box>
              <Box>{mappingRunning ? '等待停止建图后保存 PCD' : (previewCloud ? `${previewCloud.count.toLocaleString()} 点` : selectedMap.pcd_path)}</Box>
            </Box>
          )}
        </Box>
      </Box>

      <Drawer
        anchor="right"
        open={drawerOpen}
        onClose={() => { if (!pendingRef.current) { setDrawerOpen(false); } }}
        PaperProps={{ sx: { width: { xs: '100%', sm: 420 }, p: 2 } }}
      >
        <Stack spacing={2}>
          <Typography variant="h6" sx={{ fontWeight: 600 }}>新建地图</Typography>
          <TextField
            label="地图名称"
            value={mapName}
            onChange={(event) => setMapName(event.target.value)}
            size="small"
            fullWidth
          />
          <TextField
            label="保存根目录"
            value={saveRoot}
            onChange={(event) => setSaveRoot(event.target.value)}
            size="small"
            fullWidth
          />
          <TextField
            label="最终保存目录"
            value={finalSaveDir}
            size="small"
            fullWidth
            InputProps={{ readOnly: true }}
          />
          <Divider />
          <FormControlLabel
            control={<Switch checked={savePatches} onChange={(event) => setSavePatches(event.target.checked)} />}
            label="保存 patches"
          />
          <FormControlLabel
            control={<Switch checked={useLio} onChange={(event) => setUseLio(event.target.checked)} />}
            label="启动 FAST-LIO"
          />
          <Typography variant="subtitle2" gutterBottom>设备型号</Typography>
          <FormControl size="small" fullWidth>
            <Select
              value={robotProfile}
              onChange={(event) => setRobotProfile(event.target.value)}
            >
              {profiles.map((profile) => (
                <MenuItem key={profile} value={profile}>{profileLabel(profile)}</MenuItem>
              ))}
            </Select>
          </FormControl>
          <Typography variant="caption" color="text.secondary">
            LIO: fastlio_{robotProfile}.yaml / PGO: pgo_{robotProfile}.yaml
          </Typography>
          {mappingDetails?.log_path && (
            <Alert severity="info">
              {mappingDetails.map_name || ''} {mappingDetails.log_path}
            </Alert>
          )}
          {mappingDetails?.save_message && (
            <Alert severity={mappingDetails.save_success ? 'success' : 'warning'}>
              {mappingDetails.save_message}
            </Alert>
          )}
          <Stack direction="row" spacing={1} useFlexGap flexWrap="wrap">
            <Button variant="outlined" onClick={() => setDrawerOpen(false)} fullWidth>
              关闭
            </Button>
            <Button
              variant="contained"
              startIcon={loading ? <CircularProgress size={16} /> : <PlayArrowIcon />}
              onClick={handleStartMapping}
              disabled={loading || writing || stopping || !mapName.trim()}
              fullWidth
            >
              开始建图
            </Button>
          </Stack>
        </Stack>
      </Drawer>
    </Box>
  );
}
