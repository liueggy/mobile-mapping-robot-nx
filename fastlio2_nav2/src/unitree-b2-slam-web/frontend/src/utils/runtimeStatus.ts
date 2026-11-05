import type { SystemStatus } from '../types';

export function navigationSummary(status: SystemStatus | null) {
  if (!status?.navigation_running) {
    return { label: '导航节点未运行', message: '选择地图后启动导航节点。', severity: 'info' as const };
  }
  const task = status.navigation_status;
  if (task?.state === 'launch_started') {
    return status.localization_locked
      ? { label: '定位已锁定，尚未发送目标', message: '请核对地图位姿和底盘输出状态，再选择目标。', severity: 'info' as const }
      : { label: '节点已启动，等待重定位', message: '选取初始位姿并完成重定位后再发送目标。', severity: 'info' as const };
  }
  return {
    label: null,
    message: task?.message ?? '',
    severity: task?.state === 'failed' || task?.state === 'canceled' ? 'warning' as const
      : task?.state === 'succeeded' ? 'success' as const : 'info' as const,
  };
}

export function statusIsStale(lastUpdatedAt: number | null, error: string | null, now = Date.now()) {
  return Boolean(error) || lastUpdatedAt === null || now - lastUpdatedAt > 10_000;
}
