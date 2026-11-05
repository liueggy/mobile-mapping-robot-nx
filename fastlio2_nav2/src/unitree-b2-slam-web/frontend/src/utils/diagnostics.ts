export const DEFAULT_ROBOT_PROFILE = 'diff_car';
export const ROBOT_PROFILES = [
  { value: 'diff_car', label: 'Diff_Car' },
  { value: 'g1', label: 'G1' }, { value: 'go2', label: 'Go2' }, { value: 'a2', label: 'A2' },
];
export const profileLabel = (value?: string | null): string =>
  ROBOT_PROFILES.find((item) => item.value === value)?.label ?? value ?? '未确认';
const states: Record<string, string> = {
  NORMAL: '正常', PROTECTIVE_STOP: '保护停车', FAULT_LOCKED: '故障锁定', RECOVERING: '恢复检查',
  INACTIVE: '未处于恢复阶段', STOP_OBSERVE: '停车观察', RECOVERY_CHECK: '恢复条件检查',
  HEALTHY: '健康', UNKNOWN: '未知', WARNING: '警告', SUSPECT: '待确认', HARD_FAULT: '硬故障', STALE: '已过期',
  idle: '空闲', stopped: '已停止', sent: '目标已发送', moving: '行驶中', paused: '已暂停',
  blocked_waiting: '遇障等待', blocked_failed: '等待障碍超时', failed: '执行失败',
  canceled: '已取消', succeeded: '已到达', launch_started: '节点已启动，等待重定位',
};
export const stateLabel = (value: string): string => states[value] ?? value;
export const evidenceLabel: Record<string, string> = {
  Q: '定位质量', C: '位姿连续性', G: '路径几何', P: '执行进度', O: '障碍检测', H: '系统输入',
};
export function apiError(error: unknown): Error {
  const source = error as { response?: {status?: number; data?: {detail?: unknown; diagnostic?: {message?: string; trace_id?: string}}}; message?: string };
  const response = source?.response;
  const diagnostic = response?.data?.diagnostic;
  const detail = response?.data?.detail;
  let message: string;
  if (diagnostic?.message) {
    message = diagnostic.message + (diagnostic.trace_id ? '（诊断编号：' + diagnostic.trace_id + '）' : '');
  } else if (typeof detail === 'string' && /[\u4e00-\u9fff]/.test(detail)) {
    message = detail;
  } else if (!response) {
    message = '无法连接NX后端，请检查网络、后端服务和地址设置。';
  } else {
    message = '请求未完成（HTTP ' + String(response.status ?? '未知') + '），请查看后端日志中的原始原因。';
  }
  // Retain the original transport evidence without exposing it in the short operator message.
  const localized = new Error(message) as Error & { originalError?: unknown };
  localized.originalError = error;
  return localized;
}
