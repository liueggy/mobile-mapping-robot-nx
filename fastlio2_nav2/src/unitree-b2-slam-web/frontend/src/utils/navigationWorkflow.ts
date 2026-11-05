export interface WorkflowInput {
  mapSelected: boolean;
  nodesRunning: boolean;
  localized: boolean;
  outputEnabled: boolean | null;
  taskActive: boolean;
}

export function navigationBlockReason(input: WorkflowInput): string | null {
  if (!input.mapSelected) return '请先选择地图';
  if (!input.nodesRunning) return '请先启动导航节点';
  if (!input.localized) return '请先完成重定位并确认锁定';
  if (input.outputEnabled === null) return '底盘输出状态未知，请等待状态更新';
  if (!input.outputEnabled) return '底盘输出已停止，请核对现场后恢复速度';
  if (input.taskActive) return '已有任务执行中，请等待完成或停止原任务';
  return null;
}
