import type { VizCloud } from '../types';

interface CachedMapPreview {
  cloud: VizCloud;
  modifiedAt?: number;
}

// 导航页与拓扑编辑页共享静态 PCD；地图版本变化时自动失效。
const cache = new Map<string, CachedMapPreview>();
const MAX_CACHED_MAPS = 4;
const MAX_CACHED_POINTS = 600000;
let cachedPoints = 0;

function remove(mapName: string): void {
  const entry = cache.get(mapName);
  if (entry) { cachedPoints -= entry.cloud.points.length; }
  cache.delete(mapName);
}

export function getCachedPreview(mapName: string, modifiedAt?: number): VizCloud | null {
  const entry = cache.get(mapName);
  if (!entry) { return null; }
  if (modifiedAt !== undefined && entry.modifiedAt !== modifiedAt) {
    remove(mapName);
    return null;
  }
  // 命中后移到末尾，优先淘汰最久未使用的地图。
  cache.delete(mapName);
  cache.set(mapName, entry);
  return entry.cloud;
}

export function setCachedPreview(mapName: string, cloud: VizCloud, modifiedAt?: number): void {
  remove(mapName);
  if (cloud.points.length > MAX_CACHED_POINTS) { return; }
  cache.set(mapName, { cloud, modifiedAt });
  cachedPoints += cloud.points.length;
  while (cache.size > MAX_CACHED_MAPS || cachedPoints > MAX_CACHED_POINTS) {
    const oldest = cache.keys().next().value;
    if (oldest === undefined) { break; }
    remove(oldest);
  }
}

export function clearCachedPreview(mapName: string): void {
  remove(mapName);
}

export function clearAllCachedPreviews(): void {
  cache.clear();
  cachedPoints = 0;
}
