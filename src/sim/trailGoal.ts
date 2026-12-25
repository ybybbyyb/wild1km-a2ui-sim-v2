import { getRobotBodyHeightM, getRobotCollisionRadius, sweptCollision } from './collision';
import { ROBOT_PROFILES } from './profiles';
import { isTerrainValidCell, sampleTerrainSlopeDeg } from './terrainLoader';
import type { RobotId, TerrainData } from './types';

// Input validation only. The online controller never receives these map cells.
export function goalError(t:TerrainData, id:RobotId, x:number, y:number) {
  const radius = getRobotCollisionRadius(id,t);
  if (!Number.isFinite(x+y) || x<t.minX+radius || y<t.minY+radius || x>t.maxX-radius || y>t.maxY-radius ||
      !isTerrainValidCell(t,x,y)) return '目标超出有效区域';
  const slope=sampleTerrainSlopeDeg(t,x,y), limit=ROBOT_PROFILES[id].maxSlopeDeg;
  if (!Number.isFinite(slope)) return '区域缺少有效坡度';
  if (slope>limit) return '坡度 '+slope.toFixed(1)+'° 超过上限 '+limit+'°';
  const hit=sweptCollision(t,[],x,y,x,y,radius,{ignoreDynamic:true,bodyHeightM:getRobotBodyHeightM(id)});
  return hit ? '目标碰撞 · '+hit.label : '';
}
