import type {RsiSimulationEngine} from './rsiEngine';
import {obstacleDistanceXY} from './collision';

// North-up. Only use the active navigation patch and its own coverage records.
export function localLayers(engine:RsiSimulationEngine) {
  const local=engine.getLocalObservations();
  if (!local) return;
  const {patch, memory}=local;
  const {cols,rows,stepX,stepY,minX,minY,validCells,slopesDeg}=patch;
  const cells=new Uint8Array(cols*rows);
  const slope=new Float32Array(cells.length);
  for (let i=0;i<cells.length;i++) {
    if (!validCells?.[i]) continue;
    const x=minX+(i%cols)*stepX,y=minY+Math.floor(i/cols)*stepY;
    const occupied=patch.obstacles.some(o=>o.collidable && obstacleDistanceXY(o,x,y)<=0);
    cells[i]=occupied ? 2 : memory?.hasFineCoverage(x,y) ? 3 : 1;
    slope[i]=slopesDeg[i];
  }
  return {cells,cols,rows,slope,stepX,stepY,minX,minY,hasMemory:!!memory};
}
