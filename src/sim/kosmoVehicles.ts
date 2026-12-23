import type { ObstacleInstance } from './types';

// Static parked poses from kosmo1124-articulated-vehicles/assets/vehicle_manifests.json.
// Local coordinates are forward, up, right. Crane wheel half-widths bound the
// WheelSpin_* GLB primitives about their hubs. All lengths in metres.
export function kosmoVehicleObstacles(): ObstacleInstance[] {
  const parts: ObstacleInstance[] = [];
  function mount(parkedVehicle: string, x0: number, y0: number, z0: number, yaw: number) {
    const c = Math.cos(yaw), s = Math.sin(yaw);
    return (forward: number, up: number, right: number,
            length: number, height: number, width: number) => {
      const z = z0 + up - height / 2;
      parts.push({
        parkedVehicle, kind: 'rigid_entity', collidable: true, scale: 1, yaw,
        x: x0 + c * forward + s * right, y: y0 + s * forward - c * right, z,
        sizeXY: [length, width], radius: Math.hypot(length, width) / 2,
        zRange: [z, z + height],
      });
    };
  }
  const crane = mount('吊车', 5.94693, -2.94374, -0.0691, 0.040291);
  const trike = mount('三轮车', -14.18644, -22.93699, -0.07116, -0.278746);
  for (const [x, y, z, r, width] of [
    [5.3448, .5413, -.9814, .5395, .55], [5.3768, .5457, .9827, .5426, .55],
    [.7422, .538, -.9373, .5404, .68], [.7427, .5276, .9291, .5422, .68],
    [-.6049, .5475, -.9319, .5399, .68], [-.6017, .5459, .9331, .5414, .68],
  ]) crane(x, y, z, 2*r, 2*r, width);
  trike(2.07272, .30677, -.0319, .5296, .5296, .2171);
  trike(.00147, .261, -.4524, .522, .522, .1936);
  trike(.00586, .26819, .45243, .522, .522, .1936);
  crane(2.0436, 1.5331, -.0149, 11.8759, 2.7606, 3.104);
  trike(.5601, .7564, -.0081, 2.8802, 1.2572, 1.281);
  return parts;
}

// The grid stores samples at cell centres. Also mark each hub's nearest
// sample so a narrow tyre cannot disappear between samples. Continuous
// edge sweeps handle the robot radius and sub-cell obstacle boundaries.
export function markVehicleCells(mask: Uint8Array, grid: {
  rows: number; cols: number; minX: number; minY: number; stepX: number; stepY: number;
}, parts: ObstacleInstance[]) {
  const { rows, cols, minX, minY, stepX, stepY } = grid;
  for (const part of parts) {
    const [length, width] = part.sizeXY!;
    const c = Math.cos(part.yaw), s = Math.sin(part.yaw);
    const col = Math.round((part.x - minX) / stepX);
    const row = Math.round((part.y - minY) / stepY);
    if (col >= 0 && col < cols && row >= 0 && row < rows) mask[row * cols + col] = 0;
    for (let j = 0; j < rows; j++) {
      const y = minY + j * stepY - part.y;
      if (Math.abs(y) > part.radius) continue;
      for (let i = 0; i < cols; i++) {
        const x = minX + i * stepX - part.x;
        if (Math.abs(c*x+s*y) <= length/2 && Math.abs(c*y-s*x) <= width/2)
          mask[j * cols + i] = 0;
      }
    }
  }
}
