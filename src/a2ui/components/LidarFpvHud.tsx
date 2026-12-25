import { useEffect, useRef } from 'react';
import { Radio } from 'lucide-react';
import type { LidarFrameOutput } from '../../sim/lidarScanner';

interface LidarFpvHudProps {
  visible: boolean;
  isFpv: boolean;
  frame: LidarFrameOutput | null;
  goalBearingRad: number | null;
  robotName: string;
  sceneIsSmall: boolean;
}

function fmtDist(val: number | undefined, maxR: number): string {
  if (val === undefined || !Number.isFinite(val)) return '--';
  if (val >= maxR - 0.1) return `>${maxR.toFixed(0)}m`;
  return `${val.toFixed(1)}m`;
}

function distClass(val: number | undefined, small: boolean): string {
  if (val === undefined) return 'clear';
  const red = small ? 1.4 : 3.2;
  const amber = small ? 3.2 : 7.5;
  if (val <= red) return 'danger';
  if (val <= amber) return 'warn';
  return 'clear';
}

export function LidarFpvHud({
  visible,
  isFpv,
  frame,
  goalBearingRad,
  robotName,
  sceneIsSmall,
}: LidarFpvHudProps) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);

  useEffect(() => {
    if (!visible || !frame) return;
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const size = 164;
    if (canvas.width !== size * dpr) {
      canvas.width = size * dpr;
      canvas.height = size * dpr;
    }
    ctx.save();
    ctx.scale(dpr, dpr);
    ctx.clearRect(0, 0, size, size);

    const cx = size / 2;
    const cy = size / 2;
    const R = size * 0.44;
    const maxR = frame.stats.maxRangeM;

    // Radar background disc
    const bg = ctx.createRadialGradient(cx, cy, 4, cx, cy, R);
    bg.addColorStop(0, 'rgba(14, 165, 233, 0.12)');
    bg.addColorStop(1, 'rgba(6, 11, 20, 0.92)');
    ctx.fillStyle = bg;
    ctx.beginPath();
    ctx.arc(cx, cy, R, 0, Math.PI * 2);
    ctx.fill();

    // Forward 62-degree FPV optical cone
    const halfFov = (31 * Math.PI) / 180;
    ctx.fillStyle = 'rgba(56, 189, 248, 0.14)';
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.arc(cx, cy, R, -Math.PI / 2 - halfFov, -Math.PI / 2 + halfFov);
    ctx.closePath();
    ctx.fill();

    // Concentric range rings
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.22)';
    ctx.lineWidth = 1;
    for (const frac of [0.33, 0.66, 1.0]) {
      ctx.beginPath();
      ctx.arc(cx, cy, R * frac, 0, Math.PI * 2);
      ctx.stroke();
    }

    // Crosshairs
    ctx.beginPath();
    ctx.moveTo(cx - R, cy);
    ctx.lineTo(cx + R, cy);
    ctx.moveTo(cx, cy - R);
    ctx.lineTo(cx, cy + R);
    ctx.stroke();

    // Active sweep wedge
    const sweepCanvasAng = -Math.PI / 2 - frame.stats.sweepAngleRad;
    ctx.strokeStyle = 'rgba(34, 211, 238, 0.72)';
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + Math.cos(sweepCanvasAng) * R, cy + Math.sin(sweepCanvasAng) * R);
    ctx.stroke();

    // Polar hits: local angleRad = 0 is forward (-Y in canvas), +CCW left (-X in canvas)
    for (const hit of frame.polarHits) {
      const rPx = Math.min(1, hit.distM / maxR) * R;
      const px = cx - Math.sin(hit.angleRad) * rPx;
      const py = cy - Math.cos(hit.angleRad) * rPx;
      if (hit.isObstacle) {
        ctx.fillStyle = hit.distM < (sceneIsSmall ? 1.5 : 3.5) ? '#fb7185' : '#fbbf24';
        ctx.fillRect(px - 1.5, py - 1.5, 3, 3);
      } else {
        ctx.fillStyle = 'rgba(34, 211, 238, 0.62)';
        ctx.fillRect(px - 0.9, py - 0.9, 1.8, 1.8);
      }
    }

    // Goal bearing triangle on outer rim
    if (goalBearingRad !== null && Number.isFinite(goalBearingRad)) {
      const gx = cx - Math.sin(goalBearingRad) * (R + 3);
      const gy = cy - Math.cos(goalBearingRad) * (R + 3);
      ctx.fillStyle = '#f43f5e';
      ctx.beginPath();
      ctx.arc(gx, gy, 3.6, 0, Math.PI * 2);
      ctx.fill();
    }

    // Ego robot center chevron
    ctx.fillStyle = '#38bdf8';
    ctx.beginPath();
    ctx.moveTo(cx, cy - 5);
    ctx.lineTo(cx + 3.8, cy + 4);
    ctx.lineTo(cx - 3.8, cy + 4);
    ctx.closePath();
    ctx.fill();

    // Range labels
    ctx.fillStyle = 'rgba(148, 163, 184, 0.78)';
    ctx.font = '9px ui-monospace, monospace';
    ctx.fillText('F', cx - 3, cy - R + 10);
    ctx.fillText(`${maxR.toFixed(0)}m`, cx + 3, cy - R + 10);

    ctx.restore();
  }, [visible, frame, goalBearingRad, sceneIsSmall]);

  if (!visible) return null;

  const stats = frame?.stats;
  const maxR = stats?.maxRangeM ?? (sceneIsSmall ? 14 : 28);

  return (
    <>
      {isFpv && (
        <div className="lidar-fpv-reticle" aria-hidden="true">
          <div className="fpv-top-tag">
            LIVOX MID-360 FPV ASSIST · {robotName} · FOV 62°
          </div>
          <div className="fpv-crosshair">
            <span className="ch-line h-left" />
            <span className="ch-line h-right" />
            <span className="ch-line v-top" />
            <span className="ch-dot" />
          </div>
          <div className="fpv-clearance-pill">
            前向净空{' '}
            <strong className={distClass(stats?.frontClearanceM, sceneIsSmall)}>
              {fmtDist(stats?.frontClearanceM, maxR)}
            </strong>{' '}
            · 最近障碍{' '}
            <strong className={distClass(stats?.nearestObstacleM, sceneIsSmall)}>
              {fmtDist(stats?.nearestObstacleM, maxR)}
            </strong>
          </div>
        </div>
      )}

      <div className="lidar-hud-card">
        <div className="lidar-hud-header">
          <span className="lidar-title">
            <Radio size={12} /> Livox Mid-360
          </span>
          <span className="lidar-pts">{stats?.pointCount ?? 0} pts</span>
        </div>
        <canvas ref={canvasRef} className="lidar-hud-canvas" />
        <div className="lidar-hud-metrics">
          <div>
            <span>左 L</span>
            <strong className={distClass(stats?.leftClearanceM, sceneIsSmall)}>
              {fmtDist(stats?.leftClearanceM, maxR)}
            </strong>
          </div>
          <div>
            <span>前 F</span>
            <strong className={distClass(stats?.frontClearanceM, sceneIsSmall)}>
              {fmtDist(stats?.frontClearanceM, maxR)}
            </strong>
          </div>
          <div>
            <span>右 R</span>
            <strong className={distClass(stats?.rightClearanceM, sceneIsSmall)}>
              {fmtDist(stats?.rightClearanceM, maxR)}
            </strong>
          </div>
        </div>
      </div>
    </>
  );
}
