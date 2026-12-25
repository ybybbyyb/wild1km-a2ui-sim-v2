/** Independent horizontal fix in the scene's ENU frame, on the simulation clock. */
export interface GnssFix {
  xy: [number, number];
  stdM: number;
  timeSec: number;
}

export interface GnssStats {
  accepted: number;
  rejected: number;
  throttled: number;
  ageSec: number | null;
  correctionM: number;
  reason: string;
}

export function parseGnssFix(packet: Record<string, unknown>): GnssFix {
  if (packet.hardware_output_enabled !== false || packet.coord_frame !== 'ENU' ||
      packet.fix_valid !== true || !Array.isArray(packet.gnss_xy_m) ||
      packet.gnss_xy_m.length !== 2 || !packet.gnss_xy_m.every(Number.isFinite) ||
      typeof packet.std_m !== 'number' || typeof packet.sim_time_sec !== 'number') {
    throw new Error('GNSS 需要只读 ENU 有效定位、仿真时间与水平标准差');
  }
  // Project onto a narrow allowlist. In particular, never substitute a pose field.
  return { xy: [packet.gnss_xy_m[0], packet.gnss_xy_m[1]], stdM: packet.std_m, timeSec: packet.sim_time_sec };
}

type Sample = { t: number; x: number; y: number };
const maxAge = 0.5;
const interval = 2;

/** Match delayed fixes to the estimate at measurement time, never to a plant state. */
export class GnssFusion {
  private history: Sample[] = [];
  private lastFix = -Infinity;
  private lastUpdate = -Infinity;
  private stats: GnssStats = { accepted: 0, rejected: 0, throttled: 0, ageSec: null, correctionM: 0, reason: '' };

  record(t: number, x: number, y: number) {
    const h = this.history;
    if (h.length && h[h.length - 1].t === t) h.pop();
    h.push({ t, x, y });
    while (h.length > 2 && h[1].t < t - maxAge) h.shift();
  }

  getStats(now: number): GnssStats {
    return { ...this.stats, ageSec: this.stats.accepted ? Math.max(0, now - this.lastFix) : null };
  }

  ingest(fix: GnssFix, now: number, pose: readonly number[],
         correct: (xy: [number, number], stdM: number) => [number, number, number]) {
    const { xy, stdM, timeSec: t } = fix;
    const reject = (reason: string): false => {
      this.stats.rejected++;
      this.stats.reason = reason;
      return false;
    };
    if (!Array.isArray(xy) || xy.length !== 2 || !xy.every(Number.isFinite) ||
        !Number.isFinite(stdM) || stdM <= 0 || stdM > 1.5) return reject('定位精度不足');
    if (!Number.isFinite(t) || t < 0 || t <= this.lastFix || t > now + 1e-6 ||
        now - t > maxAge + 1e-6) return reject('时间无效或重复');
    if (now - this.lastUpdate < interval - 1e-6) {
      this.stats.throttled++;
      return 'throttled' as const;
    }
    this.record(now, pose[0], pose[1]);
    const h = this.history;
    if (t < h[0].t - 1e-6) return reject('缺少同步位姿');
    const i = h.findIndex(s => s.t >= Math.min(now, t));
    const b = h[i], a = h[Math.max(0, i - 1)];
    const f = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0;
    const dx = xy[0] - (a.x + (b.x - a.x) * f);
    const dy = xy[1] - (a.y + (b.y - a.y) * f);
    if (Math.hypot(dx, dy) > 8) return reject('异常跳变');
    const [x, y, yaw] = correct([pose[0] + dx, pose[1] + dy], stdM);
    this.lastFix = t;
    this.lastUpdate = now;
    this.stats.accepted++;
    this.stats.correctionM = Math.hypot(x - pose[0], y - pose[1]);
    this.stats.reason = '';
    this.history = [{ t: now, x, y }];
    return [x, y, yaw] as const;
  }
}
