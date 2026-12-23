import type { RsiSimulationEngine } from '../sim/rsiEngine';
import type { TerrainData } from '../sim/types';
import { isTerrainValidCell, sampleTerrainHeight, sampleTerrainSlopeDeg } from '../sim/terrainLoader';
import { groundIndex } from '../sim/kosmoGround';
import { queryTrenchCell } from '../sim/trenchPhysics';
import { sweptCollision } from '../sim/collision';

declare global {
  interface Window {
    kosmoAgent?: { isolated: boolean; listen(fn: (args: string[]) => unknown): () => void };
  }
}

// Only isolated sessions can skip idle GPU work. A capture requests fresh frames.
let framesRequested = 3;
let lastDraw = 0;
export function skipAgentDraw(now: number, running: boolean) {
  if (!window.kosmoAgent?.isolated) return false;
  if (framesRequested <= 0 && now - lastDraw < (running ? 100 : 1000)) return true;
  framesRequested = Math.max(0, framesRequested - 1);
  lastDraw = now;
  return false;
}

interface View {
  engine: RsiSimulationEngine;
  terrain: TerrainData;
  page: 'mapped' | 'trench';
  list(): { id: string }[];
  selected(): string;
  select(id: string): void;
  sync(): void;
  renderStats?(): { meshReady: boolean };
}

function number(value: string, min: number, max: number, integer = false) {
  const n = Number(value);
  if (!value.trim() || !Number.isFinite(n) || n < min || n > max || (integer && !Number.isInteger(n))) {
    throw Error('Expected ' + (integer ? 'integer ' : '') + 'in [' + min + ', ' + max + ']');
  }
  return n;
}

export function bindAgent(view: View) {
  const { engine, terrain, page } = view;
  function status() {
    const s = engine.getSnapshot();
    const c = engine.getConfig();
    return {
      page, id: page === 'mapped' && c.customGoal ? 'custom' : view.selected(),
      customGoal: c.customGoal, isolated: window.kosmoAgent?.isolated, scene: c.sceneId, seed: terrain.tasks.seed, robot: c.robotId,
      slam: c.slamId, mapping: c.mappingId, controller: c.rsiNavModuleId, backend: s.rsiNavState.activeBackend,
      speed: c.speedMultiplier, camera: c.cameraMode, forcedDrive: c.forcedDrive ?? null,
      status: s.status, outcome: s.outcome, message: s.statusMessage, stepCount: s.stepCount,
      simTimeSec: s.simTimeSec, poseGt: s.poseGt, velocityMps: s.velocityMps, pathLengthM: s.pathLengthM,
      remainingDistM: s.remainingDistM, collisionCount: s.collisionCount, contactEventCount: s.contactEventCount,
      gateBlockCount: s.gateBlockCount, maxPenetrationM: s.maxPenetrationM,
      physics: s.physicsEngine, trench: s.trenchTelemetry ?? null, render: view.renderStats?.()
    };
  }
  return window.kosmoAgent?.listen(([cmd, ...args]) => {
    if (engine.getConfig().sceneId !== terrain.sceneId) throw Error('UNSUPPORTED_SCENE');
    const check = (count = 0) => { if (args.length !== count) throw Error('Unexpected argument count'); };
    switch (cmd) {
      case 'status': check(); return status();
      case 'list': check(); return view.list();
      case 'plan': check(); return engine.getSnapshot().plannedPath;
      case 'track': check(); return engine.getSnapshot().gtPath;
      case 'frame': {
        const until = performance.now() + 15000;
        framesRequested = 3;
        return new Promise((resolve, reject) => {
          function wait() {
            if (performance.now() > until) return reject(Error('MESH_NOT_READY'));
            if (view.renderStats && !view.renderStats().meshReady) return requestAnimationFrame(wait);
            framesRequested = 3;
            requestAnimationFrame(() => requestAnimationFrame(() => resolve(true)));
          }
          wait();
        });
      }
      case 'route':
      case 'probe':
      case 'sweep': {
        if (cmd === 'route') {
          if (page !== 'mapped' || !window.kosmoAgent?.isolated) throw Error('Use isolated mapped mode');
          if (args.length === 5 && !['plan','straight'].includes(args[4])) throw Error('Expected plan|straight');
          if (args.length !== 5) check(4);
        } else check(cmd === 'probe' ? 2 : 4);
        const [x,y,x1,y1] = args.slice(0,4).map((v,i) => i%2
          ? number(v,terrain.minY,terrain.maxY) : number(v,terrain.minX,terrain.maxX));
        if (cmd === 'route') {
          if (!isTerrainValidCell(terrain,x,y) || !isTerrainValidCell(terrain,x1,y1) || Math.hypot(x1-x,y1-y)<.01) {
            throw Error('INVALID_ENDPOINT');
          }
          engine.updateConfig({customGoal:[x1,y1], forcedDrive:args[4] === 'straight'
            ? { vMps:.65, wRadps:0, bypassEdgeGuard:false } : null});
          engine.setCustomStartPose([x,y,Math.atan2(y1-y,x1-x)]);
          break;
        }
        if (cmd === 'sweep') {
          // Keep the full scene's first contact separate from per-part diagnostics.
          const vehicleParts = terrain.obstacles.filter(o => o.parkedVehicle).flatMap(o => {
            const hit = sweptCollision(terrain,[],x,y,x1,y1,.25,{
              bodyHeightM:.60, staticObstacles:[o], ignoreStation:true
            });
            return hit ? [{ center:[o.x,o.y], size:o.sizeXY, ...hit }] : [];
          }).sort((a,b) => a.fraction - b.fraction);
          return { radiusM:.25, bodyHeightM:.60, vehicleParts,
            hit:sweptCollision(terrain,[],x,y,x1,y1,.25,{bodyHeightM:.60}) };
        }
        const field = terrain.trenchSupport?.siteGround;
        const k = field ? groundIndex(field,x,y) : -1;
        const col = Math.round((x - terrain.minX) / terrain.stepX);
        const row = Math.round((y - terrain.minY) / terrain.stepY);
        return { x, y, heightM: sampleTerrainHeight(terrain,x,y), slopeDeg: sampleTerrainSlopeDeg(terrain,x,y),
          valid: isTerrainValidCell(terrain,x,y),
          gridValid: terrain.validCells ? terrain.validCells[row * terrain.cols + col] === 1 : null,
          edgeClearanceCm: field && k >= 0 ? field.clearance[k] : null,
          routeCell: field?.routeCells && k >= 0 ? !!(field.routeCells[k >> 3] & (1 << (k & 7))) : null,
          cell: terrain.trenchSupport ? queryTrenchCell(terrain.trenchSupport,x,y) : null };
      }
      case 'select':
        check(1);
        if (!view.list().some(item => item.id === args[0])) throw Error('UNKNOWN_SELECTION');
        view.select(args[0]);
        break;
      case 'reset': check(); engine.resetSimulation(); break;
      case 'pause': check(); engine.pause(); break;
      case 'play':
      case 'step':
      case 'run': {
        if (cmd === 'play') check();
        if (args.length > 2) throw Error('Expected [steps] [dtMs]');
        const limit = number(args[0] ?? (cmd === 'run' ? '6000' : '1'), 1, 6000, true);
        const dt = number(args[1] ?? (page === 'mapped' ? '50' : '20'), 5, 100, true);
        const state = engine.getSnapshot().status;
        if (state === 'ready' || state === 'paused') engine.start();
        if (cmd !== 'play') {
          const dtSec = dt / 1000 / engine.getConfig().speedMultiplier;
          for (let i = 0; i < limit && engine.getSnapshot().status === 'running'; i++) engine.step(dtSec);
          engine.pause();
        }
        break;
      }
      default: throw Error('UNKNOWN_COMMAND');
    }
    framesRequested = 3;
    view.sync();
    return status();
  });
}
