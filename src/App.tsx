import { useEffect, useRef, useState } from 'react';
import { A2uiSurface, type ReactCatalogComponent } from '@a2ui/react';
import type { SurfaceModel } from '@a2ui/web_core';
import { WildSimA2uiAgent } from './a2ui/simulationAgent';
import { SCENE_PROFILES } from './sim/profiles';
import { simRuntimeStore } from './sim/runtimeStore';
import { loadRun } from './sim/today';
import { TodayScenes } from './a2ui/components/TodayScenes';
import type { SceneId } from './sim/types';

const sceneQuery = new URLSearchParams(location.search).get('scene') as SceneId | null;
const runId = new URLSearchParams(location.search).get('run');
const initialScene: SceneId = sceneQuery && Object.hasOwn(SCENE_PROFILES, sceneQuery) ? sceneQuery : 'wild_A';
export default function App() {
  const [error, setError] = useState<string | null>(null);
  const [ready, setReady] = useState(false);
  const [activeSceneId, setActiveSceneId] = useState<SceneId>(initialScene);
  const [routeId,setRouteId]=useState('');
  const [surfaces, setSurfaces] = useState<Record<string, SurfaceModel<ReactCatalogComponent>>>({});
  const agentRef = useRef<WildSimA2uiAgent | null>(null);

  useEffect(() => {
    let cancelled = false;
    let rafId = 0;
    let subCreate: { unsubscribe(): void } | null = null;
    let subDel: { unsubscribe(): void } | null = null;
    let unsubFrame: (() => void) | null = null;

    loadRun(initialScene,runId)
      .then(({terrain,preset}) => {
        if (cancelled) return;
        const agent = new WildSimA2uiAgent(terrain,preset);
        if (cancelled) {
          agent.dispose();
          return;
        }
        agentRef.current = agent;
        setActiveSceneId(terrain.sceneId);
        setRouteId(agent.engine.getConfig().routeId);

        const syncMap = () => {
          const map: Record<string, SurfaceModel<ReactCatalogComponent>> = {};
          for (const [id, surf] of agent.processor.getSurfaces()) {
            map[id] = surf;
          }
          setSurfaces(map);
        };

        subCreate = agent.processor.onSurfaceCreated(syncMap);
        subDel = agent.processor.onSurfaceDeleted(syncMap);
        unsubFrame = simRuntimeStore.subscribeFrame(() => {
          const curId = simRuntimeStore.terrain?.sceneId;
          if (curId) setActiveSceneId(curId);
          setRouteId(agent.engine.getSnapshot().activeRoute?.route_id ?? '');
        });
        syncMap();
        setReady(true);

        let lastTime = performance.now();
        let lastA2uiSync = lastTime;

        const loop = (now: number) => {
          if (cancelled) return;
          const dt = (now - lastTime) / 1000;
          lastTime = now;

          const prevStatus = agent.engine.getSnapshot().status;
          if (prevStatus === 'running') {
            agent.engine.step(dt);
            simRuntimeStore.emitFrame();
            const nextStatus = agent.engine.getSnapshot().status;
            if (now - lastA2uiSync >= 90 || nextStatus !== prevStatus) {
              lastA2uiSync = now;
              agent.syncAllSurfaces(nextStatus !== prevStatus);
            }
          }
          rafId = requestAnimationFrame(loop);
        };
        rafId = requestAnimationFrame(loop);
      })
      .catch((err) => {
        if (!cancelled) {
          setError(err instanceof Error ? err.message : String(err));
        }
      });

    return () => {
      cancelled = true;
      cancelAnimationFrame(rafId);
      subCreate?.unsubscribe();
      subCreate = null;
      subDel?.unsubscribe();
      subDel = null;
      unsubFrame?.();
      unsubFrame = null;
      agentRef.current?.dispose();
      agentRef.current = null;
    };
  }, []);

  if (error) {
    return (
      <div className="loading-screen">
        <strong>场景加载失败</strong>
        <span>{error}</span>
        <a href="?scene=highlands_1km">返回 Highlands</a>
      </div>
    );
  }

  if (!ready) {
    return (
      <div className="loading-screen">
        <div className="spinner" />
        <strong>正在加载场景与导航任务…</strong>
        <span>{SCENE_PROFILES[initialScene].name} · 初始化 A2UI v1.0</span>
      </div>
    );
  }

  const sceneMeta = SCENE_PROFILES[activeSceneId] || SCENE_PROFILES.highlands_1km;

  return (
    <div className="app-shell">
      <header className="app-header">
        <div className="brand-group">
          <span className="brand-dot" />
          <span className="brand-title">野外具身导航与 3DGS 实景 RSI 自改进仿真平台</span>
          <TodayScenes active={activeSceneId}/>
        </div>
        <div className="header-meta">
          <span>
            当前实景: <strong>{sceneMeta.shortName}</strong>
          </span>
          <span>
            场地尺度:{' '}
            <strong>
              {sceneMeta.extentM[0]}×{sceneMeta.extentM[1]} m
            </strong>
          </span>
          <span>
            当前任务 <strong>{routeId}</strong>
          </span>
        </div>
      </header>

      <main className="workbench-body">
        <aside className="sidebar-left">
          {surfaces['control-surface'] && <A2uiSurface surface={surfaces['control-surface']} />}
        </aside>

        <section className="viewport-center">
          {surfaces['viewport-surface'] && <A2uiSurface surface={surfaces['viewport-surface']} />}
        </section>

        <aside className="sidebar-right">
          {surfaces['telemetry-surface'] && <A2uiSurface surface={surfaces['telemetry-surface']} />}
        </aside>
      </main>

      <footer className="protocol-footer">
        {surfaces['protocol-surface'] && <A2uiSurface surface={surfaces['protocol-surface']} />}
      </footer>
    </div>
  );
}
