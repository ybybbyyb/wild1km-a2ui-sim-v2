import { bindAgent } from './kosmo/agent';
import { stats } from './kosmo/tiles';
import { Monitor } from './kosmo/Monitor'
import { mapless, walkthrough } from './kosmo/scene';
import { useEffect, useRef, useState } from 'react';
import { A2uiSurface, type ReactCatalogComponent } from '@a2ui/react';
import type { SurfaceModel } from '@a2ui/web_core';
import { WildSimA2uiAgent } from './a2ui/simulationAgent';
import { SCENE_PROFILES } from './sim/profiles';
import { simRuntimeStore } from './sim/runtimeStore';
import { loadSceneTerrain } from './sim/terrainLoader';
import type { SceneId } from './sim/types';

declare global {
  interface Window {
    TronPadBridge?: {
      getBridgeUrl(): string;
      isLiveEnabled(): boolean;
      setConfig(url: string, enabled: boolean): void;
    };
  }
}

type WorkspaceTab = 'sim' | 'tron1b' | 'corridor';

const TRON_QUICK_PAGES: Array<{ label: string; path: string }> = [
  { label: '感知主台', path: '/tron1b/index.html' },
  { label: 'RGB-D 测距', path: '/tron1b/depth_range.html' },
  { label: '三后端对照', path: '/tron1b/backend_comparison.html' },
  { label: '轨迹预备', path: '/tron1b/navigation_prep.html' },
  { label: 'NavDP 预览', path: '/tron1b/navdp_preview.html' },
  { label: '分阶段判定', path: '/tron1b/motion_phases.html' },
  { label: '环境核查', path: '/tron1b/environment_report.html' },
  { label: '几何验收', path: '/tron1b/geometry_acceptance.html' },
  { label: '同步标定', path: '/tron1b/static_sync_report.html' },
  { label: '旋转诊断', path: '/tron1b/rotation_diagnosis.html' },
];

const BRIDGE_URL_STORAGE_KEY = 'wildisaac_bridge_url';
const BRIDGE_LIVE_STORAGE_KEY = 'wildisaac_bridge_live';

function getInitialTab(): WorkspaceTab {
  const raw = new URLSearchParams(location.search).get('tab');
  if (raw === 'tron1b' || raw === 'corridor' || raw === 'sim') {
    return raw;
  }
  return 'sim';
}

function getInitialBridgeUrl(): string {
  try {
    if (window.TronPadBridge) {
      return window.TronPadBridge.getBridgeUrl() || 'http://127.0.0.1:8765';
    }
    return localStorage.getItem(BRIDGE_URL_STORAGE_KEY) || 'http://127.0.0.1:8765';
  } catch {
    return 'http://127.0.0.1:8765';
  }
}

function getInitialBridgeLive(): boolean {
  try {
    if (window.TronPadBridge) {
      return window.TronPadBridge.isLiveEnabled();
    }
    const saved = localStorage.getItem(BRIDGE_LIVE_STORAGE_KEY);
    return saved === null ? true : saved === 'true';
  } catch {
    return true;
  }
}

const sceneQuery = new URLSearchParams(location.search).get('scene') as SceneId | null;
const initialScene: SceneId = sceneQuery && sceneQuery in SCENE_PROFILES ? sceneQuery : 'wild_A';

export default function App() {
  const [error, setError] = useState<string | null>(null);
  const [ready, setReady] = useState(false);
  const [activeSceneId, setActiveSceneId] = useState<SceneId>(initialScene);
  const [surfaces, setSurfaces] = useState<Record<string, SurfaceModel<ReactCatalogComponent>>>({});
  const [activeTab, setActiveTab] = useState<WorkspaceTab>(getInitialTab);
  const [tronPage, setTronPage] = useState<string>('/tron1b/index.html');
  const [iframeKey, setIframeKey] = useState<number>(0);
  const [bridgeOpen, setBridgeOpen] = useState<boolean>(false);
  const [bridgeUrl, setBridgeUrl] = useState<string>(getInitialBridgeUrl);
  const [bridgeLive, setBridgeLive] = useState<boolean>(getInitialBridgeLive);
  const agentRef = useRef<WildSimA2uiAgent | null>(null);
  const tronIframeRef = useRef<HTMLIFrameElement | null>(null);

  useEffect(() => {
    let cancelled = false;
    let rafId = 0;
    let unbindAgent: (() => void) | undefined;
    let subCreate: { unsubscribe(): void } | null = null;
    let subDel: { unsubscribe(): void } | null = null;
    let unsubFrame: (() => void) | null = null;

    loadSceneTerrain(initialScene)
      .then((terrain) => {
        if (cancelled) return;
        const agent = new WildSimA2uiAgent(terrain);
        if (cancelled) {
          agent.dispose();
          return;
        }
        agentRef.current = agent;
        setActiveSceneId(terrain.sceneId);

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
        });
        syncMap();
        setReady(true);
        if (window.kosmoAgent && terrain.sceneId === 'indoor_kosmo1124') {
          unbindAgent = bindAgent({
            engine: agent.engine, terrain, page: 'mapped',
            list: () => agent.engine.getAllRoutes().map(r => ({
              id: r.route_id, split: r.split, start: r.start_xyz, goal: r.goal_xyz
            })),
            selected: () => agent.engine.getConfig().routeId,
            select: id => agent.selectAgentRoute(id),
            renderStats: () => ({ ...stats }),
            sync: () => { simRuntimeStore.emitFrame(); agent.syncAllSurfaces(true); }
          });
        }

        let lastTime = performance.now();
        let lastA2uiSync = lastTime;

        const loop = (now: number) => {
          if (cancelled) return;
          const dt = (now - lastTime) / 1000;
          lastTime = now;

          const prevStatus = agent.engine.getSnapshot().status;
          if (prevStatus === 'running') {
            agent.engine.step(dt);
            agent.observeRunningFrame();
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
      unbindAgent?.();
      unsubFrame?.();
      unsubFrame = null;
      agentRef.current?.dispose();
      agentRef.current = null;
    };
  }, []);

  const handleSaveBridge = (nextLive: boolean) => {
    const cleaned = bridgeUrl.trim() || 'http://127.0.0.1:8765';
    setBridgeUrl(cleaned);
    setBridgeLive(nextLive);
    try {
      localStorage.setItem(BRIDGE_URL_STORAGE_KEY, cleaned);
      localStorage.setItem(BRIDGE_LIVE_STORAGE_KEY, String(nextLive));
    } catch {
      // Ignore storage errors
    }
    window.TronPadBridge?.setConfig(cleaned, nextLive);
    setBridgeOpen(false);
    setIframeKey((k) => k + 1);
  };

  if (error) {
    return (
      <div className="loading-screen">
        <strong>场景加载失败</strong>
        <span>{error}</span>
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
    <div className={'app-shell '+(location.protocol==='kosmo:'?'desktop-local':'')}>
      <header className="app-header">
        <div className="brand-group">
          <span className="brand-dot" />
          <span className="brand-title">WildIsaac × TRON1B · v2</span>
          <a className="brand-badge audit-link" href="/acceptance/dec20/index.html" target="_blank" rel="noopener noreferrer" title="查看 RSI 与 Isaac Sim 独立验收">A2UI v2.0 · LLM-RSI ↗</a>
        </div>

        <nav className="workspace-tabs" aria-label="工作台切换">
          <button
            type="button"
            className={`workspace-tab ${activeTab === 'sim' ? 'active' : ''}`}
            onClick={() => {
              setActiveTab('sim');
              setBridgeOpen(false);
            }}
          >
            WildIsaac A2UI 仿真台
          </button>
          <button
            type="button"
            className={`workspace-tab ${activeTab === 'tron1b' ? 'active' : ''}`}
            onClick={() => setActiveTab('tron1b')}
          >
            TRON1B / HarnessVLN 感知台
          </button>
          <button
            type="button"
            className={`workspace-tab ${activeTab === 'corridor' ? 'active' : ''}`}
            onClick={() => setActiveTab('corridor')}
          >
            Corridor A2UI 走廊采集台
          </button>
        </nav>

        <div className="header-meta">
          {activeTab === 'sim' ? (
            <>
              <span>
                实景: <strong>{sceneMeta.shortName}</strong>
              </span>
              <span>
                尺度:{' '}
                <strong>
                  {sceneMeta.extentM[0]}×{sceneMeta.extentM[1]} m
                </strong>
              </span>
              <span>
                任务: <strong>{sceneMeta.taskCount} 条 ({Object.keys(SCENE_PROFILES).length} 场景)</strong>
              </span>
            </>
          ) : (
            <div className="bridge-wrap">
              <span className="shadow-badge">SHADOW ONLY</span>
              <button
                type="button"
                className="bridge-btn"
                onClick={() => setBridgeOpen((prev) => !prev)}
              >
                桥接设置 ({bridgeLive ? '实时' : '离线'})
              </button>
              {bridgeOpen && (
                <div className="bridge-popover">
                  <div className="bridge-popover-title">实机传感器桥接 (只读代理)</div>
                  <input
                    type="text"
                    className="bridge-input"
                    value={bridgeUrl}
                    onChange={(e) => setBridgeUrl(e.target.value)}
                    placeholder="http://127.0.0.1:8765"
                  />
                  <div className="bridge-popover-row">
                    <button
                      type="button"
                      className="bridge-save-btn"
                      onClick={() => handleSaveBridge(true)}
                    >
                      保存并重连
                    </button>
                    <button
                      type="button"
                      className="bridge-mode-btn"
                      onClick={() => handleSaveBridge(!bridgeLive)}
                    >
                      {bridgeLive ? '切离线' : '开桥接'}
                    </button>
                  </div>
                </div>
              )}
            </div>
          )}
        </div>
      </header>

      {agentRef.current && activeTab==='sim' && activeSceneId==='indoor_kosmo1124' && <Monitor agent={agentRef.current}/>}
      <div className={`sim-workspace ${activeTab === 'sim' ? '' : 'is-hidden'}`}>
        <main className="workbench-body">
          <aside className="sidebar-left">
            {activeSceneId === 'indoor_kosmo1124' && (
              <nav style={{display:'flex',gap:14,padding:'6px 0 12px'}}>
                <a style={{color:'#7dd3fc'}} href={mapless('frontier')}>B · 无图观察</a>
                <a style={{color:'#99f6e4'}} href={walkthrough}>Solid 步行与调光</a>
              </nav>
            )}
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

      {activeTab === 'tron1b' && (
        <section className="tron-workspace">
          <div className="tron-subbar">
            <div className="tron-subbar-links">
              {TRON_QUICK_PAGES.map((p) => (
                <button
                  key={p.path}
                  type="button"
                  className={`tron-subbtn ${tronPage === p.path ? 'active' : ''}`}
                  onClick={() => {
                    setTronPage(p.path);
                    setIframeKey((k) => k + 1);
                  }}
                >
                  {p.label}
                </button>
              ))}
            </div>
            <button
              type="button"
              className="tron-subbtn reload"
              onClick={() => setIframeKey((k) => k + 1)}
            >
              刷新
            </button>
          </div>
          <iframe
            ref={tronIframeRef}
            key={`tron-${iframeKey}-${tronPage}`}
            className="embedded-workbench-frame"
            src={tronPage}
            title="TRON1B HarnessVLN 感知台"
            onLoad={() => {
              try {
                const p = tronIframeRef.current?.contentWindow?.location.pathname;
                if (p && p.startsWith('/tron1b/') && p !== tronPage) {
                  setTronPage(p);
                }
              } catch {
                // Ignore cross-origin checks
              }
            }}
          />
        </section>
      )}

      {activeTab === 'corridor' && (
        <section className="tron-workspace">
          <div className="tron-subbar">
            <span className="tron-subbar-note">
              TRON1A 走廊实时 SSH 感知流与重建采集台 · SHADOW ONLY · 支持离线预览与实机桥接
            </span>
            <div className="tron-subbar-actions">
              <button
                type="button"
                className="tron-subbtn"
                onClick={() => setBridgeOpen((prev) => !prev)}
              >
                桥接配置
              </button>
              <button
                type="button"
                className="tron-subbtn reload"
                onClick={() => setIframeKey((k) => k + 1)}
              >
                刷新
              </button>
            </div>
          </div>
          <iframe
            key={`corridor-${iframeKey}`}
            className="embedded-workbench-frame"
            src="/tron1b/corridor_a2ui.html"
            title="Corridor A2UI 走廊采集台"
          />
        </section>
      )}
    </div>
  );
}
