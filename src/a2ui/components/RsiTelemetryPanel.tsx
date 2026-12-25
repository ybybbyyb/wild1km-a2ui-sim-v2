import { useMemo } from 'react';
import { createComponentImplementation } from '@a2ui/react';
import { CommonSchemas } from '@a2ui/web_core/v1_0';
import { z } from 'zod';
import { Activity, ShieldCheck, Brain, GitBranch, Zap, Cpu, Server, Layers } from 'lucide-react';
import { describeLocalization, LIVE_SOURCE_DESCRIPTION, SLAM_PROFILES, formatBackendLabel, RSI_NAV_PROFILES } from '../../sim/profiles';
import { simRuntimeStore } from '../../sim/runtimeStore';
import type {
  RsiGenerationRecord,
  RsiNavRuntimeState,
  SimSnapshot, SlamId, TelemetryPoint,
} from '../../sim/types';

interface Isaac45SceneSummary {
  scene_tag: string;
  usdc: string;
  git_commit: string;
  gates_passed: number;
  gates_total: number;
  g7_mismatch_ratio: number;
  isaac45_gpu_closed_loop: {
    passed: boolean;
    device: string;
    num_envs: number;
    steps_50hz: number;
    safe_clearance_range_m: [number, number];
    safe_up_min: number;
    ray_valid_min: number;
    low_vis_self_hits: number;
    boulder_blocked: boolean;
    boulder_contact_peak_N: number;
    boulder_bypass_cleared: boolean;
    boulder_bypass_steer_ticks: number;
    physx_warnings: number;
  };
}

interface CampaignItem {
  campaignId: string;
  timestamp: string;
  totalRolloutSteps: number;
  elapsedSec: number;
  config: {
    sceneId: string;
    sceneName: string;
    robotId: string;
    slamId: string;
    rsiNavModuleId: string;
    moduleName: string;
    asyncLatencyNoise: boolean;
    dynamicObstacles: boolean;
    generationsRequested: number;
  };
  stats: {
    promotedCount: number;
    rejectedCount: number;
    cegisRepairs: number;
  };
  final: {
    versionLabel: string;
    policyHash: string;
    confirm: {
      successRate: number;
      meanSpl: number;
      collisions: number;
    };
  };
  deltas: {
    devDeltaSr: number;
    devDeltaSpl: number;
    devDeltaTimeSec: number;
    protDeltaSpl: number;
    confirmDeltaSr: number;
    confirmDeltaSpl: number;
    confirmDeltaTimeSec: number;
    confirmDeltaCollisions: number;
  };
}

export const RsiTelemetryPanelApi = {
  name: 'RsiTelemetryPanel',
  schema: z.object({
    ateM: CommonSchemas.DynamicNumber,
    rpeM: CommonSchemas.DynamicNumber,
    spl: CommonSchemas.DynamicNumber,
    remainingDistM: CommonSchemas.DynamicNumber,
    currentSlopeDeg: CommonSchemas.DynamicNumber,
    groundClearanceM: CommonSchemas.DynamicNumber,
    validScanPct: CommonSchemas.DynamicNumber,
    reviewCount: CommonSchemas.DynamicNumber,
    gateBlockCount: CommonSchemas.DynamicNumber,
    collisionCount: CommonSchemas.DynamicNumber,
    contactEventCount: CommonSchemas.DynamicNumber.optional(),
    maxPenetrationM: CommonSchemas.DynamicNumber.optional(),
    outcome: CommonSchemas.DynamicString.optional(),
    memoryWrittenCount: CommonSchemas.DynamicNumber,
    memoryProtectedCount: CommonSchemas.DynamicNumber,
    memoryRevokedCount: CommonSchemas.DynamicNumber,
    activePolicyVersion: CommonSchemas.DynamicString,
    statusMessage: CommonSchemas.DynamicString,
    historyJson: CommonSchemas.DynamicString,
    ledgerJson: CommonSchemas.DynamicString,
    perceptionJson: CommonSchemas.DynamicString.optional(),
    rsiNavStateJson: CommonSchemas.DynamicString,
    currentSceneId: CommonSchemas.DynamicString.optional(),
    isaac45RefEnabled: CommonSchemas.DynamicBoolean.optional(),
    isaac45Json: CommonSchemas.DynamicString.optional(),
    campaignsJson: CommonSchemas.DynamicString.optional(),
    progress: CommonSchemas.DynamicString.optional(),
    onTriggerRsi: CommonSchemas.Action,
    weight: z.number().optional(),
  }),
};

function Sparkline({ points }: { points: TelemetryPoint[] }) {
  const { atePath, clearPath, maxAte } = useMemo(() => {
    if (points.length < 2) {
      return { atePath: 'M 0 36 L 260 36', clearPath: 'M 0 22 L 260 22', maxAte: 0.5 };
    }
    const w = 260;
    const h = 44;
    const mAte = Math.max(0.4, ...points.map((p) => p.ateM));
    const toX = (i: number) => (i / Math.max(1, points.length - 1)) * w;
    const atePts = points
      .map((p, i) => `${i === 0 ? 'M' : 'L'} ${toX(i).toFixed(1)} ${(h - (p.ateM / mAte) * (h - 6) - 3).toFixed(1)}`)
      .join(' ');
    const clrPts = points
      .map((p, i) => `${i === 0 ? 'M' : 'L'} ${toX(i).toFixed(1)} ${(h - (Math.min(0.85, p.clearanceM) / 0.85) * (h - 6) - 3).toFixed(1)}`)
      .join(' ');
    return { atePath: atePts, clearPath: clrPts, maxAte: mAte };
  }, [points]);

  return (
    <div className="spark-box">
      <div className="spark-header">
        <span>ATE 轨迹误差 & 离地高度时序</span>
        <span className="spark-scale">峰值 {maxAte.toFixed(2)}m</span>
      </div>
      <svg viewBox="0 0 260 44" className="spark-svg">
        <line x1="0" y1="22" x2="260" y2="22" stroke="#1e293b" strokeDasharray="3 3" />
        <path d={clearPath} fill="none" stroke="#34d399" strokeWidth="1.4" opacity="0.7" />
        <path d={atePath} fill="none" stroke="#fbbf24" strokeWidth="1.8" />
      </svg>
      <div className="spark-legend">
        <span><i className="dot slam" /> ATE 漂移</span>
        <span><i className="dot gt" /> 机身离地</span>
      </div>
    </div>
  );
}

export const RsiTelemetryPanel = createComponentImplementation(
  RsiTelemetryPanelApi,
  ({ props }) => {
    const history: TelemetryPoint[] = useMemo(() => {
      try {
        return JSON.parse(props.historyJson || '[]');
      } catch {
        return [];
      }
    }, [props.historyJson]);

    const ledger: RsiGenerationRecord[] = useMemo(() => {
      try {
        return JSON.parse(props.ledgerJson || '[]');
      } catch {
        return [];
      }
    }, [props.ledgerJson]);

    const rsiNav: RsiNavRuntimeState | null = useMemo(() => {
      try {
        return props.rsiNavStateJson ? (JSON.parse(props.rsiNavStateJson) as RsiNavRuntimeState) : null;
      } catch {
        return null;
      }
    }, [props.rsiNavStateJson]);

    const chain = useMemo(() => JSON.parse(props.perceptionJson || '{}') as
      Pick<SimSnapshot, 'liveStream' | 'liveSource' | 'perception'> & { slamId?: SlamId; online?: boolean; estimated?: boolean; station?: boolean },
      [props.perceptionJson]);
    const source = SLAM_PROFILES[chain.slamId ?? 'glam_submap_1km'];
    const { liveStream: ws, liveSource, perception: map } = chain;
    const coverage = map?.coverage;
    const ev = rsiNav?.evidence;
    const mode = liveSource ? liveSource === 'replay' ? 'C · 本地自检回放' : 'C · WS 外部实流' :
      source.mode === 'real_backend' ? 'B · 浏览器在线滤波 / 子图 SLAM' : 'A · 漂移噪声模拟';
    const rsiNavProfile = rsiNav ? RSI_NAV_PROFILES[rsiNav.moduleId] : null;

    const isaac45Map: Record<string, Isaac45SceneSummary> = useMemo(() => {
      try {
        return props.isaac45Json ? (JSON.parse(props.isaac45Json) as Record<string, Isaac45SceneSummary>) : {};
      } catch {
        return {};
      }
    }, [props.isaac45Json]);

    const campaigns: CampaignItem[] = useMemo(() => {
      try {
        return props.campaignsJson ? (JSON.parse(props.campaignsJson) as CampaignItem[]) : [];
      } catch {
        return [];
      }
    }, [props.campaignsJson]);

    const isaac45Current = props.currentSceneId ? isaac45Map[props.currentSceneId] : undefined;

    return (
      <div className="telemetry-panel">
        <div className="panel-section-title">
          <Activity size={14} /> 实时定位与导航遥测
        </div>

        <section className="sensor-chain" aria-label="当前生效感知与导航链路">
          <strong>当前生效感知 → 定位 → 底层导航链路</strong>
          <div className="chain-source">{mode} · {liveSource ? 'base_link LiDAR' : source.shortName.split(' [')[0]}</div>
          <div>{liveSource ? LIVE_SOURCE_DESCRIPTION : describeLocalization(source)}</div>
          {!liveSource && <div>浏览器仿真 · 外部 ROS 模块未接入</div>}
          {chain.station && !liveSource && <div>站区规划保留原围栏和设备禁入约束</div>}
          {chain.estimated && !liveSource && <div>EVORA 地表与滑移 · 仿真估计</div>}
          <div>→ {chain.online ? 'OnlinePerception 局部补丁' : '预载场景底图'}{chain.online && map &&
            <> · 机体系 {map.bodyPointCount} 点 · {map.activeCells} 活跃栅格 · {map.obstacleCount} 个障碍框
              {map.gate !== 'off' && <> · 深度门控 {map.gate}</>}</>}</div>
          {map?.submaps && <div>子图活跃 {map.submaps.activeSubmapCount} · 归档 {map.submaps.archivedSubmapCount} · 恢复 {map.submaps.totalRevisitRestores}</div>}
          {map?.gnss && <div>GNSS · {map.gnss.ageSec == null ? '等待独立定位' :
            (map.gnss.ageSec > 5 ? '信号中断' : '已融合') + ' · 上次 ' + map.gnss.ageSec.toFixed(1) + ' s 前'}
            {' · 纠偏 '}{map.gnss.accepted} 次 · 最近 {map.gnss.correctionM.toFixed(2)} m · 拒 {map.gnss.rejected}
            {map.gnss.reason && ' · ' + map.gnss.reason}</div>}
          {coverage && <div>CoReMem · 4 m 粗网 {(coverage.coarseCoverageRatio * 100).toFixed(3)}% ({coverage.coarseCells})
            · 1 m 细网 {(coverage.fineCoverageRatio * 100).toFixed(3)}% ({coverage.fineCells}) · 持久目标 {coverage.semanticTargets}</div>}
          {ev && <div>EVORA Boost +{ev.travSigmaBoost.toFixed(3)} · 不确定性 {ev.epistemicUncertainty.toFixed(2)} · 风险 {ev.aleatoricRisk.toFixed(2)}
            {ev.isFalseObstacle && ' · 高草可通行'}</div>}
          {rsiNav && <strong>→ 第 4 栏 {formatBackendLabel(rsiNav.activeBackend)}<br />
            v {(rsiNav.chosenV ?? 0).toFixed(2)} m/s　ω {(rsiNav.chosenW ?? 0).toFixed(2)} rad/s</strong>}
          {ws && <div className="chain-lwir">热红外 LWIR · {ws.latestLwir ? <>
            {ws.connected ? '最近接收' : '自检回放'} #{ws.latestLwir.frameId} · {ws.latestLwir.width}×{ws.latestLwir.height}
            {' · '}{ws.latestLwir.encoding} · {ws.latestLwir.min_temp_c.toFixed(1)}～{ws.latestLwir.max_temp_c.toFixed(1)} °C
          </> : '等待输入'}</div>}
          {ws && <div className="chain-stream">WS {ws.connected ? '已连接' : '未连接'} · 收 {ws.receivedPackets} / 拒 {ws.rejectedPackets}
            · 帧内最大偏移 {ws.maxSensorSkewMs.toFixed(2)} ms · 只读
            {ws.lastError && <div role="alert">{ws.lastError}</div>}</div>}
        </section>
        <div className="status-banner">{props.statusMessage}</div>

        <div className="kpi-grid">
          <div className="kpi-card">
            <span className="kpi-label">SLAM ATE</span>
            <span className="kpi-value amber">{liveSource ? '—' : (props.ateM ?? 0).toFixed(3) + ' m'}</span>
          </div>
          <div className="kpi-card">
            <span className="kpi-label">逐帧 RPE</span>
            <span className="kpi-value cyan">{liveSource ? '—' : (props.rpeM ?? 0).toFixed(3) + ' m'}</span>
          </div>
          <div className="kpi-card">
            <span className="kpi-label">当前坡度</span>
            <span className="kpi-value">{(props.currentSlopeDeg ?? 0).toFixed(1)}°</span>
          </div>
          <div className="kpi-card">
            <span className="kpi-label">离地高度</span>
            <span className="kpi-value emerald">{(props.groundClearanceM ?? 0).toFixed(3)} m</span>
          </div>
          <div className="kpi-card">
            <span className="kpi-label">射线有效率</span>
            <span className="kpi-value emerald">{(props.validScanPct ?? 100).toFixed(1)}%</span>
          </div>
          <div className="kpi-card">
            <span className="kpi-label">SPL / 余距</span>
            <span className="kpi-value">
              {(props.spl ?? 0).toFixed(2)} / {(props.remainingDistM ?? 0).toFixed(1)}m
            </span>
          </div>
        </div>

        <Sparkline points={history} />

        <div className="panel-section-title">
          <ShieldCheck size={14} /> 安全门控与可逆空间记忆
        </div>
        <div className="gate-stats">
          <div>
            <span>门控复核</span>
            <strong>{props.reviewCount ?? 0}</strong>
          </div>
          <div>
            <span>安全拦截</span>
            <strong>{props.gateBlockCount ?? 0}</strong>
          </div>
          <div>
            <span>碰撞计数</span>
            <strong className={(props.collisionCount ?? 0) > 0 ? 'crimson' : 'emerald'}>
              {props.collisionCount ?? 0}
            </strong>
          </div>
          {(props.contactEventCount ?? 0) > 0 && (
            <div>
              <span>接触事件 / 最大穿透</span>
              <strong className="crimson">
                {props.contactEventCount} 次 · {(props.maxPenetrationM ?? 0).toFixed(3)} m
              </strong>
            </div>
          )}
        </div>

        <div className="memory-stats">
          <span>
            <Brain size={12} /> 写入 {props.memoryWrittenCount ?? 0}
          </span>
          <span>掠射保护 {props.memoryProtectedCount ?? 0}</span>
          <span>自动撤回 {props.memoryRevokedCount ?? 0}</span>
        </div>

        <div className="panel-section-title">
          <Cpu size={14} /> RSI 底层导航内核 (FieldHarness)
        </div>
        {rsiNav?.enabled && rsiNavProfile ? (
          <div className="rsi-nav-box">
            <div className="rsi-nav-head">
              <span className="rsi-nav-name" style={{ color: rsiNavProfile.accentColor }}>
                {rsiNavProfile.shortName}
              </span>
              <span className="rsi-nav-tier">{rsiNavProfile.tier}</span>
            </div>

            <div className="rsi-nav-grid">
              <div className="rsi-nav-cell">
                <span>底层执行器</span>
                <strong>{formatBackendLabel(rsiNav.activeBackend)}</strong>
              </div>
              <div className="rsi-nav-cell">
                <span>在线 Regime</span>
                <strong className={`regime-tag ${rsiNav.regime.replace(':', '-')}`}>
                  {rsiNav.regime.replace('regime:', '')}
                </strong>
              </div>
              <div className="rsi-nav-cell">
                <span>自由净空</span>
                <strong>{rsiNav.freeRadiusM.toFixed(2)} m</strong>
              </div>
              <div className="rsi-nav-cell">
                <span>授权 / 弧裕度</span>
                <strong>
                  #{rsiNav.grantVersion} · {rsiNav.effectiveArcMarginM.toFixed(2)}m
                </strong>
              </div>
            </div>

            <div className="rsi-policy-strip">
              <span>
                策略源: <strong>{rsiNav.policySource === 'python_export' ? 'Python 导出' : 'TS 模板'}</strong>
              </span>
              {rsiNav.policyHash && (
                <span>hash {rsiNav.policyHash.slice(0, 10)}</span>
              )}
            </div>

            <div className="rsi-mech-row">
              {[
                { label: 'Regime', on: Boolean(rsiNav.activeMechanisms?.regimeRouter ?? rsiNavProfile.usesRegimeRouter) },
                { label: 'CEGIS', on: Boolean(rsiNav.activeMechanisms?.cegisRepair ?? rsiNavProfile.usesCegisRepair) },
                { label: 'StatTrav', on: Boolean(rsiNav.activeMechanisms?.statTravGate || rsiNav.statTravEnabled) },
                { label: 'Symbolic', on: Boolean(rsiNav.activeMechanisms?.symbolicRules ?? rsiNavProfile.usesSymbolicRules) },
                { label: 'ExtSurvey', on: Boolean(rsiNav.activeMechanisms?.extendedSurvey ?? rsiNav.extendedSurveyEnabled) },
                { label: 'Replan', on: Boolean(rsiNav.activeMechanisms?.bypassReplan ?? rsiNav.bypassReplanEnabled) },
              ].map((m) => (
                <span key={m.label} className={`rsi-mech-pill ${m.on ? 'on' : ''}`}>
                  {m.label}
                </span>
              ))}
            </div>

            <div className="rsi-nav-subrow">
              <span>限速上限: {rsiNav.effectiveSpeedCapMps.toFixed(2)} m/s</span>
              <span>
                统计可通行: {rsiNav.statTravEnabled ? `开 (${rsiNav.travLowerBound.toFixed(2)}/${rsiNav.travThreshold.toFixed(2)})` : `监视 (${rsiNav.travLowerBound.toFixed(2)})`}
              </span>
            </div>

            {rsiNav.activePredicates.length > 0 && (
              <div className="rsi-pred-row">
                {rsiNav.activePredicates.map((pred) => (
                  <span key={pred} className="rsi-pred-pill">
                    {pred}
                  </span>
                ))}
              </div>
            )}

            {Boolean(rsiNav.activeMechanisms?.cegisRepair ?? rsiNavProfile.usesCegisRepair) && (
              <div className="rsi-cegis-strip">
                <span>反例 {rsiNav.cegisCounterexampleCount}</span>
                <span>CEGIS 修复 {rsiNav.cegisRepairCount}</span>
                <span>谱系回溯 {rsiNav.lineageRollbackCount}</span>
              </div>
            )}

            {Boolean(rsiNav.activeMechanisms?.symbolicRules ?? rsiNavProfile.usesSymbolicRules) && (
              <div className="rsi-rules-box">
                <div className="rsi-rules-title">
                  符号守卫程序 ({rsiNav.activeGuardRules.length} 条 · 触发 {rsiNav.firedRules.length})
                </div>
                <div className="rsi-rules-list">
                  {rsiNav.activeGuardRules.map((rule) => {
                    const text = `${rule.predicate} → ${rule.action}`;
                    const firing = rsiNav.firedRules.includes(text);
                    return (
                      <div key={text} className={`rsi-rule-item ${firing ? 'firing' : ''}`}>
                        <span>{rule.predicate}</span>
                        <strong>{rule.action}</strong>
                      </div>
                    );
                  })}
                </div>
              </div>
            )}
          </div>
        ) : (
          <div className="rsi-nav-off">
            已关闭 RSI 底层导航模块 · 当前使用默认坡度 A* 基线（可在左侧第 4 栏随时勾选开启）
          </div>
        )}

        <div className="rsi-header-row">
          <div className="panel-section-title">
            <GitBranch size={14} /> RSI 外环双集零退化演化
          </div>
          <button type="button" className="rsi-trigger-btn" disabled={!!props.progress || !!liveSource} onClick={() => void props.onTriggerRsi?.()}>
            <Zap size={12} /> {props.progress || (liveSource ? '只读流中' : '触发外环演化')}
          </button>
        </div>

        <div className="rsi-version-pill">当前生效策略: {props.activePolicyVersion}</div>

        <div className="rsi-ledger">
          {ledger
            .slice()
            .reverse()
            .map((rec) => (
              <div key={rec.generation} className={`rsi-row status-${rec.status.toLowerCase()}`}>
                <div className="rsi-row-top">
                  <span className="rsi-gen">Gen {rec.generation}</span>
                  <span className={`rsi-badge ${rec.status.toLowerCase()}`}>{rec.status}</span>
                </div>
                <div className="rsi-cand">{rec.candidateLabel}</div>
                <div className="rsi-metrics">
                  <span>
                    Dev ΔSPL: {rec.devDeltaSpl >= 0 ? '+' : ''}
                    {rec.devDeltaSpl.toFixed(4)}
                  </span>
                  <span>
                    Prot ΔSPL: {rec.protectionDeltaSpl >= 0 ? '+' : ''}
                    {rec.protectionDeltaSpl.toFixed(4)}
                  </span>
                </div>
                {rec.evalMode === 'closed_loop_rollout' && (
                  <div className="rsi-metrics">
                    <span>
                      闭环重放: {rec.rolloutRoutes ?? 0} 轨 / {rec.rolloutSteps ?? 0} 步
                    </span>
                    <span>
                      SR {Math.round((rec.devSuccessRate ?? 0) * 100)}%/{Math.round((rec.protectionSuccessRate ?? 0) * 100)}% · Δt {(rec.devDeltaTimeSec ?? 0) >= 0 ? '+' : ''}{(rec.devDeltaTimeSec ?? 0).toFixed(2)}s
                    </span>
                  </div>
                )}
                {rec.firstActionDiff && (
                  <div className="rsi-metrics">
                    <span>
                      首处分歧: {rec.firstActionDiff.routeId} @ step {rec.firstActionDiff.step} (共 {rec.actionDiffCount ?? 0} 步)
                    </span>
                  </div>
                )}
                <div className="rsi-reason">{rec.reason}</div>
              </div>
            ))}
        </div>

        {isaac45Current && props.isaac45RefEnabled !== false && (
          <>
            <div className="panel-section-title">
              <Server size={14} /> 历史 Isaac Sim 4.5 GPU 闭环核验
            </div>
            {isaac45Current ? (
              <div className="isaac45-card">
                <div className="isaac45-head">
                  <span className="isaac45-title">
                    Scene {isaac45Current.scene_tag} · RTX 4090 ({isaac45Current.isaac45_gpu_closed_loop.num_envs} Go2 × {isaac45Current.isaac45_gpu_closed_loop.steps_50hz}步)
                  </span>
                  <span className={`rsi-badge ${isaac45Current.isaac45_gpu_closed_loop.passed ? 'promoted' : 'rejected'}`}>
                    {isaac45Current.isaac45_gpu_closed_loop.passed ? 'PASSED' : 'FAIL'}
                  </span>
                </div>
                <div className="isaac45-grid">
                  <div>
                    <span>巨石接触阻挡</span>
                    <strong>{isaac45Current.isaac45_gpu_closed_loop.boulder_contact_peak_N.toFixed(0)} N</strong>
                  </div>
                  <div>
                    <span>3射线 PhysX 绕障</span>
                    <strong>{isaac45Current.isaac45_gpu_closed_loop.boulder_bypass_steer_ticks} ticks</strong>
                  </div>
                  <div>
                    <span>LowVisual 自命中</span>
                    <strong className="emerald">{isaac45Current.isaac45_gpu_closed_loop.low_vis_self_hits} / 48</strong>
                  </div>
                  <div>
                    <span>PhysX 警告 / 门控</span>
                    <strong>
                      {isaac45Current.isaac45_gpu_closed_loop.physx_warnings} / {isaac45Current.gates_passed}÷{isaac45Current.gates_total}
                    </strong>
                  </div>
                </div>
                <div className="isaac45-compare">
                  <div className="isaac45-compare-row">
                    <span>实时离地 vs PhysX 区间</span>
                    <strong
                      className={
                        (props.groundClearanceM ?? 0) >= isaac45Current.isaac45_gpu_closed_loop.safe_clearance_range_m[0] &&
                        (props.groundClearanceM ?? 0) <= isaac45Current.isaac45_gpu_closed_loop.safe_clearance_range_m[1] + 0.05
                          ? 'emerald'
                          : 'amber'
                      }
                    >
                      {(props.groundClearanceM ?? 0).toFixed(3)}m vs {isaac45Current.isaac45_gpu_closed_loop.safe_clearance_range_m[0].toFixed(2)}–{isaac45Current.isaac45_gpu_closed_loop.safe_clearance_range_m[1].toFixed(2)}m
                    </strong>
                  </div>
                  <div className="isaac45-compare-row">
                    <span>射线有效率 vs Isaac 基线</span>
                    <strong>
                      {(props.validScanPct ?? 100).toFixed(1)}% vs {(isaac45Current.isaac45_gpu_closed_loop.ray_valid_min * 100).toFixed(1)}%
                    </strong>
                  </div>
                  <div className="isaac45-compare-row">
                    <span>TS 接触/拦截 vs PhysX 绕障</span>
                    <strong>
                      {props.contactEventCount ?? 0}触/{props.gateBlockCount ?? 0}拦 vs {isaac45Current.isaac45_gpu_closed_loop.boulder_bypass_cleared ? '绕障清零' : '阻挡'} ({isaac45Current.isaac45_gpu_closed_loop.boulder_bypass_steer_ticks}t)
                    </strong>
                  </div>
                </div>
                <div className="isaac45-foot">
                  commit {isaac45Current.git_commit} · G7 {(isaac45Current.g7_mismatch_ratio * 100).toFixed(1)}% · {isaac45Current.usdc}
                </div>
              </div>
            ) : (
              <div className="isaac45-empty">
                Isaac Sim 4.5 对照层已开启 · 当前场景无 RTX 4090 GPU 基准，可切换至 wild_A / wild_B / wild_C 查看逐项对照
              </div>
            )}
          </>
        )}

        {campaigns.length > 0 && (
          <>
            <div className="panel-section-title">
              <Layers size={14} /> 已验证 RSI 闭环优化成果库 ({campaigns.length})
            </div>
            <div className="campaign-list">
              {campaigns.map((c) => {
                const isActive = (props.activePolicyVersion || '').includes(c.campaignId.slice(0, 14));
                const faults = [
                  c.config.asyncLatencyNoise ? 'R2延迟' : '',
                  c.config.dynamicObstacles ? 'R3动障' : '',
                ]
                  .filter(Boolean)
                  .join('+') || '纯净';
                const fmtSign = (v: number, digits = 3) => `${v >= 0 ? '+' : ''}${v.toFixed(digits)}`;
                return (
                  <div key={c.campaignId} className={`campaign-card ${isActive ? 'active' : ''}`}>
                    <div className="campaign-head">
                      <span className="campaign-id" title={c.campaignId}>
                        {c.config.sceneName} · {c.config.moduleName}
                      </span>
                      <button
                        type="button"
                        className="campaign-apply-btn"
                        onClick={() => simRuntimeStore.triggerApplyCampaign(c.campaignId)}
                      >
                        {isActive ? '已应用' : '应用到仿真'}
                      </button>
                    </div>
                    <div className="campaign-meta">
                      <span>{c.config.slamId} · {faults}</span>
                      <span>
                        晋升 {c.stats.promotedCount}/{c.config.generationsRequested} · {c.totalRolloutSteps} 步
                      </span>
                    </div>
                    <div className="campaign-deltas">
                      <span>Dev ΔSPL {fmtSign(c.deltas.devDeltaSpl)}</span>
                      <span>Prot ΔSPL {fmtSign(c.deltas.protDeltaSpl)}</span>
                      <span className={c.deltas.confirmDeltaSpl >= 0 && c.deltas.confirmDeltaCollisions <= 0 ? 'emerald' : 'amber'}>
                        盲测 SR {Math.round(c.final.confirm.successRate * 100)}% ({fmtSign(c.deltas.confirmDeltaSpl)} SPL · {fmtSign(c.deltas.confirmDeltaTimeSec, 2)}s)
                      </span>
                    </div>
                  </div>
                );
              })}
            </div>
          </>
        )}
      </div>
    );
  }
);
