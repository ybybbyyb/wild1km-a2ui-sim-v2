import { isaacAcceptance } from '../../sim/isaacAcceptance';
import { useMemo } from 'react';
import { createComponentImplementation } from '@a2ui/react';
import { CommonSchemas } from '@a2ui/web_core/v1_0';
import { z } from 'zod';
import { Activity, ShieldCheck, Brain, Cpu, Server, Layers } from 'lucide-react';
import { formatBackendLabel, RSI_NAV_PROFILES } from '../../sim/profiles';
import { simRuntimeStore } from '../../sim/runtimeStore';
import { RsiLlmEvolutionPanel } from './RsiLlmEvolutionPanel';
import type {
  RsiGenerationRecord,
  RsiNavRuntimeState,
  TelemetryPoint,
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
    rsiNavStateJson: CommonSchemas.DynamicString,
    currentSceneId: CommonSchemas.DynamicString.optional(),
    isaac45RefEnabled: CommonSchemas.DynamicBoolean.optional(),
    isaac45Json: CommonSchemas.DynamicString.optional(),
    campaignsJson: CommonSchemas.DynamicString.optional(),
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

    const candidate = isaacAcceptance[props.currentSceneId as keyof typeof isaacAcceptance];
    const isaac45Current = props.currentSceneId ? isaac45Map[props.currentSceneId] : undefined;

    return (
      <div className="telemetry-panel">
        <div className="panel-section-title">
          <Activity size={14} /> 实时定位与导航遥测
        </div>

        <div className="status-banner">{props.statusMessage}</div>

        <div className="kpi-grid">
          <div className="kpi-card">
            <span className="kpi-label">SLAM ATE</span>
            <span className="kpi-value amber">{(props.ateM ?? 0).toFixed(3)} m</span>
          </div>
          <div className="kpi-card">
            <span className="kpi-label">逐帧 RPE</span>
            <span className="kpi-value cyan">{(props.rpeM ?? 0).toFixed(3)} m</span>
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
                策略源:{' '}
                <strong>
                  {rsiNav.policySource === 'python_export'
                    ? rsiNav.exportedPolicyMeta?.isSyntheticExample
                      ? 'Python 示例 (仅Schema)'
                      : rsiNav.exportedPolicyMeta?.signatureVerified
                        ? 'Python 演化策略 (摘要已核验)'
                        : 'Python 导出'
                    : 'TS 演示模板 (非演化)'}
                </strong>
              </span>
              {rsiNav.policyHash && (
                <span>hash {rsiNav.policyHash.slice(0, 10)}</span>
              )}
              {rsiNav.exportedPolicyMeta && (
                <span>
                  {rsiNav.exportedPolicyMeta.arm} · seed={rsiNav.exportedPolicyMeta.seed} · depth={rsiNav.exportedPolicyMeta.effectiveDepth}
                  {rsiNav.exportedPolicyMeta.parentHash ? ` · parent ${rsiNav.exportedPolicyMeta.parentHash.slice(0, 8)}` : ''}
                  {typeof rsiNav.exportedPolicyMeta.overallSr === 'number'
                    ? ` · 训练 SR ${(rsiNav.exportedPolicyMeta.overallSr * 100).toFixed(1)}% (${rsiNav.exportedPolicyMeta.collisionsTotal ?? 0} coll)`
                    : ''}
                </span>
              )}
            </div>

            <a className="audit-route" href="/acceptance/dec20/index.html#rsi" target="_blank" rel="noopener noreferrer">
              检查两代规则与速度差异 ↗
            </a>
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

        <RsiLlmEvolutionPanel
          activePolicyVersion={props.activePolicyVersion || 'v0 (baseline)'}
          ledger={ledger}
          onTriggerLocalRsi={() => void props.onTriggerRsi?.()}
        />

        {props.isaac45RefEnabled !== false && (
          <>
            <div className="panel-section-title">
              <Server size={14} /> HiPAN Isaac Sim 4.5 · 离线复测
            </div>
            {candidate && (
              <div className="isaac45-card">
                <div className="isaac45-head"><strong>场景 v3 · 碰撞错配</strong></div>
                <div className="isaac45-foot">{props.currentSceneId==='wild_C'
                  ? '独立复测 · 25 cm 8.03% · 12.5 cm 10.77% · 未达标，保留原场景'
                  : props.currentSceneId==='wild_A' ? '25 cm 7.89% · 站门单独复测，关闭拦截 3/3，开启通行 3/3'
                  : '25 cm 6.40% · 12.5 cm 待独立复测'}</div>
                <a className="audit-route" href={'/acceptance/dec20/index.html#'+(props.currentSceneId==='wild_A'?'gate':'scene')} target="_blank" rel="noopener noreferrer">查看本轮范围与证据 ↗</a>
              </div>
            )}
            {candidate ? (
              <div className="isaac45-card">
                <div className="isaac45-head">
                  <span className="isaac45-title">{props.currentSceneId} · 历史候选 2 · 420 步</span>
                  <span className="rsi-badge rejected">未通过</span>
                </div>
                <div className="isaac45-grid">
                  <div><span>全程直立</span><strong>{candidate.upright} / {candidate.envs}</strong></div>
                  <div><span>直撞目标配对</span><strong>{candidate.paired} / {candidate.impacts}</strong></div>
                  <div><span>绕行达标</span><strong>{candidate.detoured} / {candidate.detours}</strong></div>
                  <div><span>世界三角形 G7</span><strong>{(candidate.ratio * 100).toFixed(2)}%</strong></div>
                </div>
                <div className="isaac45-foot">野外障碍独立复测 · 不含变电站墙体。接触对象仍未确认。</div>
                <a className="audit-route" href={`/acceptance/index.html?scene=${candidate.usd.slice(0, 12)}`} target="_blank" rel="noopener noreferrer">核对轨迹与接触记录 ↗</a>
                {isaac45Current && (
                <details className="isaac45-foot">
                  <summary>旧版对照 · 320 步 · 已发现翻倒</summary>
                <div className="isaac45-grid">
                  <div>
                    <span>旧版峰值力（对象未确认）</span>
                    <strong>{isaac45Current.isaac45_gpu_closed_loop.boulder_contact_peak_N.toFixed(0)} N</strong>
                  </div>
                  <div>
                    <span>3射线 PhysX 绕障</span>
                    <strong>{isaac45Current.isaac45_gpu_closed_loop.boulder_bypass_steer_ticks} ticks</strong>
                  </div>
                  <div>
                    <span>LowVisual 自命中</span>
                    <strong >{isaac45Current.isaac45_gpu_closed_loop.low_vis_self_hits} / 48</strong>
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
                      {props.contactEventCount ?? 0}触/{props.gateBlockCount ?? 0}拦 vs {isaac45Current.isaac45_gpu_closed_loop.boulder_bypass_cleared ? '旧判定通过' : '阻挡'} ({isaac45Current.isaac45_gpu_closed_loop.boulder_bypass_steer_ticks}t)
                    </strong>
                  </div>
                </div>
                <div className="isaac45-foot">
                  commit {isaac45Current.git_commit} · G7 {(isaac45Current.g7_mismatch_ratio * 100).toFixed(1)}% · {isaac45Current.usdc}
                </div>
                </details>
                )}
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
