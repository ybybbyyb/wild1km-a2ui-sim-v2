import { useEffect, useState } from 'react';
import {
  AlertTriangle,
  GitBranch,
  KeyRound,
  Play,
  Radar,
  RotateCcw,
  Settings2,
  Sparkles,
  Zap,
} from 'lucide-react';
import { simRuntimeStore } from '../../sim/runtimeStore';
import type {
  InMotionAnomalyEvent,
  LlmProposerConfig,
  LlmProviderId,
  LlmThinkingLevel,
  RsiGenerationRecord,
} from '../../sim/types';

interface LlmStatusPayload {
  ok: boolean;
  envKeys: { gemini: boolean; openai: boolean };
  defaultProvider: LlmProviderId;
  defaultModel: string;
  defaultThinkingLevel: LlmThinkingLevel;
  endpoints: {
    geminiNative: string;
    geminiOpenai: string;
    deepseek: string;
    openai: string;
    openrouter: string;
    ollama: string;
  };
}

const DEFAULT_ENDPOINTS = {
  geminiNative: 'https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent',
  geminiDecisions: 'https://generativelanguage.googleapis.com/v1beta/decisions',
  geminiOpenai: 'https://generativelanguage.googleapis.com/v1beta/openai/chat/completions',
  deepseek: 'https://api.deepseek.com/v1/chat/completions',
  openai: 'https://api.openai.com/v1/chat/completions',
  openrouter: 'https://openrouter.ai/api/v1/chat/completions',
  ollama: 'http://127.0.0.1:11434/v1/chat/completions',
};

const MODEL_PRESETS: Array<{
  id: string;
  label: string;
  thinking: LlmThinkingLevel;
  endpoint?: string;
}> = [
  { id: 'gemini-helium', label: 'gemini-helium (low)', thinking: 'low', endpoint: DEFAULT_ENDPOINTS.geminiNative },
  { id: 'gemini-decision-2', label: 'gemini-decision-2', thinking: 'off', endpoint: DEFAULT_ENDPOINTS.geminiDecisions },
  { id: 'gemini-decision-1', label: 'gemini-decision-1', thinking: 'off', endpoint: DEFAULT_ENDPOINTS.geminiDecisions },
  { id: 'gemini-4-neon', label: 'gemini-4-neon (low)', thinking: 'low', endpoint: DEFAULT_ENDPOINTS.geminiNative },
  { id: 'gemini-2.5-flash', label: 'gemini-2.5-flash', thinking: 'low', endpoint: DEFAULT_ENDPOINTS.geminiNative },
];

interface Props {
  activePolicyVersion: string;
  ledger: RsiGenerationRecord[];
  onTriggerLocalRsi?: () => void;
}

export function RsiLlmEvolutionPanel({
  activePolicyVersion,
  ledger,
  onTriggerLocalRsi,
}: Props) {
  const [provider, setProvider] = useState<LlmProviderId>('gemini');
  const [model, setModel] = useState<string>('gemini-helium');
  const [thinkingLevel, setThinkingLevel] = useState<LlmThinkingLevel>('low');
  const [liveModels, setLiveModels] = useState<string[]>([]);
  const [listingModels, setListingModels] = useState<boolean>(false);
  const [endpoint, setEndpoint] = useState<string>(DEFAULT_ENDPOINTS.geminiNative);
  const [apiKey, setApiKey] = useState<string>('');
  const [configOpen, setConfigOpen] = useState<boolean>(true);
  const [envKeys, setEnvKeys] = useState<{ gemini: boolean; openai: boolean }>({
    gemini: false,
    openai: false,
  });
  const [llmState, setLlmState] = useState({
    busy: simRuntimeStore.llmBusy,
    stage: simRuntimeStore.llmStage,
    error: simRuntimeStore.llmLastError,
    progress: simRuntimeStore.llmProgress,
    watchEnabled: simRuntimeStore.inMotionWatchEnabled,
    autoEvolve: simRuntimeStore.autoEvolveOnAnomaly,
    anomalies: simRuntimeStore.liveAnomalies as InMotionAnomalyEvent[],
  });

  useEffect(() => {
    simRuntimeStore.setActiveLlmConfig({
      provider,
      endpoint,
      model: model.trim() || 'gemini-helium',
      thinkingLevel,
      temperature: 0.25,
      apiKey,
    });
  }, [provider, endpoint, model, thinkingLevel, apiKey]);

  useEffect(() => {
    let active = true;
    fetch('/api/rsi/llm-status', { cache: 'no-store' })
      .then((r) => (r.ok ? r.json() : null))
      .then((data: LlmStatusPayload | null) => {
        if (!active || !data?.ok) return;
        setEnvKeys(data.envKeys);
      })
      .catch(() => {
        // Ignore if status endpoint unavailable
      });

    const unsub = simRuntimeStore.subscribeFrame(() => {
      setLlmState({
        busy: simRuntimeStore.llmBusy,
        stage: simRuntimeStore.llmStage,
        error: simRuntimeStore.llmLastError,
        progress: simRuntimeStore.llmProgress,
        watchEnabled: simRuntimeStore.inMotionWatchEnabled,
        autoEvolve: simRuntimeStore.autoEvolveOnAnomaly,
        anomalies: simRuntimeStore.liveAnomalies,
      });
    });

    return () => {
      active = false;
      unsub();
    };
  }, []);

  const handleProviderChange = (next: LlmProviderId) => {
    setProvider(next);
    if (next === 'gemini') {
      setEndpoint(DEFAULT_ENDPOINTS.geminiNative);
      if (!model.trim()) setModel('gemini-2.5-flash');
    } else if (next === 'openai_compatible') {
      setEndpoint(DEFAULT_ENDPOINTS.geminiOpenai);
      if (!model.trim()) setModel('gemini-2.5-flash');
    } else {
      setEndpoint('local://offline-smart-mock');
    }
  };

  const handleListGeminiModels = async () => {
    setListingModels(true);
    simRuntimeStore.setLlmStatus({ error: null, stage: '正在查询当前 Key 可用的 Gemini 模型…' });
    try {
      const headers: Record<string, string> = { 'Content-Type': 'application/json' };
      if (apiKey.trim()) headers['x-llm-api-key'] = apiKey.trim();
      const resp = await fetch('/api/rsi/list-models', {
        method: 'POST',
        headers,
        body: JSON.stringify({}),
      });
      const data = (await resp.json()) as {
        ok?: boolean;
        error?: string;
        models?: Array<{ id: string; displayName: string }>;
      };
      if (!resp.ok || !data.ok) {
        throw new Error(data.error || `HTTP ${resp.status}`);
      }
      const ids = (data.models || []).map((m) => m.id).slice(0, 12);
      setLiveModels(ids);
      if (ids.length > 0 && !ids.includes(model)) {
        setModel(ids[0]);
      }
      simRuntimeStore.setLlmStatus({
        error: null,
        stage: `已拉取 ${ids.length} 个可用 Gemini 模型，点击下方标签即可切换`,
      });
    } catch (err) {
      simRuntimeStore.setLlmStatus({
        error: err instanceof Error ? err.message : String(err),
      });
    } finally {
      setListingModels(false);
    }
  };

  const buildConfig = (): LlmProposerConfig => ({
    provider,
    endpoint,
    model: model.trim() || 'gemini-helium',
    thinkingLevel,
    temperature: 0.25,
    apiKey,
  });

  const handleRun = (rounds: number) => {
    void simRuntimeStore.triggerLlmEvolution(buildConfig(), rounds);
  };

  const promotedNodes = ledger.filter((r) => r.status === 'BASELINE' || r.status === 'PROMOTED');
  const promotedCount = ledger.filter((r) => r.status === 'PROMOTED').length;
  const rejectedCount = ledger.filter((r) => r.status === 'REJECTED').length;

  const isLocalEndpoint =
    endpoint.includes('127.0.0.1') || endpoint.includes('localhost');

  const hasKeyForProvider =
    provider === 'mock' ||
    isLocalEndpoint ||
    Boolean(apiKey.trim()) ||
    (provider === 'gemini' && envKeys.gemini) ||
    (provider === 'openai_compatible' &&
      (endpoint.includes('googleapis.com') ? envKeys.gemini : envKeys.openai));

  return (
    <div className="rsi-llm-section">
      <div className="rsi-header-row">
        <div className="panel-section-title">
          <Sparkles size={14} /> 顶层 LLM · RSI 闭环演化
        </div>
        <button
          type="button"
          className="rsi-cfg-toggle"
          onClick={() => setConfigOpen((v) => !v)}
          title="展开/收起 API 与模型配置"
        >
          <Settings2 size={12} /> {configOpen ? '收起配置' : 'API 配置'}
        </button>
      </div>

      <div className="rsi-llm-card">
        <div className="rsi-llm-status-row">
          <span className={`rsi-key-dot ${hasKeyForProvider ? 'ok' : 'warn'}`} />
          <span className="rsi-llm-status-text">
            {provider === 'mock'
              ? '离线 Smart Mock（免 Key 演示全链路演化）'
              : hasKeyForProvider
                ? `${provider === 'gemini' ? 'Gemini' : 'OpenAI 兼容'} 已就绪 · ${model} (${thinkingLevel})`
                : `未检测到 ${provider === 'gemini' ? 'GEMINI_API_KEY' : 'API Key'}（可下方填入或切离线 Mock）`}
          </span>
        </div>

        {configOpen && (
          <div className="rsi-llm-config-grid">
            <div className="rsi-llm-field">
              <label>接入方式</label>
              <div className="rsi-seg-group">
                <button
                  type="button"
                  className={provider === 'gemini' ? 'active' : ''}
                  onClick={() => handleProviderChange('gemini')}
                >
                  Gemini 原生
                </button>
                <button
                  type="button"
                  className={provider === 'openai_compatible' ? 'active' : ''}
                  onClick={() => handleProviderChange('openai_compatible')}
                >
                  OpenAI 兼容
                </button>
                <button
                  type="button"
                  className={provider === 'mock' ? 'active' : ''}
                  onClick={() => handleProviderChange('mock')}
                >
                  离线 Mock
                </button>
              </div>
            </div>

            {provider !== 'mock' && (
              <>
                <div className="rsi-llm-row-2">
                  <div className="rsi-llm-field">
                    <label>模型 (Model)</label>
                    <input
                      type="text"
                      className="rsi-llm-input"
                      value={model}
                      onChange={(e) => setModel(e.target.value)}
                      placeholder="gemini-2.5-flash"
                    />
                  </div>
                  <div className="rsi-llm-field">
                    <label>推理档位 (Thinking)</label>
                    <select
                      className="rsi-llm-select"
                      value={thinkingLevel}
                      onChange={(e) => setThinkingLevel(e.target.value as LlmThinkingLevel)}
                    >
                      <option value="low">low (轻量判断)</option>
                      <option value="medium">medium (标准)</option>
                      <option value="off">off (直出)</option>
                    </select>
                  </div>
                </div>

                <div className="rsi-preset-chips">
                  {MODEL_PRESETS.map((m) => (
                    <button
                      key={m.id}
                      type="button"
                      className={`rsi-preset-chip ${model === m.id ? 'active' : ''}`}
                      onClick={() => {
                        setModel(m.id);
                        setThinkingLevel(m.thinking);
                        if (provider === 'gemini' && m.endpoint) {
                          setEndpoint(m.endpoint);
                        }
                      }}
                    >
                      {m.label}
                    </button>
                  ))}
                  {provider === 'gemini' && (
                    <button
                      type="button"
                      className="rsi-preset-chip"
                      disabled={listingModels}
                      onClick={() => void handleListGeminiModels()}
                    >
                      {listingModels ? '查询中…' : '查可用模型'}
                    </button>
                  )}
                </div>
                {liveModels.length > 0 && (
                  <div className="rsi-preset-chips">
                    {liveModels.map((id) => (
                      <button
                        key={id}
                        type="button"
                        className={`rsi-preset-chip ${model === id ? 'active' : ''}`}
                        onClick={() => setModel(id)}
                      >
                        {id}
                      </button>
                    ))}
                  </div>
                )}

                <div className="rsi-llm-field">
                  <label>API 地址 (本地代理转发，不暴露给机载)</label>
                  <input
                    type="text"
                    className="rsi-llm-input mono"
                    value={endpoint}
                    onChange={(e) => setEndpoint(e.target.value)}
                  />
                  {provider === 'openai_compatible' && (
                    <div className="rsi-preset-chips">
                      <button
                        type="button"
                        className="rsi-preset-chip"
                        onClick={() => {
                          setEndpoint(DEFAULT_ENDPOINTS.geminiOpenai);
                          setModel('gemini-2.5-flash');
                        }}
                      >
                        Gemini OpenAI
                      </button>
                      <button
                        type="button"
                        className="rsi-preset-chip"
                        onClick={() => {
                          setEndpoint(DEFAULT_ENDPOINTS.deepseek);
                          setModel('deepseek-chat');
                        }}
                      >
                        DeepSeek
                      </button>
                      <button
                        type="button"
                        className="rsi-preset-chip"
                        onClick={() => {
                          setEndpoint(DEFAULT_ENDPOINTS.openai);
                          setModel('gpt-4.1-mini');
                        }}
                      >
                        OpenAI
                      </button>
                      <button
                        type="button"
                        className="rsi-preset-chip"
                        onClick={() => {
                          setEndpoint(DEFAULT_ENDPOINTS.ollama);
                          setModel('qwen2.5:14b');
                        }}
                      >
                        本地 Ollama
                      </button>
                    </div>
                  )}
                </div>

                <div className="rsi-llm-field">
                  <label>
                    <KeyRound size={11} /> 会话临时 API Key（可选，留空自动读环境变量）
                  </label>
                  <input
                    type="password"
                    className="rsi-llm-input mono"
                    value={apiKey}
                    onChange={(e) => setApiKey(e.target.value)}
                    placeholder={
                      envKeys.gemini && provider === 'gemini'
                        ? '已检测到环境变量 GEMINI_API_KEY（留空即用）'
                        : '粘贴 API Key（仅存于当前浏览器内存）'
                    }
                  />
                </div>
              </>
            )}
          </div>
        )}

        <div className="rsi-llm-actions">
          <button
            type="button"
            className="rsi-llm-run-btn primary"
            disabled={llmState.busy}
            onClick={() => handleRun(1)}
          >
            <Sparkles size={12} /> {llmState.busy ? '演化中…' : 'LLM 演化 1 代'}
          </button>
          <button
            type="button"
            className="rsi-llm-run-btn secondary"
            disabled={llmState.busy}
            onClick={() => handleRun(3)}
          >
            <Play size={12} /> 连续演化 3 代
          </button>
          <button
            type="button"
            className="rsi-llm-run-btn ghost"
            disabled={llmState.busy}
            onClick={() => onTriggerLocalRsi?.()}
            title="使用内置固定候选池跑 1 代对照"
          >
            <Zap size={12} /> 本地模板
          </button>
        </div>

        {(llmState.stage || llmState.error) && (
          <div className={`rsi-llm-stage ${llmState.error ? 'error' : ''}`}>
            {llmState.progress && (
              <span className="rsi-stage-step">
                [{llmState.progress.current}/{llmState.progress.total}]
              </span>
            )}
            <span>{llmState.error || llmState.stage}</span>
          </div>
        )}
      </div>

      {/* In-Motion Live Problem Discovery Monitor */}
      <div className="rsi-watch-box">
        <div className="rsi-watch-head">
          <span className="rsi-watch-title">
            <Radar size={12} /> 行进中问题发现 ({llmState.anomalies.length})
          </span>
          <div className="rsi-watch-toggles">
            <label className="rsi-watch-check">
              <input
                type="checkbox"
                checked={llmState.watchEnabled}
                onChange={(e) => simRuntimeStore.setInMotionWatch(e.target.checked)}
              />
              实时监测
            </label>
            <label className="rsi-watch-check">
              <input
                type="checkbox"
                checked={llmState.autoEvolve}
                disabled={!llmState.watchEnabled}
                onChange={(e) => simRuntimeStore.setAutoEvolveOnAnomaly(e.target.checked)}
              />
              发现即演化
            </label>
            {llmState.anomalies.length > 0 && (
              <button
                type="button"
                className="rsi-watch-clear"
                onClick={() => simRuntimeStore.clearLiveAnomalies()}
              >
                清空
              </button>
            )}
          </div>
        </div>

        {llmState.anomalies.length === 0 ? (
          <div className="rsi-watch-empty">
            {llmState.watchEnabled
              ? '监测中：点击左侧「启动仿真」后，行进中一旦检测到门控拦截、停滞、擦碰、定位漂移或陡坡风险将实时捕获'
              : '行进中异常监测已暂停'}
          </div>
        ) : (
          <div className="rsi-anomaly-list">
            {llmState.anomalies.slice(0, 5).map((a) => (
              <div key={a.id} className={`rsi-anomaly-item sev-${a.severity}`}>
                <div className="rsi-anomaly-top">
                  <span className="rsi-anomaly-kind">
                    <AlertTriangle size={11} /> {a.kind} · t={a.simTimeSec.toFixed(1)}s
                  </span>
                  <button
                    type="button"
                    className="rsi-anomaly-fix-btn"
                    disabled={llmState.busy}
                    onClick={() => void simRuntimeStore.triggerLlmEvolution(buildConfig(), 1, a)}
                  >
                    针对此问题演化
                  </button>
                </div>
                <div className="rsi-anomaly-summary">{a.summary}</div>
              </div>
            ))}
          </div>
        )}
      </div>

      {/* Version Evolution Lineage Bar */}
      <div className="rsi-lineage-box">
        <div className="rsi-lineage-head">
          <span>
            <GitBranch size={12} /> 策略版本演进链 ({promotedCount} 次晋升 · {rejectedCount} 次拦截)
          </span>
          <span className="rsi-lineage-active">{activePolicyVersion}</span>
        </div>
        <div className="rsi-lineage-nodes">
          {promotedNodes.map((node, idx) => {
            const label = node.generation === 0 ? 'v0' : `v${node.generation}`;
            const isCurrent =
              node.generation === 0
                ? activePolicyVersion.startsWith('v0')
                : activePolicyVersion.startsWith(`v${node.generation} `) ||
                  activePolicyVersion === node.versionAfter;
            return (
              <div key={node.generation} className="rsi-lineage-item">
                {idx > 0 && <span className="rsi-lineage-arrow">→</span>}
                <button
                  type="button"
                  className={`rsi-version-node ${isCurrent ? 'active' : ''}`}
                  onClick={() => simRuntimeStore.triggerCheckoutVersion(node.generation)}
                  title={`点击切换仿真至 ${node.versionAfter || label}`}
                >
                  {label}
                  {!isCurrent && <RotateCcw size={9} />}
                </button>
              </div>
            );
          })}
        </div>
      </div>

      {/* Detailed Generation Ledger */}
      <div className="rsi-ledger">
        {ledger
          .slice()
          .reverse()
          .map((rec) => {
            const diff = rec.policyDiff;
            return (
              <div key={rec.generation} className={`rsi-row status-${rec.status.toLowerCase()}`}>
                <div className="rsi-row-top">
                  <span className="rsi-gen">
                    Gen {rec.generation}
                    {rec.status === 'PROMOTED' && rec.versionAfter ? ` → v${rec.generation}` : ''}
                  </span>
                  <div className="rsi-row-badges">
                    {rec.llmModel && (
                      <span className="rsi-model-tag">
                        {rec.llmModel}
                        {rec.llmThinkingLevel ? ` · ${rec.llmThinkingLevel}` : ''}
                        {rec.llmLatencyMs ? ` · ${rec.llmLatencyMs}ms` : ''}
                      </span>
                    )}
                    <span className={`rsi-badge ${rec.status.toLowerCase()}`}>{rec.status}</span>
                  </div>
                </div>

                <div className="rsi-cand">{rec.candidateLabel}</div>

                {rec.llmDiagnosis && (
                  <div className="rsi-diagnosis">
                    <strong>LLM 诊断：</strong>
                    {rec.llmDiagnosis}
                  </div>
                )}

                {diff && (
                  <div className="rsi-diff-box">
                    {diff.addedRule ? (
                      <span className="rsi-diff-rule">+ 规则: {diff.addedRule}</span>
                    ) : (
                      <>
                        <span>
                          裕度 {diff.marginBefore >= 0 ? '+' : ''}
                          {diff.marginBefore.toFixed(2)}→{diff.marginAfter >= 0 ? '+' : ''}
                          {diff.marginAfter.toFixed(2)}m
                        </span>
                        <span>
                          提速 {diff.speedBefore >= 0 ? '+' : ''}
                          {diff.speedBefore.toFixed(2)}→{diff.speedAfter >= 0 ? '+' : ''}
                          {diff.speedAfter.toFixed(2)}m/s
                        </span>
                        <span>
                          复核 {diff.cadenceBefore.toFixed(2)}→{diff.cadenceAfter.toFixed(2)}
                        </span>
                      </>
                    )}
                  </div>
                )}

                <div className="rsi-metrics">
                  <span>
                    Dev ΔSPL: {rec.devDeltaSpl >= 0 ? '+' : ''}
                    {rec.devDeltaSpl.toFixed(4)}
                    {rec.baselineDevMeanSpl !== undefined && rec.devMeanSpl !== undefined
                      ? ` (${rec.baselineDevMeanSpl.toFixed(3)}→${rec.devMeanSpl.toFixed(3)})`
                      : ''}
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
                      SR {Math.round((rec.devSuccessRate ?? 0) * 100)}%/
                      {Math.round((rec.protectionSuccessRate ?? 0) * 100)}% · Δt{' '}
                      {(rec.devDeltaTimeSec ?? 0) >= 0 ? '+' : ''}
                      {(rec.devDeltaTimeSec ?? 0).toFixed(2)}s
                    </span>
                  </div>
                )}

                <div className="rsi-reason">{rec.reason}</div>
              </div>
            );
          })}
      </div>
    </div>
  );
}
