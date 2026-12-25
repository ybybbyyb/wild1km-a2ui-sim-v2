import { existsSync, readFileSync } from 'node:fs';
import type { IncomingMessage, ServerResponse } from 'node:http';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { defineConfig, type Plugin } from 'vite';
import react from '@vitejs/plugin-react';

const __dirname = path.dirname(fileURLToPath(import.meta.url));

const ALLOWED_PREDICATES = new Set([
  'occluded_cue',
  'tight_clearance',
  'noisy_scan',
  'contact_loss_seen',
  'recent_blocks',
  'blackout_active',
  'recovery_mode',
  'open_corridor',
]);

const ALLOWED_ACTION_PATTERNS: RegExp[] = [
  /^route:(guarded_arc|guarded_pursuit)$/,
  /^stat_trav:(0\.\d{1,2})$/,
  /^arc_margin:(0\.\d{1,2})$/,
  /^cruise_speed:([012]\.\d{1,2})$/,
  /^bypass_replan:(on|off)$/,
  /^extended_survey:(on|off)$/,
];

const LLM_ENDPOINTS = {
  geminiNative: 'https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent',
  geminiDecisions: 'https://generativelanguage.googleapis.com/v1beta/decisions',
  geminiOpenai: 'https://generativelanguage.googleapis.com/v1beta/openai/chat/completions',
  deepseek: 'https://api.deepseek.com/v1/chat/completions',
  openai: 'https://api.openai.com/v1/chat/completions',
  openrouter: 'https://openrouter.ai/api/v1/chat/completions',
  ollama: 'http://127.0.0.1:11434/v1/chat/completions',
};

function sanitizeSecret(text: string, secret?: string): string {
  if (!text) return '';
  let out = String(text);
  if (secret && secret.trim()) {
    out = out.split(secret.trim()).join('[REDACTED]');
    const enc = encodeURIComponent(secret.trim());
    if (enc) out = out.split(enc).join('[REDACTED]');
  }
  return out;
}

function readRequestBody(req: IncomingMessage): Promise<string> {
  return new Promise((resolve, reject) => {
    const chunks: Buffer[] = [];
    let total = 0;
    req.on('data', (chunk: Buffer) => {
      total += chunk.length;
      if (total > 512 * 1024) {
        reject(new Error('Request body too large'));
        return;
      }
      chunks.push(chunk);
    });
    req.on('end', () => resolve(Buffer.concat(chunks).toString('utf8')));
    req.on('error', reject);
  });
}

function extractStrictJsonObject(raw: string): Record<string, unknown> {
  let cleaned = String(raw || '').trim();
  const fence = cleaned.match(/^\s*```(?:json)?\s*\n?([\s\S]*?)\n?\s*```\s*$/i);
  if (fence) {
    cleaned = fence[1].trim();
  }
  if (!cleaned.startsWith('{')) {
    const start = cleaned.indexOf('{');
    const end = cleaned.lastIndexOf('}');
    if (start >= 0 && end > start) {
      cleaned = cleaned.slice(start, end + 1);
    }
  }
  const parsed = JSON.parse(cleaned);
  if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) {
    throw new Error('LLM output is not a JSON object');
  }
  return parsed as Record<string, unknown>;
}

function isValidAction(action: string): boolean {
  const trimmed = action.trim();
  if (!ALLOWED_ACTION_PATTERNS.some((re) => re.test(trimmed))) return false;
  if (trimmed.startsWith('stat_trav:')) {
    const v = Number(trimmed.split(':')[1]);
    return Number.isFinite(v) && v >= 0.2 && v <= 0.85;
  }
  if (trimmed.startsWith('arc_margin:')) {
    const v = Number(trimmed.split(':')[1]);
    return Number.isFinite(v) && v >= 0.2 && v <= 0.6;
  }
  if (trimmed.startsWith('cruise_speed:')) {
    const v = Number(trimmed.split(':')[1]);
    return Number.isFinite(v) && v >= 0.5 && v <= 2.2;
  }
  return true;
}

function finiteBounded(val: unknown, lo: number, hi: number, fallback = 0): number {
  if (typeof val === 'boolean') return fallback;
  const n = Number(val);
  if (!Number.isFinite(n)) return fallback;
  return Math.max(lo, Math.min(hi, n));
}

interface ValidatedLlmProposal {
  diagnosis: string;
  proposalType: 'symbolic_rule' | 'param_tuning';
  label: string;
  marginDelta: number;
  cadenceDelta: number;
  speedDelta: number;
  rule: { predicate: string; action: string } | null;
}

function validateFailClosedProposal(
  raw: Record<string, unknown>,
  symbolicRulesEnabled: boolean
): ValidatedLlmProposal {
  const diagnosis =
    typeof raw.diagnosis === 'string' && raw.diagnosis.trim()
      ? raw.diagnosis.trim().slice(0, 320)
      : '基于当前场景遥测与历史教训生成的候选演化策略';
  const label =
    typeof raw.label === 'string' && raw.label.trim()
      ? raw.label.trim().slice(0, 120)
      : 'LLM 候选策略提案';

  let proposalType: 'symbolic_rule' | 'param_tuning' =
    raw.proposalType === 'symbolic_rule' && symbolicRulesEnabled ? 'symbolic_rule' : 'param_tuning';

  let rule: { predicate: string; action: string } | null = null;
  if (proposalType === 'symbolic_rule') {
    const r = raw.rule as Record<string, unknown> | null | undefined;
    if (!r || typeof r !== 'object') {
      throw new Error('Fail-Closed: symbolic_rule proposal missing rule object');
    }
    const predicate = typeof r.predicate === 'string' ? r.predicate.trim() : '';
    const action = typeof r.action === 'string' ? r.action.trim() : '';
    if (!ALLOWED_PREDICATES.has(predicate)) {
      throw new Error(`Fail-Closed: unknown predicate "${predicate}"`);
    }
    if (!isValidAction(action)) {
      throw new Error(`Fail-Closed: invalid or out-of-envelope action "${action}"`);
    }
    rule = { predicate, action };
    // Anti-cheat invariant: symbolic_rule must not bundle speed/margin tuning
    return {
      diagnosis,
      proposalType: 'symbolic_rule',
      label,
      marginDelta: 0,
      cadenceDelta: 0,
      speedDelta: 0,
      rule,
    };
  }

  const marginDelta = Number(finiteBounded(raw.marginDelta, -0.12, 0.12, 0).toFixed(3));
  const cadenceDelta = Number(finiteBounded(raw.cadenceDelta, -0.15, 0.3, 0).toFixed(3));
  const speedDelta = Number(finiteBounded(raw.speedDelta, -0.2, 0.25, 0).toFixed(3));
  if (Math.abs(marginDelta) < 1e-4 && Math.abs(cadenceDelta) < 1e-4 && Math.abs(speedDelta) < 1e-4) {
    throw new Error('Fail-Closed: param_tuning proposal has zero parameter delta');
  }
  return {
    diagnosis,
    proposalType: 'param_tuning',
    label,
    marginDelta,
    cadenceDelta,
    speedDelta,
    rule: null,
  };
}

function buildSmartMockProposal(context: Record<string, unknown>): ValidatedLlmProposal {
  const gen = Number(context.generation ?? 1);
  const symbolicEnabled = Boolean(context.symbolicRulesEnabled);
  const activePolicy = (context.activePolicy ?? {}) as {
    marginBonusM?: number;
    speedBonusMps?: number;
    guardRules?: Array<{ predicate: string; action: string }>;
  };
  const existingRuleKeys = new Set(
    (activePolicy.guardRules ?? []).map((r) => `${r.predicate}->${r.action}`)
  );
  const lessons = Array.isArray(context.negativeLessons)
    ? (context.negativeLessons as Array<{ label?: string; reason?: string; status?: string }>)
    : [];
  const triedLabels = new Set(lessons.map((l) => String(l.label ?? '')));

  const paramBank: ValidatedLlmProposal[] = [
    {
      diagnosis:
        '离线诊断：当前基线巡航速度保守且复核频率偏低，优先在保证安全裕度微增的前提下提升有效巡航速度以降低耗时、提高 SPL。',
      proposalType: 'param_tuning',
      label: `G${gen} 稳健提速 (+0.12m/s) + 净空微调 (+0.04m)`,
      marginDelta: 0.04,
      cadenceDelta: 0.14,
      speedDelta: 0.12,
      rule: null,
    },
    {
      diagnosis:
        '离线诊断：在前一代稳健提速基础上，进一步提高门控复核频率 (+0.16) 并小幅提速 (+0.08m/s)，保持 Protection 集零碰撞。',
      proposalType: 'param_tuning',
      label: `G${gen} 门控高频复核 (+0.16) + 巡航 (+0.08m/s)`,
      marginDelta: 0.03,
      cadenceDelta: 0.16,
      speedDelta: 0.08,
      rule: null,
    },
    {
      diagnosis:
        '离线诊断：探索安全边界，适当增强弧线净空 (+0.06m) 并温和提速 (+0.06m/s) 以抑制窄道接触事件。',
      proposalType: 'param_tuning',
      label: `G${gen} 窄道裕度加固 (+0.06m) + 温和提速 (+0.06m/s)`,
      marginDelta: 0.06,
      cadenceDelta: 0.12,
      speedDelta: 0.06,
      rule: null,
    },
    {
      diagnosis:
        '离线诊断：尝试轻度激进提速 (+0.16m/s) 并保持净空不变，用于探测双集零退化门上限。',
      proposalType: 'param_tuning',
      label: `G${gen} 边界探索提速 (+0.16m/s)`,
      marginDelta: 0.0,
      cadenceDelta: 0.1,
      speedDelta: 0.16,
      rule: null,
    },
  ];

  const ruleBank: ValidatedLlmProposal[] = [
    {
      diagnosis:
        '离线诊断：检测到窄道净空生态位尚未绑定扩展前瞻规则，提议新增 tight_clearance → extended_survey:on 以提前规避局部死胡同。',
      proposalType: 'symbolic_rule',
      label: `G${gen} 符号规则: tight_clearance → extended_survey:on`,
      marginDelta: 0,
      cadenceDelta: 0,
      speedDelta: 0,
      rule: { predicate: 'tight_clearance', action: 'extended_survey:on' },
    },
    {
      diagnosis:
        '离线诊断：连续受阻时默认局部重规划响应偏慢，提议新增 recent_blocks → bypass_replan:on 加速绕行切换。',
      proposalType: 'symbolic_rule',
      label: `G${gen} 符号规则: recent_blocks → bypass_replan:on`,
      marginDelta: 0,
      cadenceDelta: 0,
      speedDelta: 0,
      rule: { predicate: 'recent_blocks', action: 'bypass_replan:on' },
    },
    {
      diagnosis:
        '离线诊断：弱语义遮挡场景下缺少弧线保护，提议新增 occluded_cue → route:guarded_arc。',
      proposalType: 'symbolic_rule',
      label: `G${gen} 符号规则: occluded_cue → route:guarded_arc`,
      marginDelta: 0,
      cadenceDelta: 0,
      speedDelta: 0,
      rule: { predicate: 'occluded_cue', action: 'route:guarded_arc' },
    },
  ];

  if (symbolicEnabled && gen % 2 === 0) {
    const pickRule = ruleBank.find(
      (c) => c.rule && !existingRuleKeys.has(`${c.rule.predicate}->${c.rule.action}`)
    );
    if (pickRule) return pickRule;
  }

  const pickParam =
    paramBank.find((c) => !triedLabels.has(c.label)) ?? paramBank[(gen - 1) % paramBank.length];
  return pickParam;
}

function buildPrompts(context: Record<string, unknown>): { systemPrompt: string; userPrompt: string } {
  const symbolicEnabled = Boolean(context.symbolicRulesEnabled);
  const systemPrompt = [
    'You are the top-level FieldHarness-RSI Meta-Proposer for an autonomous robot navigation simulator.',
    'Your job is to propose ONE concrete, strictly valid, anti-collapse policy mutation for the next RSI generation.',
    'The simulator will immediately run a real closed-loop trajectory rollout on Dev and Protection splits and enforce a strict Dual-Set Zero-Regression Gate (0 collisions, no Protection SPL degradation, measurable Dev gain in SPL or sim time).',
    'Output MUST be a single valid JSON object with NO markdown fences and NO extra commentary:',
    '{',
    '  "diagnosis": "简洁中文诊断（<=120字），说明当前瓶颈以及为何本次提案能避免表征坍缩或重复历史失败",',
    `  "proposalType": ${symbolicEnabled ? '"param_tuning" or "symbolic_rule"' : '"param_tuning"'},`,
    '  "label": "简短中文提案标题（<=40字）",',
    '  "marginDelta": number in [-0.12, 0.12] (must be 0 if proposalType is symbolic_rule),',
    '  "cadenceDelta": number in [-0.15, 0.30] (must be 0 if proposalType is symbolic_rule),',
    '  "speedDelta": number in [-0.20, 0.25] (must be 0 if proposalType is symbolic_rule),',
    '  "rule": null or { "predicate": "<from allowedPredicates>", "action": "<from allowedActions>" }',
    '}',
    'Strict anti-cheat rules:',
    '- If proposalType is "symbolic_rule", marginDelta, cadenceDelta, and speedDelta MUST all be 0, and rule MUST NOT duplicate an existing active rule.',
    '- If proposalType is "param_tuning", rule MUST be null and at least one delta must be non-zero.',
    '- Do NOT repeat previously rejected proposals listed in negativeLessons.',
  ].join('\n');

  const userPrompt = `Current RSI evolution state (sanitized Dev/Protection telemetry only):\n${JSON.stringify(
    context,
    null,
    2
  )}`;
  return { systemPrompt, userPrompt };
}

function rsiLlmProxyPlugin(): Plugin {
  const attachMiddleware = (middlewares: {
    use: (
      handler: (req: IncomingMessage, res: ServerResponse, next: () => void) => void
    ) => void;
  }) => {
    middlewares.use((req, res, next) => {
      const rawUrl = req.url || '';
      const pathname = rawUrl.split('?')[0];
      if (
        pathname !== '/api/rsi/llm-status' &&
        pathname !== '/api/rsi/propose' &&
        pathname !== '/api/rsi/list-models'
      ) {
        next();
        return;
      }

      res.setHeader('Content-Type', 'application/json; charset=utf-8');
      res.setHeader('Cache-Control', 'no-store');
      res.setHeader('Access-Control-Allow-Origin', '*');

      if (req.method === 'OPTIONS') {
        res.setHeader('Access-Control-Allow-Methods', 'GET, POST, OPTIONS');
        res.setHeader('Access-Control-Allow-Headers', 'Content-Type, x-llm-api-key');
        res.statusCode = 204;
        res.end();
        return;
      }

      if (pathname === '/api/rsi/llm-status') {
        res.statusCode = 200;
        res.end(
          JSON.stringify({
            ok: true,
            envKeys: {
              gemini: Boolean(process.env.GEMINI_API_KEY?.trim()),
              openai: Boolean(process.env.OPENAI_API_KEY?.trim()),
            },
            defaultProvider: 'gemini',
            defaultModel: 'gemini-helium',
            defaultThinkingLevel: 'low',
            endpoints: LLM_ENDPOINTS,
          })
        );
        return;
      }

      if (pathname === '/api/rsi/list-models' && req.method === 'POST') {
        void (async () => {
          let secretToScrub = '';
          try {
            const headerKey =
              typeof req.headers['x-llm-api-key'] === 'string'
                ? req.headers['x-llm-api-key'].trim()
                : '';
            const rawBody = await readRequestBody(req);
            const body = JSON.parse(rawBody || '{}') as { apiKey?: string };
            const apiKey = (headerKey || body.apiKey || process.env.GEMINI_API_KEY || '').trim();
            secretToScrub = apiKey;
            if (!apiKey) {
              res.statusCode = 400;
              res.end(JSON.stringify({ ok: false, error: '请先填入 GEMINI_API_KEY 再查询可用模型' }));
              return;
            }
            const resp = await fetch('https://generativelanguage.googleapis.com/v1beta/models', {
              headers: { 'x-goog-api-key': apiKey },
              signal: AbortSignal.timeout(20_000),
            });
            if (!resp.ok) {
              const errText = await resp.text();
              throw new Error(
                `ListModels HTTP ${resp.status}: ${sanitizeSecret(errText.slice(0, 260), apiKey)}`
              );
            }
            const data = (await resp.json()) as {
              models?: Array<{
                name?: string;
                displayName?: string;
                supportedGenerationMethods?: string[];
              }>;
            };
            const models = (data.models || [])
              .filter((m) => (m.supportedGenerationMethods || []).includes('generateContent'))
              .map((m) => ({
                id: String(m.name || '').replace(/^models\//, ''),
                displayName: m.displayName || String(m.name || '').replace(/^models\//, ''),
              }))
              .filter((m) => m.id.startsWith('gemini'));
            res.statusCode = 200;
            res.end(JSON.stringify({ ok: true, models }));
          } catch (err) {
            const msg = sanitizeSecret(
              err instanceof Error ? err.message : String(err),
              secretToScrub
            );
            res.statusCode = 400;
            res.end(JSON.stringify({ ok: false, error: msg }));
          }
        })();
        return;
      }

      if (pathname === '/api/rsi/propose' && req.method === 'POST') {
        void (async () => {
          const startedAt = Date.now();
          let secretToScrub = '';
          try {
            const rawBody = await readRequestBody(req);
            const body = JSON.parse(rawBody || '{}') as {
              provider?: 'gemini' | 'openai_compatible' | 'mock';
              endpoint?: string;
              model?: string;
              thinkingLevel?: 'low' | 'medium' | 'off';
              temperature?: number;
              apiKey?: string;
              context?: Record<string, unknown>;
            };

            const provider = body.provider || 'gemini';
            const model = (body.model || 'gemini-helium').trim();
            const thinkingLevel = body.thinkingLevel || 'low';
            const temperature = finiteBounded(body.temperature, 0, 1.2, 0.25);
            const context = body.context || {};
            const symbolicRulesEnabled = Boolean(context.symbolicRulesEnabled);

            const headerKey =
              typeof req.headers['x-llm-api-key'] === 'string'
                ? req.headers['x-llm-api-key'].trim()
                : '';
            const explicitKey = (headerKey || body.apiKey || '').trim();

            if (provider === 'mock') {
              const proposal = buildSmartMockProposal(context);
              res.statusCode = 200;
              res.end(
                JSON.stringify({
                  ok: true,
                  proposal,
                  meta: {
                    provider: 'mock',
                    model: 'offline-smart-mock',
                    thinkingLevel,
                    latencyMs: Date.now() - startedAt,
                    endpointUsed: 'local://offline-smart-mock',
                  },
                })
              );
              return;
            }

            const { systemPrompt, userPrompt } = buildPrompts(context);

            if (provider === 'gemini') {
              const isDecisionsModel =
                model.startsWith('gemini-decision') ||
                (body.endpoint || '').trim().endsWith('/decisions');
              const customEp = (body.endpoint || '').trim();
              const endpointUrl = isDecisionsModel
                ? customEp && customEp.includes('/decisions')
                  ? customEp
                  : LLM_ENDPOINTS.geminiDecisions
                : customEp && !customEp.includes('/decisions')
                  ? customEp.replace('{model}', encodeURIComponent(model))
                  : LLM_ENDPOINTS.geminiNative.replace('{model}', encodeURIComponent(model));
              const isLocalGemini = /^https?:\/\/(127\.0\.0\.1|localhost)(:\d+)?\//i.test(endpointUrl);
              const apiKey = explicitKey || (process.env.GEMINI_API_KEY || '').trim();
              secretToScrub = apiKey;
              if (!apiKey && !isLocalGemini) {
                res.statusCode = 400;
                res.end(
                  JSON.stringify({
                    ok: false,
                    code: 'MISSING_API_KEY',
                    error:
                      '未检测到 GEMINI_API_KEY（请先在终端 export GEMINI_API_KEY=... 或在右侧面板临时填入 Key，或切换为离线 Mock 演练模式）',
                  })
                );
                return;
              }

              // Branch A: Official Gemini Decisions API (gemini-decision-2 / gemini-decision-1)
              if (isDecisionsModel) {
                const gen = Number(context.generation ?? 1);
                const activePolicy = (context.activePolicy ?? {}) as {
                  guardRules?: Array<{ predicate: string; action: string }>;
                };
                const existingRules = new Set(
                  (activePolicy.guardRules ?? []).map((r) => `${r.predicate}->${r.action}`)
                );

                const candidateCatalog: Record<
                  string,
                  { criteria: string; proposal: ValidatedLlmProposal }
                > = {
                  param_balanced_speed: {
                    criteria:
                      'Moderate speed boost (+0.12 m/s) with small clearance safety buffer (+0.04 m) and higher review cadence (+0.14) to reduce time while staying collision-free.',
                    proposal: {
                      diagnosis: '',
                      proposalType: 'param_tuning',
                      label: `G${gen} 稳健提速 (+0.12m/s) + 净空 (+0.04m)`,
                      marginDelta: 0.04,
                      cadenceDelta: 0.14,
                      speedDelta: 0.12,
                      rule: null,
                    },
                  },
                  param_high_cadence: {
                    criteria:
                      'Increase gate review cadence (+0.18) with mild cruise speed (+0.08 m/s) and slight margin (+0.02 m) for tight passages or noisy scans.',
                    proposal: {
                      diagnosis: '',
                      proposalType: 'param_tuning',
                      label: `G${gen} 高频门控 (+0.18) + 温和提速 (+0.08m/s)`,
                      marginDelta: 0.02,
                      cadenceDelta: 0.18,
                      speedDelta: 0.08,
                      rule: null,
                    },
                  },
                  param_safety_margin: {
                    criteria:
                      'Prioritize safety by widening arc clearance (+0.06 m) and review cadence (+0.15) with small speed gain (+0.05 m/s).',
                    proposal: {
                      diagnosis: '',
                      proposalType: 'param_tuning',
                      label: `G${gen} 净空加固 (+0.06m) + 稳健 (+0.05m/s)`,
                      marginDelta: 0.06,
                      cadenceDelta: 0.15,
                      speedDelta: 0.05,
                      rule: null,
                    },
                  },
                  param_fast_cruise: {
                    criteria:
                      'Aggressive cruise speed boost (+0.18 m/s) with unchanged margin (+0.00 m) to maximize SPL/time reduction on open routes.',
                    proposal: {
                      diagnosis: '',
                      proposalType: 'param_tuning',
                      label: `G${gen} 巡航提速 (+0.18m/s) 效率探索`,
                      marginDelta: 0.0,
                      cadenceDelta: 0.1,
                      speedDelta: 0.18,
                      rule: null,
                    },
                  },
                };

                if (symbolicRulesEnabled) {
                  const symCandidates: Array<[string, string, string, string]> = [
                    [
                      'rule_tight_survey',
                      'tight_clearance',
                      'extended_survey:on',
                      'Add symbolic guard rule tight_clearance -> extended_survey:on for earlier lookahead in narrow corridors.',
                    ],
                    [
                      'rule_blocks_bypass',
                      'recent_blocks',
                      'bypass_replan:on',
                      'Add symbolic guard rule recent_blocks -> bypass_replan:on to recover faster from repeated gate blocks.',
                    ],
                    [
                      'rule_occluded_arc',
                      'occluded_cue',
                      'route:guarded_arc',
                      'Add symbolic guard rule occluded_cue -> route:guarded_arc for safer turning under occlusion.',
                    ],
                  ];
                  for (const [key, pred, act, desc] of symCandidates) {
                    if (!existingRules.has(`${pred}->${act}`)) {
                      candidateCatalog[key] = {
                        criteria: desc,
                        proposal: {
                          diagnosis: '',
                          proposalType: 'symbolic_rule',
                          label: `G${gen} 符号规则: ${pred} → ${act}`,
                          marginDelta: 0,
                          cadenceDelta: 0,
                          speedDelta: 0,
                          rule: { predicate: pred, action: act },
                        },
                      };
                    }
                  }
                }

                const criteriaMap: Record<string, string> = {};
                for (const [k, v] of Object.entries(candidateCatalog)) {
                  criteriaMap[k] = v.criteria;
                }

                const headers: Record<string, string> = { 'Content-Type': 'application/json' };
                if (apiKey) headers['x-goog-api-key'] = apiKey;

                const resp = await fetch(endpointUrl, {
                  method: 'POST',
                  headers,
                  body: JSON.stringify({
                    model,
                    input: userPrompt,
                    questions: {
                      best_mutation: {
                        type: 'choice',
                        instructions:
                          'Select the single best RSI navigation policy mutation for the next generation, avoiding previously rejected directions in negativeLessons while maximizing Dev SPL/speed with zero collisions.',
                        criteria: criteriaMap,
                      },
                      prioritize_safety: {
                        type: 'noul',
                        instructions:
                          'Should this generation prioritize safety/clearance margin over raw cruise speed?',
                      },
                    },
                  }),
                  signal: AbortSignal.timeout(45_000),
                });

                if (!resp.ok) {
                  const errText = await resp.text();
                  throw new Error(
                    `Gemini Decisions HTTP ${resp.status}: ${sanitizeSecret(errText.slice(0, 300), apiKey)}`
                  );
                }

                const data = (await resp.json()) as {
                  answers?: {
                    best_mutation?: {
                      choice?: string;
                      confidence?: number;
                      probabilities?: Record<string, number>;
                    };
                    prioritize_safety?: {
                      noul?: number;
                      confidence?: number;
                    };
                  };
                  usage?: Record<string, unknown>;
                };

                const choiceKey = data.answers?.best_mutation?.choice || 'param_balanced_speed';
                const chosen = candidateCatalog[choiceKey] || candidateCatalog.param_balanced_speed;
                const conf = Number(data.answers?.best_mutation?.confidence ?? 0);
                const safetyProb = Number(data.answers?.prioritize_safety?.noul ?? 0.5);
                const proposal: ValidatedLlmProposal = {
                  ...chosen.proposal,
                  diagnosis: `Decisions API (${model}) 零输出直判：选定 ${choiceKey}（置信度 ${(conf * 100).toFixed(1)}% · 安全优先概率 ${(safetyProb * 100).toFixed(1)}%），零幻觉直连双集闭环重放。`,
                };

                res.statusCode = 200;
                res.end(
                  JSON.stringify({
                    ok: true,
                    proposal,
                    meta: {
                      provider: 'gemini',
                      model,
                      thinkingLevel: 'decisions',
                      latencyMs: Date.now() - startedAt,
                      endpointUsed: endpointUrl,
                      usage: data.usage ?? null,
                    },
                  })
                );
                return;
              }

              // Branch B: Standard Gemini generateContent API (gemini-helium / gemini-4-* / gemini-2.5-*)
              const usesThinkingLevel =
                model.startsWith('gemini-helium') || model.startsWith('gemini-4');
              const thinkingBudget =
                thinkingLevel === 'off' ? 0 : thinkingLevel === 'medium' ? 4096 : 1024;
              const thinkingConfig = usesThinkingLevel
                ? { thinkingLevel: thinkingLevel === 'off' ? 'minimal' : thinkingLevel }
                : { thinkingBudget };

              const callGemini = async (includeThinking: boolean) => {
                const payload: Record<string, unknown> = {
                  system_instruction: { parts: [{ text: systemPrompt }] },
                  contents: [{ role: 'user', parts: [{ text: userPrompt }] }],
                  generationConfig: {
                    temperature,
                    responseMimeType: 'application/json',
                    ...(includeThinking ? { thinkingConfig } : {}),
                  },
                };
                const headers: Record<string, string> = { 'Content-Type': 'application/json' };
                if (apiKey) headers['x-goog-api-key'] = apiKey;
                return fetch(endpointUrl, {
                  method: 'POST',
                  headers,
                  body: JSON.stringify(payload),
                  signal: AbortSignal.timeout(45_000),
                });
              };

              let resp = await callGemini(true);
              if (resp.status === 400) {
                const errText = await resp.text();
                if (/thinking/i.test(errText)) {
                  resp = await callGemini(false);
                } else {
                  throw new Error(`Gemini HTTP 400: ${sanitizeSecret(errText.slice(0, 300), apiKey)}`);
                }
              }

              if (!resp.ok) {
                const errText = await resp.text();
                throw new Error(
                  `Gemini HTTP ${resp.status}: ${sanitizeSecret(errText.slice(0, 300), apiKey)}`
                );
              }

              const data = (await resp.json()) as {
                candidates?: Array<{ content?: { parts?: Array<{ text?: string }> } }>;
                usageMetadata?: { promptTokenCount?: number; candidatesTokenCount?: number };
              };
              const parts = data.candidates?.[0]?.content?.parts ?? [];
              const text = parts.map((p) => p.text ?? '').join('\n').trim();
              if (!text) {
                throw new Error('Gemini returned empty candidate text');
              }

              const parsed = extractStrictJsonObject(text);
              const proposal = validateFailClosedProposal(parsed, symbolicRulesEnabled);
              res.statusCode = 200;
              res.end(
                JSON.stringify({
                  ok: true,
                  proposal,
                  meta: {
                    provider: 'gemini',
                    model,
                    thinkingLevel,
                    latencyMs: Date.now() - startedAt,
                    endpointUsed: endpointUrl,
                    usage: data.usageMetadata ?? null,
                  },
                })
              );
              return;
            }

            // OpenAI-compatible provider (Gemini OpenAI endpoint / DeepSeek / OpenAI / Ollama)
            const endpointUrl = (body.endpoint || LLM_ENDPOINTS.geminiOpenai).trim();
            const isLocal = /^https?:\/\/(127\.0\.0\.1|localhost)(:\d+)?\//i.test(endpointUrl);
            const apiKey =
              explicitKey ||
              (endpointUrl.includes('googleapis.com')
                ? (process.env.GEMINI_API_KEY || '').trim()
                : (process.env.OPENAI_API_KEY || '').trim());
            secretToScrub = apiKey;

            if (!apiKey && !isLocal) {
              res.statusCode = 400;
              res.end(
                JSON.stringify({
                  ok: false,
                  code: 'MISSING_API_KEY',
                  error:
                    '未检测到 API Key（请配置环境变量或填入会话 Key；本地 Ollama 地址免 Key）',
                })
              );
              return;
            }

            const headers: Record<string, string> = { 'Content-Type': 'application/json' };
            if (apiKey) headers.Authorization = `Bearer ${apiKey}`;

            const resp = await fetch(endpointUrl, {
              method: 'POST',
              headers,
              body: JSON.stringify({
                model,
                temperature,
                response_format: { type: 'json_object' },
                messages: [
                  { role: 'system', content: systemPrompt },
                  { role: 'user', content: userPrompt },
                ],
              }),
              signal: AbortSignal.timeout(45_000),
            });

            if (!resp.ok) {
              const errText = await resp.text();
              throw new Error(
                `LLM HTTP ${resp.status}: ${sanitizeSecret(errText.slice(0, 300), apiKey)}`
              );
            }

            const data = (await resp.json()) as {
              choices?: Array<{ message?: { content?: string } }>;
              usage?: Record<string, unknown>;
            };
            const text = data.choices?.[0]?.message?.content?.trim() ?? '';
            if (!text) {
              throw new Error('OpenAI-compatible endpoint returned empty content');
            }
            const parsed = extractStrictJsonObject(text);
            const proposal = validateFailClosedProposal(parsed, symbolicRulesEnabled);
            res.statusCode = 200;
            res.end(
              JSON.stringify({
                ok: true,
                proposal,
                meta: {
                  provider: 'openai_compatible',
                  model,
                  thinkingLevel,
                  latencyMs: Date.now() - startedAt,
                  endpointUsed: endpointUrl,
                  usage: data.usage ?? null,
                },
              })
            );
          } catch (err) {
            const baseMsg = err instanceof Error ? err.message : String(err);
            const causeObj =
              err instanceof Error && 'cause' in err ? (err as { cause?: unknown }).cause : null;
            const causeMsg =
              causeObj instanceof Error
                ? causeObj.message
                : causeObj && typeof causeObj === 'object' && 'code' in causeObj
                  ? String((causeObj as { code?: unknown }).code)
                  : causeObj
                    ? String(causeObj)
                    : '';
            const fullMsg = causeMsg ? `${baseMsg} (${causeMsg})` : baseMsg;
            const msg = sanitizeSecret(fullMsg, secretToScrub);
            res.statusCode = 400;
            res.end(JSON.stringify({ ok: false, error: msg }));
          }
        })();
        return;
      }

      next();
    });
  };

  return {
    name: 'rsi-llm-proxy',
    configureServer(server) {
      attachMiddleware(server.middlewares);
    },
    configurePreviewServer(server) {
      attachMiddleware(server.middlewares);
    },
  };
}

function tron1bOfflineApiPlugin(): Plugin {
  const missionPath = path.join(__dirname, 'public', 'tron1b', 'mission.json');

  const attachMiddleware = (middlewares: {
    use: (
      handler: (
        req: { url?: string; method?: string },
        res: {
          statusCode: number;
          setHeader: (name: string, value: string) => void;
          end: (body: string) => void;
        },
        next: () => void
      ) => void
    ) => void;
  }) => {
    middlewares.use((req, res, next) => {
      const rawUrl = req.url || '';
      const pathname = rawUrl.split('?')[0];
      if (!pathname.startsWith('/api/') || pathname.startsWith('/api/rsi/')) {
        next();
        return;
      }

      res.setHeader('Content-Type', 'application/json; charset=utf-8');
      res.setHeader('Cache-Control', 'no-store');
      res.setHeader('Access-Control-Allow-Origin', '*');

      if (pathname === '/api/mission') {
        const body = existsSync(missionPath) ? readFileSync(missionPath, 'utf8') : '{}';
        res.statusCode = 200;
        res.end(body);
        return;
      }

      if (pathname === '/api/sources') {
        res.statusCode = 200;
        res.end(
          JSON.stringify({
            active: 'offline_web',
            sources: [
              {
                id: 'offline_web',
                label: 'Web 离线预览 (SHADOW ONLY)',
                kind: 'offline',
              },
            ],
          })
        );
        return;
      }

      if (pathname === '/api/status' || pathname === '/api/state') {
        res.statusCode = 200;
        res.end(
          JSON.stringify({
            ok: true,
            mode: 'offline_web',
            shadow_only: true,
            execution_enabled: false,
            connected: false,
            fps: 0,
            message: '离线预览模式（启动本机 tron1b-viewer 或在安卓端配置桥接地址接入实机流）',
          })
        );
        return;
      }

      res.statusCode = 200;
      res.end(
        JSON.stringify({
          ok: false,
          mode: 'offline_web',
          shadow_only: true,
          execution_enabled: false,
        })
      );
    });
  };

  return {
    name: 'tron1b-offline-api',
    configureServer(server) {
      attachMiddleware(server.middlewares);
    },
    configurePreviewServer(server) {
      attachMiddleware(server.middlewares);
    },
  };
}

export default defineConfig({
  plugins: [react(), rsiLlmProxyPlugin(), tron1bOfflineApiPlugin()],
  build: {
    target: 'esnext',
    minify: false,
    rollupOptions: {
      output: {
        manualChunks: {
          three: ['three'],
          ui: ['lucide-react', '@a2ui/react', '@a2ui/web_core'],
        },
      },
    },
  },
  server: {
    host: '127.0.0.1',
    port: 5174,
  },
});
