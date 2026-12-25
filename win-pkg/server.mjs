import { createReadStream, existsSync, readFileSync, statSync } from 'node:fs';
import http from 'node:http';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);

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

const ALLOWED_ACTION_PATTERNS = [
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

const MIME_TYPES = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.mjs': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.svg': 'image/svg+xml',
  '.png': 'image/png',
  '.jpg': 'image/jpeg',
  '.jpeg': 'image/jpeg',
  '.webp': 'image/webp',
  '.ico': 'image/x-icon',
  '.gif': 'image/gif',
  '.woff': 'font/woff',
  '.woff2': 'font/woff2',
  '.ttf': 'font/ttf',
  '.wasm': 'application/wasm',
  '.mp4': 'video/mp4',
  '.webm': 'video/webm',
  '.glb': 'model/gltf-binary',
  '.gltf': 'model/gltf+json',
  '.obj': 'text/plain; charset=utf-8',
  '.mtl': 'text/plain; charset=utf-8',
  '.stl': 'application/octet-stream',
  '.npy': 'application/octet-stream',
  '.bin': 'application/octet-stream',
  '.csv': 'text/csv; charset=utf-8',
  '.txt': 'text/plain; charset=utf-8',
  '.md': 'text/markdown; charset=utf-8',
  '.xml': 'application/xml; charset=utf-8',
};

function loadDotEnvFiles() {
  const dirs = [path.dirname(process.execPath), __dirname, process.cwd()];
  const seen = new Set();
  for (const dir of dirs) {
    if (!dir) continue;
    const envPath = path.join(dir, '.env');
    if (seen.has(envPath)) continue;
    seen.add(envPath);
    if (!existsSync(envPath)) continue;
    try {
      const content = readFileSync(envPath, 'utf8');
      for (const rawLine of content.split(/\r?\n/)) {
        const line = rawLine.trim();
        if (!line || line.startsWith('#')) continue;
        const eqIdx = line.indexOf('=');
        if (eqIdx <= 0) continue;
        const key = line.slice(0, eqIdx).trim();
        if (!key || !/^[A-Za-z_][A-Za-z0-9_]*$/.test(key)) continue;
        let val = line.slice(eqIdx + 1).trim();
        if (
          (val.startsWith('"') && val.endsWith('"') && val.length >= 2) ||
          (val.startsWith("'") && val.endsWith("'") && val.length >= 2)
        ) {
          val = val.slice(1, -1);
        }
        if (process.env[key] === undefined) {
          process.env[key] = val;
        }
      }
    } catch {
      // Ignore unreadable .env files
    }
  }
}

function sanitizeSecret(text, secret) {
  if (!text) return '';
  let out = String(text);
  if (secret && secret.trim()) {
    out = out.split(secret.trim()).join('[REDACTED]');
    const enc = encodeURIComponent(secret.trim());
    if (enc) out = out.split(enc).join('[REDACTED]');
  }
  return out;
}

function readRequestBody(req) {
  return new Promise((resolve, reject) => {
    const chunks = [];
    let total = 0;
    req.on('data', (chunk) => {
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

function extractStrictJsonObject(raw) {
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
  return parsed;
}

function isValidAction(action) {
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

function finiteBounded(val, lo, hi, fallback = 0) {
  if (typeof val === 'boolean') return fallback;
  const n = Number(val);
  if (!Number.isFinite(n)) return fallback;
  return Math.max(lo, Math.min(hi, n));
}

function validateFailClosedProposal(raw, symbolicRulesEnabled) {
  const diagnosis =
    typeof raw.diagnosis === 'string' && raw.diagnosis.trim()
      ? raw.diagnosis.trim().slice(0, 320)
      : '基于当前场景遥测与历史教训生成的候选演化策略';
  const label =
    typeof raw.label === 'string' && raw.label.trim()
      ? raw.label.trim().slice(0, 120)
      : 'LLM 候选策略提案';

  const proposalType =
    raw.proposalType === 'symbolic_rule' && symbolicRulesEnabled ? 'symbolic_rule' : 'param_tuning';

  if (proposalType === 'symbolic_rule') {
    const r = raw.rule;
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
    // Anti-cheat invariant: symbolic_rule must not bundle speed/margin tuning
    return {
      diagnosis,
      proposalType: 'symbolic_rule',
      label,
      marginDelta: 0,
      cadenceDelta: 0,
      speedDelta: 0,
      rule: { predicate, action },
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

function buildSmartMockProposal(context) {
  const gen = Number(context.generation ?? 1);
  const symbolicEnabled = Boolean(context.symbolicRulesEnabled);
  const activePolicy = context.activePolicy ?? {};
  const existingRuleKeys = new Set(
    (activePolicy.guardRules ?? []).map((r) => `${r.predicate}->${r.action}`)
  );
  const lessons = Array.isArray(context.negativeLessons) ? context.negativeLessons : [];
  const triedLabels = new Set(lessons.map((l) => String(l.label ?? '')));

  const paramBank = [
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

  const ruleBank = [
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

function buildPrompts(context) {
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

function handleRsiApi(pathname, req, res) {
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
        const body = JSON.parse(rawBody || '{}');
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
        const data = await resp.json();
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
        const body = JSON.parse(rawBody || '{}');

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
                  '未检测到 GEMINI_API_KEY（请先配置环境变量/.env 或在右侧面板临时填入 Key，或切换为离线 Mock 演练模式）',
              })
            );
            return;
          }

          // Branch A: Official Gemini Decisions API (gemini-decision-2 / gemini-decision-1)
          if (isDecisionsModel) {
            const gen = Number(context.generation ?? 1);
            const activePolicy = context.activePolicy ?? {};
            const existingRules = new Set(
              (activePolicy.guardRules ?? []).map((r) => `${r.predicate}->${r.action}`)
            );

            const candidateCatalog = {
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
              const symCandidates = [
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

            const criteriaMap = {};
            for (const [k, v] of Object.entries(candidateCatalog)) {
              criteriaMap[k] = v.criteria;
            }

            const headers = { 'Content-Type': 'application/json' };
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

            const data = await resp.json();
            const choiceKey = data.answers?.best_mutation?.choice || 'param_balanced_speed';
            const chosen = candidateCatalog[choiceKey] || candidateCatalog.param_balanced_speed;
            const conf = Number(data.answers?.best_mutation?.confidence ?? 0);
            const safetyProb = Number(data.answers?.prioritize_safety?.noul ?? 0.5);
            const proposal = {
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

          const callGemini = async (includeThinking) => {
            const payload = {
              system_instruction: { parts: [{ text: systemPrompt }] },
              contents: [{ role: 'user', parts: [{ text: userPrompt }] }],
              generationConfig: {
                temperature,
                responseMimeType: 'application/json',
                ...(includeThinking ? { thinkingConfig } : {}),
              },
            };
            const headers = { 'Content-Type': 'application/json' };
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

          const data = await resp.json();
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
                '未检测到 API Key（请配置环境变量/.env 或填入会话 Key；本地 Ollama 地址免 Key）',
            })
          );
          return;
        }

        const headers = { 'Content-Type': 'application/json' };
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

        const data = await resp.json();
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
        const causeObj = err instanceof Error && 'cause' in err ? err.cause : null;
        const causeMsg =
          causeObj instanceof Error
            ? causeObj.message
            : causeObj && typeof causeObj === 'object' && 'code' in causeObj
              ? String(causeObj.code)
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

  res.statusCode = 405;
  res.end(JSON.stringify({ ok: false, error: 'Method not allowed' }));
}

function handleTron1bOfflineApi(pathname, missionPath, res) {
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
}

function serveStaticFile(distRoot, rawPathname, req, res) {
  if (req.method !== 'GET' && req.method !== 'HEAD') {
    res.statusCode = 405;
    res.setHeader('Content-Type', 'text/plain; charset=utf-8');
    res.end('Method Not Allowed');
    return;
  }

  let decodedPathname;
  try {
    decodedPathname = decodeURIComponent(rawPathname);
  } catch {
    res.statusCode = 400;
    res.setHeader('Content-Type', 'text/plain; charset=utf-8');
    res.end('Bad Request');
    return;
  }

  if (decodedPathname.includes('\0')) {
    res.statusCode = 400;
    res.setHeader('Content-Type', 'text/plain; charset=utf-8');
    res.end('Bad Request');
    return;
  }

  const relativePath = decodedPathname.replace(/^\/+/, '');
  let filePath = path.resolve(distRoot, relativePath);

  if (filePath !== distRoot && !filePath.startsWith(distRoot + path.sep)) {
    res.statusCode = 403;
    res.setHeader('Content-Type', 'text/plain; charset=utf-8');
    res.end('Forbidden');
    return;
  }

  let stat = null;
  if (existsSync(filePath)) {
    try {
      stat = statSync(filePath);
    } catch {
      stat = null;
    }
  }

  if (stat && stat.isDirectory()) {
    const dirIndex = path.join(filePath, 'index.html');
    if (existsSync(dirIndex)) {
      filePath = dirIndex;
      stat = statSync(filePath);
    } else {
      stat = null;
    }
  }

  if (!stat || !stat.isFile()) {
    // SPA fallback for extension-less GET requests
    if (!path.extname(decodedPathname)) {
      const spaIndex = path.join(distRoot, 'index.html');
      if (existsSync(spaIndex)) {
        filePath = spaIndex;
        stat = statSync(filePath);
      }
    }
  }

  if (!stat || !stat.isFile()) {
    res.statusCode = 404;
    res.setHeader('Content-Type', 'text/plain; charset=utf-8');
    res.end('Not Found');
    return;
  }

  const ext = path.extname(filePath).toLowerCase();
  const contentType = MIME_TYPES[ext] || 'application/octet-stream';
  const totalSize = stat.size;

  res.setHeader('Content-Type', contentType);
  res.setHeader('Accept-Ranges', 'bytes');

  const rangeHeader = req.headers.range;
  if (rangeHeader && typeof rangeHeader === 'string' && rangeHeader.startsWith('bytes=')) {
    const match = rangeHeader.match(/^bytes=(\d*)-(\d*)$/);
    if (match) {
      let start = match[1] === '' ? 0 : Number.parseInt(match[1], 10);
      let end = match[2] === '' ? totalSize - 1 : Number.parseInt(match[2], 10);

      if (match[1] === '' && match[2] !== '') {
        // Suffix range: bytes=-500
        const suffixLen = Number.parseInt(match[2], 10);
        start = Math.max(0, totalSize - suffixLen);
        end = totalSize - 1;
      }

      if (
        !Number.isFinite(start) ||
        !Number.isFinite(end) ||
        start < 0 ||
        end < start ||
        start >= totalSize
      ) {
        res.statusCode = 416;
        res.setHeader('Content-Range', `bytes */${totalSize}`);
        res.end();
        return;
      }

      end = Math.min(end, totalSize - 1);
      res.statusCode = 206;
      res.setHeader('Content-Range', `bytes ${start}-${end}/${totalSize}`);
      res.setHeader('Content-Length', String(end - start + 1));

      if (req.method === 'HEAD') {
        res.end();
        return;
      }

      const stream = createReadStream(filePath, { start, end });
      stream.on('error', () => {
        if (!res.headersSent) res.statusCode = 500;
        res.end();
      });
      stream.pipe(res);
      return;
    }
  }

  res.statusCode = 200;
  res.setHeader('Content-Length', String(totalSize));

  if (req.method === 'HEAD') {
    res.end();
    return;
  }

  const stream = createReadStream(filePath);
  stream.on('error', () => {
    if (!res.headersSent) res.statusCode = 500;
    res.end();
  });
  stream.pipe(res);
}

function listenOnce(server, host, port) {
  return new Promise((resolve, reject) => {
    const onError = (err) => {
      server.removeListener('listening', onListening);
      reject(err);
    };
    const onListening = () => {
      server.removeListener('error', onError);
      resolve(server.address());
    };
    server.once('error', onError);
    server.once('listening', onListening);
    server.listen(port, host);
  });
}

export async function startServer(options = {}) {
  loadDotEnvFiles();

  const distRoot = path.resolve(options.distDir || path.join(__dirname, 'dist'));
  const missionPath = path.join(distRoot, 'tron1b', 'mission.json');
  const host = options.host || process.env.A2UI_HOST || '127.0.0.1';
  const rawPort =
    options.port !== undefined
      ? Number(options.port)
      : Number(process.env.A2UI_PORT || process.env.PORT || 5174);
  const requestedPort = Number.isFinite(rawPort) && rawPort >= 0 ? rawPort : 5174;

  const server = http.createServer((req, res) => {
    const rawUrl = req.url || '/';
    const qIdx = rawUrl.indexOf('?');
    const pathname = qIdx >= 0 ? rawUrl.slice(0, qIdx) : rawUrl;

    if (
      pathname === '/api/rsi/llm-status' ||
      pathname === '/api/rsi/propose' ||
      pathname === '/api/rsi/list-models'
    ) {
      handleRsiApi(pathname, req, res);
      return;
    }

    if (pathname.startsWith('/api/') && !pathname.startsWith('/api/rsi/')) {
      handleTron1bOfflineApi(pathname, missionPath, res);
      return;
    }

    serveStaticFile(distRoot, pathname, req, res);
  });

  let addr;
  try {
    addr = await listenOnce(server, host, requestedPort);
  } catch (err) {
    if (err && err.code === 'EADDRINUSE' && requestedPort !== 0) {
      addr = await listenOnce(server, host, 0);
    } else {
      throw err;
    }
  }

  const actualPort = typeof addr === 'object' && addr ? addr.port : requestedPort;
  const displayHost = host === '0.0.0.0' || host === '::' ? '127.0.0.1' : host;
  const url = `http://${displayHost}:${actualPort}`;

  const close = () =>
    new Promise((resolve) => {
      server.close(() => resolve());
      if (typeof server.closeAllConnections === 'function') {
        server.closeAllConnections();
      }
    });

  return { server, host, port: actualPort, url, close };
}

const isDirectExecution =
  Boolean(process.argv[1]) &&
  path.resolve(fileURLToPath(import.meta.url)) === path.resolve(process.argv[1]);

if (isDirectExecution) {
  const args = process.argv.slice(2);
  let cliHost;
  let cliPort;
  let cliDist;
  for (const arg of args) {
    if (arg.startsWith('--host=')) cliHost = arg.slice(7);
    else if (arg.startsWith('--port=')) cliPort = Number(arg.slice(7));
    else if (arg.startsWith('--dist=')) cliDist = arg.slice(7);
  }

  startServer({ host: cliHost, port: cliPort, distDir: cliDist })
    .then((info) => {
      console.log(`A2UI Terminal v2 server running at ${info.url} (bind: ${info.host}:${info.port})`);
      const shutdown = () => {
        void info.close().then(() => process.exit(0));
      };
      process.on('SIGINT', shutdown);
      process.on('SIGTERM', shutdown);
    })
    .catch((err) => {
      console.error('Failed to start A2UI Terminal server:', err);
      process.exit(1);
    });
}
