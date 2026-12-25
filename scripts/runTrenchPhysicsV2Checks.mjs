#!/usr/bin/env node
/**
 * Non-destructive V2 verification runner for Kosmo1124 Trench Candidate.
 * - Preserves live dist/ (does NOT run vite build or start any server).
 * - Preserves v1 regression_summary.json / REGRESSION_REPORT.md.
 * - Preserves pre-extracted geometry artifacts (GEOMETRY GATE = HOLD / openPairDerived=false).
 */
import { spawnSync } from 'node:child_process';
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import path from 'node:path';

const ROOT = process.cwd();
const REPORT_DIR = path.join(ROOT, 'reports', 'kosmo1124_trench_physics');
const EXTRACT_JSON = path.join(REPORT_DIR, 'trench_geometry_extract.json');

mkdirSync(REPORT_DIR, { recursive: true });
if (!existsSync(EXTRACT_JSON)) {
  throw new Error(`Missing pre-extracted report: ${EXTRACT_JSON}`);
}

const STEPS = [
  { name: 'tscNoEmit', cmd: 'npx', args: ['tsc', '--noEmit'] },
  { name: 'trenchPhysicsRegressionV2', cmd: 'node', args: ['tests/trenchPhysicsRegressionV2.mjs'] },
  { name: 'solidWalkTest', cmd: 'node', args: ['tests/solidWalk.mjs'] },
  { name: 'indoorScanTest', cmd: 'node', args: ['tests/indoorScan.mjs'] },
  { name: 'generateTrenchPatch', cmd: 'node', args: ['scripts/generateTrenchPatch.mjs'] },
];

const results = [];
let allPassed = true;

for (const step of STEPS) {
  const fullCmd = `${step.cmd} ${step.args.join(' ')}`;
  console.log(`\n>>> [${step.name}] ${fullCmd}`);
  const t0 = Date.now();
  const proc = spawnSync(step.cmd, step.args, {
    cwd: ROOT,
    encoding: 'utf8',
    maxBuffer: 16 * 1024 * 1024,
  });
  const durationMs = Date.now() - t0;
  const exitCode = proc.status ?? 1;
  if (proc.stdout) process.stdout.write(proc.stdout);
  if (proc.stderr) process.stderr.write(proc.stderr);
  if (exitCode !== 0) allPassed = false;

  results.push({
    name: step.name,
    command: fullCmd,
    exitCode,
    passed: exitCode === 0,
    durationMs,
    stdoutTail: (proc.stdout || '').split('\n').slice(-25).join('\n'),
    stderrTail: (proc.stderr || '').split('\n').slice(-25).join('\n'),
  });
}

const extractDoc = JSON.parse(readFileSync(EXTRACT_JSON, 'utf8'));
const geomPassed = Boolean(extractDoc.verificationPassed);

const logDoc = {
  schema: 'kosmo1124_trench_execution_log_v2',
  generatedAt: new Date().toISOString(),
  distPreservedUntouched: true,
  geometryGateStatus: geomPassed ? 'PASS' : 'HOLD',
  geometryVerificationPassed: geomPassed,
  geometryFailedChecks: Object.entries(extractDoc.checks || {})
    .filter(([, ok]) => !ok)
    .map(([k]) => k),
  v2ChecksAllPassed: allPassed,
  steps: results,
};

writeFileSync(path.join(REPORT_DIR, 'EXECUTION_LOG_V2.json'), JSON.stringify(logDoc, null, 2));

const md = [
  '# Kosmo1124 V2 物理与台阶安全验证执行摘要',
  '',
  `- 执行时间: ${logDoc.generatedAt}`,
  `- live \`dist/\` 保护: 未执行 vite build，未修改现有 5394 服务静态文件`,
  `- 几何提取总门控: **${logDoc.geometryGateStatus}** (verificationPassed=${geomPassed}, failedChecks=${logDoc.geometryFailedChecks.join(', ') || 'none'})`,
  `- V2 检查命令全部通过: **${allPassed ? 'YES' : 'NO'}**`,
  '',
  '| 步骤 | 命令 | Exit Code | 耗时(ms) | 状态 |',
  '|---|---|---:|---:|---|',
  ...results.map((r) => `| ${r.name} | \`${r.command}\` | ${r.exitCode} | ${r.durationMs} | ${r.passed ? 'PASS' : 'FAIL'} |`),
  '',
];
writeFileSync(path.join(REPORT_DIR, 'EXECUTION_SUMMARY_V2.md'), md.join('\n'));

if (!allPassed) {
  process.exit(1);
}
