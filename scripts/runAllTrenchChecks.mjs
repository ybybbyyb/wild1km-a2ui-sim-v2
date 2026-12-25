#!/usr/bin/env node
/**
 * Sequential verification runner for A2UI-Solid Kosmo1124 Trench Candidate.
 * Preserves existing geometry extraction output (including openPairDerived=false / HOLD)
 * unless explicitly invoked with --reextract.
 */
import { spawnSync } from 'node:child_process';
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import path from 'node:path';

const ROOT = process.cwd();
const REPORT_DIR = path.join(ROOT, 'reports', 'kosmo1124_trench_physics');
const PATCH_DIR = path.join(ROOT, 'public', 'assets', 'indoor-scans', 'indoor_kosmo1124', 'trench_candidate');
const EXTRACT_JSON = path.join(REPORT_DIR, 'trench_geometry_extract.json');
const reextract = process.argv.includes('--reextract');

mkdirSync(REPORT_DIR, { recursive: true });

for (const reqFile of [
  EXTRACT_JSON,
  path.join(PATCH_DIR, 'support_patch.json'),
  path.join(PATCH_DIR, 'support_patch.bin'),
  path.join(ROOT, 'public', 'assets', 'indoor-scans', 'indoor_kosmo1124', 'solid_trench_candidate.glb'),
]) {
  if (!existsSync(reqFile) && !reextract) {
    throw new Error(`Missing required extracted candidate artifact: ${reqFile}`);
  }
}

const STEPS = [
  ...(reextract
    ? [{ name: 'extractTrenchSupport', cmd: 'node', args: ['scripts/extractTrenchSupport.mjs'] }]
    : []),
  { name: 'tscCheck', cmd: 'npx', args: ['tsc', '-b'] },
  { name: 'generateTrenchPatch', cmd: 'node', args: ['scripts/generateTrenchPatch.mjs'] },
  { name: 'trenchPhysicsRegression', cmd: 'node', args: ['tests/trenchPhysicsRegression.mjs'] },
  { name: 'solidWalkTest', cmd: 'node', args: ['tests/solidWalk.mjs'] },
  { name: 'indoorScanTest', cmd: 'node', args: ['tests/indoorScan.mjs'] },
  { name: 'viteBuild', cmd: 'npm', args: ['run', 'build'] },
];

const results = [];
let allChecksPassed = true;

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
  if (exitCode !== 0) allChecksPassed = false;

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

const extractDoc = existsSync(EXTRACT_JSON) ? JSON.parse(readFileSync(EXTRACT_JSON, 'utf8')) : null;
const geomPassed = Boolean(extractDoc?.verificationPassed);

const execLog = {
  schema: 'kosmo1124_trench_execution_log_v1',
  generatedAt: new Date().toISOString(),
  reextracted: reextract,
  geometryGateStatus: geomPassed ? 'PASS' : 'HOLD',
  geometryVerificationPassed: geomPassed,
  geometryFailedChecks: Object.entries(extractDoc?.checks || {})
    .filter(([, ok]) => !ok)
    .map(([k]) => k),
  allChecksPassed,
  steps: results,
};

writeFileSync(path.join(REPORT_DIR, 'EXECUTION_LOG.json'), JSON.stringify(execLog, null, 2));

const md = [
  '# Kosmo1124 Trench Candidate Execution Summary',
  '',
  `- 执行时间: ${execLog.generatedAt}`,
  `- 几何提取门控 (Geometry Gate): **${execLog.geometryGateStatus}** (verificationPassed=${geomPassed}, failedChecks=${execLog.geometryFailedChecks.join(', ') || 'none'})`,
  `- 代码构建/物理诊断/回归命令结果: **${allChecksPassed ? 'ALL PASSED' : 'HAS FAILURES'}**`,
  '',
  '| 步骤 | 命令 | Exit Code | 耗时(ms) | 状态 |',
  '|---|---|---:|---:|---|',
  ...results.map((r) => `| ${r.name} | \`${r.command}\` | ${r.exitCode} | ${r.durationMs} | ${r.passed ? 'PASS' : 'FAIL'} |`),
  '',
];
writeFileSync(path.join(REPORT_DIR, 'EXECUTION_SUMMARY.md'), md.join('\n'));

console.log(`\nExecution log saved to reports/kosmo1124_trench_physics/EXECUTION_LOG.json`);
console.log(`Geometry Gate: ${execLog.geometryGateStatus}; Checks Passed: ${allChecksPassed}`);

if (!allChecksPassed) {
  process.exit(1);
}
