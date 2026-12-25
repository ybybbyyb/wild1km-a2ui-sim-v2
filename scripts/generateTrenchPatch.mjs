#!/usr/bin/env node
/**
 * Pure-Node Unified Diff Patch & SHA-256 Audit Generator for A2UI-Solid Trench Candidate.
 * Writes:
 *   - reports/kosmo1124_trench_physics/candidate_changes.patch
 *   - reports/kosmo1124_trench_physics/checksums.json
 */
import { createHash } from 'node:crypto';
import { existsSync, mkdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import path from 'node:path';

const ROOT = process.cwd();
const REPORT_DIR = path.join(ROOT, 'reports', 'kosmo1124_trench_physics');
const ROLLBACK_DIR = path.join(REPORT_DIR, 'rollback');

const MODIFIED_FILES = [
  'src/sim/types.ts',
  'src/sim/indoorScan.ts',
  'src/sim/rsiEngine.ts',
  'src/sim/rsiNavModules.ts',
  'src/a2ui/components/WildTerrainViewport.tsx',
  'vite.config.ts',
];

const ADDED_CODE_FILES = [
  'scripts/extractTrenchSupport.mjs',
  'src/sim/trenchPhysics.ts',
  'trench_candidate.html',
  'src/trenchPreview.css',
  'src/trenchPreviewMain.tsx',
  'scripts/serveTrenchCandidate.py',
  'tests/trenchPhysicsRegression.mjs',
  'tests/trenchPhysicsRegressionV2.mjs',
  'tests/trenchPhysicsRegressionV3.mjs',
  'scripts/generateTrenchPatch.mjs',
  'scripts/runAllTrenchChecks.mjs',
  'scripts/runTrenchPhysicsV2Checks.mjs',
  'reports/kosmo1124_trench_physics/README_RUNBOOK.md',
];

const PRESERVED_BASELINE_FILES = [
  'public/assets/indoor-scans/indoor_kosmo1124/solid.glb',
  'public/assets/indoor-scans/indoor_kosmo1124/mesh.glb',
  'public/assets/indoor-scans/indoor_kosmo1124/walk.bin',
  'public/assets/indoor-scans/indoor_kosmo1124/grid.bin',
  'public/assets/indoor-scans/indoor_kosmo1124/meta.json',
  'public/assets/indoor-scans/indoor_kosmo1124/trajectory.json',
  'public/assets/indoor-scans/indoor_kosmo1124/obstacles.json',
  'public/assets/indoor-scans/indoor_kosmo1124/splats.bin',
  'public/assets/indoor-scans/indoor_kosmo1124/preview.jpg',
  'serve.py',
  'index.html',
  'src/App.tsx',
  'src/sim/solidWalk.ts',
];

const CANDIDATE_ASSET_FILES = [
  'public/assets/indoor-scans/indoor_kosmo1124/solid_trench_candidate.glb',
  'public/assets/indoor-scans/indoor_kosmo1124/trench_candidate/support_patch.bin',
  'public/assets/indoor-scans/indoor_kosmo1124/trench_candidate/support_patch.json',
  'public/assets/indoor-scans/indoor_kosmo1124/trench_candidate/regression_summary.json',
  'reports/kosmo1124_trench_physics/trench_geometry_extract.json',
  'reports/kosmo1124_trench_physics/regression_summary.json',
  'reports/kosmo1124_trench_physics/regression_summary_v2.json',
  'reports/kosmo1124_trench_physics/REGRESSION_REPORT_V2.md',
  'reports/kosmo1124_trench_physics/regression_summary_v3.json',
  'reports/kosmo1124_trench_physics/REGRESSION_REPORT_V3.md',
];

function sha256File(relPath) {
  const full = path.join(ROOT, relPath);
  if (!existsSync(full)) return null;
  const h = createHash('sha256');
  h.update(readFileSync(full));
  return {
    exists: true,
    bytes: statSync(full).size,
    sha256: h.digest('hex'),
  };
}

/**
 * Simple patience-style bounded LCS unified diff for line arrays.
 */
function buildUnifiedDiff(relPath, oldText, newText) {
  const a = oldText.replace(/\r\n/g, '\n').split('\n');
  const b = newText.replace(/\r\n/g, '\n').split('\n');
  if (oldText === newText) return '';

  // Trim identical prefix and suffix to keep LCS table small on large files
  let pre = 0;
  while (pre < a.length && pre < b.length && a[pre] === b[pre]) pre++;
  let suf = 0;
  while (
    suf < a.length - pre &&
    suf < b.length - pre &&
    a[a.length - 1 - suf] === b[b.length - 1 - suf]
  ) {
    suf++;
  }

  const midA = a.slice(pre, a.length - suf);
  const midB = b.slice(pre, b.length - suf);

  const ops = [];
  for (let i = 0; i < pre; i++) ops.push({ type: ' ', line: a[i], ai: i, bi: i });

  if (midA.length * midB.length <= 2_500_000) {
    const m = midA.length;
    const n = midB.length;
    const dp = new Int32Array((m + 1) * (n + 1));
    const stride = n + 1;
    for (let i = m - 1; i >= 0; i--) {
      for (let j = n - 1; j >= 0; j--) {
        dp[i * stride + j] =
          midA[i] === midB[j]
            ? 1 + dp[(i + 1) * stride + (j + 1)]
            : Math.max(dp[(i + 1) * stride + j], dp[i * stride + (j + 1)]);
      }
    }
    let i = 0;
    let j = 0;
    while (i < m && j < n) {
      if (midA[i] === midB[j]) {
        ops.push({ type: ' ', line: midA[i], ai: pre + i, bi: pre + j });
        i++;
        j++;
      } else if (dp[(i + 1) * stride + j] >= dp[i * stride + (j + 1)]) {
        ops.push({ type: '-', line: midA[i], ai: pre + i, bi: pre + j });
        i++;
      } else {
        ops.push({ type: '+', line: midB[j], ai: pre + i, bi: pre + j });
        j++;
      }
    }
    while (i < m) {
      ops.push({ type: '-', line: midA[i], ai: pre + i, bi: pre + j });
      i++;
    }
    while (j < n) {
      ops.push({ type: '+', line: midB[j], ai: pre + i, bi: pre + j });
      j++;
    }
  } else {
    for (let i = 0; i < midA.length; i++) ops.push({ type: '-', line: midA[i], ai: pre + i, bi: pre });
    for (let j = 0; j < midB.length; j++) ops.push({ type: '+', line: midB[j], ai: pre + midA.length, bi: pre + j });
  }

  for (let k = 0; k < suf; k++) {
    const ai = a.length - suf + k;
    const bi = b.length - suf + k;
    ops.push({ type: ' ', line: a[ai], ai, bi });
  }

  // Group edits into hunks with 3 lines of context
  const CTX = 3;
  const hunks = [];
  let idx = 0;
  while (idx < ops.length) {
    if (ops[idx].type === ' ') {
      idx++;
      continue;
    }
    const start = Math.max(0, idx - CTX);
    let end = idx;
    while (end < ops.length) {
      if (ops[end].type !== ' ') {
        end++;
        continue;
      }
      let nextChange = end;
      while (nextChange < ops.length && nextChange - end <= CTX * 2 && ops[nextChange].type === ' ') {
        nextChange++;
      }
      if (nextChange < ops.length && ops[nextChange].type !== ' ') {
        end = nextChange;
      } else {
        end = Math.min(ops.length, end + CTX);
        break;
      }
    }
    const slice = ops.slice(start, end);
    const oldStart = (slice[0]?.ai ?? 0) + 1;
    const newStart = (slice[0]?.bi ?? 0) + 1;
    const oldLen = slice.filter((o) => o.type === ' ' || o.type === '-').length;
    const newLen = slice.filter((o) => o.type === ' ' || o.type === '+').length;
    const header = `@@ -${oldStart},${oldLen} +${newStart},${newLen} @@`;
    hunks.push([header, ...slice.map((o) => `${o.type}${o.line}`)].join('\n'));
    idx = end;
  }

  if (hunks.length === 0) return '';
  return [`--- a/${relPath}`, `+++ b/${relPath}`, ...hunks, ''].join('\n');
}

mkdirSync(REPORT_DIR, { recursive: true });

const patchChunks = [
  `# A2UI-Solid Kosmo1124 Cable-Trench Candidate Patch`,
  `# Generated at: ${new Date().toISOString()}`,
  `# Rollback dir: reports/kosmo1124_trench_physics/rollback/`,
  '',
];

const modifiedAudit = {};
for (const rel of MODIFIED_FILES) {
  const rbPath = path.join(ROLLBACK_DIR, rel);
  const curPath = path.join(ROOT, rel);
  if (!existsSync(rbPath) || !existsSync(curPath)) {
    throw new Error(`Missing rollback or current file for diff: ${rel}`);
  }
  const oldTxt = readFileSync(rbPath, 'utf8');
  const newTxt = readFileSync(curPath, 'utf8');
  const diff = buildUnifiedDiff(rel, oldTxt, newTxt);
  if (diff) patchChunks.push(diff);
  modifiedAudit[rel] = {
    rollback: sha256File(path.relative(ROOT, rbPath)),
    current: sha256File(rel),
    changed: oldTxt !== newTxt,
  };
}

patchChunks.push('# Added Candidate Files:');
const addedAudit = {};
for (const rel of ADDED_CODE_FILES) {
  patchChunks.push(`#   + ${rel}`);
  addedAudit[rel] = sha256File(rel);
}

const patchPath = path.join(REPORT_DIR, 'candidate_changes.patch');
writeFileSync(patchPath, patchChunks.join('\n') + '\n');

const preservedAudit = {};
for (const rel of PRESERVED_BASELINE_FILES) {
  preservedAudit[rel] = sha256File(rel);
}

const candidateAssetAudit = {};
for (const rel of CANDIDATE_ASSET_FILES) {
  candidateAssetAudit[rel] = sha256File(rel);
}

const checksums = {
  schema: 'kosmo1124_trench_checksums_v1',
  generatedAt: new Date().toISOString(),
  modifiedSourceFiles: modifiedAudit,
  addedCodeFiles: addedAudit,
  preservedBaselineFiles: preservedAudit,
  candidateAssetFiles: candidateAssetAudit,
};

const checksumsPath = path.join(REPORT_DIR, 'checksums.json');
writeFileSync(checksumsPath, JSON.stringify(checksums, null, 2));

console.log(`Generated unified patch: ${patchPath}`);
console.log(`Generated SHA-256 manifest: ${checksumsPath}`);
