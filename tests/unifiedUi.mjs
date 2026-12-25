// Run from the project root with: node tests/unifiedUi.mjs
import assert from 'node:assert/strict';
import { existsSync, readdirSync, readFileSync } from 'node:fs';
import path from 'node:path';

const tronDir = path.join(process.cwd(), 'public', 'tron1b');
assert.ok(existsSync(tronDir), 'public/tron1b must exist');

const stagedFiles = readdirSync(tronDir);
assert.ok(stagedFiles.length >= 30, `expected >= 30 staged files in public/tron1b, got ${stagedFiles.length}`);

for (const reqFile of [
  'index.html',
  'corridor_a2ui.html',
  'mission.json',
  'depth_range.html',
  'backend_comparison.html',
  'navigation_prep.html',
  'codegen_status.js',
  'lowlevel_status.js',
  'supervised_modes_status.js',
]) {
  assert.ok(stagedFiles.includes(reqFile), `public/tron1b missing ${reqFile}`);
}

const bundledJs = stagedFiles.filter((f) => f.endsWith('.js'));
for (const file of stagedFiles.filter((f) => f.endsWith('.html'))) {
  const html = readFileSync(path.join(tronDir, file), 'utf8');
  assert.ok(!/href=(["'])\/(?:index\.html)?\1/.test(html), `${file} still contains unrewritten root href="/"`);
  for (const jsFile of bundledJs) {
    assert.ok(
      !html.includes(`src="/${jsFile}"`) && !html.includes(`src='/${jsFile}'`),
      `${file} still contains unrewritten src="/${jsFile}"`
    );
  }
}

const tronIndex = readFileSync(path.join(tronDir, 'index.html'), 'utf8');
assert.ok(tronIndex.includes('/api/mission'), 'TRON1B index.html must retain /api/mission endpoint');
const corridorHtml = readFileSync(path.join(tronDir, 'corridor_a2ui.html'), 'utf8');
assert.ok(corridorHtml.includes('/api/status'), 'corridor_a2ui.html must retain /api/status endpoint');

const appSrc = readFileSync(path.join(process.cwd(), 'src', 'App.tsx'), 'utf8');
for (const token of ["'sim'", "'tron1b'", "'corridor'", 'TronPadBridge', 'is-hidden']) {
  assert.ok(appSrc.includes(token), `src/App.tsx missing ${token}`);
}

for (const distFile of [
  'dist/index.html',
  'dist/tron1b/index.html',
  'dist/tron1b/corridor_a2ui.html',
  'dist/tron1b/mission.json',
]) {
  assert.ok(existsSync(path.join(process.cwd(), distFile)), `${distFile} must exist after build`);
}

console.log(`Unified UI test PASSED (${stagedFiles.length} staged TRON1B + Corridor files verified).`);
