// Run from project root: node tests/seasonalRsiEfficiency.mjs
import assert from 'node:assert/strict';
import { build } from 'esbuild';

const bundle = await build({
  stdin: {
    contents: ['seasonalEnv', 'rsiEfficiencyOptimizer']
      .map((name) => `export * from './src/sim/${name}';`)
      .join('\n'),
    resolveDir: process.cwd(),
  },
  bundle: true,
  format: 'esm',
  platform: 'node',
  write: false,
});

const {
  ALL_SEASONS,
  buildSeasonalDataset,
  runMultiRoundRsiOptimization,
  evaluatePolicyAcrossScenarios,
  ROUND0_BASELINE_POLICY,
} = await import(
  'data:text/javascript;base64,' + Buffer.from(bundle.outputFiles[0].contents).toString('base64')
);

// 1. Verify 4 seasonal environments & domain shift diversity
{
  const { trainScenarios, testScenarios } = buildSeasonalDataset();
  assert.equal(trainScenarios.length, 12, 'expected 4 seasons x 3 train seeds');
  assert.equal(testScenarios.length, 16, 'expected 4 seasons x 4 test seeds');

  const spring = testScenarios.find((s) => s.season.seasonId === 'spring_wet_mud_grass');
  const summer = testScenarios.find((s) => s.season.seasonId === 'summer_dense_canopy');
  const autumn = testScenarios.find((s) => s.season.seasonId === 'autumn_slippery_leaves');
  const winter = testScenarios.find((s) => s.season.seasonId === 'winter_snow_ice');

  assert.ok(spring.tallGrassZones.length >= 2, 'spring must include tall grass false obstacles');
  assert.ok(summer.terrain.obstacles.some((o) => o.zRange && o.zRange[0] > 2.0), 'summer must include overhead canopy');
  assert.ok(autumn.terrain.slopesDeg.some((s) => s > 25), 'autumn must include steep bank slopes');
  assert.ok(winter.terrain.validCells.some((v) => v === 0), 'winter must include validCells=0 unknown pit');
  assert.ok(winter.season.frictionMu < spring.season.frictionMu && winter.season.badFrameRate > summer.season.badFrameRate);
  console.log('1. Multi-season outdoor simulation environments (Spring/Summer/Autumn/Winter) PASSED');
}

// 2. Run Multi-Round RSI Efficiency Optimization (Round 0 -> Round 4)
{
  const { rounds, bestPolicy } = runMultiRoundRsiOptimization();
  assert.equal(rounds.length, 5, 'expected Round 0..4');

  for (const r of rounds) {
    assert.equal(r.promoted, true, `Round ${r.round} must pass safety & efficiency gate`);
    assert.equal(r.testSummary.collisionRatePct, 0, `Round ${r.round} must have 0% collision`);
    assert.equal(r.testSummary.hazardViolationRatePct, 0, `Round ${r.round} must have 0% hazard violation`);
    assert.equal(r.testSummary.srPct, 100, `Round ${r.round} must achieve 100% SR`);
    assert.ok(r.testSummary.p95StepMs < 20.0, `Round ${r.round} p95 ${r.testSummary.p95StepMs}ms must stay < 20ms WCET`);
    console.log(
      `Round ${r.round} | SR=${r.testSummary.srPct}% | SPL=${r.testSummary.meanSpl.toFixed(4)} | ` +
        `Time=${r.testSummary.meanTimeSec.toFixed(2)}s | EffSpd=${r.testSummary.meanEffectiveSpeedMps.toFixed(3)}m/s | ` +
        `PathEff=${r.testSummary.meanPathEfficiency.toFixed(4)} | Replans=${r.testSummary.meanReplanCount.toFixed(1)} | ` +
        `p95=${r.testSummary.p95StepMs.toFixed(3)}ms | Coll=${r.testSummary.collisionRatePct}% | Haz=${r.testSummary.hazardViolationRatePct}%`
    );
  }

  const r0 = rounds[0].testSummary;
  const r4 = rounds[4].testSummary;
  assert.ok(r4.meanSpl > r0.meanSpl + 0.015, `Round 4 SPL (${r4.meanSpl}) must improve over Round 0 (${r0.meanSpl})`);
  assert.ok(r4.meanTimeSec < r0.meanTimeSec * 0.65, `Round 4 time (${r4.meanTimeSec}s) must cut Round 0 (${r0.meanTimeSec}s) by >35%`);
  assert.ok(r4.meanEffectiveSpeedMps > r0.meanEffectiveSpeedMps * 1.4, 'Round 4 effective speed must improve >40%');
  assert.ok(r4.meanReplanCount < r0.meanReplanCount * 0.25, 'Round 4 event-driven replanning must cut replans by >75%');
  assert.equal(bestPolicy.enableSpeedEnvelope && bestPolicy.enablePathSmoothing && bestPolicy.enableTallGrassPassThrough && bestPolicy.enableEventDrivenReplan, true);

  // Per-season check for Round 4
  for (const s of ALL_SEASONS) {
    const ps0 = rounds[0].perSeasonTest[s];
    const ps4 = rounds[4].perSeasonTest[s];
    assert.equal(ps4.collisionRatePct, 0);
    assert.equal(ps4.hazardViolationRatePct, 0);
    assert.ok(ps4.meanTimeSec < ps0.meanTimeSec, `${s} Round 4 time must beat Round 0`);
    console.log(
      `  Season ${s}: R0(${ps0.meanTimeSec.toFixed(2)}s, SPL ${ps0.meanSpl.toFixed(3)}) -> ` +
        `R4(${ps4.meanTimeSec.toFixed(2)}s, SPL ${ps4.meanSpl.toFixed(3)}, EffSpd ${ps4.meanEffectiveSpeedMps.toFixed(2)}m/s)`
    );
  }
  console.log('2. Multi-round RSI efficiency optimization (Round 0 -> Round 4) PASSED');

  // 3. Quick single-method sanity check: disabling SpeedEnvelope or TallGrassPassThrough degrades efficiency cleanly
  const { testScenarios } = buildSeasonalDataset();
  const noSpeed = evaluatePolicyAcrossScenarios(testScenarios, { ...bestPolicy, enableSpeedEnvelope: false }).summary;
  const noGrass = evaluatePolicyAcrossScenarios(testScenarios, { ...bestPolicy, enableTallGrassPassThrough: false }).summary;
  const baselineCheck = evaluatePolicyAcrossScenarios(testScenarios, ROUND0_BASELINE_POLICY).summary;
  assert.ok(noSpeed.meanTimeSec > r4.meanTimeSec, 'disabling SpeedEnvelope must increase time-to-goal');
  assert.ok(noGrass.meanSpl < r4.meanSpl, 'disabling TallGrassPassThrough must lower SPL');
  assert.equal(baselineCheck.meanTimeSec, r0.meanTimeSec);
  console.log('3. Individual efficiency method contribution sanity check PASSED');
}

console.log('ALL SEASONAL RSI EFFICIENCY TESTS PASSED.');
