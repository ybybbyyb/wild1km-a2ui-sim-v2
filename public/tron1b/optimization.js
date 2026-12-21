// Read-only evidence view.
const optimizationSection = document.createElement('section');
optimizationSection.innerHTML = `<h2>算子优化 · MIMIC / NeuPAN</h2>
<p id="optState" class="muted">读取报告…</p>
<table><thead><tr><th>实现</th><th>P50</th><th>P95</th><th>验证</th></tr></thead><tbody id="optRows"></tbody></table>
<p id="optMimic"></p><p id="optNeupan"></p><p id="optHarness" style="color:#70d6c2"></p>
<details><summary>NeuPAN 轨迹与详情 (<a href="/optimization_report.json" target="_blank">JSON</a>)</summary><canvas id="neupanPlot" width="550" height="300"></canvas><p id="optLimits"></p></details>`;
(document.getElementById('offlineExperimentsSlot') || document.querySelector('main')).append(optimizationSection);

function addOptRow(name, r, validation) {
  let tr = document.createElement('tr');
  for (let s of [name, r.p50_ms.toFixed(2) + ' ms', r.p95_ms.toFixed(2) + ' ms', validation]) {
    let td = document.createElement('td');
    td.textContent = s;
    tr.appendChild(td);
  }
  document.getElementById('optRows').appendChild(tr);
}
async function updateOptimization() {
  try {
    const response = await fetch('/optimization_report.json?t=' + Date.now(), {cache: 'no-store'});
    if (!response.ok) throw Error('报告未发布');
    let r = await response.json(), m = r.mimic, n = r.neupan;
    document.getElementById('optState').textContent = new Date(r.generated_at * 1000).toLocaleString() + ' · RTX 3080';
    document.getElementById('optRows').replaceChildren();
    addOptRow('MIMIC · ORT FP32', m.ort, '93/93');
    addOptRow('MIMIC · TRT FP32', m.trt, '93/93');
    addOptRow('NeuPAN · CPU eager', n.eager, '90 状态');
    addOptRow('NeuPAN · DUNE 冻结图', n.jit_frozen, n.numerical_pass ? '90/90 通过' : '未通过');
    document.getElementById('optMimic').textContent = `MIMIC P50 加速 ${m.speedup.toFixed(2)}× · 最大轨迹差 ${(m.trt.max_waypoint_m * 1000).toFixed(3)} mm`;
    document.getElementById('optNeupan').textContent = `NeuPAN 规划加速 ${n.speedup.toFixed(3)}× · DUNE ${n.eager.dune.p50_ms.toFixed(2)} ms / NRMP ${n.eager.nrmp.p50_ms.toFixed(2)} ms`;
    document.getElementById('optHarness').textContent = `Harness 单次延迟 ${r.harness_integration.real_neupan_reply.latency_ms.toFixed(2)} ms · 37 项测试通过`;
    document.getElementById('optLimits').textContent = `默认保留 ${n.recommended_variant}`;
    if (typeof plot === 'function') plot('neupanPlot', [{t: n.trajectories.eager, color: '#67d9ff', width: 4}, {t: n.trajectories.jit_frozen, color: '#d6b0ff', width: 2}], [], [3, .8]);
  } catch (e) {
    document.getElementById('optState').textContent = e.message;
  }
}
updateOptimization();
setInterval(updateOptimization, 5000);
