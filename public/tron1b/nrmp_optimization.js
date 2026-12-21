// Offline evidence view.
const nrmpSection = document.createElement('section');
nrmpSection.innerHTML = `<h2>NRMP 参数装配与缓存</h2><p id="nrmpStatus" class="muted">读取对照进度…</p><div id="nrmpResults"></div><p id="nrmpScope" hidden></p>`;
(document.getElementById('offlineExperimentsSlot') || document.querySelector('main')).append(nrmpSection);
async function updateNRMP() {
  try {
    const f = await fetch('/nrmp_report.json?t=' + Date.now(), {cache: 'no-store'});
    if (!f.ok) throw Error('暂无 NRMP 报告');
    const r = await f.json();
    document.getElementById('nrmpStatus').textContent = `${r.message} (${new Date(r.generated_at * 1000).toLocaleString()})`;
    const holder = document.getElementById('nrmpResults');
    holder.replaceChildren();
    if (r.status !== 'passed') return;
    const table = document.createElement('table');
    const header = table.insertRow();
    for (const x of ['实现', 'P50 / P95', '装配 P50', 'NRMP P50']) {
      const c = document.createElement('th');
      c.textContent = x;
      header.append(c);
    }
    for (const [key, label] of [['upstream', '原版'], ['assembly', '减少装配分配'], ['solve_only', '仅前向求解'], ['cached_canonical', '装配优化+缓存']]) {
      const s = r.planning[key], row = table.insertRow();
      for (const x of [label, `${s.ms.p50_ms.toFixed(2)} / ${s.ms.p95_ms.toFixed(2)} ms`, s.assembly_ms.p50_ms.toFixed(2) + ' ms', s.nrmp_ms.p50_ms.toFixed(2) + ' ms']) {
        const c = row.insertCell();
        c.textContent = x;
      }
    }
    holder.append(table);
    const p = document.createElement('p');
    p.textContent = `规划加速 ${r.planning_speedup.toFixed(2)}× · ${r.validation_cases} 组校验最大误差 ${r.max_error.toExponential(2)} · 缓存命中 ${r.requests.cached.p50_ms.toFixed(2)} ms`;
    holder.append(p);
  } catch (e) {
    document.getElementById('nrmpStatus').textContent = e.message;
  }
}
updateNRMP();
setInterval(updateNRMP, 5000);
