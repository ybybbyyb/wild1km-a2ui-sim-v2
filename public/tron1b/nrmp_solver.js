// Read-only offline evidence.
const solverSection = document.createElement('section');
solverSection.innerHTML = '<h2>NRMP 求解路径加速 · Ashara</h2><p id="solverStatus" class="muted">读取复测结果…</p><div id="solverResults"></div>';
(document.getElementById('offlineExperimentsSlot') || document.querySelector('main')).append(solverSection);
async function updateSolver() {
  try {
    const response = await fetch('/nrmp_solver_report.json?t=' + Date.now(), {cache: 'no-store'});
    if (!response.ok) return;
    const report = await response.json();
    document.getElementById('solverStatus').textContent = report.message;
    const dest = document.getElementById('solverResults');
    dest.replaceChildren();
    if (report.table) {
      const table = document.createElement('table');
      for (const values of report.table) {
        const row = table.insertRow();
        for (const value of values) {
          const cell = row.insertCell();
          cell.textContent = value;
        }
      }
      dest.append(table);
    }
    for (const text of (report.lines || []).slice(0, 2)) {
      const p = document.createElement('p');
      p.textContent = text;
      dest.append(p);
    }
  } catch (e) {
    document.getElementById('solverStatus').textContent = '读取失败：' + e.message;
  }
}
updateSolver();
setInterval(updateSolver, 5000);
