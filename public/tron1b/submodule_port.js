// Read-only offline evidence.
const portSection = document.createElement('section');
portSection.innerHTML = '<h2>算子移植 · RTX 3080</h2><p id="portStatus" class="muted">验证数值一致性…</p><div id="portResults"></div>';
(document.getElementById('offlineExperimentsSlot') || document.querySelector('main')).append(portSection);
async function updatePort() {
  try {
    const f = await fetch('/submodule_port.json?t=' + Date.now(), {cache: 'no-store'});
    if (!f.ok) return;
    const r = await f.json();
    document.getElementById('portStatus').textContent = r.message;
    const dest = document.getElementById('portResults');
    dest.replaceChildren();
    if (r.rows) {
      const t = document.createElement('table');
      for (const values of [['子模块', 'Torch GPU', '移植 GPU', 'CPU', '回传'], ...r.rows]) {
        const row = t.insertRow();
        for (const value of values) {
          const c = row.insertCell();
          c.textContent = value;
        }
      }
      dest.append(t);
    }
  } catch (e) {
    document.getElementById('portStatus').textContent = '读取失败：' + e.message;
  }
}
updatePort();
setInterval(updatePort, 5000);
