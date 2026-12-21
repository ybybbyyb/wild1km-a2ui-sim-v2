// Read-only offline experiment status.
(() => {
  const box = document.createElement('section');
  box.id = 'codegen-status';
  box.className = 'exp-card';
  box.style.cssText = 'padding:12px 14px;background:#0f1721;color:#dce8f4;border:1px solid #22303d;border-radius:9px;font:12px/1.55 system-ui';
  box.innerHTML = '<div style="display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:6px"><strong style="font-size:13px;color:#e7edf5">NRMP 代码生成 · Ashara 对照</strong><span class="links" style="display:flex;gap:10px;font-size:11px"></span></div><div class="codegen-content" style="color:#9eb0c2"></div>';
  const dest = document.getElementById('offlineExperimentsSlot') || document.querySelector('main') || document.body;
  dest.append(box);
  async function update() {
    try {
      const res = await fetch('/codegen_status.json?t=' + Date.now(), {cache: 'no-store'});
      if (!res.ok) throw Error(res.status);
      const r = await res.json();
      const content = box.querySelector('.codegen-content');
      const links = box.querySelector('.links');
      content.replaceChildren();
      links.replaceChildren();
      for (const text of [r.message, ...(r.lines || [])].filter(Boolean)) {
        const p = document.createElement('div');
        p.style.margin = '2px 0';
        p.textContent = text;
        content.append(p);
      }
      const a = document.createElement('a');
      a.href = '/tron1b/navigation_prep.html';
      a.textContent = '规划面板';
      a.style.color = '#70d6c2';
      links.append(a);
      if (r.report_url) {
        const b = document.createElement('a');
        b.href = r.report_url;
        b.textContent = '对照报告';
        b.style.color = '#81cef7';
        links.append(b);
      }
    } catch (e) {
      box.querySelector('.codegen-content').textContent = '暂无报告 (' + e.message + ')';
    }
  }
  update();
  setInterval(update, 5000);
})();
