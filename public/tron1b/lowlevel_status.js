// Read-only offline experiment status.
(() => {
  const dest = document.getElementById('offlineExperimentsSlot') || document.querySelector('main') || document.body;

  const box = document.createElement('section');
  box.id = 'lowlevel-status';
  box.className = 'exp-card';
  box.style.cssText = 'padding:12px 14px;background:#0f1721;color:#dce8f4;border:1px solid #22303d;border-radius:9px;font:12px/1.55 system-ui';
  box.innerHTML = '<div style="display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:6px"><strong style="font-size:13px;color:#e7edf5">导航后端接入 · DWA 算子实测</strong><span class="links" style="display:flex;gap:10px;font-size:11px"></span></div><div class="lowlevel-content" style="color:#9eb0c2"></div>';
  dest.append(box);

  const card = document.createElement('section');
  card.id = 'ds41f-harness-status';
  card.className = 'exp-card';
  card.style.cssText = 'padding:12px 14px;background:#0f1721;color:#dce8f4;border:1px solid #22303d;border-radius:9px;font:12px/1.55 system-ui';
  card.innerHTML = '<div style="display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:6px;flex-wrap:wrap"><strong style="font-size:13px;color:#e7edf5">DS4.1F · Harness 仿真闭环</strong><span class="ds-links" style="display:flex;gap:10px;font-size:11px;flex-wrap:wrap"></span></div><div class="ds-body" style="color:#9eb0c2"></div>';
  dest.append(card);

  async function update() {
    try {
      const res = await fetch('/lowlevel_status.json?t=' + Date.now(), {cache: 'no-store'});
      if (!res.ok) throw Error(res.status);
      const r = await res.json();

      const content = box.querySelector('.lowlevel-content');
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

      const data = r.ds41f_harness;
      const dsBody = card.querySelector('.ds-body');
      const dsLinks = card.querySelector('.ds-links');
      dsBody.replaceChildren();
      dsLinks.replaceChildren();
      if (!data) {
        dsBody.textContent = '暂无 DS4.1F 闭环记录';
        return;
      }
      const states = data.states || [];
      const summaryLine = document.createElement('div');
      summaryLine.textContent = `共 ${states.length} 组运行记录 · 更新于 ${data.published_at || '—'}`;
      dsBody.append(summaryLine);
      if (states.length) {
        const det = document.createElement('details');
        det.style.marginTop = '6px';
        const sum = document.createElement('summary');
        sum.style.cssText = 'cursor:pointer;color:#b8c4cf;font-size:11px;padding:2px 0';
        sum.textContent = `展开 ${states.length} 条仿真明细`;
        det.append(sum);
        for (const s of states) {
          const row = document.createElement('div');
          row.style.cssText = 'padding:3px 0;border-bottom:1px solid #1b2632;font-size:11px';
          const agent = s.agent === 'fixed' ? '固定路线' : s.agent === 'ds41f' ? 'DS4.1F' : '未知';
          row.textContent = `${s.run_id} · ${agent} · ${s.method}/${s.scene}: ${s.display_status || s.task_status} (MLLM ${s.mllm_calls ?? '-'} / 驱动 ${s.driver_calls ?? '-'})`;
          det.append(row);
        }
        dsBody.append(det);
      }
      const navItems = [
        [data.report_url, '回放报告'],
        ['http://127.0.0.1:18769/harness_architecture.html', '架构与延迟'],
        ['http://127.0.0.1:18769/ds41f_NAVDP_TERMINAL_REPORT.md', 'NavDP接管'],
        ['http://127.0.0.1:18769/ds41f_NAVDP_GPU_REPORT.md', 'GPU推理'],
        ['http://127.0.0.1:18769/ds41f_ASHARA_NAVDP_LATENCY.md', 'Ashara耗时']
      ];
      for (const [href, label] of navItems) {
        if (!href) continue;
        const l = document.createElement('a');
        l.href = href;
        l.textContent = label;
        l.style.color = '#81cef7';
        dsLinks.append(l);
      }
    } catch (e) {
      box.querySelector('.lowlevel-content').textContent = '暂无报告 (' + e.message + ')';
    }
  }
  update();
  setInterval(update, 5000);
})();
