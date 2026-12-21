(() => {
  const video = document.getElementById('mode-video-stationarity');
  const strip = document.getElementById('supervisedStrip');
  const stationarity = video || document.createElement('span');
  const body = document.createElement('span');
  const badge = document.createElement('span');

  if (!video) {
    const host = strip || (() => {
      const s = document.createElement('section');
      s.style.cssText = 'margin:10px 0;padding:8px 14px;background:#111923;border:1px solid #22303d;border-radius:9px;color:#dce8f4;font:12px system-ui;display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap';
      (document.querySelector('.app') || document.body).prepend(s);
      return s;
    })();
    badge.className = 'pill';
    badge.textContent = '主控待连接';
    body.style.cssText = 'color:#c8d6e5;font-size:12px';
    stationarity.style.cssText = 'color:#8fa3b8;font-size:11px';
    const left = document.createElement('div');
    left.style.cssText = 'display:flex;align-items:center;gap:10px;flex-wrap:wrap;min-width:0';
    const label = document.createElement('strong');
    label.style.cssText = 'font-size:12px;color:#e7edf5;white-space:nowrap';
    label.textContent = '原地模式状态';
    left.append(label, badge, body, stationarity);

    const link = document.createElement('a');
    link.href = 'http://127.0.0.1:8768/';
    link.target = '_blank';
    link.rel = 'noopener';
    link.textContent = '模式操作台 (8768) ↗';
    link.style.cssText = 'color:#70d6c2;font-size:11px;text-decoration:none;white-space:nowrap';
    host.replaceChildren(left, link);
  }

  async function update() {
    try {
      const response = await fetch('/supervised_modes_status.json', {cache: 'no-store'});
      if (!response.ok) throw Error('主控状态未就绪');
      const status = await response.json();
      const main = status.main || {};
      const modes = main.supervised_modes || {};
      const stale = (Date.now() / 1000 - status.pc_time > 5) || (status.main_age_s > 5);
      if (stale) {
        badge.className = 'pill expired';
        badge.textContent = (main.mode || '离线') + ' · 缓存';
        body.textContent = '状态快照超过 5s 未刷新';
        stationarity.textContent = video ? '主控状态超过 5s 未刷新' : '';
        return;
      }
      const process = status.running ? '执行中' : status.result?.complete ? '往返完成' : '待命';
      badge.className = 'pill ' + (status.error ? 'expired' : 'live');
      badge.textContent = (main.mode || '未知') + ' · ' + process;
      const summary = `模式指令 ${main.mode_sent || 0} · 速度指令 ${main.velocity_sent || 0}`;
      body.textContent = (status.error || summary) + (modes.human_takeover_required ? ` · 接管：${modes.reason}` : '');

      const walk = modes.receipts?.find(r => r.operation === 'walk')?.stationarity;
      const observation = main.mode === 'WALK' ? modes.stationary_observation : walk;
      const offsets = observation?.sources;
      const mm = n => Number.isFinite(n) ? (n * 1000).toFixed(1) + ' 毫米' : '—';
      const detail = offsets ? `WALK ${observation.ready ? '停稳' : '待停稳'}，轮端 ${mm(offsets.wheel?.offset_m)}，雷达 ${mm(offsets.lidar?.offset_m)}` : '';

      const roundtrip = modes.roundtrip_displacement;
      const cm = n => Number.isFinite(n) ? (n * 100).toFixed(1) + ' 厘米' : '—';
      const sources = roundtrip?.sources;
      const whole = sources ? `｜整程估计 峰值（轮端／雷达）${cm(sources.wheel?.peak?.xy_m)}／${cm(sources.lidar?.peak?.xy_m)}`
        + (roundtrip.end_at != null ? `，首尾 ${cm(sources.wheel?.endpoint?.xy_m)}／${cm(sources.lidar?.endpoint?.xy_m)}`
          + (roundtrip.dual_source_complete ? '' : '，双源记录不完整') : '') : '';

      stationarity.textContent = video ? `${badge.textContent} · ${body.textContent} ${detail}${whole}` : `${detail}${whole}`;
    } catch (error) {
      badge.className = 'pill';
      badge.textContent = '未连接';
      body.textContent = error.message;
      stationarity.textContent = video ? error.message : '';
    }
  }
  update();
  setInterval(update, 1000);
})();
