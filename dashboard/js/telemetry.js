/* =====================================================================
   SafePath – LIVE JSON TELEMETRY PANEL  (ADDED)
   Shows the packet from GET /api/telemetry (firmware section
   "ADDED: FULL JSON TELEMETRY"). Read-only: it never sends commands.

   To keep the command link fast it only polls while the card is OPEN,
   never while another request to the robot is in flight, once a second
   when idle and every 2.5 s while a mapping / mission task is running.
   ===================================================================== */
(function () {
  'use strict';
  const $ = s => document.querySelector(s);
  const card = $('#teleCard'), meta = $('#teleMeta'), gridEl = $('#teleGrid'), pre = $('#teleJson');
  if (!card) return;

  let last = null, lastAt = 0, lastSeq = null, busy = false, nextAt = 0, err = '', latency = 0;
  const rate = [];                                   // arrival times, for packets/second

  const esc = s => String(s).replace(/[&<>]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' }[c]));
  function highlight(obj) {
    return esc(JSON.stringify(obj, null, 2)).replace(
      /("(?:\\.|[^"\\])*")(\s*:)?|\b(true|false|null)\b|(-?\d+(?:\.\d+)?)/g,
      (m, str, colon, lit, num) => str ? (colon ? `<span class="k">${str}</span>${colon}` : `<span class="s">${str}</span>`)
        : lit ? `<span class="b">${lit}</span>` : `<span class="n">${num}</span>`);
  }
  const cm = s => (s && s.valid ? s.distance_cm.toFixed(1) + ' cm' : null);
  function cell(label, value, na) { return `<div><span>${label}</span><b${value == null ? ' class="na"' : ''}>${value == null ? (na || 'no echo') : esc(value)}</b></div>`; }

  function render() {
    const now = Date.now(), age = last ? now - lastAt : null;
    const chips = [];
    if (err) chips.push(`<span class="chip bad">${esc(err)}</span>`);
    if (last) {
      chips.push(`<span class="chip ${age < 3000 ? 'ok' : 'warn'}">${age < 3000 ? 'live' : 'stale'} · ${(age / 1000).toFixed(1)} s ago</span>`);
      chips.push(`<span class="chip">seq ${last.seq}</span>`);
      chips.push(`<span class="chip">${latency.toFixed(0)} ms reply</span>`);
      const recent = rate.filter(t => now - t < 10000);
      if (recent.length > 1) chips.push(`<span class="chip">${(recent.length / ((now - recent[0]) / 1000 || 1)).toFixed(1)} pkt/s</span>`);
    } else if (!err) chips.push('<span>Waiting for the first packet…</span>');
    meta.innerHTML = chips.join('');
    if (!last) { gridEl.innerHTML = ''; return; }
    const s = last.sensors || {}, f = s.front || {}, r = s.rear || {};
    gridEl.innerHTML = [
      cell(`Front · ${f.height_cm} cm high`, cm(f)),
      cell(`Rear · ${r.height_cm} cm high`, cm(r)),
      cell('Servo', last.servo ? last.servo.angle_deg + '°' : null, '—'),
      cell('Motors', last.motion ? `${last.motion.state} · PWM ${last.motion.speed_pwm}` : null, '—'),
      cell('Command', last.command ? `#${last.command.id} ${last.command.state} / ${last.command.result}` : null, '—'),
      cell('Uptime', (last.uptime_ms / 1000).toFixed(1) + ' s'),
      cell('Wi-Fi', last.wifi ? `${last.wifi.ssid} · ${last.wifi.clients} client(s)` : null, '—'),
      cell('Battery', last.battery && last.battery.available ? last.battery.volts + ' V' : null, 'not measured')
    ].join('');
    pre.innerHTML = highlight(last);
  }

  async function tick() {
    const api = window.SafePath;
    if (!card.open || !api || !api.connected || !api.robot || busy) return;
    if (typeof api.robot.telemetry !== 'function') { err = 'Telemetry not supported by this connection'; render(); return; }
    const now = Date.now();
    if (now < nextAt || api.robot.inFlight > 0) return;
    nextAt = now + (api.running ? 2500 : 1000);
    busy = true;
    const t0 = performance.now();
    try {
      const j = await api.robot.telemetry();
      latency = performance.now() - t0;
      if (j && j.type === 'telemetry') {
        if (j.seq !== lastSeq) { rate.push(Date.now()); while (rate.length > 30) rate.shift(); }
        lastSeq = j.seq; last = j; lastAt = Date.now(); err = '';
      } else err = 'Unexpected reply';
    } catch (e) {
      err = /404/.test(e.message) ? 'Upload the updated firmware (adds /api/telemetry)' : 'No reply from robot';
    } finally { busy = false; render(); }
  }
  setInterval(tick, 200);
  setInterval(() => { if (card.open && last) render(); }, 1000);   // keeps the "x s ago" chip honest
  card.addEventListener('toggle', () => { nextAt = 0; if (card.open) render(); });

  $('#teleCopy').addEventListener('click', async () => {
    if (!last) return;
    try { await navigator.clipboard.writeText(JSON.stringify(last, null, 2)); $('#teleCopy').textContent = 'Copied ✓'; }
    catch (e) { $('#teleCopy').textContent = 'Copy blocked'; }
    setTimeout(() => { $('#teleCopy').textContent = 'Copy JSON'; }, 1500);
  });
  $('#teleSave').addEventListener('click', () => {
    if (!last) return;
    const a = document.createElement('a');
    a.href = URL.createObjectURL(new Blob([JSON.stringify(last, null, 2)], { type: 'application/json' }));
    a.download = `safepath-telemetry-${last.seq}.json`; a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 2000);
  });
})();
