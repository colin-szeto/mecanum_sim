/**
 * ui.js — Browser front end for the Python simulator (sim.py, served by server.py).
 *
 * Owns rendering (canvas room + strip charts), DOM readouts, input (keyboard, on-screen
 * joystick, Logitech F310 gamepad), gamepad button bindings, and log recording.
 * Every physics step happens on the server. Each animation frame this page POSTs
 * /api/frame with the elapsed time, current input and queued commands; the server replies
 * with the full state plus only the log and trail rows this page has not seen yet.
 */
(function () {
  'use strict';
  const $ = id => document.getElementById(id);
  const H2 = Math.SQRT1_2;
  const WHEELS = ['FL', 'FR', 'RL', 'RR'];
  const ROLLER_AXIS = [[H2, -H2], [H2, H2], [H2, H2], [H2, -H2]];
  const WHEEL_POS = [[1, 1], [1, -1], [-1, 1], [-1, -1]];
  const ALIM_OFF = 12;
  const LOG_KEEP = 1200, TRAIL_MAX = 4000, TRAIL_DROP = 500;

  const WC = ['#4fb3e8', '#ff7a1a', '#8b6fd6', '#c99a1e'];
  const SKY = '#4fb3e8', ORANGE = '#ff7a1a', PURPLE = '#8b6fd6', GREY = '#8a9bb0';
  const clamp = (v, a, b) => (v < a ? a : v > b ? b : v);

  /* --------------------------- client state --------------------------- */
  let st = null;                 // last state from the server
  let epoch = null, logSeq = -1, trailSeq = -1;
  const logRows = [];            // 100 Hz samples for the strip charts
  const trail = [];              // [seq, x, y, ex, ey, dwx, dwy] room-view points
  const pending = [];            // commands waiting for the next frame request
  const input = { forward: 0, left: 0, rotate: 0 };
  const keys = {}, joy = { x: 0, y: 0, w: 0 };
  const gp = { live: false, id: '', lx: 0, ly: 0, rx: 0, ry: 0, prev: [] };
  const lastEdit = {};           // slider key -> time of last user edit
  let running = true, simSpeed = 1, owed = 0, last = performance.now();
  let inFlight = false, routesBuilt = false;
  let view = { sc: 1, ox: 0, oy: 0 };
  let recording = null;          // array of log rows while logging, else null
  let recStarted = 0;
  const queue = cmd => pending.push(cmd);

  /* ----------------------------- helpers ----------------------------- */
  let C = {};
  function readColors() { for (const k of ['ink', 'muted', 'line', 'panel', 'bg']) C[k] = getComputedStyle($('p-' + k)).color; }
  function fit(cv) {
    const b = cv.getBoundingClientRect(), d = window.devicePixelRatio || 1;
    const W = Math.max(1, Math.round(b.width * d)), H = Math.max(1, Math.round(b.height * d));
    if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
    const g = cv.getContext('2d'); g.setTransform(d, 0, 0, d, 0, 0);
    return [g, b.width, b.height];
  }
  const nice = x => { const p = 10 ** Math.floor(Math.log10(x)), f = x / p; return (f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10) * p; };
  const srcName = s => (s === 'deadwheel' ? 'dead-wheel' : 'encoder');

  /* ------------------------------ room ------------------------------ */
  function drawRoom() {
    const T = st.telemetry, P = st.params, SLIP = st.slip_threshold;
    const [g, W, H] = fit($('room')), R = P.room, sc = Math.min(W, H) / (R + 0.3), ox = (W - R * sc) / 2, oy = (H + R * sc) / 2;
    view = { sc, ox, oy };
    const X = x => ox + x * sc, Y = y => oy - y * sc;
    g.clearRect(0, 0, W, H);
    // Grid and walls
    g.strokeStyle = C.line; g.lineWidth = 1; g.beginPath();
    for (let v = 0.5; v < R; v += 0.5) { g.moveTo(X(v), Y(0)); g.lineTo(X(v), Y(R)); g.moveTo(X(0), Y(v)); g.lineTo(X(R), Y(v)); }
    g.stroke();
    g.lineWidth = 5; g.strokeStyle = T.wall_contact ? ORANGE : C.ink; g.strokeRect(X(0), Y(R), R * sc, R * sc);
    g.fillStyle = C.muted; g.font = '13px Inter,sans-serif'; g.fillText(`${R} m × ${R} m · grid 0.5 m`, X(0) + 8, Y(R) + 20);
    // Route / target
    if (st.mode === 'route') {
      const pts = st.waypoints, act = st.active_waypoint;
      g.setLineDash([3, 5]); g.strokeStyle = C.muted; g.lineWidth = 1; g.beginPath();
      pts.forEach((p, i) => i ? g.lineTo(X(p.x), Y(p.y)) : g.moveTo(X(p.x), Y(p.y))); g.closePath(); g.stroke(); g.setLineDash([]);
      pts.forEach((p, i) => { g.beginPath(); g.arc(X(p.x), Y(p.y), i === act ? 7 : 3.5, 0, 7); g.fillStyle = i === act ? SKY : C.muted; g.fill(); });
    }
    if (st.mode === 'click' && st.target) {
      const tx = X(st.target.x), ty = Y(st.target.y);
      g.strokeStyle = ORANGE; g.lineWidth = 2; g.beginPath(); g.arc(tx, ty, 9, 0, 7);
      g.moveTo(tx - 14, ty); g.lineTo(tx + 14, ty); g.moveTo(tx, ty - 14); g.lineTo(tx, ty + 14); g.stroke();
    }
    // Trails: the dashed one follows whichever odometry source is selected
    const useDw = st.odom_source === 'deadwheel';
    const path = (pts, col, dash, lw) => {
      if (pts.length < 2) return; g.setLineDash(dash); g.strokeStyle = col; g.lineWidth = lw; g.beginPath();
      pts.forEach((p, i) => i ? g.lineTo(X(p[0]), Y(p[1])) : g.moveTo(X(p[0]), Y(p[1]))); g.stroke(); g.setLineDash([]);
    };
    path(trail.map(p => (useDw ? [p[5], p[6]] : [p[3], p[4]])), C.muted, [6, 5], 1.5);
    path(trail.map(p => [p[1], p[2]]), SKY, [], 2.5);
    // Robot bodies (drawn in body-frame metres)
    const body = (x, y, th, fn) => { g.save(); g.translate(X(x), Y(y)); g.scale(sc, -sc); g.rotate(th); g.lineWidth = 1.5 / sc; fn(); g.restore(); };
    const od = T.odom_pose;
    body(od.x, od.y, od.th, () => { g.setLineDash([5 / sc, 4 / sc]); g.strokeStyle = C.muted; g.strokeRect(-P.BX, -P.BY, 2 * P.BX, 2 * P.BY); g.setLineDash([]); });
    const pz = T.pose;
    body(pz.x, pz.y, pz.th, () => {
      g.fillStyle = 'rgba(79,179,232,.35)'; g.strokeStyle = C.ink; g.fillRect(-0.2, -0.15, 0.4, 0.3); g.strokeRect(-0.2, -0.15, 0.4, 0.3);
      g.fillStyle = C.ink; g.beginPath(); g.moveTo(0.19, 0); g.lineTo(0.1, 0.06); g.lineTo(0.1, -0.06); g.fill();
      for (let i = 0; i < 4; i++) {
        const wh = T.wheels[i];
        const px = WHEEL_POS[i][0] * P.lx, py = WHEEL_POS[i][1] * P.ly, slip = Math.abs(wh.slip) > SLIP, u = clamp(Math.abs(wh.slip) / 0.25, 0, 1);
        g.fillStyle = slip ? `rgba(255,122,26,${0.55 + 0.45 * u})` : C.ink; g.fillRect(px - P.r, py - 0.028, 2 * P.r, 0.056);
        // Top-visible rollers (mirror of the contact roller)
        g.save(); g.beginPath(); g.rect(px - P.r, py - 0.028, 2 * P.r, 0.056); g.clip(); g.strokeStyle = C.bg; g.lineWidth = 1 / sc;
        const sg = -Math.sign(ROLLER_AXIS[i][1]);
        for (let k = -6; k <= 6; k++) { const o = px + k * 0.016; g.moveTo(o - 0.03, py - 0.03 * sg); g.lineTo(o + 0.03, py + 0.03 * sg); }
        g.stroke(); g.restore();
        // Contact force arrow
        const fs = 0.006, fx = wh.force * ROLLER_AXIS[i][0] * fs, fy = wh.force * ROLLER_AXIS[i][1] * fs;
        if (Math.hypot(fx, fy) > 0.01) {
          g.strokeStyle = slip ? ORANGE : WC[i]; g.lineWidth = 3 / sc; g.beginPath(); g.moveTo(px, py); g.lineTo(px + fx, py + fy); g.stroke();
          const an = Math.atan2(fy, fx), hl = 0.035; g.beginPath();
          g.moveTo(px + fx, py + fy); g.lineTo(px + fx - hl * Math.cos(an - 0.5), py + fy - hl * Math.sin(an - 0.5));
          g.moveTo(px + fx, py + fy); g.lineTo(px + fx - hl * Math.cos(an + 0.5), py + fy - hl * Math.sin(an + 0.5)); g.stroke();
        }
      }
      // Dead-wheel pods (drawn only when they are the odometry source, as small grey ticks)
      if (useDw) {
        g.fillStyle = C.muted;
        for (const [px, py] of [[0, P.dw_yl], [0, P.dw_yr], [P.dw_xp, 0]]) g.fillRect(px - 0.018, py - 0.018, 0.036, 0.036);
      }
    });
    // Velocity vector (0.5 s look-ahead)
    const vx = T.velocity.x * 0.5, vy = T.velocity.y * 0.5;
    if (Math.hypot(vx, vy) > 0.02) { g.strokeStyle = C.ink; g.lineWidth = 2; g.beginPath(); g.moveTo(X(pz.x), Y(pz.y)); g.lineTo(X(pz.x + vx), Y(pz.y + vy)); g.stroke(); }
  }

  /* ----------------------------- charts ----------------------------- */
  function chart(id, sers, o) {
    const log = logRows, [g, W, H] = fit($(id)); g.clearRect(0, 0, W, H);
    const n = log.length; if (n < 2) return;
    const t1 = log[n - 1].t, t0 = t1 - 10, L = 44, Rp = 8, T = 8, B = 22;
    let lo = Infinity, hi = -Infinity;
    for (const r of log) if (r.t >= t0) for (const s of sers) { const v = s.f(r); if (v < lo) lo = v; if (v > hi) hi = v; }
    for (const v of (o.inc || [])) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
    if (hi - lo < o.span) { const m = (hi + lo) / 2; lo = o.floor0 ? Math.max(0, m - o.span / 2) : m - o.span / 2; hi = lo + o.span; }
    const pad = (hi - lo) * 0.08; hi += pad; if (!(o.floor0 && lo >= 0)) lo -= pad;
    const sx = t => L + (t - t0) / 10 * (W - L - Rp), sy = v => T + (hi - v) / (hi - lo) * (H - T - B), st_ = nice((hi - lo) / 4);
    g.font = '13px Inter,sans-serif'; g.textAlign = 'right'; g.textBaseline = 'middle'; g.lineWidth = 1;
    for (let v = Math.ceil(lo / st_) * st_; v <= hi; v += st_) {
      const y = sy(v); g.strokeStyle = C.line; g.beginPath(); g.moveTo(L, y); g.lineTo(W - Rp, y); g.stroke();
      g.fillStyle = C.muted; g.fillText(+v.toFixed(3), L - 6, y);
    }
    g.textBaseline = 'alphabetic';
    for (let k = 0; k <= 10; k += W < 420 ? 5 : 2) { g.textAlign = k === 10 ? 'right' : k === 0 ? 'left' : 'center'; g.fillText(k === 10 ? 'now' : `−${10 - k}s`, sx(t0 + k), H - 5); }
    for (const r of (o.refs || [])) { g.setLineDash([4, 4]); g.strokeStyle = r.c || C.muted; g.beginPath(); g.moveTo(L, sy(r.v)); g.lineTo(W - Rp, sy(r.v)); g.stroke(); g.setLineDash([]); }
    for (const s of sers) {
      g.strokeStyle = s.c; g.lineWidth = s.w || 1.8; g.setLineDash(s.dash || []); g.beginPath(); let started = false;
      for (const r of log) { if (r.t < t0) continue; const x = sx(r.t), y = sy(s.f(r)); started ? g.lineTo(x, y) : (g.moveTo(x, y), started = true); }
      g.stroke(); g.setLineDash([]);
    }
  }
  const wheelSer = k => WHEELS.map((n, i) => ({ f: r => r[k][i], c: WC[i] }));
  const LG = {
    lg1: [...WHEELS.map((n, i) => [n, WC[i]]), ['± current limit', GREY]],
    lg2: [...WHEELS.map((n, i) => [n, WC[i]]), ['± slip threshold', ORANGE]],
    lg3: [['Actual', SKY], ['Commanded (after accel limit)', GREY]],
    lg4: [['Forward (body x)', SKY], ['Sideways (body y)', ORANGE]],
    lg5: [['x from start', SKY], ['y from start', PURPLE], ['Net displacement', ORANGE]],
    lg6: [['Position drift (cm)', ORANGE], ['Heading drift (°)', PURPLE], ['Battery bus (V)', SKY]],
  };
  for (const k in LG) $(k).innerHTML = LG[k].map(([n, c]) => `<span><i style="background:${c}"></i>${n}</span>`).join('');
  function drawCharts() {
    const P = st.params, SLIP = st.slip_threshold;
    chart('c1', wheelSer('I'), { span: 4, inc: [0], refs: [{ v: P.Ilim }, { v: -P.Ilim }] });
    chart('c2', wheelSer('sl'), { span: 0.2, inc: [0], refs: [{ v: SLIP, c: ORANGE }, { v: -SLIP, c: ORANGE }] });
    chart('c3', [{ f: r => r.vc, c: GREY, dash: [5, 4] }, { f: r => r.v, c: SKY, w: 2.2 }], { span: 0.5, inc: [0], floor0: true });
    chart('c4', [{ f: r => r.ax, c: SKY }, { f: r => r.ay, c: ORANGE }], { span: 2, inc: [0] });
    chart('c5', [{ f: r => r.x, c: SKY }, { f: r => r.y, c: PURPLE }, { f: r => r.disp, c: ORANGE }], { span: 1, inc: [0] });
    chart('c6', [{ f: r => r.drift, c: ORANGE }, { f: r => r.hd, c: PURPLE }, { f: r => r.vbus, c: SKY }], { span: 2, inc: [0, P.Vbat] });
  }

  /* ---------------------------- readouts ---------------------------- */
  $('wt').innerHTML = WHEELS.map((n, i) => `<tr><td><i style="background:${WC[i]}"></i>${n}</td><td id="w${i}r"></td><td id="w${i}i"></td><td id="w${i}s"></td><td id="w${i}n"></td><td><span class="chip" id="w${i}g"></span></td></tr>`).join('');
  function readouts() {
    const T = st.telemetry;
    T.wheels.forEach((w, i) => {
      $(`w${i}r`).textContent = w.rpm.toFixed(0); $(`w${i}i`).textContent = w.current.toFixed(1) + ' A';
      $(`w${i}s`).textContent = w.slip.toFixed(3); $(`w${i}n`).textContent = w.load.toFixed(0) + ' N';
      const ch = $(`w${i}g`); ch.textContent = w.slipping ? 'Slipping' : 'Grip'; ch.className = 'chip' + (w.slipping ? ' slip' : '');
    });
    $('fSpeed').textContent = T.speed.toFixed(2) + ' m/s'; $('fAcc').textContent = T.accel.toFixed(1) + ' m/s²';
    $('fCur').textContent = T.total_current.toFixed(1) + ' A';
    $('fSlip').textContent = T.slipping_count + ' of 4'; $('fSlip').className = T.slipping_count ? 'hot' : '';
    $('fDisp').textContent = T.net_displacement.toFixed(2) + ' m';
    $('fDrift').textContent = T.odom_drift_cm.toFixed(1) + ' cm';
    $('driftLabel').textContent = `Odometry drift (${srcName(T.odom_source)})`;
    $('msg').textContent = `t ${T.t.toFixed(1)} s · path ${T.path_length.toFixed(1)} m · energy ${T.energy_wh.toFixed(2)} Wh · peak ${T.peak_current.toFixed(1)} A`;
  }

  /* ----------------------------- controls ----------------------------- */
  const SL = [['vmax', 'Top speed', 0.2, 2.5, 0.05, 'm/s'], ['alim', 'Accel limit', 0.5, 12, 0.5, 'm/s²'], ['m', 'Mass', 5, 40, 0.5, 'kg'], ['h', 'CG height', 0.02, 0.3, 0.01, 'm'],
    ['mus', 'Peak floor grip μs', 0.2, 1.3, 0.05, ''], ['muk', 'Sliding grip μk', 0.1, 1.2, 0.05, ''], ['Ilim', 'Current limit', 5, 60, 1, 'A'], ['Vbat', 'Battery', 9, 14.8, 0.1, 'V'],
    ['G', 'Gear ratio', 3, 40, 0.1, ':1'], ['room', 'Room size', 2, 8, 0.25, 'm']];
  $('sliders').innerHTML = SL.map(([k, l, mn, mx, st_]) => `<label class="sl"><span>${l}<b id="v-${k}"></b></span><input type="range" id="s-${k}" min="${mn}" max="${mx}" step="${st_}"></label>`).join('');
  function syncSliders() {
    const P = st.params, now = performance.now();
    for (const [k, , , , stp, u] of SL) {
      // Don't fight a slider the user just moved: the server reply may predate that edit.
      if (now - (lastEdit[k] || 0) > 300) $('s-' + k).value = P[k];
      const dp = String(stp).split('.')[1]?.length || 0;
      $('v-' + k).textContent = k === 'alim' && P[k] >= ALIM_OFF ? 'off' : (+P[k]).toFixed(dp) + (u === ':1' ? ':1' : u ? ' ' + u : '');
    }
    const t = st.traction;
    $('insight').innerHTML = `Per wheel: motor can push <b>${t.push_n.toFixed(0)} N</b> at the rim (current-limited), the floor grips up to <b>${t.grip_n.toFixed(0)} N</b> before rollers slide. ` +
      (t.can_slip ? '<b style="color:var(--or)">Wheels can break loose</b> under hard acceleration.' : 'Motors cannot overpower grip — slip only from load transfer or impacts.') +
      ` Geared top speed ≈ <b>${t.top_speed.toFixed(2)} m/s</b>.`;
  }
  for (const [k] of SL) $('s-' + k).addEventListener('input', e => {
    const v = +e.target.value;
    lastEdit[k] = performance.now();
    if (st) st.params[k] = v;
    queue({ op: 'params', p: { [k]: v } });
    syncSliders();
  });
  document.querySelectorAll('[data-p]').forEach(b => b.addEventListener('click', () => queue({ op: 'preset', name: b.dataset.p })));

  $('route').addEventListener('change', e => { queue({ op: 'route', route: e.target.value }); if (st) st.mode = 'route'; showMode(); });
  $('odomsrc').addEventListener('change', e => queue({ op: 'odom_source', source: e.target.value }));
  $('nav').addEventListener('change', e => queue({ op: 'nav', nav: e.target.value }));
  $('loop').addEventListener('change', e => queue({ op: 'loop', loop: e.target.value }));
  $('field').addEventListener('change', e => queue({ op: 'field', on: e.target.checked }));

  function showMode() {
    const m = st ? st.mode : 'route';
    document.querySelectorAll('#modeSeg button').forEach(b => b.classList.toggle('on', b.dataset.v === m));
    $('manual').classList.toggle('on', m === 'manual');
  }
  function setMode(m) { queue({ op: 'mode', mode: m }); if (st) st.mode = m; showMode(); }
  document.querySelectorAll('#modeSeg button').forEach(b => b.addEventListener('click', () => setMode(b.dataset.v)));

  /* ------------------------- actions (buttons, keys, gamepad) ------------------------- */
  function toggleRun() { running = !running; $('run').textContent = running ? 'Pause' : 'Run'; }
  function resetOdom() { queue({ op: 'reset_odom' }); flash('Odometry reset to the current pose.'); }
  function flash(text) {
    $('recStatus').textContent = text;
    clearTimeout(flash.t); flash.t = setTimeout(updateRecStatus, 2500);
  }
  $('run').addEventListener('click', toggleRun);
  $('reset').addEventListener('click', () => queue({ op: 'reset' }));
  $('resetodom').addEventListener('click', resetOdom);
  $('speed').addEventListener('change', e => { simSpeed = +e.target.value; });

  $('room').addEventListener('pointerdown', e => {
    if (!st) return;
    const b = e.currentTarget.getBoundingClientRect();
    const x = (e.clientX - b.left - view.ox) / view.sc, y = (view.oy - (e.clientY - b.top)) / view.sc;
    if (x < 0 || y < 0 || x > st.params.room || y > st.params.room) return;
    queue({ op: 'goto', x, y }); setMode('click');
  });

  $('copy').addEventListener('click', async () => {
    const ta = $('csvOut');
    try {
      const csv = await (await fetch('api/csv?seconds=10')).text();
      ta.value = csv;
      await navigator.clipboard.writeText(csv);
      $('copy').textContent = 'Copied ✓'; ta.hidden = true;
      setTimeout(() => { $('copy').textContent = 'Copy last 10 s as CSV'; }, 1500);
    } catch (err) { ta.hidden = false; ta.select(); }
  });

  /* ------------------------------ logging ------------------------------ */
  // Columns of the saved CSV. Each row is one 100 Hz sample from the server.
  const LOG_COLS = [
    ['t_s', r => r.t.toFixed(3)],
    ...WHEELS.map((n, i) => [`I_${n}_A`, r => r.I[i].toFixed(3)]),
    ...WHEELS.map((n, i) => [`slip_${n}_mps`, r => r.sl[i].toFixed(4)]),
    ['speed_mps', r => r.v.toFixed(4)], ['cmd_speed_mps', r => r.vc.toFixed(4)],
    ['ax_body_mps2', r => r.ax.toFixed(3)], ['ay_body_mps2', r => r.ay.toFixed(3)],
    ['true_x_m', r => r.px.toFixed(4)], ['true_y_m', r => r.py.toFixed(4)], ['true_th_rad', r => r.pth.toFixed(5)],
    ['encoder_x_m', r => r.ex.toFixed(4)], ['encoder_y_m', r => r.ey.toFixed(4)], ['encoder_th_rad', r => r.eth.toFixed(5)],
    ['deadwheel_x_m', r => r.dwx.toFixed(4)], ['deadwheel_y_m', r => r.dwy.toFixed(4)], ['deadwheel_th_rad', r => r.dwth.toFixed(5)],
    ['drift_encoder_cm', r => r.drift_enc.toFixed(2)], ['drift_deadwheel_cm', r => r.drift_dw.toFixed(2)],
    ['odom_source', r => r.src],
    ['vbus_V', r => r.vbus.toFixed(3)], ['ibatt_A', r => r.ib.toFixed(3)],
  ];
  function stamp() {
    const d = new Date(), p = n => String(n).padStart(2, '0');
    return `${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}${p(d.getSeconds())}`;
  }
  function saveRecording(rows) {
    const csv = [LOG_COLS.map(c => c[0]).join(','), ...rows.map(r => LOG_COLS.map(c => c[1](r)).join(','))].join('\n') + '\n';
    const url = URL.createObjectURL(new Blob([csv], { type: 'text/csv' }));
    const a = document.createElement('a');
    a.href = url; a.download = `mecanum_log_${stamp()}.csv`;
    document.body.appendChild(a); a.click(); a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }
  function startRec() {
    if (recording) return;
    recording = []; recStarted = performance.now();
    $('rec').textContent = '■ Stop & save';
    updateRecStatus();
  }
  function stopRec() {
    if (!recording) return;
    const rows = recording; recording = null;
    $('rec').textContent = '● Start logging';
    if (rows.length) { saveRecording(rows); flash(`Saved ${rows.length} samples (${(rows.length / 100).toFixed(1)} s).`); }
    else flash('Nothing recorded yet.');
  }
  function updateRecStatus() {
    if (!recording) { $('recStatus').textContent = 'Not logging'; return; }
    // Report simulated time (100 samples per second), so it matches the saved file.
    $('recStatus').textContent = `Logging: ${(recording.length / 100).toFixed(1)} s of sim time · ${recording.length} samples`;
  }
  $('rec').addEventListener('click', () => (recording ? stopRec() : startRec()));

  /* ----------------------------- keyboard ----------------------------- */
  const KM = { w: 'w', s: 's', a: 'a', d: 'd', q: 'q', e: 'e', arrowup: 'w', arrowdown: 's', arrowleft: 'a', arrowright: 'd' };
  addEventListener('keydown', e => {
    if (/INPUT|SELECT|TEXTAREA/.test(e.target.tagName)) return;
    const k = KM[e.key.toLowerCase()];
    if (k) { keys[k] = true; if (!st || st.mode !== 'manual') setMode('manual'); if (e.key.startsWith('Arrow')) e.preventDefault(); }
    if (e.key === ' ') { e.preventDefault(); toggleRun(); }
  });
  addEventListener('keyup', e => { const k = KM[e.key.toLowerCase()]; if (k) keys[k] = false; });
  addEventListener('blur', () => { for (const k in keys) keys[k] = false; });

  /* ---------------------------- on-screen joystick ---------------------------- */
  const jz = $('joy'), kn = $('knob'); let jid = null;
  const jmove = e => {
    const b = jz.getBoundingClientRect(), dx = e.clientX - b.left - 70, dy = e.clientY - b.top - 70, m = Math.hypot(dx, dy), s = m > 50 ? 50 / m : 1;
    kn.style.left = 44 + dx * s + 'px'; kn.style.top = 44 + dy * s + 'px'; joy.x = -dx * s / 50; joy.y = -dy * s / 50;
  };
  jz.addEventListener('pointerdown', e => { jid = e.pointerId; jz.setPointerCapture(jid); jmove(e); });
  jz.addEventListener('pointermove', e => { if (e.pointerId === jid) jmove(e); });
  const jend = () => { jid = null; joy.x = joy.y = 0; kn.style.left = kn.style.top = '44px'; };
  jz.addEventListener('pointerup', jend); jz.addEventListener('pointercancel', jend);
  for (const [id, v] of [['rl', 1], ['rr', -1]]) {
    const b = $(id); b.addEventListener('pointerdown', () => { joy.w = v; });
    for (const ev of ['pointerup', 'pointerleave', 'pointercancel']) b.addEventListener(ev, () => { joy.w = 0; });
  }

  /* ------------------------------ gamepad ------------------------------ */
  // Logitech F310 in XInput (X) mode uses the W3C "standard" layout:
  // axes 0/1 = left stick, 2/3 = right stick; buttons 0 A, 1 B, 2 X, 3 Y, 4 LB, 5 RB,
  // 6 LT, 7 RT, 8 Back, 9 Start, 10 left stick click, 11 right stick click, 12-15 D-pad.
  const BTN_NAMES = ['A', 'B', 'X', 'Y', 'LB', 'RB', 'LT', 'RT', 'Back', 'Start', 'L3', 'R3', 'D-pad up', 'D-pad down', 'D-pad left', 'D-pad right'];
  const DEADZONE = 0.12;
  const ACTIONS = [
    { id: 'rec_start', label: 'Start logging', run: startRec },
    { id: 'rec_stop', label: 'Stop logging & save', run: stopRec },
    { id: 'reset_odom', label: 'Reset odometry', run: resetOdom },
    { id: 'pause', label: 'Pause / resume', run: toggleRun },
    { id: 'reset_sim', label: 'Reset simulation', run: () => queue({ op: 'reset' }) },
  ];
  const DEFAULT_BINDS = { rec_start: 5, rec_stop: 4, reset_odom: 3, pause: 9, reset_sim: 2 };
  const BIND_KEY = 'mecanumGamepadBindings';
  let binds = loadBinds();
  let listening = null;          // action id waiting for a button press

  function loadBinds() {
    try {
      const saved = JSON.parse(localStorage.getItem(BIND_KEY) || 'null');
      if (saved && typeof saved === 'object') return { ...DEFAULT_BINDS, ...saved };
    } catch (e) { /* storage blocked or corrupt: fall back to defaults */ }
    return { ...DEFAULT_BINDS };
  }
  function saveBinds() {
    try { localStorage.setItem(BIND_KEY, JSON.stringify(binds)); } catch (e) { /* not persisted */ }
  }
  function renderBinds() {
    $('gpBinds').innerHTML = ACTIONS.map(a => {
      const b = binds[a.id];
      const bound = b === null || b === undefined ? 'unbound' : BTN_NAMES[b] || `button ${b}`;
      const busy = listening === a.id;
      return `<div class="row" style="align-items:center"><span style="flex:1">${a.label}</span>` +
        `<span style="min-width:96px;color:var(--muted)">${busy ? 'press a button…' : bound}</span>` +
        `<button data-bind="${a.id}">${busy ? 'Cancel' : 'Rebind'}</button>` +
        `<button data-unbind="${a.id}">Clear</button></div>`;
    }).join('');
    $('gpBinds').querySelectorAll('[data-bind]').forEach(b => b.addEventListener('click', () => {
      listening = listening === b.dataset.bind ? null : b.dataset.bind; renderBinds();
    }));
    $('gpBinds').querySelectorAll('[data-unbind]').forEach(b => b.addEventListener('click', () => {
      binds[b.dataset.unbind] = null; saveBinds(); renderBinds();
    }));
  }
  $('gpDefaults').addEventListener('click', () => { binds = { ...DEFAULT_BINDS }; listening = null; saveBinds(); renderBinds(); });
  renderBinds();

  const dz = v => (Math.abs(v) < DEADZONE ? 0 : Math.sign(v) * (Math.abs(v) - DEADZONE) / (1 - DEADZONE));

  function pollGamepad() {
    const pads = navigator.getGamepads ? navigator.getGamepads() : [];
    let pad = null;
    for (const p of pads) if (p && p.connected) { pad = p; break; }
    if (!pad) {
      if (gp.live) { gp.live = false; gp.lx = gp.ly = gp.rx = 0; gp.prev = []; setGpStatus(); }
      return;
    }
    if (!gp.live || gp.id !== pad.id) { gp.live = true; gp.id = pad.id; setGpStatus(); }
    gp.lx = dz(pad.axes[0] || 0); gp.ly = dz(pad.axes[1] || 0); gp.rx = dz(pad.axes[2] || 0);
    const pressed = pad.buttons.map(b => b.pressed);
    // Act on the press edge only.
    pressed.forEach((down, i) => {
      if (!down || gp.prev[i]) return;
      if (listening) {
        for (const id in binds) if (binds[id] === i) binds[id] = null;   // a button drives one action
        binds[listening] = i; listening = null; saveBinds(); renderBinds(); setGpStatus();
        return;
      }
      for (const a of ACTIONS) if (binds[a.id] === i) a.run();
    });
    gp.prev = pressed;
    $('gpLive').textContent = `Left stick ${gp.lx.toFixed(2)}, ${gp.ly.toFixed(2)} · right stick x ${gp.rx.toFixed(2)}`;
  }
  function setGpStatus() {
    if (!gp.live) { $('gpStatus').textContent = 'No gamepad detected. Set the switch on the back of the F310 to X (XInput), plug it in, and press any button.'; return; }
    $('gpStatus').textContent = listening
      ? `Connected: ${gp.id}. Press the button to bind to “${ACTIONS.find(a => a.id === listening).label}”.`
      : `Connected: ${gp.id}`;
  }
  addEventListener('gamepadconnected', () => setGpStatus());
  addEventListener('gamepaddisconnected', () => setGpStatus());

  function pushInput() {
    pollGamepad();
    // Keyboard, joystick and gamepad sticks are summed and clamped.
    input.forward = clamp((keys.w ? 1 : 0) - (keys.s ? 1 : 0) + joy.y - gp.ly, -1, 1);
    input.left = clamp((keys.a ? 1 : 0) - (keys.d ? 1 : 0) + joy.x - gp.lx, -1, 1);
    input.rotate = clamp((keys.q ? 1 : 0) - (keys.e ? 1 : 0) + joy.w - gp.rx, -1, 1);
    // Moving a stick takes the robot into manual mode, like pressing a key does.
    const driving = input.forward || input.left || input.rotate;
    if (driving && st && st.mode !== 'manual') setMode('manual');
  }

  /* ----------------------------- sliders wired ----------------------------- */
  // (slider listeners are attached above in controls)

  /* ------------------------------ server ------------------------------ */
  function apply(d) {
    if (d.epoch !== epoch) {          // trail or log was cleared on the server: start over
      epoch = d.epoch; logRows.length = 0; trail.length = 0;
    }
    for (const r of d.log) {
      logRows.push(r);
      if (recording) recording.push(r);
    }
    if (logRows.length > LOG_KEEP + 200) logRows.splice(0, logRows.length - LOG_KEEP);
    for (const p of d.trail) trail.push(p);
    if (trail.length > TRAIL_MAX) trail.splice(0, TRAIL_DROP);
    logSeq = d.log_seq; trailSeq = d.trail_seq;
    st = d;
    if (!routesBuilt) {
      $('route').innerHTML = Object.entries(d.routes).map(([k, name]) => `<option value="${k}">${name}</option>`).join('');
      $('route').value = d.route;
      $('odomsrc').value = d.odom_source;
      $('nav').value = d.nav;
      $('loop').value = d.loop;
      $('field').checked = d.field_centric;
      routesBuilt = true;
    }
    showMode();
    syncSliders();
    readouts();
    if (recording) updateRecStatus();
  }

  async function pump(dt) {
    inFlight = true;
    const cmds = pending.splice(0);
    try {
      const res = await fetch('api/frame', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ dt, input, cmds, epoch, log_seq: logSeq, trail_seq: trailSeq }),
      });
      const data = await res.json();
      if (!res.ok) throw new Error(data.error || res.statusText);
      apply(data);
    } catch (err) {
      $('msg').textContent = 'Lost contact with the simulator server (' + err.message + ').';
    } finally {
      inFlight = false;
    }
  }

  /* ------------------------------ main loop ------------------------------ */
  readColors();
  let fr = 0;
  function frame(now) {
    const el = Math.min(0.05, (now - last) / 1000); last = now;
    pushInput();
    // Simulated time owed to the sim. It keeps accumulating while a request is in flight,
    // so the sim still runs at real-time speed even when the server is slower than 60 fps.
    if (running) owed = Math.min(owed + el * simSpeed, 0.5);
    if (!inFlight) { const dt = owed; owed = 0; pump(dt); }
    if (++fr % 60 === 0) readColors();
    if (recording && fr % 10 === 0) updateRecStatus();
    if (st) { drawRoom(); drawCharts(); }
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);
  window.simState = () => st;   // handy for poking at from the dev console
})();
