// Plays back replay schema 1.0 (python/interface/replay.py). It computes
// nothing about the flight: every quantity is a field of the file, read at
// the last sample at or before the current time. Numbers reach the page only
// through num(), which stamps the field path and format on the element, so
// web/check_replay.py can compare each one with the file. The canvases draw
// no digits.
const viewer = (() => {
  const SCHEMA = '1.0';
  let AGENTS = ['full', 'ce'], other = null;       // the view of another level, while its scene plays
  const who = {full: 'Full agent', ce: 'Best-guess agent', goal_only: 'Goal-only', rule: 'Rule-based agent', detect: 'Detection-only agent'};
  const color = {full: '#009068', ce: '#8651bf', rule: '#a5620a', detect: '#a5620a'};
  const family = {
    ig_nav: ['learn', 'Learn wind and sensor errors'], ig_search: ['learn', 'Learn where targets are'],
    u_confirm: ['gain', 'Confirm a target'], u_detect: ['gain', 'Detect a target'],
    v_togo: ['gain', 'Best search still ahead'],
    c_threat: ['cost', 'Time under threat'], c_fuel: ['cost', 'Risk of running short of fuel'],
    c_shadow: ['cost', 'Fuel another search could use'], c_timely: ['cost', 'Finding things later'],
    c_forfeit: ['cost', 'Search given up by going home'], c_time: ['cost', 'Fixed charge for time']};
  const tone = {learn: '#009068', gain: '#2a6fd0', cost: '#d0602a'};
  const kindWords = {gps_pos: 'GPS position', gps_vel: 'GPS velocity', flow: 'optical flow',
    landmark: 'landmark fix', camera: 'camera look'};
  const $ = id => document.getElementById(id);
  const cache = {};
  let doc = null, id = '', time = 0, end = 0, agent = 'full', row = null, raf = 0, last = 0;
  let view = {}, box = null, panelKey = '', current = '', n5 = null, n8 = null, n9 = null;

  // ---------------------------------------------------------------- numbers
  const path = p => p.match(/[^.[\]]+/g).reduce((o, k) => o == null ? o : o[k], /^n[589]\./.test(p) ? {n5, n8, n9} : doc);
  const plain = s => /^-0(\.0+)?$/.test(s) ? s.slice(1) : s;
  const two = v => String(v).padStart(2, '0');
  const show = {
    f0: v => plain(v.toFixed(0)), f1: v => plain(v.toFixed(1)), f2: v => plain(v.toFixed(2)),
    f3: v => plain(v.toFixed(3)), pct0: v => (100 * v).toFixed(0) + '%', pct1: v => (100 * v).toFixed(1) + '%',
    n0: v => Math.round(v).toLocaleString('en-US'),
    s1: v => (v > 0 ? '+' : '') + plain(v.toFixed(1)), s2: v => (v > 0 ? '+' : '') + plain(v.toFixed(2)),
    km: v => plain((v / 1000).toFixed(0)), km1: v => plain((v / 1000).toFixed(1)), str: v => String(v), hash: v => v.slice(0, 7),
    clock: v => {
      const s = Math.floor(v), h = Math.floor(s / 3600), m = Math.floor(s / 60) % 60;
      return (h ? h + ':' + two(m) : m) + ':' + two(s % 60);
    }};
  function num(p, fmt) {
    const v = path(p);
    if (v == null) throw Error('no field ' + p);
    return `<span data-f="${p}" data-fmt="${fmt}">${show[fmt](v)}</span>`;
  }
  const fill = s => s.replace(/\{\{([^|}]+)\|(\w+)\}\}/g, (_, p, f) => num(p.trim(), f));

  // ------------------------------------------------------------------ file
  function column(c) {
    if (c.flips) {
      const flips = new Set(c.flips);
      let v = c.first;
      return Array.from({length: c.n}, (_, i) => (flips.has(i) ? v = !v : v));
    }
    if ('const' in c) return Array(c.n).fill(c.const / c.q);
    if (c.diff) { let k = 0; return c.diff.map(d => (k += d) / c.q); }
    return c.v.map(k => k / c.q);
  }
  const table = t => Object.fromEntries(Object.entries(t).map(([k, c]) => [k, column(c)]));
  function decode(raw) {
    if (raw.schema !== SCHEMA) throw Error('This page reads replay schema ' + SCHEMA + '; the file says ' + raw.schema + '.');
    for (const r of Object.values(raw.runs)) {
      for (const k of ['truth', 'score', 'free_energy']) r[k] = table(r[k]);
      r.mission.belief = table(r.mission.belief);
      if (r.reflex.built) r.reflex.log = table(r.reflex.log);
    }
    return raw;
  }
  // index of the last sample at or before t
  function at(ts, t) {
    let a = 0, b = ts.length;
    while (a < b) { const m = (a + b) >> 1; if (ts[m] <= t + 1e-6) a = m + 1; else b = m; }
    return Math.max(a - 1, 0);
  }
  const decisionTimes = a => other ? other.times(a) : view[a].dt;
  const decisionIndex = (a, t) => at(view[a].dt, t);

  // --------------------------------------------------------------- drawing
  function canvas(c) {
    const w = c.clientWidth, h = c.clientHeight, d = Math.min(devicePixelRatio || 1, 2);
    if (c.width !== Math.round(w * d) || c.height !== Math.round(h * d)) {
      c.width = Math.round(w * d); c.height = Math.round(h * d);
    }
    const g = c.getContext('2d');
    g.setTransform(d, 0, 0, d, 0, 0); g.clearRect(0, 0, w, h);
    return [g, w, h];
  }
  function plane(g, x, y, a, s, fill = '#fff') {
    g.save(); g.translate(x, y); g.rotate(-a); g.scale(s, s); g.beginPath(); g.moveTo(18, 0);
    for (const p of [[6, -2.8], [1, -20], [-3, -20], [-2, -3], [-12, -1.8], [-15, -7], [-17, -7], [-16, 0],
      [-17, 7], [-15, 7], [-12, 1.8], [-2, 3], [-3, 20], [1, 20], [6, 2.8]]) g.lineTo(...p);
    g.closePath(); g.lineWidth = 2; g.strokeStyle = '#0a2332'; g.stroke(); g.fillStyle = fill; g.fill(); g.restore();
  }
  function track(g, xs, ys, n, X, Y) {
    const step = Math.max(1, Math.floor(n / 2500));
    g.beginPath();
    for (let i = 0; i < n; i += step) g.lineTo(X(xs[i]), Y(ys[i]));
    g.lineTo(X(xs[n]), Y(ys[n])); g.stroke();
  }
  function probabilities(a) {                     // prior, then each look's changed cells
    const v = view[a], looks = doc.runs[a].mission.looks, n = looks.length ? at(v.lt, time) + (looks[0].t <= time + 1e-6) : 0;
    if (!v.map || v.seen > n) { v.map = doc.runs[a].meta.prior.map(r => r.slice()); v.seen = 0; }
    for (; v.seen < n; v.seen++) for (const [x, y, p] of looks[v.seen].cells) v.map[y][x] = p;
    return v.map;
  }
  function drawMap(a) {
    const r = doc.runs[a], m = r.meta, tr = r.truth, b = r.mission.belief;
    const i = at(tr.t, time), j = at(b.t, time), truth = $('truth').checked;
    const [g, w, h] = canvas($('map-' + a));
    if (w < 40 || h < 40) return;
    const k = Math.min(w / (box.x1 - box.x0), h / (box.y1 - box.y0));
    const X = v => w / 2 + (v - (box.x0 + box.x1) / 2) * k, Y = v => h / 2 - (v - (box.y0 + box.y1) / 2) * k;
    if ($('heat').checked) probabilities(a).forEach((line, y) => line.forEach((p, x) => {
      if (p < .002) return;
      g.fillStyle = `rgba(61,235,202,${Math.min(.85, .9 * Math.sqrt(p))})`;
      g.fillRect(X(x * m.cell), Y((y + 1) * m.cell), m.cell * k, m.cell * k);
    }));
    g.lineWidth = 1; g.strokeStyle = '#b4e1ef1c'; g.beginPath();
    for (let v = 0; v <= m.area; v += m.cell) {
      g.moveTo(X(v), Y(0)); g.lineTo(X(v), Y(m.area)); g.moveTo(X(0), Y(v)); g.lineTo(X(m.area), Y(v));
    }
    g.stroke();
    for (const z of m.jammed) {
      const edge = () => { g.beginPath(); z.forEach(p => g.lineTo(X(p[0]), Y(p[1]))); g.closePath(); };
      edge(); g.save(); g.clip(); g.fillStyle = 'rgba(227,128,77,.10)'; g.fillRect(0, 0, w, h);
      g.strokeStyle = 'rgba(237,157,118,.14)'; g.beginPath();
      for (let q = -h; q < w; q += 13) { g.moveTo(q, h); g.lineTo(q + h, 0); }
      g.stroke(); g.restore();
      edge(); g.strokeStyle = '#e8976c'; g.lineWidth = 1.3; g.setLineDash([6, 5]); g.stroke(); g.setLineDash([]);
    }
    for (const [x, y, q] of m.threats) {
      g.beginPath(); g.arc(X(x), Y(y), q * k, 0, 7); g.fillStyle = '#ff7d7d26'; g.fill();
      g.strokeStyle = '#ff7d7d'; g.lineWidth = 1.4; g.stroke();
    }
    for (const [x, y] of m.landmarks) {
      g.save(); g.translate(X(x), Y(y)); g.rotate(Math.PI / 4); g.fillStyle = '#9cc4ff'; g.fillRect(-4.5, -4.5, 9, 9); g.restore();
    }
    if (truth) for (const [x, y] of m.truth.targets) {
      g.beginPath(); g.arc(X(x), Y(y), 6, 0, 7); g.strokeStyle = '#fff'; g.lineWidth = 2; g.stroke();
    }
    g.fillStyle = '#b6e7ea'; g.fillRect(X(m.base[0]) - 5, Y(m.base[1]) - 5, 10, 10);
    if (truth) { g.strokeStyle = '#f0fcffb0'; g.lineWidth = 4; track(g, tr.x, tr.y, i, X, Y); }
    g.strokeStyle = '#ffc26d'; g.lineWidth = 1.7; g.setLineDash([5, 4]); track(g, b.x, b.y, j, X, Y); g.setLineDash([]);
    g.beginPath(); g.ellipse(X(b.x[j]), Y(b.y[j]), b.major[j] * k, b.minor[j] * k, -b.tilt[j], 0, 7);
    g.fillStyle = '#ffbb4938'; g.fill(); g.lineWidth = 1.4; g.stroke();
    if (truth) plane(g, X(tr.x[i]), Y(tr.y[i]), tr.psi[i], w < 420 ? .6 : .75);
    g.beginPath(); g.arc(X(b.x[j]), Y(b.y[j]), 9, 0, 7); g.lineWidth = 1.6; g.stroke();
    drawZoom(a, i, j, truth); drawWind(a, j, truth);
  }
  function dial(id) {
    const [g, w, h] = canvas($(id)), c = w / 2, q = Math.min(w, h) / 2 - 2;
    g.beginPath(); g.arc(c, h / 2, q, 0, 7); g.fillStyle = '#071b29'; g.fill(); g.strokeStyle = '#55778366'; g.lineWidth = 1; g.stroke();
    return [g, c, h / 2, q];
  }
  function drawZoom(a, i, j, truth) {             // centred on the belief, its own scale
    const tr = doc.runs[a].truth, b = doc.runs[a].mission.belief, [g, cx, cy, q] = dial('zoom-' + a);
    // the truth is drawn at the belief sample's own instant, so the gap is not flight time
    const n = at(tr.t, b.t[j]), dx = tr.x[n] - b.x[j], dy = tr.y[n] - b.y[j];
    const k = .78 * q / Math.max(b.major[j], Math.hypot(dx, dy), 1);
    g.beginPath(); g.ellipse(cx, cy, b.major[j] * k, b.minor[j] * k, -b.tilt[j], 0, 7);
    g.fillStyle = '#ffbb4938'; g.fill(); g.strokeStyle = '#ffc26d'; g.lineWidth = 1.5; g.stroke();
    g.beginPath(); g.arc(cx, cy, 3, 0, 7); g.fillStyle = '#ffc26d'; g.fill();
    if (truth) { g.beginPath(); g.arc(cx + dx * k, cy - dy * k, 4.5, 0, 7); g.fillStyle = '#fff'; g.fill(); g.strokeStyle = '#0a2230'; g.stroke(); }
  }
  function drawWind(a, j, truth) {
    const m = doc.runs[a].meta, b = doc.runs[a].mission.belief, [g, cx, cy, q] = dial('wind-' + a);
    const top = Math.max(m.truth.wind_speed, view[a].windTop, 1), L = v => .86 * q * v / top;
    const arrow = (x, y, c, lw) => {
      const n = Math.hypot(x, y); if (n < 1) return;
      const u = x / n, v = y / n;
      g.strokeStyle = g.fillStyle = c; g.lineWidth = lw; g.beginPath(); g.moveTo(cx, cy); g.lineTo(cx + x, cy - y); g.stroke();
      g.beginPath(); g.moveTo(cx + x, cy - y); g.lineTo(cx + x - 8 * u - 4 * v, cy - y + 8 * v - 4 * u);
      g.lineTo(cx + x - 8 * u + 4 * v, cy - y + 8 * v + 4 * u); g.fill();
    };
    const len = L(b.wspeed[j]), d = b.wdir[j], s = b.wdir_sd[j];
    g.beginPath(); g.moveTo(cx, cy); g.arc(cx, cy, Math.max(len, 6), -d - s, -d + s); g.closePath(); g.fillStyle = '#ffbb4950'; g.fill();
    arrow(len * Math.cos(d), len * Math.sin(d), '#ffc26d', 3);
    if (truth) arrow(L(m.truth.wind[0]), L(m.truth.wind[1]), '#fff', 1.4);
  }

  // ---------------------------------------------------------------- strips
  const X = (t, w) => 6 + t / end * (w - 12);
  function cached(c, key, paint) {                // the static part, drawn once per size
    const [g, w, h] = canvas(c), k = [key, w, h].join();
    if (w < 40 || h < 40) return;                 // mid-resize: the next paint draws it
    if (c._key !== k) {
      const o = document.createElement('canvas'); o.width = c.width; o.height = c.height;
      const q = o.getContext('2d'); q.scale(c.width / w, c.height / h); paint(q, w, h);
      c._key = k; c._back = o;
    }
    g.drawImage(c._back, 0, 0, w, h);
    g.strokeStyle = '#162f36'; g.lineWidth = 1.2; g.beginPath(); g.moveTo(X(time, w), 0); g.lineTo(X(time, w), h); g.stroke();
    return [g, w, h];
  }
  function drawStrips() {
    const base = (q, w, h, y) => { q.strokeStyle = '#cfdbd7'; q.lineWidth = 1; q.beginPath(); q.moveTo(6, y); q.lineTo(w - 6, y); q.stroke(); };
    cached($('sigma'), id, (q, w, h) => {
      const top = Math.max(...AGENTS.map(a => doc.runs[a].mission.belief.sigma[view[a].peak]));
      base(q, w, h, h - 4);
      for (const a of AGENTS) {
        const b = doc.runs[a].mission.belief, s = Math.max(1, Math.floor(b.t.length / (3 * w)));
        q.strokeStyle = color[a]; q.lineWidth = 2; q.beginPath();
        for (let i = 0; i < b.t.length; i += s) q.lineTo(X(b.t[i], w), h - 4 - b.sigma[i] / top * (h - 10));
        q.stroke();
      }
    });
    cached($('fe'), id + agent, (q, w, h) => {
      const f = doc.runs[agent].free_energy, lo = f.surprise[view[agent].feLow], hi = f.surprise[view[agent].feHigh];
      const Yf = v => h - 5 - (v - lo) / (hi - lo || 1) * (h - 10);
      if (lo < 0 && hi > 0) base(q, w, h, Yf(0));
      const cam = doc.runs[agent].meta.fe_kinds.indexOf('camera');
      for (const c of [false, true]) {
        q.fillStyle = c ? '#d0602acc' : '#00906866';
        for (let i = 0; i < f.t.length; i++) if ((f.kind[i] === cam) === c) q.fillRect(X(f.t[i], w) - .8, Yf(f.surprise[i]) - .8, c ? 2.4 : 1.6, c ? 2.4 : 1.6);
      }
    });
    cached($('prec'), id + agent, (q, w, h) => {
      const run = doc.runs[agent], y = k => 22 + k * (h - 28) / 2, stop = run.truth.t.at(-1);
      q.font = '12px system-ui,sans-serif'; q.textBaseline = 'middle';
      ['Mission', 'Tactical, no other traffic in this flight', 'Reflex, not used in this flight'].forEach((s, k) => {
        q.fillStyle = k ? '#7b8f92' : '#162f36'; q.textAlign = 'left'; q.fillText(s, 6, y(k) - 11);
        if (k) { q.setLineDash([2, 5]); q.strokeStyle = '#a9b9b8'; q.lineWidth = 1; } else { q.strokeStyle = color[agent]; q.lineWidth = 2.5; }
        q.beginPath(); q.moveTo(X(0, w), y(k)); q.lineTo(X(k ? end : stop, w), y(k)); q.stroke(); q.setLineDash([]);
      });
    });
  }
  function readouts() {
    const s = a => {
      const i = at(doc.runs[a].mission.belief.t, time), p = `runs.${a}.mission.belief.sigma`;
      return `<span class="item"><i style="background:${color[a]}"></i>${who[a]} ${num(`${p}[${i}]`, 'f1')} m <small>(peak ${num(`${p}[${view[a].peak}]`, 'f0')} m)</small></span>`;
    };
    $('sigmaRead').innerHTML = AGENTS.map(s).join('');
    const f = doc.runs[agent].free_energy, i = at(f.t, time), p = `runs.${agent}.free_energy`;
    $('feRead').innerHTML = `<span class="item">${who[agent]}, last update: ${kindWords[doc.runs[agent].meta.fe_kinds[f.kind[i]]]}.</span>
      <span class="item">F ${num(`${p}.F[${i}]`, 'f2')}</span><span class="item">complexity ${num(`${p}.complexity[${i}]`, 'f2')}</span>
      <span class="item">accuracy ${num(`${p}.accuracy[${i}]`, 'f2')}</span><span class="item">surprise ${num(`${p}.surprise[${i}]`, 'f2')} nats</span>
      <br><span class="item"><i style="background:#009068"></i>navigation</span><span class="item"><i style="background:#d0602a"></i>search map</span>
      Dots are surprise, from ${num(`${p}.surprise[${view[agent].feLow}]`, 'f0')} to ${num(`${p}.surprise[${view[agent].feHigh}]`, 'f0')}.`;
    $('precRead').innerHTML = `The mission level runs at a fixed ${num(`runs.${agent}.meta.gamma`, 'f0')}. A reflex taking over would show here as a spike. "The early dodge" has one.`;
  }

  // ------------------------------------------------------------------ panes
  const gerund = {Sweep: 'Sweeping this cell', Orbit: 'Orbiting', Landmark: 'Flying to a landmark', Exit: 'Leaving the jammed zone', Return: 'Returning to base'};
  const points = {E: 'east', NE: 'northeast', N: 'north', NW: 'northwest', W: 'west', SW: 'southwest', S: 'south', SE: 'southeast'};
  const primitive = (a, k) => doc.runs[a].meta.names[k];
  const doing = n => gerund[n] || 'Flying ' + points[n.split(' ')[1]];
  const chose = {Sweep: 'to sweep this cell', Orbit: 'to orbit', Landmark: 'to fly to a landmark', Exit: 'to leave the jammed zone', Return: 'to return to base'};
  const word = n => n.startsWith('Transit ') ? points[n.split(' ')[1]] : n.toLowerCase();
  const cap = s => s[0].toUpperCase() + s.slice(1);
  const ended = {returned: 'Landed', stopped: 'Recording ends', time: 'Recording ends', fuel_exhausted: 'Out of fuel'};
  function pane(a) {
    const r = doc.runs[a], tr = r.truth, i = at(tr.t, time), j = at(r.mission.belief.t, time), over = time >= tr.t.at(-1) - 1e-6;
    const p = `runs.${a}`, d = r.mission.decisions[decisionIndex(a, time)];
    $('head-' + a).innerHTML = `<b>${who[a]}: ${over ? ended[r.meta.outcome] : doing(primitive(a, d.action))}</b><span class="${tr.gps_up[i] ? '' : 'off'}">${tr.gps_up[i] ? 'GPS' : 'GPS jammed'}</span>`;
    const truth = $('truth').checked;
    $('stats-' + a).innerHTML = [
      ['Time', num(`${p}.truth.t[${i}]`, 'clock')],
      ['Off by', truth ? num(`${p}.score.err[${at(r.score.t, time)}]`, 'f1') + ' m' : 'hidden'],
      ['Believes within', num(`${p}.mission.belief.major[${j}]`, 'f0') + ' m'],
      ['Wind, est.', num(`${p}.mission.belief.wspeed[${j}]`, 'f1') + ' m/s'],
      ['Wind, true', truth ? num(`${p}.meta.truth.wind_speed`, 'f1') + ' m/s' : 'hidden'],
      ['Fuel left', num(`${p}.truth.fuel_left[${i}]`, 'f1') + ' kg']
    ].map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('');
  }

  // ------------------------------------------------------------- plan panel
  function plans(d, p) {                          // the chosen plan first, then the rest of the top list
    const same = (x, y) => x.plan.join() === y.plan.join();
    return [{f: p + '.chosen', v: d.chosen, chosen: true},
      ...d.top.map((v, k) => ({f: `${p}.top[${k}]`, v})).filter(o => !same(o.v, d.chosen)).slice(0, 6)];
  }
  function panel() {
    const n = decisionIndex(agent, time), key = [id, agent, n, row].join();
    if (key === panelKey) return;
    panelKey = key;
    const r = doc.runs[agent], M = r.meta, d = r.mission.decisions[n], p = `runs.${agent}.mission.decisions[${n}]`;
    const name = k => primitive(agent, k), list = plans(d, p);
    const other = {...Object.fromEntries(list.map(o => [o.f, o])), ...Object.fromEntries(Object.entries(d.picks).map(([k, v]) => [`${p}.picks.${k}`, {f: `${p}.picks.${k}`, v}]))};
    const alt = other[row] || list.find(o => o.v.plan[0] !== d.action) || list[1] || list[0];
    const gains = [...M.epistemic, ...M.pragmatic_gain], costs = M.pragmatic_cost;
    // for the plan: right of the line. Against it: left, a negative gain included
    const sides = T => [...gains.map(k => ({k, v: T[k]})), ...costs.map(k => ({k, v: -T[k]}))].filter(o => o.v);
    const reach = (T, s) => sides(T).reduce((q, o) => q + Math.max(s * o.v, 0), 0);
    const left = Math.max(...list.map(o => reach(o.v.terms, -1))), right = Math.max(...list.map(o => reach(o.v.terms, 1))), wide = left + right || 1;
    const bar = T => {                            // geometry only
      const zero = 100 * left / wide; let out = '', x = zero;
      const seg = (o, x0, w) => `<i style="left:${x0}%;width:calc(${w}% - 1px);background:${tone[family[o.k][0]]};opacity:${1 - .13 * Object.keys(family).filter(q => family[q][0] === family[o.k][0]).indexOf(o.k)}"></i>`;
      for (const o of sides(T).filter(o => o.v > 0)) { const w = 100 * o.v / wide; out += seg(o, x, w); x += w; }
      x = zero;
      for (const o of sides(T).filter(o => o.v < 0)) { const w = -100 * o.v / wide; x -= w; out += seg(o, x, w); }
      return `<span class="bar" style="--zero:${zero}%">${out}</span>`;
    };
    const cell = (o, k) => `<td class="${path(o.f + '.terms.' + k) === 0 ? 'zero' : ''}">${num(`${o.f}.terms.${k}`, 'f3')}</td>`;
    const route = v => v.plan.map(k => M.short[k]).map(s => ({Sw: 'sweep', Or: 'orbit', Lm: 'landmark', Ex: 'exit', Rt: 'return'})[s] || s).join(', ');
    const pick = k => {
      const q = d.picks[k], differs = q.action !== d.picks[agent].action;
      return `<div class="${differs ? 'differs' : ''}"><small>${who[k]}</small><b>${cap(word(name(q.action)))}</b><small>${num(`${p}.picks.${k}.p`, 'pct1')} probability</small></div>`;
    };
    const sampled = d.action !== d.picks[agent].action;
    $('plan').innerHTML = `
      <div class="tabs">${AGENTS.map(a => `<button data-agent="${a}" aria-pressed="${a === agent}">${who[a]}</button>`).join('')}</div>
      <h2>It chose ${chose[name(d.action)] || 'to fly ' + word(name(d.action))}</h2>
      <p class="sub">Decided at ${num(p + '.t', 'clock')}, ${d.in_jam ? 'believing it was inside the jammed zone' : 'believing it had GPS cover'}, with a position spread of ${num(p + '.sigma', 'f1')} m.
        ${sampled ? `It draws its move at random in proportion to the odds, and drew one with ${num(p + '.p', 'pct1')}.` : ''}</p>
      <h3>What each agent would choose from this same belief</h3>
      <div class="picks">${['full', 'goal_only', 'ce'].map(pick).join('')}</div>
      <h3>The leading plans</h3>
      <div class="legend"><span><i style="background:var(--cost)"></i>costs</span><span><i style="background:var(--learn)"></i>what it should learn</span><span><i style="background:var(--gain)"></i>what it should achieve</span></div>
      <div class="rows">${list.map(o => `<button data-row="${o.f}" class="${o.chosen ? 'chosen' : ''}" aria-pressed="${o.f === alt.f}"><span class="name">${route(o.v)}</span>${bar(o.v.terms)}<span class="g">${num(o.f + '.G', 'f3')}</span></button>`).join('')}</div>
      <p class="sub">The number is G, costs minus gains. Lower is better. The chosen plan is in bold. Select a plan to compare it below.</p>
      <h3>Every term, in nats</h3>
      <table><thead><tr><th></th><th>Chosen: ${route(d.chosen)}</th><th>${route(alt.v)}</th></tr></thead><tbody>
        ${[...costs, ...gains].map(k => `<tr><td>${costs.includes(k) ? '+' : '&minus;'} ${family[k][1]}</td>${cell(list[0], k)}${cell(alt, k)}</tr>`).join('')}
        <tr class="total"><td>G</td><td>${num(list[0].f + '.G', 'f3')}</td><td>${num(alt.f + '.G', 'f3')}</td></tr></tbody></table>`;
  }

  // ------------------------------------------------------------ whole frame
  function paint() {
    if (!doc) return;
    if (other) other.paint();
    else { for (const a of AGENTS) { drawMap(a); pane(a); } drawStrips(); readouts(); panel(); }
    $('clock').value = time;
    const long = AGENTS.find(a => doc.runs[a].truth.t.at(-1) === end), t = doc.runs[long].truth.t;
    $('timer').innerHTML = `${num(`runs.${long}.truth.t[${at(t, time)}]`, 'clock')}<span> of ${num(`runs.${long}.truth.t[${t.length - 1}]`, 'clock')}</span>`;
    document.querySelectorAll('.moments button').forEach(b => b.setAttribute('aria-current', Math.abs(+b.dataset.t - time) < .05));
  }
  function icon() {
    $('go').innerHTML = raf ? '<svg viewBox="0 0 24 24"><path d="M5 4h5v16H5zM14 4h5v16h-5z"/></svg>' : '<svg viewBox="0 0 24 24"><path d="M6 3v18l15-9Z"/></svg>';
    $('go').setAttribute('aria-label', raf ? 'Pause' : 'Play');
  }
  function pause() { cancelAnimationFrame(raf); raf = 0; icon(); }
  function seek(t) { pause(); time = Math.max(0, Math.min(t, end)); paint(); }
  function tick(now) {
    time = Math.min(end, time + Math.min(.1, (now - last) / 1000) * +$('rate').value * (other ? .05 : 1)); last = now;
    if (time >= end) { seek(end); return; }
    paint(); raf = requestAnimationFrame(tick);
  }
  function play() {
    if (raf) return pause();
    if (time >= end) time = 0;
    last = performance.now(); raf = requestAnimationFrame(tick); icon();
  }
  const step = s => {
    const ts = decisionTimes(agent);
    seek(s > 0 ? ts.find(t => t > time + 1e-6) ?? end : ts.findLast(t => t < time - 1e-6) ?? 0);
  };
  const argmax = (v, s = 1) => v.reduce((k, x, i) => s * x > s * v[k] ? i : k, 0);

  function story() {
    const s = SCENES[id], S = doc.scene, by = Object.fromEntries(S.moments.map((m, k) => [m.id, [m, k]]));
    const button = ([m, label]) => {
      const [f, k] = by[m];
      if (f.t == null) return `<p class="miss">${label}: did not happen in this flight.</p>`;
      return `<button data-moment="${m}" data-t="${f.t}" data-run="${f.run}" class="${m === S.main ? 'main' : ''}"><span>${label}</span>${num(`scene.moments[${k}].t`, 'clock')}</button>`;
    };
    $('story').className = '';
    $('story').innerHTML = `<div><h2>${s.title}</h2>${s.text.map(t => `<p>${fill(t)}</p>`).join('')}</div><div class="moments">${s.moments.map(button).join('')}</div>`;
  }
  async function open(name) {
    const s = SCENES[name];
    current = name; pause();
    document.querySelectorAll('#scenes button').forEach(b => b.setAttribute('aria-pressed', b.dataset.scene === name));
    const live = !!s.moments;
    for (const e of document.querySelectorAll('#maps,.key,.cols,#transport')) e.hidden = !live;
    if (!live) {
      $('story').className = 'limit';
      $('story').innerHTML = `<div><h2>${s.title}</h2>${s.text.map(t => `<p>${t}</p>`).join('')}</div>`;
      $('viewer').setAttribute('aria-busy', false);
      return;
    }
    $('viewer').setAttribute('aria-busy', true);
    try {
      if (!cache[name]) {
        const res = await fetch(`replays/${name}.json`);
        if (!res.ok) throw Error('The recording could not be loaded.');
        cache[name] = decode(await res.json());
      }
    } catch (e) {
      if (current !== name) return;
      doc = null;
      for (const q of document.querySelectorAll('#maps,.key,.cols,#transport')) q.hidden = true;
      $('story').innerHTML = `<p class="error">${location.protocol === 'file:' ? 'The recordings load over HTTP, so this page cannot be opened as a file. Run <code>python -m demos.demo_n6 --serve</code> from the python folder.' : e.message + ' Reload the page to try again.'}</p>`;
      $('viewer').setAttribute('aria-busy', false);
      return;
    }
    if (current !== name) return;                  // another scene was chosen meanwhile
    doc = cache[name]; id = name; row = null; panelKey = ''; agent = 'full'; view = {};
    AGENTS = Object.keys(doc.runs);
    const kind = {encounter: 'traffic', approach: 'approach'}[doc.runs.full.meta.kind] || 'mission';
    other = {traffic: encounter, approach}[kind] || null;
    for (const k of ['mission', 'traffic', 'approach']) for (const e of document.querySelectorAll('.' + k)) e.hidden = k !== kind;
    for (const k of ['cellKey', 'ringKey', 'sigmaRead', 'feRead', 'precRead', 'tsureRead', 'triskRead', 'aspeedRead', 'ahazRead', 'aprecRead']) $(k).innerHTML = '';   // nothing of the last scene stays
    end = Math.max(...AGENTS.map(a => doc.runs[a].truth.t.at(-1)));
    $('clock').max = end;
    if (other) other.open(); else openMission();
    $('ticks').innerHTML = AGENTS.flatMap(a => decisionTimes(a).map(t => `<i class="${a}" style="left:${100 * t / end}%;--who:${color[a]}"></i>`)).join('');
    document.querySelectorAll('[data-later]').forEach(e => { const [q, f] = e.dataset.later.split('|'); e.innerHTML = num(q, f); });
    const v = 'runs.full.meta.provenance';
    $('prov').innerHTML = `This scene: ${{mission: 'map', traffic: 'encounter', approach: 'approach'}[kind]} <code>${num('scene.fixture', 'str')}</code>, seed ${num('scene.seed', 'str')}, replay schema ${num('schema', 'str')}, simulation commit <code>${num(v + '.commit', 'hash')}</code>.`;
    story(); seek(0);
    $('viewer').setAttribute('aria-busy', false);
  }
  function openMission() {
    const xs = [], ys = [];
    for (const a of AGENTS) {
      const r = doc.runs[a], b = r.mission.belief, f = r.free_energy;
      view[a] = {dt: r.mission.decisions.map(d => d.t), lt: r.mission.looks.map(d => d.t), peak: argmax(b.sigma),
        feLow: argmax(f.surprise, -1), feHigh: argmax(f.surprise), windTop: b.wspeed[argmax(b.wspeed)]};
      for (const v of [r.truth.x, b.x]) xs.push(v[argmax(v)], v[argmax(v, -1)]);
      for (const [x, y] of [r.meta.base, ...r.meta.truth.targets]) { xs.push(x); ys.push(y); }
      for (const v of [r.truth.y, b.y]) ys.push(v[argmax(v)], v[argmax(v, -1)]);
    }
    const c = doc.runs.full.meta.cell;
    box = {x0: Math.min(...xs) - 1.2 * c, x1: Math.max(...xs) + 1.2 * c, y0: Math.min(...ys) - c, y1: Math.max(...ys) + c};
    $('maps').innerHTML = AGENTS.map(a => `<div class="pane" style="--who:${color[a]}"><header id="head-${a}"></header>
      <canvas class="map" id="map-${a}" role="img" aria-label="Map of the ${who[a].toLowerCase()}'s flight"></canvas>
      <div class="under"><canvas id="zoom-${a}" role="img" aria-label="Zoom on the believed position"></canvas><canvas id="wind-${a}" role="img" aria-label="Wind compass"></canvas><dl id="stats-${a}"></dl></div></div>`).join('');
    $('cellKey').innerHTML = `Grid cells are ${num('runs.full.meta.cell', 'km')} km across`;
  }
  function results() {                            // the N5 sweeps, from replays/n5_results.json
    const R = RESULTS, H = 'n5.hypotheses.', A = 'n5.agents.';
    const ci = q => `${num(q + '.mean', 's2')} <small>[${num(q + '.lo', 's2')}, ${num(q + '.hi', 's2')}]</small>`;
    $('results').innerHTML = `<h2>${fill(R.title)}</h2>${R.intro.map(t => `<p>${fill(t)}</p>`).join('')}
      <table class="agents"><thead><tr><th></th><th>Targets found per mission</th><th>Missions failed</th><th>Time under threat, worst tenth (s)</th></tr></thead><tbody>
      ${R.agents.map(([a, name]) => `<tr><td>${name}</td><td>${num(A + a + '.targets_mean', 'f2')}</td><td>${num(A + a + '.failures', 'f0')} of ${num(A + a + '.missions', 'f0')}</td><td>${num(A + a + '.dwell_p90', 'f0')}</td></tr>`).join('')}</tbody></table>
      ${R.middle.map(t => `<p>${fill(t)}</p>`).join('')}
      <h3>The questions written down before the missions flew</h3>
      <table class="questions"><thead><tr><th>Question</th><th>Measured as</th><th>Difference [${num('n5.interval', 'pct0')} interval]</th><th>Result</th></tr></thead><tbody>
      ${R.questions.map(([id, q, m]) => `<tr><td>${q}</td><td>${m}</td><td>${ci(H + id)}</td><td>${num(H + id + '.verdict', 'str')}</td></tr>`).join('')}</tbody></table>
      ${R.end.map(t => `<p>${fill(t)}</p>`).join('')}`;
  }
  function trafficResults() {                     // H8.1 to H8.6, from replays/n8_results.json
    const R = TRAFFIC, H = 'n8.hypotheses.', A = 'n8.agents.';
    const ci = (q, f) => `${num(q + '.mean', f)} <small>[${num(q + '.lo', f)}, ${num(q + '.hi', f)}]</small>`;
    const ask = (rows, f, level, unit) => `<table class="questions"><thead><tr><th>Question</th><th>Measured as</th><th>${unit} [${num(level, level.includes('link') ? 'pct1' : 'pct0')} interval]</th><th>Result</th></tr></thead><tbody>
      ${rows.map(([id, q, m]) => `<tr><td>${q}</td><td>${m}</td><td>${ci(H + id, f)}</td><td>${num(H + id + '.verdict', 'str')}</td></tr>`).join('')}</tbody></table>`;
    $('traffic-results').innerHTML = `<h2>${fill(R.title)}</h2>${R.intro.map(t => `<p>${fill(t)}</p>`).join('')}
      <table class="agents"><thead><tr><th></th><th>Got too close</th><th>Strayed from its path, typically (m)</th></tr></thead><tbody>
      ${R.agents.map(([a, name]) => `<tr><td>${name}</td><td>${num(A + a + '.losses', 'f0')} of ${num('n8.n_encounters', 'f0')}</td><td>${num(A + a + '.deviation', 'f0')}</td></tr>`).join('')}</tbody></table>
      ${R.middle.map(t => `<p>${fill(t)}</p>`).join('')}
      <h3>The questions written down before the encounters flew</h3>
      ${ask(R.questions, 's1', 'n8.interval', 'Difference in points')}
      ${ask(R.link, 's2', 'n8.link_interval', 'Difference')}
      ${R.end.map(t => `<p>${fill(t)}</p>`).join('')}
      <p>"Null shown" means any difference is smaller than the size set in advance as worth caring about. "Inconclusive" means these flights cannot tell.</p>`;
  }
  function reflexResults() {                      // H9.1 to H9.8, from replays/n9_results.json
    const R = REFLEX, H = 'n9.hypotheses.', A = 'n9.agents.';
    const ci = (q, f) => `${num(q + '.mean', f)} <small>[${num(q + '.lo', f)}, ${num(q + '.hi', f)}]</small>`;
    const ask = (rows, f, level, unit) => `<table class="questions"><thead><tr><th>Question</th><th>Measured as</th><th>${unit} [${num(level, level.includes('link') ? 'pct1' : 'pct0')} interval]</th><th>Result</th></tr></thead><tbody>
      ${rows.map(([id, q, m]) => `<tr><td>${q}</td><td>${m}</td><td>${ci(H + id, f)}</td><td>${num(H + id + '.verdict', 'str')}</td></tr>`).join('')}</tbody></table>`;
    const text = ts => ts.map(t => `<p>${fill(t)}</p>`).join('');
    $('reflex-results').innerHTML = `<h2>${fill(R.title)}</h2>${text(R.intro)}
      <h3>Wind shear</h3>${text(R.shear)}
      <table class="agents"><thead><tr><th></th><th>Lost its speed margin in a downburst</th><th>Escaped when there was no danger</th></tr></thead><tbody>
      ${R.agents.map(([a, name]) => `<tr><td>${name}</td><td>${num(A + a + '.margin_lost', 'f0')} of ${num('n9.n_cells', 'f0')}</td><td>${num(A + a + '.calm_escapes', 'f0')} of ${num('n9.n_calm', 'f0')}</td></tr>`).join('')}</tbody></table>
      <h3>Other aircraft, seen late</h3>${text(R.traffic)}
      <table class="agents"><thead><tr><th></th><th>Let the other aircraft in</th><th>Times it dodged</th><th>Strayed from its path, on average (m)</th></tr></thead><tbody>
      ${R.agents.map(([a, name]) => `<tr><td>${name}</td><td>${num(A + a + '.breaches', 'f0')} of ${num('n9.n_traffic', 'f0')}</td><td>${num(A + a + '.dodges', 'f0')}</td><td>${num(A + a + '.deviation', 'f0')}</td></tr>`).join('')}</tbody></table>
      ${text(R.price)}
      <table class="onsets"><thead><tr><th>Let in, by seconds of warning</th>${n9.onsets.map((o, i) => `<th>${num(`n9.onsets[${i}].onset`, 'f0')} s</th>`).join('')}</tr></thead><tbody>
      ${R.agents.map(([a, name]) => `<tr><td>${name}</td>${n9.onsets.map((o, i) => `<td>${num(`n9.onsets[${i}].let_in.${a}`, 'pct0')}</td>`).join('')}</tr>`).join('')}</tbody></table>
      <h3>The questions written down before any of it was scored</h3>
      ${ask(R.questions, 's1', 'n9.interval', 'Difference in points')}
      ${ask(R.link, 's2', 'n9.link_interval', 'Difference per tour')}
      ${text(R.end)}`;
  }
  const helpers = {$, num, at, canvas, plane, who, color, cached, X, doc: () => doc, id: () => id,
    agents: () => AGENTS, time: () => time, end: () => end, agent: () => agent, row: () => row};
  const encounter = trafficView(helpers), approach = approachView(helpers);
  function init() {
    if (window.IntersectionObserver)                // the playback bar steps aside for the results
    {
      const on = new Set(), watch = new IntersectionObserver(es => {
        for (const e of es) on[e.isIntersecting ? 'add' : 'delete'](e.target);
        $('transport').classList.toggle('away', on.size > 0);
      }, {rootMargin: '0px 0px -50% 0px'});
      for (const e of document.querySelectorAll('.findings')) watch.observe(e);
    }
    fetch('replays/n5_results.json').then(r => { if (!r.ok) throw Error(); return r.json(); })
      .then(d => { n5 = d; results(); },
            () => { $('results').innerHTML = '<p class="error">The comparison results could not be loaded. Reload the page to try again.</p>'; });
    fetch('replays/n8_results.json').then(r => { if (!r.ok) throw Error(); return r.json(); })
      .then(d => { n8 = d; trafficResults(); },
            () => { $('traffic-results').innerHTML = '<p class="error">The traffic results could not be loaded. Reload the page to try again.</p>'; });
    fetch('replays/n9_results.json').then(r => { if (!r.ok) throw Error(); return r.json(); })
      .then(d => { n9 = d; reflexResults(); },
            () => { $('reflex-results').innerHTML = '<p class="error">The reflex results could not be loaded. Reload the page to try again.</p>'; });
    $('scenes').innerHTML = Object.entries(SCENES).map(([k, s]) => `<button data-scene="${k}" class="${s.moments ? '' : 'later'}">${s.name}</button>`).join('');
    $('scenes').onclick = e => { const b = e.target.closest('button'); if (b) { history.replaceState(null, '', '#' + b.dataset.scene); open(b.dataset.scene); } };
    $('story').onclick = e => {
      const b = e.target.closest('[data-moment]'); if (!b) return;
      agent = b.dataset.run; row = null; seek(+b.dataset.t);
    };
    $('plan').onclick = e => {
      const a = e.target.closest('[data-agent]'), r = e.target.closest('[data-row]');
      if (a) { agent = a.dataset.agent; row = null; paint(); $('plan').querySelector(`[data-agent=${agent}]`).focus(); }
      if (r) { row = r.dataset.row; paint(); $('plan').querySelector(`[data-row="${row}"]`)?.focus(); }
    };
    for (const c of ['sigma', 'fe', 'prec', 'tsure', 'trisk', 'tview', 'aspeed', 'ahaz', 'aprec']) $(c).onclick = e => seek((e.offsetX - 6) / (e.target.clientWidth - 12) * end);
    $('clock').oninput = e => seek(+e.target.value);
    $('go').onclick = play; $('prev').onclick = () => step(-1); $('next').onclick = () => step(1);
    $('truth').onchange = $('heat').onchange = paint;
    document.addEventListener('keydown', e => {
      if (e.altKey || e.ctrlKey || e.metaKey || !doc || $('transport').hidden || e.target.closest('input,select,summary')) return;
      if (e.code === 'Space' && !e.target.closest('button')) { e.preventDefault(); play(); }
      if (e.key === 'ArrowLeft' || e.key === 'ArrowRight') { e.preventDefault(); step(e.key === 'ArrowLeft' ? -1 : 1); }
    });
    document.addEventListener('visibilitychange', () => { if (document.hidden) pause(); });
    new ResizeObserver(() => { if (!$('maps').hidden) paint(); }).observe($('viewer'));
    icon();
    const wanted = location.hash.slice(1);
    open(wanted in SCENES ? wanted : Object.keys(SCENES)[0]);
  }
  return {init, state: () => ({scene: current, time, end, agent, playing: !!raf})};
})();
viewer.init();
