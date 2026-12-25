// The reflex view (N9): an approach through wind shear, side on, from the `truth`
// and `reflex` streams of the recording. Same rules as flight.js: nothing is
// computed about the flight, numbers go through num(), and the canvases draw no
// digits. `v` holds the viewer's helpers and its state.
function approachView(v) {
  const {$, num, at, canvas, who, color} = v;
  const RUN = a => v.doc().runs[a], RF = a => RUN(a).reflex, LOG = a => RF(a).log;
  const now = (a, t) => at(LOG(a).t, t), frame = (a, t) => at(RUN(a).truth.t, t);
  let box = null, panelKey = '', gone = {};
  // where the arrow keys stop: the start, each maneuver's start and end, the margin going
  const times = a => [0, ...RF(a).maneuver.flatMap(e => [e.start, e.end]), ...(gone[a] == null ? [] : [gone[a]])].sort((x, y) => x - y);

  // ------------------------------------------------------------------ setup
  function open() {
    panelKey = ''; gone = {};
    for (const a of v.agents()) {
      const i = RUN(a).truth.ratio.findIndex(q => q < RF(a).meta.stall_margin);
      gone[a] = i < 0 ? null : RUN(a).truth.t[i];
    }
    const T = v.agents().map(a => RUN(a).truth);
    box = {x0: Math.min(...T.map(r => r.x[0])), x1: Math.max(...T.map(r => r.x.at(-1))),
      h1: 1.12 * Math.max(...T.flatMap(r => [Math.max(...r.h)]))};
    $('maps').innerHTML = v.agents().map(a => `<div class="pane" style="--who:${color[a]}"><header id="head-${a}"></header>
      <canvas class="map side" id="amap-${a}" role="img" aria-label="Side view of the approach flown by the ${who[a].toLowerCase()}"></canvas>
      <div class="under two"><div class="intent" id="think-${a}"></div><dl id="stats-${a}"></dl></div></div>`).join('');
  }

  // --------------------------------------------------------------- side view
  function silhouette(g, x, y, pitch, s) {
    g.save(); g.translate(x, y); g.rotate(-pitch); g.scale(s, s); g.beginPath(); g.moveTo(22, 0);
    for (const p of [[17, -4], [6, -4.5], [-15, -2.5], [-22, -11], [-25, -11], [-22, 1], [-10, 3], [14, 3.5]]) g.lineTo(...p);
    g.closePath(); g.lineWidth = 2; g.strokeStyle = '#0a2332'; g.stroke(); g.fillStyle = '#fff'; g.fill();
    g.fillStyle = '#0a2332'; g.fillRect(-4, -1.6, 12, 1.8); g.restore();
  }
  function drawMap(a) {
    const r = RUN(a), tr = r.truth, M = r.meta, m = RF(a).meta, t = v.time(), i = frame(a, t), truth = $('truth').checked;
    const [g, w, h] = canvas($('amap-' + a));
    if (w < 40 || h < 40) return;
    const strip = 26, ground = h - strip - 8, X = x => 10 + (x - box.x0) / (box.x1 - box.x0) * (w - 20), Y = z => ground - z / box.h1 * (ground - 8);
    // the downburst's own wind, hidden from the agent
    if (truth) {
      const every = w < 480 ? 3 : 2, k = Math.min(w / 640, 1) * 1.5;
      const xs = [...new Set(M.truth.wind.map(q => q[0]))];
      g.strokeStyle = g.fillStyle = '#8fc7ff';
      for (const [x, z, along, up] of M.truth.wind) {
        const n = Math.hypot(along, up); if (xs.indexOf(x) % every || n < .8) continue;
        const px = X(x), py = Y(z), dx = along * k, dy = -up * k, q = Math.hypot(dx, dy), ux = dx / q, uy = dy / q;
        g.globalAlpha = Math.min(1, .25 + n / 18); g.lineWidth = 1.6;
        g.beginPath(); g.moveTo(px - dx / 2, py - dy / 2); g.lineTo(px + dx / 2, py + dy / 2); g.stroke();
        const ex = px + dx / 2, ey = py + dy / 2;
        g.beginPath(); g.moveTo(ex + 3 * ux, ey + 3 * uy); g.lineTo(ex - 4 * ux - 3 * uy, ey - 4 * uy + 3 * ux); g.lineTo(ex - 4 * ux + 3 * uy, ey - 4 * uy - 3 * ux); g.fill();
      }
      g.globalAlpha = 1;
    }
    // the path it was given, and the ground
    g.strokeStyle = '#9fc6cc'; g.lineWidth = 1.2; g.setLineDash([2, 6]); g.beginPath();
    for (const [x, z] of M.path) g.lineTo(X(x), Y(z));
    g.stroke(); g.setLineDash([]);
    g.fillStyle = '#3b5a4c'; g.fillRect(0, ground, w, 3);
    // where it believes the downburst's centre is
    const B = RF(a).where, p = B.p[at(B.t, t)], top = Math.max(.25, ...p);
    p.forEach((q, j) => {
      const x0 = X(j * m.bin), x1 = X((j + 1) * m.bin), z = q / top * (strip - 4);
      if (x0 > w) return;
      g.fillStyle = '#ffc26d'; g.globalAlpha = .35 + .65 * q / top; g.fillRect(x0, ground + 5 + strip - 4 - z, Math.max(x1 - x0 - 1, 1), z);
    });
    g.globalAlpha = 1;
    // its own track: the part flown under the margin, and the part flown by the reflex
    const part = (test, c, lw) => {
      g.strokeStyle = c; g.lineWidth = lw; g.lineJoin = 'round'; let on = false; g.beginPath();
      for (let q = 0; q <= i; q++) {
        if (test(q)) { on ? g.lineTo(X(tr.x[q]), Y(tr.h[q])) : g.moveTo(X(tr.x[q]), Y(tr.h[q])); on = true; } else on = false;
      }
      g.stroke();
    };
    const by = q => RF(a).maneuver.some(e => tr.t[q] >= e.start - 1e-6 && tr.t[q] < e.end);
    part(() => true, '#f0fcffb0', 2.5); part(by, '#4ce8cb', 4); part(q => tr.ratio[q] < m.stall_margin, '#ff7d7d', 4);
    silhouette(g, X(tr.x[i]), Y(tr.h[i]), tr.pitch[i], w < 420 ? .8 : 1);
  }

  function pane(a) {
    const t = v.time(), i = frame(a, t), n = now(a, t), L = LOG(a), m = RF(a).meta, p = `runs.${a}`, truth = $('truth').checked;
    const low = RUN(a).truth.ratio[i] < m.stall_margin;
    $('head-' + a).innerHTML = `<b>${who[a]}: ${L.flying[n] ? 'Flying the escape' : 'On its way down'}</b><span class="${low ? 'off' : ''}">${low ? 'Too slow' : 'Speed margin held'}</span>`;
    const row = (label, f, c) => `<div><span>${label}</span><u><i style="width:${100 * L[f][n]}%;background:${c}"></i></u><span>${num(`${p}.reflex.log.${f}[${n}]`, 'pct0')}</span></div>`;
    $('think-' + a).innerHTML = `<h3>What it believes</h3>${row('A downburst is on this path', 'p_cell', '#ffc26d')}${row('It meets it shortly', 'p_hazard', '#ff9d6c')}
      <p>Shortly means within ${num(p + '.reflex.meta.horizon', 'f0')} seconds.</p>`;
    $('stats-' + a).innerHTML = [
      ['Time', num(`${p}.truth.t[${i}]`, 'clock')],
      ['Height', num(`${p}.truth.h[${i}]`, 'f0') + ' m'],
      ['Airspeed', num(`${p}.truth.V[${i}]`, 'f1') + ' m/s'],
      ['Over stalling', num(`${p}.truth.ratio[${i}]`, 'f2') + ' times'],
      ['Tailwind', truth ? num(`${p}.truth.tail[${i}]`, 'f1') + ' m/s' : 'hidden'],
      ['Updraft', truth ? num(`${p}.truth.up[${i}]`, 'f1') + ' m/s' : 'hidden']
    ].map(([k, x]) => `<dt>${k}</dt><dd>${x}</dd>`).join('');
  }

  // ---------------------------------------------------------------- strips
  const level = (q, w, y) => { q.setLineDash([4, 4]); q.strokeStyle = '#7b8f92'; q.lineWidth = 1; q.beginPath(); q.moveTo(6, y); q.lineTo(w - 6, y); q.stroke(); q.setLineDash([]); };
  function lines(id, key, series, dashed, lo, hi) {
    v.cached($(id), key, (q, w, h) => {
      const Y = x => h - 5 - (x - lo) / (hi - lo) * (h - 10);
      level(q, w, Y(dashed));
      for (const a of v.agents()) {
        const [t, y] = series(a), s = Math.max(1, Math.floor(t.length / (3 * w)));
        q.strokeStyle = color[a]; q.lineWidth = 2; q.beginPath();
        for (let i = 0; i < t.length; i += s) q.lineTo(v.X(t[i], w), Y(y[i]));
        q.stroke();
      }
    });
  }
  function strips() {
    const id = v.id(), m = RF('full').meta, M = 'runs.full.reflex.meta', R = v.agents().map(a => RUN(a).truth.ratio);
    lines('aspeed', id, a => [RUN(a).truth.t, RUN(a).truth.ratio], m.stall_margin, Math.min(...R.map(r => Math.min(...r))) - .02, Math.max(...R.map(r => Math.max(...r))));
    lines('ahaz', id, a => [LOG(a).t, LOG(a).p_hazard], m.engage, 0, 1);
    lines('aprec', id, a => [LOG(a).t, LOG(a).precision], m.pi_tactical, 0, Math.max(...v.agents().map(a => Math.max(...LOG(a).precision))));
    const item = (a, x) => `<span class="item"><i style="background:${color[a]}"></i>${who[a]} ${x}</span>`;
    const each = f => v.agents().map(a => item(a, f(a))).join('');
    $('aspeedRead').innerHTML = each(a => num(`runs.${a}.truth.ratio[${frame(a, v.time())}]`, 'f2')) + ` Times stalling speed. The dashed line is the safe margin, ${num(M + '.stall_margin', 'f2')}.`;
    $('ahazRead').innerHTML = each(a => num(`runs.${a}.reflex.log.p_hazard[${now(a, v.time())}]`, 'pct0')) + ` The full agent may act above the dashed line, ${num(M + '.engage', 'pct0')}. The other may not act on this at all.`;
    $('aprecRead').innerHTML = each(a => num(`runs.${a}.reflex.log.precision[${now(a, v.time())}]`, 'f2')) + ` The level with the most precision flies. The dashed line is the level above, fixed at ${num(M + '.pi_tactical', 'f0')}.`;
  }

  // ----------------------------------------------------------- decision panel
  function panel() {
    const a = v.agent(), n = now(a, v.time()), key = [v.id(), a, n].join();
    if (key === panelKey) return;
    panelKey = key;
    const L = LOG(a), p = `runs.${a}.reflex`, l = f => `${p}.log.${f}[${n}]`, M = p + '.meta', on = L.flying[n];
    const k = RF(a).maneuver.findLastIndex(e => e.start <= L.t[n] + 1e-6), E = `${p}.maneuver[${k}]`;
    const mark = ok => ok ? '<b>yes</b>' : 'no';
    $('plan').innerHTML = `
      <div class="tabs">${v.agents().map(q => `<button data-agent="${q}" aria-pressed="${q === a}">${who[q]}</button>`).join('')}</div>
      <h2>${on ? 'The reflex is flying the escape' : 'The reflex leaves it to the levels above'}</h2>
      <p class="sub">It looks again ${num(p + '.rate_hz', 'f0')} times a second. This look was at ${num(l('t'), 'clock')}.</p>
      <h3>What can set it off</h3>
      <table class="triggers"><thead><tr><th></th><th>Now</th><th>Needs</th><th>Set off</th></tr></thead><tbody>
        <tr class="${a === 'full' ? '' : 'mute'}"><td>Inferred: the chance of meeting the downburst shortly</td><td>${num(l('p_hazard'), 'pct1')}</td><td>${num(M + '.engage', 'pct1')}</td><td>${a === 'full' ? mark(L.p_hazard[n] >= RF(a).meta.engage) : 'barred'}</td></tr>
        <tr><td>Measured: airspeed lost, averaged over a second (m/s)</td><td>${num(l('loss'), 'f1')}</td><td>${num(M + '.loss_limit', 'f1')}</td><td>${mark(L.detected[n])}</td></tr></tbody></table>
      <h3>${on ? 'Why it took over, at ' + num(E + '.start', 'clock') : 'Would an escape help from here?'}</h3>
      <table><thead><tr><th>Chance of losing the speed margin</th><th></th></tr></thead><tbody>
        <tr><td>If it ${on ? 'had gone' : 'goes'} on</td><td>${num(on ? E + '.risk_on' : l('risk_on'), 'pct1')}</td></tr><tr><td>If it ${on ? 'escaped then' : 'starts the escape now'}</td><td>${num(on ? E + '.risk_escape' : l('risk_escape'), 'pct1')}</td></tr></tbody></table>
      <p class="sub">Both come from a table flown in advance. Losing the aircraft is priced at ${num(M + '.price', 'f0')} nats, and going on starts with a head start of ${num(M + '.habit', 'f0')}. So the escape is flown only if it lowers the chance by enough to pay for that.${on ? ` It hands back once the chance of meeting the downburst shortly is under ${num(M + '.release', 'pct0')} and nothing is detected.` : ''}</p>`;
  }
  const paint = () => { for (const a of v.agents()) { drawMap(a); pane(a); } strips(); panel(); };
  return {open, paint, times};
}
