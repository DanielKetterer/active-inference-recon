// The tactical view (N8): an encounter with another aircraft, from the
// `tactical` and `traffic` streams of the recording. Same rules as flight.js:
// nothing is computed about the flight, numbers go through num(), and the
// canvases draw no digits. `v` holds the viewer's helpers and its state.
function trafficView(v) {
  const {$, num, at, canvas, plane, who, color} = v;
  const RUN = a => v.doc().runs[a], TAC = a => RUN(a).tactical;
  const intents = {straight: ['Straight on', '#e6f0f1'], left: ['Turning left', '#6db8ff'],
    right: ['Turning right', '#ff9d6c'], vertical: ['Climbing or descending', '#b9e36c']};
  const guess = {straight: 'flying straight on', left: 'turning left', right: 'turning right', vertical: 'climbing or descending'};
  const doing = {continue: 'Holding its path', left: 'Turning left', right: 'Turning right', 'hard left': 'Turning hard left',
    'hard right': 'Turning hard right', climb: 'Climbing', descend: 'Descending', slow: 'Slowing down', fast: 'Speeding up'};
  const chose = {continue: 'hold its path', left: 'turn left', right: 'turn right', 'hard left': 'turn hard left',
    'hard right': 'turn hard right', climb: 'climb', descend: 'descend', slow: 'slow down', fast: 'speed up'};
  const short = {continue: 'hold', 'hard left': 'hard left', 'hard right': 'hard right'};
  const agents = {full: 'Full agent', no_info: 'Without the learning term', mli: 'Trusting its best guess', rule: 'Rule-based agent'};
  const family = {loss: ['cost', 'Risk of getting too close'], deviation: ['cost', 'Leaving its path'],
    fuel: ['cost', 'Extra fuel'], information: ['learn', 'Learning what the other aircraft intends (a gain)']};
  const tone = {cost: '#d0602a', learn: '#009068'};
  const argmax = m => m.reduce((k, x, i) => x > m[k] ? i : k, 0);
  let box = null, panelKey = '';
  const times = a => TAC(a).plans.map(p => p.t);
  const sweep = (a, t) => at(TAC(a).t, t), decision = (a, t) => at(times(a), t);
  const act = a => TAC(a).meta.names[TAC(a).plans[decision(a, v.time())].action];

  // ------------------------------------------------------------------ setup
  function open() {
    panelKey = '';
    const xs = [], ys = [], ring = TAC('full').meta.sep_horizontal;
    for (const a of v.agents()) {
      const r = RUN(a);
      for (const s of [r.truth, ...r.traffic.intruders]) { xs.push(...s.x); ys.push(...s.y); }
      ys.push(Math.min(...r.truth.y) - ring);     // the whole ring stays on the map
    }
    const pad = ring / 5;
    box = {x0: Math.min(...xs) - pad, x1: Math.max(...xs) + pad, y0: Math.min(...ys) - pad, y1: Math.max(...ys) + pad};
    $('maps').innerHTML = v.agents().map(a => `<div class="pane" style="--who:${color[a]}"><header id="head-${a}"></header>
      <canvas class="map near" id="tmap-${a}" role="img" aria-label="Close view of the encounter flown by the ${who[a].toLowerCase()}"></canvas>
      <div class="under two"><div class="intent" id="intent-${a}"></div><dl id="stats-${a}"></dl></div></div>`).join('');
    const m = 'runs.full.tactical.meta';
    $('ringKey').innerHTML = `Too close: inside ${num(m + '.sep_horizontal', 'km')} km with under ${num(m + '.sep_vertical', 'f0')} m of height between them`;
  }

  // ------------------------------------------------------------------- maps
  function drawMap(a) {
    const r = RUN(a), tac = r.tactical, m = tac.meta, t = v.time(), i = at(r.truth.t, t), k0 = sweep(a, t);
    const [g, w, h] = canvas($('tmap-' + a));
    if (w < 40 || h < 40) return;
    const k = Math.min(w / (box.x1 - box.x0), h / (box.y1 - box.y0));
    const X = x => w / 2 + (x - (box.x0 + box.x1) / 2) * k, Y = y => h / 2 - (y - (box.y0 + box.y1) / 2) * k;
    const truth = $('truth').checked, x = r.truth.x[i], y = r.truth.y[i], psi = r.truth.psi[i];
    g.lineWidth = 1; g.strokeStyle = '#b4e1ef1c'; g.beginPath();
    for (let q = Math.ceil((box.x0 - w / k) / 1000) * 1000; X(q) < w; q += 1000) { g.moveTo(X(q), 0); g.lineTo(X(q), h); }
    for (let q = Math.ceil((box.y0 - h / k) / 1000) * 1000; Y(q) > 0; q += 1000) { g.moveTo(0, Y(q)); g.lineTo(w, Y(q)); }
    g.stroke();
    // behind the field of regard: the sensor cannot see here
    g.beginPath(); g.moveTo(X(x), Y(y));
    g.arc(X(x), Y(y), 2 * (w + h), -psi + m.half_fov, -psi + 2 * Math.PI - m.half_fov); g.closePath();
    g.save(); g.clip(); g.fillStyle = '#00000066'; g.fillRect(0, 0, w, h);
    g.strokeStyle = '#8fb0bb26'; g.beginPath();
    for (let q = -h; q < w; q += 11) { g.moveTo(q, h); g.lineTo(q + h, 0); }
    g.stroke(); g.restore();
    // the path it was given
    g.strokeStyle = '#9fc6cc88'; g.setLineDash([2, 6]); g.beginPath(); g.moveTo(X(box.x0) - w, Y(0)); g.lineTo(X(box.x1) + w, Y(0)); g.stroke(); g.setLineDash([]);
    // separation ring
    g.beginPath(); g.arc(X(x), Y(y), m.sep_horizontal * k, 0, 7); g.strokeStyle = '#ff7d7d'; g.lineWidth = 1.4; g.setLineDash([7, 5]); g.stroke(); g.setLineDash([]);
    // the plan being flown
    const d = tac.plans[decision(a, t)];
    if (d.chosen) {
      g.strokeStyle = '#4ce8cb'; g.lineWidth = 2; g.setLineDash([3, 4]); g.beginPath();
      const j = at(r.truth.t, d.t); g.moveTo(X(r.truth.x[j]), Y(r.truth.y[j]));
      for (const [px, py] of d.chosen.path) g.lineTo(X(px), Y(py));
      g.stroke(); g.setLineDash([]);
    }
    const line = (xs, ys, c, lw) => { g.strokeStyle = c; g.lineWidth = lw; g.beginPath(); for (let q = 0; q <= i; q++) g.lineTo(X(xs[q]), Y(ys[q])); g.stroke(); };
    line(r.truth.x, r.truth.y, '#f0fcffb0', 3);
    if (truth) for (const o of r.traffic.intruders) line(o.x, o.y, '#ff7d7d99', 2);
    // what it believes: where each intent leads, as strong as it is likely
    tac.tracks[k0].forEach((tr, q) => {
      const mu = tac.intent[k0][q];
      tr.fan.forEach((pts, j) => {
        g.globalAlpha = .18 + .82 * mu[j]; g.strokeStyle = g.fillStyle = intents[m.intents[j]][1]; g.lineWidth = 1 + 5 * mu[j];
        g.beginPath(); g.moveTo(X(tr.x), Y(tr.y)); for (const [px, py] of pts) g.lineTo(X(px), Y(py)); g.stroke();
        const [px, py] = pts.at(-1); g.beginPath(); g.arc(X(px), Y(py), 2 + 3 * mu[j], 0, 7); g.fill();
      });
      g.globalAlpha = 1;
      g.beginPath(); g.ellipse(X(tr.x), Y(tr.y), Math.max(tr.major * k, 5), Math.max(tr.minor * k, 5), -tr.tilt, 0, 7);
      g.fillStyle = '#ffbb4938'; g.fill(); g.strokeStyle = '#ffc26d'; g.lineWidth = 1.6; g.stroke();
    });
    if (truth) for (const o of r.traffic.intruders) plane(g, X(o.x[i]), Y(o.y[i]), o.psi[i], .5, '#ff9c9c');
    plane(g, X(x), Y(y), psi, w < 420 ? .6 : .75);
  }

  function pane(a) {
    const r = RUN(a), tac = r.tactical, t = v.time(), i = at(r.traffic.t, t), k = sweep(a, t), n = decision(a, t);
    const p = `runs.${a}`, truth = $('truth').checked, seen = r.traffic.intruders[0].in_view[i], mu = tac.intent[k][0];
    $('head-' + a).innerHTML = `<b>${who[a]}: ${doing[act(a)]}</b><span class="${seen ? '' : 'off'}">${seen ? 'In view' : 'Out of view'}</span>`;
    $('intent-' + a).innerHTML = `<h3>What it thinks the other aircraft is doing</h3>` + (mu ? tac.meta.intents.map((q, j) =>
      `<div><span>${intents[q][0]}</span><u><i style="width:${100 * mu[j]}%;background:${intents[q][1]}"></i></u>${num(`${p}.tactical.intent[${k}][0][${j}]`, 'pct0')}</div>`).join('') : '<p>Nothing tracked.</p>');
    $('stats-' + a).innerHTML = [
      ['Time', num(`${p}.truth.t[${at(r.truth.t, t)}]`, 'clock')],
      ['Apart', truth ? num(`${p}.traffic.intruders[0].distance[${i}]`, 'km1') + ' km' : 'hidden'],
      ['Height gap', truth ? num(`${p}.traffic.intruders[0].above[${i}]`, 'f0') + ' m' : 'hidden'],
      ['Conflict risk', num(`${p}.tactical.separation_risk[${n}].hold`, 'pct1')]
    ].map(([q, x]) => `<dt>${q}</dt><dd>${x}</dd>`).join('');
  }

  // ----------------------------------------------------------------- strips
  const nights = (q, w, h, y) => { q.strokeStyle = '#cfdbd7'; q.lineWidth = 1; q.beginPath(); q.moveTo(6, y); q.lineTo(w - 6, y); q.stroke(); };
  function strips() {
    const id = v.id(), X = v.X, step = (q, ts, ys, Yf, w, c) => {
      q.strokeStyle = c; q.lineWidth = 2; q.beginPath();
      ts.forEach((t, i) => { q.lineTo(X(t, w), Yf(ys[i])); q.lineTo(X(ts[i + 1] ?? v.end(), w), Yf(ys[i])); });
      q.stroke();
    };
    v.cached($('tsure'), id, (q, w, h) => {
      const Yf = p => h - 4 - p * (h - 10); nights(q, w, h, Yf(0));
      q.setLineDash([4, 4]); q.strokeStyle = '#7b8f92'; q.beginPath(); q.moveTo(6, Yf(TAC('full').meta.resolved)); q.lineTo(w - 6, Yf(TAC('full').meta.resolved)); q.stroke(); q.setLineDash([]);
      for (const a of v.agents()) step(q, TAC(a).t, TAC(a).intent.map(m => m.length ? Math.max(...m[0]) : 0), Yf, w, color[a]);
    });
    v.cached($('trisk'), id, (q, w, h) => {
      const all = v.agents().flatMap(a => TAC(a).separation_risk.map(r => r.hold)), top = Math.max(...all) || 1, Yf = p => h - 4 - p / top * (h - 10);
      nights(q, w, h, Yf(0));
      for (const a of v.agents()) step(q, times(a), TAC(a).separation_risk.map(r => r.hold), Yf, w, color[a]);
    });
    v.cached($('tview'), id, (q, w, h) => {
      q.font = '12px system-ui,sans-serif'; q.textBaseline = 'middle';
      v.agents().forEach((a, n) => {
        const tr = RUN(a).traffic, y = 24 + n * (h - 34), s = tr.intruders[0].in_view;
        q.fillStyle = '#162f36'; q.fillText(who[a], 6, y - 12); nights(q, w, h, y);
        q.fillStyle = color[a];
        s.forEach((on, i) => { if (on) q.fillRect(X(tr.t[i], w), y - 4, X(tr.t[i + 1] ?? v.end(), w) - X(tr.t[i], w) + .5, 8); });
      });
    });
    const item = (a, x) => `<span class="item"><i style="background:${color[a]}"></i>${who[a]}: ${x}</span>`;
    $('tsureRead').innerHTML = v.agents().map(a => {
      const k = sweep(a, v.time()), mu = TAC(a).intent[k][0];
      if (!mu) return item(a, 'nothing tracked');
      const j = argmax(mu);
      return item(a, `${num(`runs.${a}.tactical.intent[${k}][0][${j}]`, 'pct0')} for ${guess[TAC(a).meta.intents[j]]}`);
    }).join('') + ` It counts as sure at the dashed line, ${num('runs.full.tactical.meta.resolved', 'pct0')}.`;
    $('triskRead').innerHTML = v.agents().map(a => item(a, num(`runs.${a}.tactical.separation_risk[${decision(a, v.time())}].hold`, 'pct1'))).join('')
      + ` The chance of getting too close within ${num('runs.full.tactical.meta.horizon', 'f0')} seconds if it kept to its path, by its own tracker.`;
  }

  // ------------------------------------------------------------- plan panel
  function panel() {
    const a = v.agent(), t = v.time(), n = decision(a, t), key = [v.id(), a, n, v.row()].join();
    if (key === panelKey) return;
    panelKey = key;
    const M = TAC(a).meta, d = TAC(a).plans[n], p = `runs.${a}.tactical.plans[${n}]`, name = k => M.names[k];
    const same = (x, y) => x.plan.join() === y.plan.join();
    const list = d.chosen ? [{f: p + '.chosen', v: d.chosen, chosen: true},
      ...d.top.map((q, k) => ({f: `${p}.top[${k}]`, v: q})).filter(o => !same(o.v, d.chosen)).slice(0, 6)] : [];
    const alt = list.find(o => o.f === v.row()) || list.find(o => o.v.plan[0] !== d.action) || list[1];
    const route = q => q.plan.map(k => short[name(k)] || name(k)).join(', ');
    const cost = T => M.terms.reduce((s, k) => s + Math.max(T[k], 0), 0), gain = T => M.terms.reduce((s, k) => s + Math.max(-T[k], 0), 0);
    const left = Math.max(...list.map(o => cost(o.v.terms))), wide = left + Math.max(...list.map(o => gain(o.v.terms))) || 1;
    const bar = T => {                            // geometry only
      const zero = 100 * left / wide; let out = '', x0 = zero, x1 = zero;
      M.terms.forEach((k, j) => {
        const w = 100 * Math.abs(T[k]) / wide; if (!w) return;
        if (T[k] > 0) x0 -= w;
        out += `<i style="left:${T[k] > 0 ? x0 : x1}%;width:calc(${w}% - 1px);background:${tone[family[k][0]]};opacity:${1 - .25 * (j % 3)}"></i>`;
        if (T[k] < 0) x1 += w;
      });
      return `<span class="bar" style="--zero:${zero}%">${out}</span>`;
    };
    const pick = k => `<div class="${d.picks[k].action !== d.action ? 'differs' : ''}"><small>${agents[k]}</small><b>${doing[name(d.picks[k].action)]}</b></div>`;
    const cell = (o, k) => `<td class="${o.v.terms[k] === 0 ? 'zero' : ''}">${num(`${o.f}.terms.${k}`, 'f3')}</td>`;
    const scored = `<h3>The leading plans, three moves of ${num(`runs.${a}.tactical.meta.segment`, 'f0')} seconds each</h3>
      <div class="legend"><span><i style="background:var(--cost)"></i>costs</span><span><i style="background:var(--learn)"></i>what it should learn</span></div>
      <div class="rows">${list.map(o => `<button data-row="${o.f}" class="${o.chosen ? 'chosen' : ''}" aria-pressed="${o === alt}"><span class="name">${route(o.v)}</span>${bar(o.v.terms)}<span class="g">${num(o.f + '.G', 'f3')}</span></button>`).join('')}</div>
      <p class="sub">The number is G, costs minus gains. Lower is better. The chosen plan is in bold. Near-equal plans go to the move already being flown.</p>
      ${alt ? `<h3>Every term, in nats</h3>
      <table><thead><tr><th></th><th>Chosen: ${route(d.chosen)}</th><th>${route(alt.v)}</th></tr></thead><tbody>
        ${M.terms.map(k => `<tr><td>${family[k][1]}</td>${cell(list[0], k)}${cell(alt, k)}</tr>`).join('')}
        <tr class="total"><td>G</td><td>${num(list[0].f + '.G', 'f3')}</td><td>${num(alt.f + '.G', 'f3')}</td></tr></tbody></table>` : ''}`;
    $('plan').innerHTML = `
      <div class="tabs">${v.agents().map(q => `<button data-agent="${q}" aria-pressed="${q === a}">${who[q]}</button>`).join('')}</div>
      <h2>It chose to ${chose[name(d.action)]}</h2>
      <p class="sub">Decided at ${num(p + '.t', 'f1')} seconds.${d.chosen ? ` It compared ${num(p + '.n_plans', 'n0')} plans.` : ''}</p>
      <h3>What each agent would do from this same belief</h3>
      <div class="picks four">${Object.keys(agents).map(pick).join('')}</div>
      ${a === 'rule' ? `<p class="sub rule">This agent scores no plans. When another aircraft is within ${num('runs.rule.tactical.meta.rule_range', 'km')} km and closing, it turns away from that side. Otherwise it keeps to its path.</p>`
        : d.chosen ? scored : '<p class="sub rule">Nothing is tracked yet, so there is nothing to weigh.</p>'}`;
  }
  const paint = () => { for (const a of v.agents()) { drawMap(a); pane(a); } strips(); panel(); };
  return {open, paint, times};
}
