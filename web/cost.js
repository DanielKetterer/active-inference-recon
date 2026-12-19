// Two fixed Play decisions. Only the intrinsic reward varies in the slider.
(() => {
  const el = id => document.getElementById(id);
  const cases = JSON.parse(el('forkData').textContent);
  const pairs = JSON.parse(el('pairedData').textContent);
  const names = ['East','Northeast','North','Northwest','West','Southwest','South','Southeast','Sweep','Orbit','Landmark','Exit','Return'];
  const short = ['E','NE','N','NW','W','SW','S','SE','Sweep','Orbit'];
  const kg = n => n.toFixed(2)+' kg';
  const pct = n => n<.0001 ? '<0.01%' : n>.9999 ? '>99.99%' : (100*n).toFixed(2)+'%';
  const span = t => Math.floor(t/60)+'m '+String(Math.floor(t%60)).padStart(2,'0')+'s';
  const winner = p => p.indexOf(Math.max(...p));
  const score = n => n.toFixed(3);
  const slider = el('bonus');
  let current;

  function strip(route) {
    let j=0;
    const blocks = route.moves.slice(0,-1).map((k,i)=>{
      const value=k===8 ? route.sweeps[j++] : short[k];
      const hint='Turn '+(current.turn+i)+' · '+names[k]+(k===8?' '+value:'');
      return `<span title="${hint}" aria-label="${hint}" class="${k===8?'look':k===9?'circle':''}">${value}</span>`;
    });
    return `<div class="routeHead"><div><b>${names[route.move]} first</b><small>${route.firstSeconds}s · ${kg(route.firstFuel)}</small></div>
      <span>Home in ${span(route.seconds)} · <strong>${kg(route.fuel)} left</strong></span></div>
      <div class="moveStrip">${blocks.join('')}</div>`;
  }

  function ledger() {
    const [a,b]=current.routes;
    const row=(name,fn)=>`<tr><td>${name}</td><td>${score(fn(a))}</td><td>${score(fn(b))}</td></tr>`;
    return `<p>Higher scores favor a route. A nat is a unit of information. The model puts mission rewards and risks on that same scale.</p>
      <table><thead><tr><th>Route scores in nats</th><th>${names[a.move]}</th><th>Orbit</th></tr></thead><tbody>
      ${row('Mission after costs',r=>r.mission)}
      ${row('Continue previous plan',r=>r.habit)}
      ${row('Navigation learning',r=>r.nav)}
      ${row('Camera learning',r=>r.search)}
      ${row('Delay on camera learning',r=>r.reward-r.nav-r.search)}
      ${row('Net learning at 100%',r=>r.reward)}
      ${row('Total at 0%',r=>r.mission+r.habit)}
      ${row('Total at 100%',r=>r.mission+r.habit+r.reward)}
      </tbody></table>
      <p>${current.turn===2?
        'Orbit leads by 0.043 on mission value alone. The previous plan points northeast, giving it a 0.100 head start. That leaves Orbit 0.057 behind. The extra 0.202 for learning more than covers it.':
        'Orbit adds just 0.008 of navigation information. Losing the second sweep costs 1.201 in expected camera information even before delay. Sweep already wins on mission value.'}</p>
      ${current.turn===2?`<p>Keep all mission terms and reward only camera learning, and Orbit leads (${pct(current.searchOnly[9])}). Reward only navigation learning, and west leads (${pct(current.navOnly[4])}). Navigation includes wind, heading bias and airspeed calibration.</p>`:''}
      <p>These are the highest-weight routes for the two moves. The planner adds up the probabilities of <b>all ${current.count} routes</b> by first move. Each route gets weight proportional to exp(64 × score), including the previous plan’s bonus of 6.4 / 64. Values are rounded.</p>
      <p>Mission value includes expected detections, confirmations, delay and risk. Both routes clear the fuel reserve. Each has to fit the available moves and fuel, so there’s no extra flat fee per kilogram.</p>`;
  }

  function update() {
    const w=+slider.value, p=current.weights[w], best=winner(p);
    el('weight').textContent=w+'%';
    document.querySelectorAll('[data-weight]').forEach(b=>b.setAttribute('aria-pressed',+b.dataset.weight===w));
    const shown=current.routes.map(r=>r.move);
    const rest=p.reduce((total,v,k)=>shown.includes(k)?total:total+v,0);
    el('odds').innerHTML=[...shown,-1].map(k=>{
      const chance=k<0?rest:p[k];
      return `<div class="oddsRow ${best===k?'top':''}"><span>${names[k]||'Others'}</span>
        <i><b style="width:${100*chance}%"></b></i><span>${pct(chance)}</span></div>`;
    }).join('');
    const [a,b]=current.routes;
    const gap=a.mission+a.habit-b.mission-b.habit;
    const bonus=w/100*(b.reward-a.reward);
    const why=current.turn===2?
      `The Orbit route needs to make up ${gap.toFixed(4)} nats against the northeast route. At this setting its extra learning is worth ${bonus.toFixed(4)}. Try 28% and 29% to see the lead change.`:
      `Even at zero reward, two chances to search beat one. At ${w}%, learning adds another ${score(Math.abs(bonus))} nats in favor of sweeping now.`;
    el('leader').innerHTML=`<strong>${names[best]} leads.</strong> ${why}`;
  }

  function repeatCheck() {
    const diff=p=>p.orbit.confirmed.length-p.ne.confirmed.length;
    const more=pairs.filter(p=>diff(p)>0).length, fewer=pairs.filter(p=>diff(p)<0).length;
    const saved=pairs.filter(p=>p.orbit.fuel>p.ne.fuel).length;
    const cell=r=>`${r.genuine} hits · ${pct(r.belief.J13)}<br>${r.confirmed.length?'Confirmed':'Missed'} · ${kg(r.fuel)}`;
    return `<div class="repeat"><h2>Would different readings change the result?</h2>
      <p>We repeated turn 2 with ${pairs.length} more sets of sensor readings. Orbit brought back more fuel in <b>${saved} of ${pairs.length}</b> pairs. It confirmed more targets in <b>${more}</b>, tied in <b>${pairs.length-more-fewer}</b> and confirmed fewer in <b>${fewer}</b>. Fuel savings alone can hide a missed target.</p>
      <details><summary>Compare all ${pairs.length} pairs</summary>
      <p>Each pair shares the original flight up to this decision, the same hidden layout, gust inputs and pilot draws. Only future sensor noise changes, matched by time within a pair. These repeats test this one decision in one world.</p>
      <table><thead><tr><th>Draw</th><th>Northeast first</th><th>Orbit first</th></tr></thead><tbody>
      ${pairs.map(p=>`<tr><td>${p.seed}</td><td>${cell(p.ne)}</td><td>${cell(p.orbit)}</td></tr>`).join('')}</tbody></table>
      <p>Each entry shows genuine positive reports, final belief in J13, confirmation and fuel at home. Confirmation requires at least 95% final belief.</p></details></div>`;
  }

  function resultBox(r) {
    const o=r.result;
    return `<div class="resultBox">
      <div class="row"><b>${names[r.move]} first</b><span class="tag">${r.move===current.sample?'Recorded':'Forced'}</span></div>
      <p><strong>${o.confirmed.join(', ')||'No target'} confirmed · ${kg(o.fuel)} left</strong></p>
      <p>First move used ${kg(o.first.fuel)} in ${o.first.seconds.toFixed(1)} s. Wind uncertainty ended at ${o.first.windSpread.toFixed(3)} m/s.</p>
      <p>Then ${names[o.moves[1]]} from ${o.first.cell} · ${o.sweeps.length?'Swept '+o.sweeps.join(' → '):'No sweeps'}.</p>
      <p>${o.covered} readings in range · ${o.genuine} genuine positives<br>Final belief · J13 ${pct(o.belief.J13)} · K14 ${pct(o.belief.K14)}</p>
      </div>`;
  }

  function outcomes() {
    const early=current.turn===2;
    const [a,b]=current.routes;
    const text=early?
      `All three flights confirmed J13. Orbit came home with <b>${kg(b.result.fuel-a.result.fuel)} more</b> than northeast. Why the reversal? After flying northeast, Full turned west and later swept K13 instead of following the forecast to J15. K14 came close at ${pct(a.result.belief.K14)}, just below the 95% threshold.`:
      'Sweep now gave Full two chances to look. It confirmed J13. The orbit ended in K13 instead of J13. Full then flew east on its last move, so even the one planned sweep disappeared. It returned with more fuel and no confirmation.';
    return `<p>We forced each alternative once, then let Full replan using the same sensor draws at matching times. These results stay fixed as you move the slider.</p>
      <div class="costNote">${text}</div>
      <div class="resultsGrid">${current.routes.map(resultBox).join('')}</div>
      <p>All returned above reserve with zero threat exposure and no false confirmations. Wind uncertainty measures the spread of the estimate. Sweeps are named for their estimated starting cells. A camera can see into a neighboring cell.</p>
      ${early?repeatCheck():''}`;
  }

  function reveal(show) {
    el('outcomes').hidden=!show;
    el('reveal').setAttribute('aria-expanded',show);
    el('reveal').textContent=show?'Hide flight results':'Show flight results';
    el('outcomes').innerHTML=show?outcomes():'';
  }

  function choose(turn) {
    current=cases[turn];
    const early=turn===2;
    const [a,b]=current.routes;
    document.querySelectorAll('[data-turn]').forEach(btn=>btn.setAttribute('aria-pressed',+btn.dataset.turn===turn));
    el('costPrompt').textContent=early?
      'You’re at K8. Fly northeast toward the search area or circle once to refine your wind estimate?':
      'You’re over J13. Sweep now and again next turn, or circle first and leave room for just one sweep?';
    el('forkState').textContent=current.cell+' · '+current.left+' moves · '+kg(current.fuel)+' available';
    el('strips').innerHTML=current.routes.map(strip).join('');
    el('tradeTitle').textContent=early?'Three sweeps either way. Which last square?':'The price of circling is a whole sweep.';
    el('tradeText').innerHTML=early?
      `Orbit spends the move you’d use to fly north from J14 to J15. You can still sweep J14, but expect <b>${kg(a.fuel-b.fuel)} less fuel</b> at home. Most of the extra reward comes from the <b>later camera sweeps</b>. Even a series of misses can help rule out a patch of ground. The camera stays off during Orbit.`:
      `The first sweep is expected to end in J14, ready for a second sweep. Circle first and you expect to land with <b>${kg(b.fuel-a.fuel)} more fuel</b>, but you lose the J14 sweep. The extra navigation information is tiny next to what the camera could teach you.`;
    el('scoreMath').open=false;
    el('mathBody').innerHTML=ledger();
    el('tipPoint').hidden=!early;
    el('controlsNote').textContent=`Both pilots learn from readings. Full also rewards the chance to learn. Try both rules on Full’s exact beliefs, ${current.count} possible routes and previous plan.`;
    el('sampleNote').innerHTML=early?
      '<b>Full actually flew west.</b> Full samples from the probabilities at 100% reward. Orbit was the favorite, but west still had a 44.46% chance.':
      '<b>Full actually swept J13.</b> Both pilots favor Sweep across the entire range. The camera helps find targets even without a separate reward for learning.';
    slider.value=100;
    update();
    reveal(false);
  }
  document.querySelectorAll('[data-turn]').forEach(b=>b.onclick=()=>choose(+b.dataset.turn));
  document.querySelectorAll('[data-weight]').forEach(b=>b.onclick=()=>{slider.value=b.dataset.weight;update()});
  slider.oninput=update;
  el('reveal').onclick=()=>reveal(el('outcomes').hidden);
  choose(2);
})();
