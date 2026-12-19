// Compare independently flown policies with a local rescore of original Full.
(() => {
  const el=id=>document.getElementById(id);
  const data=JSON.parse(el('policyData').textContent);
  const missions={headwind_fuel:'The way home', calibrate_edge:'Crosswind crossing',
    reacquire_gps:'Search in the dark', landmark_detour:'The landmark detour'};
  const labels={full:'Full', full_early:'Early credit'};
  const names=['E','NE','N','NW','W','SW','S','SE','Sweep','Orbit','Landmark','Exit','Return'];
  const kg=n=>n.toFixed(2)+' kg';
  const pct=p=>p>.9999?'over 99.99%':(p*100).toFixed(2)+'%';
  const best=p=>p.indexOf(Math.max(...p));
  const selected=()=>data.find(r=>r.scene===el('policyScene').value&&r.seed===0);
  const route=(r)=>{
    let j=0;
    return r.moves.slice(0,-1).map(k=>`<span class="${k===8?'look':''}">${k===8?r.sweeps[j++]:names[k]==='Landmark'?'LM':names[k]}</span>`).join('');
  };
  function inspect(){
    const row=selected(), i=+el('policyTurn').value;
    const d=row.decisions[i];
    const leader=p=>names[best(p)]+' · '+pct(p[best(p)]);
    const shift=best(d.full)!==best(d.full_early);
    const explanation={
      'headwind_fuel-1':'The two routes start north or west. They predict the same camera information. West offers more wind and calibration information before the last sweep. Full counts the trip home too, which narrows that advantage.',
      'calibrate_edge-6':'The northwest route puts more camera information into the first two sweeps. Counting the last sweep almost erases that edge. This is where the two recorded flights first split.',
      'reacquire_gps-2':'West and Orbit both plan to sweep L13, J13 and J14. West earns more navigation credit before the last sweep. With later readings included, the Orbit route narrowly wins on total score.'
    }[row.scene+'-'+(i+1)] || (i===11?'Only one move remains. There is no later sweep to change. Early credit now scores every route like Goal-only.':'');
    el('policyForecast').innerHTML=`
      <p>On turn ${i+1}, all three rules score the same ${d.count} routes with identical beliefs and prior. Each percentage sums all plans starting with that move.</p>
      <table><thead><tr><th>Scoring rule</th><th>Most likely move</th></tr></thead><tbody>
        <tr><td>Goal-only</td><td>${leader(d.goal)}</td></tr>
        <tr><td>Full</td><td>${leader(d.full)}</td></tr>
        <tr><td>Early credit</td><td>${leader(d.full_early)}</td></tr>
      </tbody></table>
      <div class="costNote"><b>${shift?'The preferred move changes.':'The preferred move holds.'}</b> Full sampled ${names[d.sampled]}. ${i===0?'Both flights began here.':'This is a replay of Full’s decision. The other flight may have reached a different state.'}</div>
      ${explanation?`<p>${explanation}</p>`:''}
      <details><summary>Compare reward on the same routes</summary>
        <p>Selected high-weight routes for the leading and sampled moves. Figures show navigation + camera credit in nats before the delay discount. The total includes mission value, costs, discount and habit. Higher totals carry more weight.</p>
        ${d.routes.map(r=>`<p><b>${r.plan.map(k=>names[k]).join(' → ')}</b></p>
          ${Object.keys(labels).map(m=>`<div>${labels[m]} · ${r[m].nav.toFixed(3)} + ${r[m].camera.toFixed(3)} · total ${r[m].total.toFixed(3)}</div>`).join('')}`).join('')}
      </details>`;
  }
  function results(){
    const row=selected(), repeats=data.filter(d=>d.scene===row.scene&&d.seed);
    const sentence={
      headwind_fuel:'Full swept L16 and K17. Early credit swept J16 and J15 instead, confirmed J16 and brought home more fuel.',
      calibrate_edge:'Both began with five identical moves. Early credit turned northwest on turn 6. It later went to a landmark and swept I13. Full used that last sweep on J14 and confirmed it.',
      reacquire_gps:'Full flew south and Early credit chose Exit. Both reached K8, then flew the same remaining moves and confirmed J13.',
      landmark_detour:'Both flew the same moves. One genuine positive left K15 at 74.92%, short of confirmation.'
    };
    const score=r=>r.confirmed.length;
    const flights=Object.keys(labels).map(m=>{
      const r=row[m];
      return `<div class="routeHead"><b>${labels[m]}</b><span>${r.confirmed.join(', ')||'No target'} confirmed · ${kg(r.fuel)} left</span></div>
        <div class="moveStrip">${route(r)}</div>
        <p>${r.covered} readings in range · ${r.genuine} genuine positives · ${r.false} false confirmations · ${r.exposure} s in threat</p>`;
    }).join('');
    const repeatsText=repeats.length?`<p><b>Six more pairs with new sensor noise.</b> Full confirmed a target in ${repeats.reduce((n,p)=>n+score(p.full),0)} of 6 flights and Early credit in ${repeats.reduce((n,p)=>n+score(p.full_early),0)} of 6. The hidden layout, approach, gust inputs and sampling draws stay fixed. We picked the two missions where the initial confirmation differed.</p>`:'';
    el('policyFlights').innerHTML=`<div class="flightBoard"><h2>Moves flown · Seed 0</h2>${flights}
      <div class="stripKey">Green cells show sweeps · LM means Landmark · Automatic Return follows move 12</div></div>
      <div class="costBody"><h2>${missions[row.scene]}</h2><p>${sentence[row.scene]}</p>${repeatsText}</div>`;
    const turns=row.decisions;
    el('policyTurn').replaceChildren(...turns.map((d,i)=>new Option('Turn '+(i+1)+(best(d.full)!==best(d.full_early)?' · changes':''),i)));
    const firstChange=turns.findIndex(d=>best(d.full)!==best(d.full_early));
    el('policyTurn').value=row.scene==='reacquire_gps'?1:Math.max(0,firstChange);
    inspect();
  }
  function show(active){
    for(const [panel,button] of [['timing','showTiming'],['policy','showPolicy'],['originalStudy','showOriginal']]){
      el(panel).hidden=active!==panel;
      el(button).setAttribute('aria-pressed',active===panel);
    }
  }
  el('policyScene').replaceChildren(...Object.entries(missions).map(([key,label])=>new Option(label,key)));
  el('showTiming').onclick=()=>show('timing');
  el('showPolicy').onclick=()=>show('policy');
  el('showOriginal').onclick=()=>show('originalStudy');
  el('policyTurn').onchange=inspect;
  el('policyScene').onchange=results;
  el('watchEarly').onclick=()=>{
    openView('lab');
    el('lessonSelect').value='denied_launch_3';
    el('lessonSelect').onchange();
    el('moments').querySelector('[data-early]').click();
    window.scrollTo(0,0);
  };
  const study=()=>({'#policy':'policy','#orbit':'originalStudy'}[location.hash]||'timing');
  window.addEventListener('hashchange',()=>{
    if(location.hash==='#early')el('watchEarly').click();
    if(['#cost','#policy','#orbit'].includes(location.hash)){
      openView('cost');
      show(study());
    }
  });
  show(study());
  results();
})();
