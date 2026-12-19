const pilotGame=(()=>{
  const el=id=>document.getElementById(id);
  const scenes={
    calibrate_edge:['Crosswind crossing','Search the green cells north of you and bring the aircraft home. A turn toward GPS costs fuel. Will a better fix help you search the right patch?'],
    landmark_detour:['The landmark detour','Reach the likely search cells beyond the red circle. Can a landmark help you steer around danger without spending your reserve?'],
    reacquire_gps:['Search in the dark','Your camera sees a narrow strip. When you lose track of your position, even a useful report can be hard to place. Decide when to leave for GPS.'],
    headwind_fuel:['The way home','The wind can carry you north quickly and slow your return. How many camera passes can you afford before you need to head home?']
  };
  const labels={full:'Full',full_early:'Early credit',goal_only:'Goal-only',ce:'CE'};
  const dirs=['E','NE','N','NW','W','SW','S','SE'];
  const tips=[
    'Search this cell in three passes. The camera can report false alarms. Even a miss changes the odds.',
    'Circle once. Turning helps separate wind from airspeed errors. Without GPS or a landmark, heading bias remains uncertain.',
    'Fly toward the nearest landmark. Within 2 km you can get a position reading even without GPS.',
    'Cross the nearest boundary to get GPS. A better fix may be worth the lost search time.',
    'End the search and fly back to base. Another sweep needs both a spare move and enough fuel to get home safely.'
  ];
  const grid=v=>Math.max(0,Math.min(19,Math.floor(v/3000)));
  const cell=(x,y)=>String.fromCharCode(65+grid(x))+(grid(y)+1);
  const fmt=t=>String(Math.floor(t/60)).padStart(2,'0')+':'+String(Math.floor(t%60)).padStart(2,'0');
  const num=n=>n.toFixed(1),kg=n=>num(n)+' kg';
  const pos=([x,y])=>[x/100,600-y/100];
  const points=ps=>ps.map(p=>pos(p).map(n=>n.toFixed(2)).join(',')).join(' ');
  const elapsed=f=>(f.i-f.start)/10;
  const key=name=>'n6b-v1-'+name;
  let world,Flight,name,flight,now,chosen,forecast,anim=0,peer,storage=true;
  const moves=()=>flight.turns.map(t=>t.kind);
  function targets(f){
    const cells=f.map.probs.map((p,j)=>p>=world.config.mission.confirm_threshold?j:-1).filter(j=>j>=0);
    const real=f.sc.targets.map(([x,y])=>grid(y)*20+grid(x));
    return {valid:cells.filter(j=>real.includes(j)).length,falseAlarms:cells.filter(j=>!real.includes(j)).length};
  }
  function ellipse(a){
    const d=Math.hypot(a.xx-a.yy,2*a.xy);
    return [Math.sqrt(5.991*(a.xx+a.yy+d)/2),Math.sqrt(Math.max(0,5.991*(a.xx+a.yy-d)/2)),
      -Math.atan2(2*a.xy,a.xx-a.yy)*90/Math.PI];
  }
  function map(f,id,until,preview=null,progress=null){
    const live=id==='pilotMap',sc=f.sc;
    const track=f.history.filter(v=>v.i<=until),last=track.at(-1)||f.history[0];
    const [x,y]=pos([last.x,last.y]);
    let svg=`<svg viewBox="-20 -20 640 640" role="img" aria-label="${live?'Estimated position and planned path':'Actual and estimated paths'}">
      <defs><pattern id="grid${id}" width="30" height="30" patternUnits="userSpaceOnUse"><path d="M30 0H0V30" stroke="#87afbd" stroke-opacity=".34" fill="none"/></pattern>
      <pattern id="jam${id}" width="12" height="12" patternUnits="userSpaceOnUse"><path d="M0 12L12 0" stroke="#e2a26c" opacity=".24"/></pattern></defs>
      <rect width="600" height="600" fill="#153a46"/>`;
    for(const z of sc.jammed)svg+=`<polygon points="${points(z)}" stroke="#f1a665" stroke-width="1.7" stroke-dasharray="7 5" fill="url(#jam${id})"/>`;
    for(const [p,r] of sc.threats){
      const [cx,cy]=pos(p);
      svg+=`<circle cx="${cx}" cy="${cy}" r="${r/100}" fill="#ca565c" fill-opacity=".32" stroke="#ff887d" stroke-width="2"/>`;
    }
    const prior=sc.intel_prior.flat();const probs=live?(progress?progress.probs:now.probs):prior;
    probs.forEach((v,j)=>{
      const X=j%20*30,Y=570-Math.floor(j/20)*30;
      if(v>.012||prior[j]>.1)
        svg+=`<rect x="${X}" y="${Y}" width="30" height="30" fill="#44f2c6" opacity="${.1+.85*Math.sqrt(v)}"/>
          <text x="${X+15}" y="${Y+20}" font-size="14" text-anchor="middle" font-weight="700" fill="${v>.25?'#092731':'white'}">${Math.round(v*100)}</text>`;
    });
    svg+=`<rect width="600" height="600" fill="url(#grid${id})"/>`;
    for(let j=0;j<20;j++)svg+=`<g font-size="13" fill="#b7d5dc" text-anchor="middle"><text x="${15+j*30}" y="-5">${String.fromCharCode(65+j)}</text><text x="-10" y="${591-30*j}">${j+1}</text></g>`;
    for(const lm of sc.landmarks){
      const [a,b]=pos(lm);
      svg+=`<path d="M${a} ${b-8}l8 8-8 8-8-8Z" fill="#c3b3ff" stroke="#2a2357" stroke-width="2"/>`;
    }
    svg+='<path d="M304 593h22v-16h-22Z" stroke="white" fill="none" stroke-width="2"/><text x="337" y="590" fill="#deeff3" font-size="15">BASE</text><text x="555" y="30" fill="#deeff3" font-size="18">N ↑</text>';
    if(!live){
      svg+=`<polyline points="${points(track.map(v=>v.truth))}" fill="none" stroke="white" stroke-width="4"/>`;
      for(const t of sc.targets){
        const [u,v]=pos(t);
        svg+=`<circle cx="${u}" cy="${v}" r="13" fill="none" stroke="#fff" stroke-width="3"/>`;
      }
      const [a,b]=pos(last.truth);
      svg+=`<circle cx="${a}" cy="${b}" r="7" fill="white"/>`;
    }
    svg+=`<polyline points="${points(track.map(v=>[v.x,v.y]))}" fill="none" stroke="#ffcb71" stroke-width="3" stroke-dasharray="${live?'none':'6 6'}"/>`;
    if(live&&!progress){
      const [a,b,angle]=ellipse(now),div=2**Math.ceil(Math.log2(Math.max(2,1.25*a))),k=50/div;
      const zx=x<180&&y<185?494:96;
      svg+=`<ellipse cx="${x}" cy="${y}" rx="${a/100}" ry="${b/100}" transform="rotate(${angle} ${x} ${y})" fill="#ffcf6b66" stroke="#ffcc74"/>
       <g transform="translate(${zx} 88)"><rect x="-82" y="-74" width="164" height="162" rx="13" fill="#092330" stroke="#466b76"/>
       <circle r="50" fill="none" stroke="#5b7981"/><path d="M-50 0H50M0-50V50" stroke="#426373"/>
       <ellipse rx="${a*k}" ry="${b*k}" transform="rotate(${angle})" fill="#ffbf5933" stroke="#ffcb71" stroke-width="2"/>
       <circle r="3" fill="#ffcb71"/><text text-anchor="middle" y="72" font-size="14" fill="#ffe2a5">95% · radius ${div} m</text></g>`;
      if(preview){
        const [u,v]=pos(preview.path.at(-1));
        svg+=`<polyline points="${points(preview.path)}" fill="none" stroke="#fff1ac" stroke-width="2.8" stroke-dasharray="6 5"/><circle cx="${u}" cy="${v}" r="6" stroke="#ffdb7c" stroke-width="2" fill="none"/>`;
      }
      for(let i=0;i<8;i++){
        const dest=f.option(i)?.target;
        if(dest){const [u,v]=pos(dest);svg+=`<rect data-step="${i}" x="${u-15}" y="${v-15}" width="30" height="30"/>`}
      }
    }
    if(live)svg+=`<path transform="translate(${x},${y}) rotate(${-last.p*180/Math.PI})" d="M18 0L4 -3 0 -17 -4 -17 -3 -3 -12 -2 -16 -7 -18 -7 -16 0 -18 7 -16 7 -12 2 -3 3 -4 17 0 17 4 3Z" fill="#ffda81" stroke="#0c1c2c" stroke-width="2" pointer-events="none"/>`;
    return svg+'</svg>';
  }
  function load(next,reset=false){
    pause();name=next;el('sceneChoice').value=name;
    flight=new Flight(name);now=flight.approach();
    try{
      localStorage.setItem('n6b-scene',name);
      if(reset)localStorage.removeItem(key(name));
      const saved=JSON.parse(localStorage.getItem(key(name))||'[]');
      if(Array.isArray(saved))for(const k of saved.slice(0,world.turns+1)){
        if(flight.end||!Number.isInteger(k)||!flight.option(k))break;
        now=flight.fly(k);
      }
    }catch{storage=false}
    el('missionName').textContent=scenes[name][0];
    el('brief').textContent=scenes[name][1];
    render();
  }
  function choose(k){
    if(anim||flight.end||!flight.option(k))return;
    chosen=k;forecast=flight.forecast(k);
    for(const b of el('cockpit').querySelectorAll('[data-kind]'))b.setAttribute('aria-pressed',+b.dataset.kind===k);
    const dest=forecast.path.at(-1),desc=k<8?'Fly one cell toward '+cell(...dest)+'. Transit keeps the camera off. Sweep once you reach a likely cell.':tips[k-8];
    const margin=forecast.margin;
    const here=20*grid(now.y)+grid(now.x),there=20*grid(dest[1])+grid(dest[0]);
    const near=forecast.path.some(([x,y])=>flight.sc.landmarks.some(([a,b])=>Math.hypot(a-x,b-y)<=2000));
    const outage=([x,y])=>flight.sc.jammed.some(([[a,b],,[c,d]])=>x>=a&&x<c&&y>=b&&y<d);
    const gps=forecast.path.some(p=>!outage(p)),lost=forecast.path.some(outage);
    const cue=(!now.gps&&gps?'GPS may return. ':now.gps&&lost?'Expect to lose GPS. ':'')+
      (near?'A landmark fix is within reach. ':!now.gps&&!gps?'No GPS or landmark fix expected. ':'');
    const risk=forecast.path.some(([x,y])=>flight.sc.threats.some(([[a,b],r])=>Math.hypot(a-x,b-y)<r));
    const chance=k<=8?' Target chance in '+cell(...(k===8?[now.x,now.y]:dest))+' · '+num(100*now.probs[k===8?here:there])+'%.':'';
    const landing=flight.sc.fuel_budget*.1+margin;
    el('forecast').innerHTML=`<b>${world.names[k]} · ~${fmt(forecast.seconds)} · ~${kg(forecast.used)}</b><p>${desc}${chance}</p><p>${cue}${risk?'<b class="warning">Forecast crosses a threat zone.</b>':''}</p>
      <p class="${margin<0?'warning':''}">${landing<0?'Estimated shortfall · '+kg(-landing):'Est. landing fuel · '+kg(landing)+(margin<0?' (below reserve)':' including 6.5 kg reserve')}</p>`;
    el('commitMove').textContent=k===12?'Return to base':'Fly · '+world.names[k];
    el('pilotMap').innerHTML=map(flight,'pilotMap',flight.i,forecast);
  }
  function summary(t,j){
    const prev=j?flight.turns[j-1].now:flight.initial;
    return `${j+1}. ${world.names[t.kind]} · ${fmt((t.now.i-t.start)/10)} · ${kg(t.now.fuel-prev.fuel)}`;
  }
  function render(){
    const ended=!!flight.end;
    el('cockpit').hidden=ended;el('debrief').hidden=!ended;
    if(ended){finish();return}
    const n=flight.turns.length;
    el('turnNo').textContent='Move '+(n+1)+' of '+world.turns;
    el('reserveMeter').textContent=kg(flight.sc.fuel_budget-now.fuel)+' left';
    el('fixStatus').textContent=now.gps?'GPS available':'GPS denied';
    el('fixStatus').className=now.gps?'ok':'';
    el('cellName').textContent='Cell '+cell(now.x,now.y);
    el('gameTime').textContent=fmt(elapsed(flight))+' elapsed';
    const dir=dirs[(Math.round(Math.atan2(now.wind[1],now.wind[0])*4/Math.PI)+8)%8];
    el('readings').innerHTML=[['Position spread',num(now.sigma)+' m'],['Wind toward '+dir,num(Math.hypot(...now.wind))+' ± '+num(now.windSD)+' m/s'],
      ['Est. trip home',kg(now.home)],['Cells ≥ 95%',now.probs.filter(p=>p>=.95).length]]
      .map(([a,b])=>`<div><small>${a}</small><b>${b}</b></div>`).join('');
    const likely=now.probs.map((p,j)=>[p,j]).filter(([p,j])=>p>=.1||flight.sc.intel_prior[Math.floor(j/20)][j%20]>.1)
      .sort(([a],[b])=>b-a).slice(0,5);
    el('likely').textContent='Search odds · '+likely.map(([p,j])=>String.fromCharCode(65+j%20)+(Math.floor(j/20)+1)+' '+num(100*p)+'%').join('  /  ');
    const arrow=k=>'<svg aria-hidden="true" width="21" height="21" viewBox="0 0 24 24" style="transform:rotate('+(-45*k)+'deg)"><path d="M3 12h17m-7-7 7 7-7 7" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"/></svg>';
    const btn=k=>`<button data-kind="${k}" ${flight.option(k)?'':'disabled'} aria-label="${world.names[k]}">${k<8?'<b>'+arrow(k)+'</b>'+dirs[k]:world.names[k]}</button>`;
    el('directions').innerHTML=[3,2,1,4,-1,0,5,6,7].map(k=>k<0?'<span>'+cell(now.x,now.y)+'</span>':btn(k)).join('');
    el('operations').innerHTML=[8,9,10,11,12].map(btn).join('');
    el('commitMove').disabled=false;
    el('turnLog').innerHTML=flight.turns.map((t,j)=>'<div>'+summary(t,j)+'</div>').join('')||'No moves yet.';
    const prev=n>1?flight.turns[n-2].now:flight.initial;
    if(n){
      const scans=now.looks-prev.looks;
      const improved=now.sigma<prev.sigma-.1;
      const clue=now.fixes>prev.fixes?'Landmark readings · '+(now.fixes-prev.fixes)+'. ':now.gps&&!prev.gps?'GPS returned. ':'';
      const prompt=improved?'Would the tighter fix change where you search next?':!now.gps?'Would a better fix help you place a camera report?':'';
      const changes=now.probs.map((p,j)=>[Math.abs(p-prev.probs[j]),j]).sort((a,b)=>b[0]-a[0])[0];
      const j=changes[1],label=String.fromCharCode(65+j%20)+(Math.floor(j/20)+1);
      el('lastMove').innerHTML=`<b>${summary(flight.turns.at(-1),n-1)}</b>
        <p>${clue}Position spread changed from ${num(prev.sigma)} m to ${num(now.sigma)} m. ${prompt}</p>
        <p>${scans?scans+' camera readings, '+(now.reports-prev.reports)+' positive. '+(changes[0]>.0001?label+' changed from '+num(100*prev.probs[j])+'% to '+num(100*now.probs[j])+'%.':''):'The camera stayed off.'}</p>`;
    }else el('lastMove').innerHTML='<b>First flight?</b><p>Pick an arrow to move one 3 km cell. Green numbers are target probabilities in percent. Sweep a promising cell, avoid red circles, then return with 6.5 kg to spare. After move 12 you automatically head home.</p>';
    choose(flight.option(2)?2:8);
  }
  function pause(){
    cancelAnimationFrame(anim);anim=0;
    el('watch').textContent='Replay';
  }
  function execute(){
    if(anim||flight.end)return;
    const before=now,from=flight.i;
    el('commitMove').disabled=true;
    if(innerWidth<=880)el('pilotMap').scrollIntoView({block:'nearest'});
    now=flight.fly(chosen);
    if(!flight.end&&flight.turns.length===world.turns)now=flight.fly(12);
    try{localStorage.setItem(key(name),JSON.stringify(moves()))}catch{storage=false}
    const start=performance.now();
    const duration=matchMedia('(prefers-reduced-motion: reduce)').matches?0:Math.min(1800,450+(flight.i-from)*.35);
    const tick=t=>{
      const p=duration?Math.min(1,(t-start)/duration):1;
      if(p>=1){anim=0;render();return}
      const i=from+(flight.i-from)*p;
      el('pilotMap').innerHTML=map(flight,'pilotMap',i,null,before);
      el('gameTime').textContent=fmt((i-flight.start)/10)+' elapsed';
      anim=requestAnimationFrame(tick);
    };
    anim=requestAnimationFrame(tick);
  }
  function finish(){
    pause();
    const score=targets(flight),reserve=flight.sc.fuel_budget-now.fuel;
    const landed=flight.end==='Returned';
    el('result').textContent=!landed?flight.end:reserve<6.5?'Home below reserve':score.valid?'Target confirmed · home safely':'Home without a confirmed target';
    el('brief').textContent='Debrief · Truth revealed. Compare your route with each agent from the same starting point.';
    const mode=el('comparePilot').value;
    peer=new Flight(name);peer.approach();
    for(const k of flight.sc.runs[mode])peer.fly(k);
    const cost=now.fuel-peer.state[5];
    const n=flight.turns.filter(t=>t.kind===8).length,other=peer.turns.filter(t=>t.kind===8).length;
    const lesson=!flight.looks?'The camera only takes readings during a sweep.':
      !flight.covered?'Your camera never came within 500 m of a target while taking a reading.':
      !flight.realReports?'A target came within range, but the camera missed it.':
      !score.valid?'Your camera saw a real target. The evidence still left each target cell below 95% belief.':
      'One or more real target cells reached the 95% confirmation threshold by the end.';
    const fuel=Math.abs(cost)<.05?'Both routes used about the same fuel.':
      'Your route used '+kg(Math.abs(cost))+(cost>0?' more':' less')+' fuel.';
    el('takeaway').textContent=lesson+' You flew '+n+(n===1?' sweep. ':' sweeps. ')+labels[mode]+' flew '+other+'. '+fuel;
    const flights=[flight,peer];
    // Compare uncertainty at a common event, without assigning causal credit to a fix.
    function firstSearch(f){
      const j=f.turns.findIndex(t=>t.kind===8);
      if(j<0)return 'No sweep';
      const prior=j?f.turns[j-1].now:f.initial;
      return num(prior.sigma)+' m at '+fmt((prior.i-f.start)/10);
    }
    const row=(label,fn)=>'<tr><td>'+label+'</td>'+flights.map(f=>'<td>'+fn(f)+'</td>').join('')+'</tr>';
    el('ratings').innerHTML=`<table><thead><tr><th>Final results</th><th>You</th><th>${labels[mode]}</th></tr></thead><tbody>
      ${row('Confirmed targets',f=>targets(f).valid+' / '+f.sc.targets.length)}
      ${row('False confirmations',f=>targets(f).falseAlarms)}
      ${row('Spread before first sweep',firstSearch)}
      ${row('Camera readings',f=>f.looks)}
      ${row('Readings over a target',f=>f.covered)}
      ${row('True positive reports',f=>f.realReports)}
      ${flight.sc.targets.map(([x,y])=>row('Final belief in '+cell(x,y),f=>{
        const p=f.map.probs[grid(y)*20+grid(x)];
        if(p>=.99995)return '&gt;99.99%';
        if(p<.95&&p>=.94995)return '&lt;95%';
        return (100*p).toFixed(2)+'%';
      })).join('')}
      ${row('In threat zones',f=>fmt(f.exposure/10))}
      ${row('Fuel left',f=>kg(Math.max(0,f.sc.fuel_budget-f.state[5])))}
      ${row('Reserve met',f=>f.end==='Returned'&&f.state[5]<=f.sc.fuel_budget*.9?'Yes':'No')}
      ${row('Time after takeover',f=>fmt(elapsed(f)))}
      </tbody></table>`;
    el('routes').innerHTML=flights.map((f,j)=>'<p><b>'+(j?labels[mode]:'You')+'</b> · '+f.turns.map(t=>world.names[t.kind].replace('Transit ','')).join(' → ')+'</p>').join('')+
      '<p>Both pilots started with the same eight legs. The clocks start at takeover. Green numbers show the starting probabilities. A white ring marks a real target. A reading covers a target within 500 m. The camera can still miss it. Even a true positive may leave the cell below the 95% confirmation threshold.</p>';
    const slider=el('duelClock');
    slider.max=Math.ceil(Math.max(...flights.map(elapsed)));slider.value=slider.max;
    replay();
  }
  function replay(){
    const t=+el('duelClock').value;
    el('duelTime').textContent=fmt(t)+' / '+fmt(+el('duelClock').max);
    for(const [f,id,pilot] of [[flight,'yourTrack','You'],[peer,'agentTrack',labels[el('comparePilot').value]]]){
      const i=f.start+10*t;
      const status=i>=f.i?f.end:world.names[f.turns.findLast(v=>v.start<=i).kind];
      el(id).innerHTML='<strong>'+pilot+' · '+status+'</strong>'+map(f,id,i);
    }
  }
  function watch(){
    if(anim){pause();return}
    const slider=el('duelClock');
    if(+slider.value>=+slider.max)slider.value=0;
    const start=performance.now(),base=+slider.value;
    el('watch').textContent='Pause';
    const tick=t=>{
      const next=Math.floor(base+(t-start)*.06);
      if(next!==+slider.value){slider.value=next;replay()}
      if(next>=+slider.max){pause();return}
      anim=requestAnimationFrame(tick);
    };
    anim=requestAnimationFrame(tick);
  }
  function open(){
    if(world){render();return}
    world=JSON.parse(el('gameData').textContent);
    ({Flight}=playModel(world));
    el('sceneChoice').replaceChildren(...Object.keys(scenes).map((k,i)=>new Option('0'+(i+1)+' · '+scenes[k][0],k)));
    el('sceneChoice').onchange=e=>load(e.target.value);
    el('cockpit').onclick=e=>{
      const target=e.target.closest('[data-kind],[data-step]');
      if(target)choose(+(target.dataset.kind??target.dataset.step));
    };
    el('commitMove').onclick=execute;
    el('restart').onclick=()=>{if(!flight.turns.length||flight.end||confirm('Restart this mission and clear its flight log?'))load(name,true)};
    el('retry').onclick=()=>load(name,true);
    el('rules').onclick=()=>el('pilotHelp').showModal();
    el('closeHelp').onclick=()=>el('pilotHelp').close();
    el('comparePilot').onchange=finish;
    el('duelClock').oninput=()=>{pause();replay()};
    el('watch').onclick=watch;
    let saved;
    try{saved=localStorage.getItem('n6b-scene')}catch{storage=false}
    load(Object.hasOwn(scenes,saved)?saved:'calibrate_edge');
    if(!storage)el('game').querySelector('footer').textContent='Browser storage unavailable. Refreshing will clear this flight.';
  }
  window.addEventListener('hashchange',()=>{
    if(location.hash==='#play'&&el('game').hidden)openView('pilot');
  });
  return {open,pause};
})();
