// Read the very same embedded traces and frame interpolation as Flight lab.
let archive=false,reviewMode='full';
const gpsLesson='denied_launch_3',searchLesson='calibrate_edge';
const learningBonus=o=>o.terms.ig_nav+o.terms.ig_search;
function recording(lesson,mode){
 const trace=flight.traces[lesson+'_'+mode],f=trace.frames;
 const decisions=trace.decisions.map(d=>{
   const s=flight.frame(f,d.t),i=Math.floor(d.t);
   const selected=d.options.find(v=>v.action===d.chosen);
   return {...d,selected,p:selected.p,action:actions.indexOf(d.chosen),x:s.mx,y:s.my,
     cell:flight.cellName(f.mx[i],f.my[i]),sigma:s.sigma,fuel:s.fuel};
 });
 const visits=new Map(),sweeps=[];
 for(const [i,d] of decisions.entries()){
   if(d.chosen!=='Sweep')continue;
   const count=(visits.get(d.cell)||0)+1;
   visits.set(d.cell,count);
   const kind=count===1?'new':sweeps.at(-1).cell===d.cell?'same':'back';
   const readings=trace.looks.filter(l=>l.t>=d.t&&l.t<(decisions[i+1]?.t??Infinity)).length;
   sweeps.push({...d,x:d.cell.charCodeAt(0)-65,y:Number(d.cell.slice(1))-1,visits:count,kind,readings});
 }
 return {decisions,sweeps,looks:trace.looks.length,gps:f.gps.findIndex(Boolean)};
}
function watch(lesson,mode,t,peer){
 openView('lab');
 flight.openRecording(lesson,mode,t,peer);
 window.scrollTo(0,0);
}
function showRecordings(mode){
 const lesson=$('reviewLesson').value,fix=lesson===gpsLesson;
 $('source').textContent='Teaching flights · Seed 0 · '+(fix?'13 min':'27 min 30 s');
 $('heading').textContent={compare:'When does the camera start searching?',sweep:'Where did the pilot search?',scene:'What did the pilot choose?'}[mode];
 $('subtitle').textContent={
   compare:fix?'Full flies north. Early credit turns southeast for GPS. Both start searching in K17.':
     'Full and Goal-only search L14 first. Goal-only also fits in K16 before the deadline.',
   sweep:'Each step marks the estimated cell where a sweep began. Open the flight to watch the camera readings.',
   scene:'Step through the pilot’s decisions. Each dot marks the estimated position when the pilot chose a move.'
 }[mode];
 if(mode!=='compare'){
   $('runlabel').textContent='Pilot';
   $('run').replaceChildren(...Object.entries(flight.agents).map(([id,name])=>option(id,name)));
   $('run').value=reviewMode;
   loadRun();
   return;
 }
 const rows=Object.entries(flight.agents).map(([id,name])=>{
   const r=recording(lesson,id),first=r.sweeps[0];
   return `<tr><td><b>${name}</b></td><td><span>First sweep</span>${flight.stamp(first.t)}</td>
    <td><span>Fuel to first sweep</span>${first.fuel.toFixed(2)} kg</td>
    <td><span>Sweep order</span>${r.sweeps.map(d=>d.cell).join(' → ')}</td>
    <td><span>Readings</span>${r.looks}</td>
    <td><button data-mode="${id}" data-tab="sweep">Sweeps</button> · <button data-mode="${id}" data-tab="scene">Decisions</button></td></tr>`;
 }).join('');
 $('currentComparison').innerHTML=`<article><h2>${$('reviewLesson').selectedOptions[0].textContent}</h2>
 <table><thead><tr><th>Pilot</th><th>First sweep</th><th>Fuel to first sweep</th><th>Sweep order</th><th>Readings</th><th>Replay</th></tr></thead><tbody>${rows}</tbody></table>
 <p>Fuel counts from launch until the first sweep starts. Readings cover the whole search.</p></article>
 <article><h2>${fix?'What did the earlier fix buy?':'Where did the routes split?'}</h2>
 <p>${fix?gpsTradeoff() :searchTradeoff()}</p>
 <p><button id="watchPair">${fix?'Watch both pilots at K17':'Watch the turn at 01:20.4'}</button></p></article>`;
 $('watchPair').onclick=()=>watchPair(fix);
}
function describeEvent(d,sweep){
 const agent=flight.agents[reviewMode];
 $('where').textContent=agent+' · '+flight.stamp(d.t)+' · '+d.cell;
 const alt=d.options.find(o=>o!==d.selected);
 const info=learningBonus(d.selected);
 $('context').innerHTML=(sweep?
   `<h2>Sweep ${d.cell}</h2><p>${agent} had used ${d.fuel.toFixed(2)} kg of fuel by the start of this sweep. The camera took ${d.readings} readings during it.</p>`:
   `<h2>${alt?'At this decision':'Heading home'}</h2><p>${alt?
     `${agent} chose ${d.chosen}. The leading alternative was ${alt.action} (${(alt.p*100).toFixed(2)}%).</p>
     <p>The top plan starting with ${d.chosen} earned ${info.toFixed(3)} nats for learning. The top ${alt.action} plan earned ${learningBonus(alt).toFixed(3)}. Open the forecast to compare search rewards and costs.` :
     'Return was the only available action. The recording ends at the search deadline.'}</p>`)+
   '<button id="inspectFlight">Open in Flight lab</button>';
 $('inspectFlight').onclick=()=>watch($('reviewLesson').value,reviewMode,d.t);
}
const direct=recording(gpsLesson,'full'),early=recording(gpsLesson,'full_early');
const search=recording(searchLesson,'full'),goal=recording(searchLesson,'goal_only');
const fork=search.decisions.find((d,i)=>d.chosen!==goal.decisions[i].chosen);
function watchPair(fix){
 if(fix)watch(gpsLesson,'full',early.sweeps[0].t,'full_early');
 else watch(searchLesson,'full',fork.t,'goal_only');
}
function gpsTradeoff(){
 const a=direct.sweeps[0],b=early.sweeps[0];
 return `Early credit got GPS ${direct.gps-early.gps} seconds sooner. Full got a fix on the way north and began the same K17 sweep ${(b.t-a.t).toFixed(1)} seconds earlier, using ${(b.fuel-a.fuel).toFixed(2)} kg less fuel. Both took ${direct.looks} camera readings.`;
}
function searchTradeoff(){
 return `At ${flight.stamp(fork.t)}, Full turned northeast while Goal-only flew north. After replanning, Full started searching ${(search.sweeps[0].t-goal.sweeps[0].t).toFixed(1)} seconds later and made ${search.sweeps.length} sweeps. Goal-only made ${goal.sweeps.length}. The flights differed again after this turn.`;
}
function timingStudy(){
 const ne=fork.selected,n=fork.options.find(o=>o.action==='Transit N');
 const bonus=learningBonus(ne)-learningBonus(n),gain=n.G-ne.G;
 const row=(title,a,b)=>`<tr><td>${title}</td><td>${a}</td><td>${b}</td></tr>`;
 const scores=(label,fn)=>row(label,fn(ne).toFixed(3),fn(n).toFixed(3));
 $('timing').innerHTML=`<div class="labTitle"><div><div class="eyebrow">Teaching flights · Seed 0</div>
 <h1>When is information worth the detour?</h1>
 <p>Full gives extra credit for what it expects to learn. Compare the score at the turn with what the pilots actually had time to search.</p></div></div>
 <div class="costGrid"><article class="costBody"><div class="eyebrow">Searching the map · ${flight.stamp(fork.t)}</div>
 <h2>Turn northeast or stay north?</h2>
 <p>North wins on mission value alone. Full expects to learn more about navigation and possible targets by going northeast.</p>
 <table><thead><tr><th>Full’s forecast in nats</th><th>NE</th><th>N</th></tr></thead><tbody>
 ${scores('Mission after costs',o=>-o.G-learningBonus(o))}
 </tbody><tbody id="turnScores"></tbody></table>
 <label for="turnWeight">Learning reward <output id="turnPercent" for="turnWeight"></output></label>
 <input id="turnWeight" min="0" max="100" value="100" step="1" type="range">
 <p id="turnWinner" aria-live="polite"></p>
 <p>At full weight, the extra ${bonus.toFixed(3)} for learning covers a ${(bonus-gain).toFixed(3)} loss in mission value. The two plans tie at ${(100*(bonus-gain)/bonus).toFixed(1)}%. This slider rescores only these plans, before the route prior and sampling. The recording stays fixed.</p>
 <p>${searchTradeoff()}</p><button id="watchTurn">Watch the turn</button></article>
 <article class="costBody"><div class="eyebrow">Finding a GPS fix · Launch</div>
 <h2>Get GPS sooner or search sooner?</h2>
 <p>Early credit only rewards learning before the last planned sweep. It turns southeast for a fix. Full goes straight north.</p>
 <table><thead><tr><th>Recorded flight</th><th>Full</th><th>Early credit</th></tr></thead><tbody>
 ${row('First GPS fix',flight.stamp(direct.gps),flight.stamp(early.gps))}
 ${row('First sweep',flight.stamp(direct.sweeps[0].t),flight.stamp(early.sweeps[0].t))}
 ${row('Fuel to sweep',direct.sweeps[0].fuel.toFixed(2)+' kg',early.sweeps[0].fuel.toFixed(2)+' kg')}</tbody></table>
 <p>${gpsTradeoff()}</p><p><b>Both had GPS before searching.</b> Getting it earlier bought no extra sweep on this flight.</p>
 <button id="watchFix">Compare at K17</button></article></div>`;
 function rescore(){
   const weight=Number($('turnWeight').value)/100;
   const advantage=gain-(1-weight)*bonus;
   $('turnPercent').textContent=$('turnWeight').value+'%';
   $('turnScores').innerHTML=scores('Learning reward',o=>weight*learningBonus(o))+
     scores('Total',o=>-o.G-(1-weight)*learningBonus(o));
   const margin=Math.abs(advantage);
   $('turnWinner').textContent=(advantage>0?'Northeast':'North')+' leads by '+
     (margin<.0005?'less than 0.001':margin.toFixed(3))+' nats.';
 }
 $('turnWeight').oninput=rescore;
 rescore();
 $('watchTurn').onclick=()=>watchPair(false);
 $('watchFix').onclick=()=>watchPair(true);
}
$('reviewLesson').replaceChildren(...Array.from($('lessonSelect').options,o=>o.cloneNode(true)));
$('reviewLesson').onchange=()=>openView(view);
$('liveSource').onclick=()=>{archive=false;openView(view)};
$('archiveSource').onclick=()=>{archive=true;openView(view)};
$('currentComparison').onclick=e=>{
 if(!e.target.dataset.tab)return;
 reviewMode=e.target.dataset.mode;
 openView(e.target.dataset.tab);
};
timingStudy();
