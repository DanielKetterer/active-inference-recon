// Read-only display. Scores and action probabilities are supplied by Python.
const flight = (() => {
  const traces = JSON.parse(document.getElementById('traces').textContent);
  const el = id => document.getElementById(id);
  const agents = {full:'Full',full_early:'Early credit',goal_only:'Goal-only',ce:'CE'};
  const hues = ['#007e73','#8651bf'];
  const yellow = '#ffc26d';
  const stamp = t => clock(t)+(t%1 ? '.'+(Math.round(t*10)%10) : '');
  const clock = t => Math.floor(t/60).toString().padStart(2,'0')+':'+Math.floor(t%60).toString().padStart(2,'0');
  const pct = p => p < .0001 ? '<0.01%' : (100*p).toFixed(p>.999?2:1)+'%';
  const idx = (items,t) => items.findLastIndex(d=>d.t<=t+1e-7);
  const fmt = v => (Math.abs(v)<.0005?0:v).toFixed(3);
  const spread = (xx,xy,yy) => Math.pow(Math.max(0,xx*yy-xy*xy),.25);
  const cellName=(x,y)=>String.fromCharCode(65+Math.floor(x/3000))+(1+Math.floor(y/3000));
  const sum = (v,keys) => keys.reduce((s,k)=>s+v.terms[k],0);
  const learning = ['ig_nav','ig_search'], utility=['u_confirm','u_detect'];
  const costs=['c_threat','c_fuel','c_shadow','c_timely','c_forfeit','c_time'];
  let runs=[], focus=0, time=0, end=0, token=0, last=0, inspecting='', split=false;
  const run = ()=>runs[focus];
  const steps = ()=>run().decisions;
  function setupCanvas(c){
    const w=c.clientWidth, h=c.clientHeight, dpr=Math.min(devicePixelRatio||1,2);
    if(c.width!==Math.round(w*dpr)||c.height!==Math.round(h*dpr)){
      c.width=Math.round(w*dpr);c.height=Math.round(h*dpr);
    }
    const ctx=c.getContext('2d');
    ctx.setTransform(dpr,0,0,dpr,0,0);
    ctx.clearRect(0,0,w,h);
    return [ctx,w,h];
  }
  function frame(f,t){
    const i=Math.min(Math.floor(t),f.t.length-1),j=Math.min(i+1,f.t.length-1);
    const mix=(a,b)=>a+(b-a)*(t-i);
    const s={i,gps:f.gps[i],wx:mix(f.wind[i][0],f.wind[j][0]),wy:mix(f.wind[i][1],f.wind[j][1])};
    for(const k of ['x','y','mx','my','xx','xy','yy','fuel'])s[k]=mix(f[k][i],f[k][j]);
    // A restored GPS fix is a discrete observation. Avoid showing its
    // correction during the preceding second when GPS is still unavailable.
    if(!f.gps[i] && f.gps[j]){
      for(const k of ['mx','my','xx','xy','yy'])s[k]=f[k][i];
      [s.wx,s.wy]=f.wind[i];
    }
    const angle=f.heading[j]-f.heading[i];
    s.angle=f.heading[i]+Math.atan2(Math.sin(angle),Math.cos(angle))*(t-i);
    s.error=Math.hypot(s.mx-s.x,s.my-s.y);
    s.sigma=spread(s.xx,s.xy,s.yy);
    const d=Math.hypot(s.xx-s.yy,2*s.xy);
    s.major=Math.sqrt(Math.max(0,5.991*(s.xx+s.yy+d)/2));
    s.minor=Math.sqrt(Math.max(0,5.991*(s.xx+s.yy-d)/2));
    s.tilt=-Math.atan2(2*s.xy,s.xx-s.yy)/2;
    return s;
  }
  function paintMap(trace,slot){
    const pane=el('maps').children[slot], canvas=pane.querySelector('canvas');
    const [c,w,h]=setupCanvas(canvas);
    // A collapsed pane has no drawable map after headers and insets.
    // ResizeObserver schedules a fresh paint when layout settles.
    if(w<=150 || h<=150)return;
    const f=trace.frames,s=frame(f,time),truth=el('truth').checked,belief=el('belief').checked;
    const gps=pane.querySelector('.mapHead span');
    gps.textContent=s.gps?'GPS available':'No GPS';
    gps.className=s.gps?'':'off';
    const action=trace.decisions[idx(trace.decisions,time)];
    const step=Math.floor(action.t);
    pane.querySelector('.mapHead b').textContent=agents[trace.mode]+' · '+action.chosen+
      (action.chosen==='Sweep'?' '+cellName(f.mx[step],f.my[step]):'');
    const footer=pane.querySelectorAll('.mapFoot b');
    footer[0].textContent=truth&&belief?s.error.toFixed(1)+' m':'Hidden';
    footer[1].textContent=belief?s.sigma.toFixed(1)+' m':'Hidden';
    footer[2].textContent=Math.hypot(s.wx,s.wy).toFixed(1)+' m/s';
    footer[3].textContent=s.fuel.toFixed(1)+' kg';
    const lookIndex=idx(trace.looks,time);
    const look=trace.looks[lookIndex];
    pane.querySelector('.camera').textContent=look?
      'Camera · '+(lookIndex+1)+(lookIndex===0?' look · ':' looks · ')+(look.report?'Possible target':'No detection')+' at '+stamp(look.t):
      'Camera · No observations yet';
    // Both panes use the same scale in comparison mode.
    const {left,right,bottom,top}=bounds;
    const rad=Math.min(63,w*.145,h*.15);
    const inset=2*rad+32;
    const scale=Math.min((w-inset-38)/(right-left),(h-130)/(top-bottom));
    const X=v=>(w-inset)/2+6+(v-(right+left)/2)*scale;
    const Y=v=>h/2-5-(v-(top+bottom)/2)*scale;
    const circle=(x,y,r,fill,stroke)=>{
      c.beginPath();c.arc(x,y,r,0,2*Math.PI);
      if(fill){c.fillStyle=fill;c.fill()}
      if(stroke){c.strokeStyle=stroke;c.lineWidth=1.5;c.stroke()}
    };
    function label(txt,x,y,color='#b3d0db',align='left',font='11px ui-monospace,monospace'){
      c.font=font;c.fillStyle=color;c.textAlign=align;c.fillText(txt,x,y);
    }
    function plane(x,y,angle,size){
      c.save();c.translate(x,y);c.rotate(-angle);c.scale(size,size);
      c.beginPath();c.moveTo(18,0);c.quadraticCurveTo(16,-2.5,6,-2.8);
      for(const point of [[1,-20],[-3,-20],[-2,-3],[-12,-1.8],[-15,-7],[-17,-7],[-16,0],[-17,7],[-15,7],[-12,1.8],[-2,3],[-3,20],[1,20],[6,2.8]])c.lineTo(...point);
      c.quadraticCurveTo(16,2.5,18,0);c.closePath();c.lineWidth=2;
      c.strokeStyle='#0a2332';c.stroke();c.fillStyle='white';c.fill();c.restore();
    }
    const bg=c.createRadialGradient(w*.54,h*.6,10,w*.54,h*.6,w*.9);
    bg.addColorStop(0,'#173f4b');bg.addColorStop(1,'#061925');
    c.fillStyle=bg;c.fillRect(0,0,w,h);
    const z=trace.zone,ax=X(Math.min(...z.map(v=>v[0]))),bx=X(Math.max(...z.map(v=>v[0])));
    const ay=Y(Math.max(...z.map(v=>v[1]))),by=Y(Math.min(...z.map(v=>v[1])));
    c.save();c.beginPath();c.rect(ax,ay,bx-ax,by-ay);c.clip();
    c.fillStyle='rgba(227,128,77,.105)';c.fillRect(0,0,w,h);
    c.strokeStyle='rgba(237,157,118,.13)';c.lineWidth=.85;
    c.beginPath();for(let i=-h;i<w;i+=13){c.moveTo(i,h);c.lineTo(i+h,0)}c.stroke();c.restore();
    c.strokeStyle='#e8976c';c.lineWidth=1.35;c.setLineDash([6,5]);c.strokeRect(ax,ay,bx-ax,by-ay);c.setLineDash([]);
    const size=trace.cell,px=size*scale;
    if(el('heat').checked){
      const probs=trace.prior.map(row=>row.slice());
      for(const look of trace.looks){
        if(look.t>time)break;
        for(const [x,y,p] of look.cells)probs[y][x]=p;
      }
      probs.forEach((row,y)=>row.forEach((p,x)=>{
        if(p<.0001)return;
        c.fillStyle='rgba(61,235,202,'+Math.min(.92,.93*Math.sqrt(p))+')';
        c.fillRect(X(x*size),Y((y+1)*size),px,px);
      }));
    }
    c.beginPath();c.lineWidth=1;c.strokeStyle='#b4e1ef21';
    for(let i=0;i<=20;i++){
      c.moveTo(X(i*size),Y(0));c.lineTo(X(i*size),Y(60000));
      c.moveTo(X(0),Y(i*size));c.lineTo(X(60000),Y(i*size));
    }
    c.stroke();
    // Direction and length reflect the current estimate of the steady wind.
    const windSpeed=Math.hypot(s.wx,s.wy);
    if(windSpeed>.1){
      c.save();c.strokeStyle='#b1e2ed4a';c.lineWidth=1;c.beginPath();
      const len=Math.min(21,4+windSpeed*.8),dx=s.wx/windSpeed,dy=-s.wy/windSpeed;
      for(let x=32;x<w;x+=69)for(let y=66;y<h-50;y+=59){
        const ex=x+dx*len,ey=y+dy*len;
        c.moveTo(x,y);c.lineTo(ex,ey);c.lineTo(ex-3*dx-2*dy,ey-3*dy+2*dx);
        c.moveTo(ex,ey);c.lineTo(ex-3*dx+2*dy,ey-3*dy-2*dx);
      }
      c.stroke();c.restore();
    }
    if(by>60&&ay<h-70&&ax<w&&bx>0){
      const u=Math.max(14,ax+9),v=Math.max(78,ay+17);
      if(u+85<Math.min(bx,w)&&v<by)label('NO GPS',u,v,'#ffc497');
    }
    const start=[X(trace.base[0]),Y(trace.base[1])];
    circle(...start,4,'#0c2c37','#b6e7ea');
    if(Math.hypot(X(s.mx)-start[0],Y(s.my)-start[1])>35)
      label('START',start[0]+8,start[1]+4);
    const trail=(kx,ky,color,dash)=>{
      c.beginPath();c.strokeStyle=color;c.lineWidth=dash?1.8:2.5;c.setLineDash(dash?[4,4]:[]);
      for(let i=0;i<=s.i;i++)c.lineTo(X(f[kx][i]),Y(f[ky][i]));
      c.lineTo(X(s[kx]),Y(s[ky]));c.stroke();c.setLineDash([]);
    };
    if(truth)trail('x','y','#f0fcffd0',false);
    if(belief)trail('mx','my',yellow,true);
    function ellipse(x,y,k){
      c.beginPath();c.ellipse(x,y,s.major*k,s.minor*k,s.tilt,0,Math.PI*2);
      c.fillStyle='#ffbb4938';c.fill();c.strokeStyle=yellow;c.lineWidth=1.4;c.stroke();
      circle(x,y,3,yellow);
    }
    if(belief){ellipse(X(s.mx),Y(s.my),scale);circle(X(s.mx),Y(s.my),9,null,yellow)}
    if(truth)plane(X(s.x),Y(s.y),s.angle,w<415?.65:.84);
    // Local, estimate-centred magnification, always separate from world coordinates.
    if(belief){
      const cx=w-rad-16,cy=rad+55;
      const extent=Math.max(5,s.major*1.24,truth?s.error*1.26:0);
      const radius=Math.pow(2,Math.ceil(Math.log2(extent)));
      const k=rad/radius;
      circle(cx,cy,rad,'#071b29f2','#557783');
      c.strokeStyle='#355564';c.lineWidth=1;c.beginPath();
      c.moveTo(cx-rad,cy);c.lineTo(cx+rad,cy);c.moveTo(cx,cy-rad);c.lineTo(cx,cy+rad);c.stroke();
      ellipse(cx,cy,k);
      if(truth)circle(cx+(s.x-s.mx)*k,cy-(s.y-s.my)*k,4.5,'white','#102d36');
      label('95% region',cx,cy+rad+16,'#ffd091','center');
      label('radius '+radius+' m',cx,cy+rad+30,'#b9d6dc','center');
    }
    const km=[5,2,1,.5].find(k=>k*1000*scale<inset-20) || .25;
    const y=h-76;
    c.fillStyle='#b3d0db';c.fillRect(w-16-km*1000*scale,y,km*1000*scale,1.5);label(km+' km',w-16,y-6,'#d3e9ef','right');
    label('N ↑',17,55,'#c6e7f1');
    canvas.setAttribute('aria-label',agents[trace.mode]+' at '+clock(time)+', '+gps.textContent+
      ', error '+footer[0].textContent+', position spread '+footer[1].textContent);
  }
  const termNames={
    ig_nav:'Navigation learning',ig_search:'Search learning',u_confirm:'Confirmation value',
    u_detect:'Detection value',v_togo:'Future estimate',c_threat:'Exposure risk',
    c_fuel:'Fuel shortfall',c_shadow:'Fuel opportunity',c_timely:'Delay penalty',
    c_forfeit:'Forgone search',c_time:'Fixed time cost'
  };
  const moves={
    Sweep:'Search this cell with the camera', Exit:'Fly out of the GPS dead zone',
    Orbit:'Circle once', Landmark:'Head for a known landmark', Return:'Fly home'
  };
  const compass={N:'north',NE:'northeast',E:'east',SE:'southeast',S:'south',SW:'southwest',W:'west',NW:'northwest'};
  const move=name=>moves[name]||'Fly '+compass[name.split(' ')[1]]+' one cell';
  const costText={
    c_shadow:'fuel that could fund another search',c_timely:'the loss in value from searching later',
    c_fuel:'the risk of running short of fuel',c_threat:'time exposed to threats',
    c_forfeit:'search given up by returning',c_time:'a fixed charge for time'
  };
  function describe(a,b,d,r){
    // Use the last logged sample available at the decision, never a later fix.
    const before=frame(r.frames,Math.floor(d.t));
    const belief=(before.gps?'GPS available':'No GPS')+' · '+before.sigma.toFixed(1)+' m position spread';
    const leading=costs.slice().sort((x,y)=>a.terms[y]-a.terms[x])[0];
    const price=sum(a,costs),other=sum(b,costs);
    const learn=sum(a,learning)-sum(b,learning);
    const lesson=r.mode==='full_early'?
      'Only information available before the last planned sweep earns a bonus. The final sweep still counts for detection and confirmation.':
      r.mode!=='full'?
      agents[r.mode]+' updates its beliefs, but gives learning no direct reward. '+(r.mode==='ce'?'It scores routes as if its estimated position were exact.':'It still accounts for position uncertainty when scoring risks.'):
      Math.abs(learn)<.0005?'The two plans predict almost equal learning.':
      'The '+a.action+' plan expects '+fmt(Math.abs(learn))+' nats '+(learn>0?'more':'less')+' learning than '+b.action+', mainly about '+
      (Math.abs(a.terms.ig_nav-b.terms.ig_nav)>Math.abs(a.terms.ig_search-b.terms.ig_search)?'wind and sensor errors.':'where targets might be.');
    const gap=b.G-a.G;
    const verdict=Math.abs(gap)<.0005?'The plan scores are nearly tied.':
      (gap>0?a.action:b.action)+' has the lower G by '+fmt(Math.abs(gap))+'.';
    const trade=price>.0005?'The biggest cost is '+costText[leading]+'.':
      'The selected plan carries almost no cost.';
    const delta=price-other;
    const costDiff=Math.abs(delta)<.0005?'The two costs are nearly equal.':
      a.action+' costs '+fmt(Math.abs(delta))+' nats'+(delta>0?' more':' less')+' than '+b.action+'.';
    const lead=Object.keys(termNames).map(k=>({k,d:(a.terms[k]-b.terms[k])*(costs.includes(k)?-1:1)}))
      .sort((x,y)=>Math.abs(y.d)-Math.abs(x.d))[0];
    const why=
      Math.abs(lead.d)<.0005?'':'The largest difference is '+termNames[lead.k].toLowerCase()+', favoring '+(lead.d>0?a.action:b.action)+'. ';
    return `<p class="beliefNow">At the decision · ${belief}</p>
      <div class="reason"><p><b>${move(a.action)}.</b> The alternative is to ${move(b.action)[0].toLowerCase()+move(b.action).slice(1)}.</p>
      <p>${lesson}</p><p>${trade} ${costDiff}</p></div>
      <p class="verdict">${why}${verdict}</p>`;
  }
  function observed(){
    const r=run(),d=steps()[idx(steps(),time)],f=r.frames;
    const s=frame(f,time),start=frame(f,Math.floor(d.t));
    const n=idx(r.looks,time)-idx(r.looks,d.t);
    const event=r.changes.findLast(t=>t>d.t && t<=time);
    let gps='';
    if(event){
      gps='GPS '+(f.gps[event]?'returned':'was lost')+' at '+clock(event)+'. ';
      if(f.gps[event]&&el('belief').checked)
        gps+='In one second, position spread fell from '+r.sigmas[event-1].toFixed(1)+' m to '+r.sigmas[event].toFixed(1)+' m. ';
    }
    const peer=runs[1-focus];
    let note='';
    if(peer){
      const diff=s.fuel-frame(peer.frames,time).fuel;
      note=Math.abs(diff)<.005?'Fuel use differs by less than 0.005 kg.':
        'Since launch, '+agents[r.mode]+' has burned '+Math.abs(diff).toFixed(2)+' kg '+(diff>0?'more':'less')+' than '+agents[peer.mode]+'.';
      if(runs.some(v=>v.mode==='full_early') && runs.some(v=>v.mode==='full')){
        if(r.fixture==='denied_launch_3'){
          if(time>=93 && time<232)note+=' Early credit turned southeast for a fix. Full kept heading north toward K17.';
          if(time>=232 && time<346.7)note+=' Full got GPS on the way north. Both pilots are now heading toward K17.';
          if(time>=346.7 && time<500.4)note+=' Full is sweeping K17 while Early credit is still on the way.';
          if(time>=500.4)note='At the start of the K17 sweep, Full had burned about 9.96 kg and Early credit 14.58 kg. The detour cost 4.62 kg and 153.7 seconds. Both pilots had GPS before the camera switched on.';
        }else note+=' The two rules gave different move probabilities, but the sampled routes match in this flight.';
      }
    }
    el('pairedCost').textContent=note;
    el('nowTime').textContent=agents[r.mode]+' at '+stamp(Math.floor(time*10+1e-7)/10);
    el('observed').textContent=gps+'Since the decision, the aircraft has used about '+
      Math.max(0,s.fuel-start.fuel).toFixed(1)+' kg of fuel and taken '+n+' camera '+(n===1?'reading.':'readings.')+
      (!gps&&el('belief').checked?' Position spread went from '+start.sigma.toFixed(1)+' m to '+s.sigma.toFixed(1)+' m.':'');
  }
  function inspect(against){
    const r=run(),i=idx(steps(),time),d=steps()[i],opts=d.options;
    inspecting=focus+'-'+i;
    const a=opts.find(o=>o.action===d.chosen),others=opts.filter(o=>o!==a);
    const b=others.find(o=>o.action===against)||others[0];
    el('decisionLabel').textContent='Decision '+(i+1)+' / '+steps().length+' at '+stamp(d.t);
    if(!b){
      el('score').innerHTML=`<h2>Return</h2><div class="reason"><p>No further search route fits the remaining time and reserve. The pilot starts home. The recording ends at the search deadline.</p></div>
        <p class="footnote">Only one move remains. Its probability is 100%.</p>`;
      return;
    }
    const open=Array.from(el('score').querySelectorAll('details')).map(v=>v.open);
    const max=Math.max(...[a,b].flatMap(o=>[sum(o,learning),sum(o,utility),o.terms.v_togo,sum(o,costs)]),.001);
    const td=(v,color)=>`<td class="number">${fmt(v)}${color?`<div class="mini"><i style="width:${Math.abs(v)/max*100}%;background:${color}"></i></div>`:''}</td>`;
    const line=(label,fn,color)=>`<tr><td>${label}</td>${td(fn(a),color)}${td(fn(b),color)}</tr>`;
    const head=`<thead><tr><th>Forecast · nats</th><th>${a.action}</th><th>${b.action}</th></tr></thead>`;
    const plan=o=>`<div class="plan"><b>${o===a?'Selected move':'Alternative'} · ${pct(o.p)} across ${o.count} plans</b>
      ${o.plan.map(name=>name.replace('Transit ','')).join(' → ')}<br><small>Plan probability ${pct(o.q)} · log prior ${o.prior.toFixed(1)}</small></div>`;
    const sampled=opts[0]!==a?`The agent sampled ${a.action}. ${opts[0].action} was more probable at ${pct(opts[0].p)}.`:
      'This was the most probable first move.';
    el('score').innerHTML=`
      <div class="row"><h2>${a.action}</h2><span class="pickPill">${pct(a.p)} move probability</span></div>
      ${describe(a,b,d,r)}
      <label class="row choice">Compare with
        <select id="alternative">${others.map(o=>`<option ${o===b?'selected':''} value="${o.action}">${o.action} · ${pct(o.p)}</option>`).join('')}</select>
      </label>
      <table>${head}<tbody>
        ${line('Navigation learning',o=>o.terms.ig_nav,'#14857b')}
        ${line('Search learning',o=>o.terms.ig_search,'#14857b')}
        ${line('Task gain',o=>sum(o,utility),'#487eac')}
        ${line('Total costs',o=>sum(o,costs),'#c17538')}
        ${costs.filter(k=>a.terms[k]>0||b.terms[k]>0).sort((x,y)=>a.terms[y]-a.terms[x]).slice(0,2)
          .map(k=>line('<small class="costPart">'+termNames[k]+'</small>',o=>o.terms[k])).join('')}
        <tr class="total"><td>G · lower is better</td>${td(a.G)}${td(b.G)}</tr>
      </tbody></table>
      <p class="footnote">The score covers one plan per move. The agent samples a move across many plans. ${sampled}</p>
      <details><summary>All gains and costs</summary>
        <table>${head}<tbody>${Object.keys(termNames).map(k=>line(termNames[k],o=>o.terms[k])).join('')}</tbody></table>
        <p>A nat measures information. Resolving one fair yes-or-no question gives about 0.693 nats. The model assigns weights to mission outcomes so it can compare them with learning.</p>
        <p>Navigation learning concerns wind and sensor calibration. Search learning concerns the contents of map cells. Goal-only and CE assign both a score of zero, even when observations teach them something.</p>
        <p>Task gains reward predicted detections and confirmations. Searches must fit before the deadline. Every route includes the forecast flight home.</p>
        <p>Time spent detouring can cost the last sweep. Delay also reduces the value of later discoveries.</p>
        <p>Threat exposure and the risk of running short of fuel carry separate penalties. The fixed time charge is off in these runs.</p>
      </details>
      <details><summary>From plan scores to choices</summary>
        <p>Each column represents the most probable continuation for that first move. Later decisions can revise the plan.</p>
        ${plan(a)}${plan(b)}
        <div class="formula">G = costs − credited learning − task gain<br>
          P(plan) ∝ exp(log prior − ${r.gamma} × G)</div>
        <p>The prior rewards continuing a previous plan. The move probability sums the probabilities of every plan that starts with that move. Rounding can hide small differences.</p>
      </details>`;
    el('score').querySelectorAll('details').forEach((v,j)=>v.open=!!open[j]);
    el('alternative').onchange=e=>{inspect(e.target.value);el('alternative').focus({preventScroll:true})};
  }
  function plot(){
    const [c,w,h]=setupCanvas(el('history'));
    const px=t=>36+t/end*(w-46),py=v=>h-21-v/maxSigma*(h-32);
    c.font='11px system-ui';c.textAlign='left';c.lineWidth=1;
    for(const v of [0,maxSigma/2,maxSigma]){
      c.beginPath();c.moveTo(36,py(v));c.lineTo(w-10,py(v));
      c.strokeStyle='#dfe7e9';c.stroke();
      c.fillStyle='#4d6369';c.fillText(String(v),0,py(v)+3);
    }
    for(let k=0;k<=4;k++){
      c.textAlign=k===0?'left':k===4?'right':'center';
      c.fillText(clock(k*end/4),px(k*end/4),h-3);
    }
    runs.forEach((r,j)=>{
      c.beginPath();c.strokeStyle=hues[j];c.lineWidth=1.8;
      if(j===1)c.setLineDash([4,2]);
      r.sigmas.forEach((v,i)=>{
        if(i && r.frames.gps[i]&&!r.frames.gps[i-1])c.lineTo(px(i),py(r.sigmas[i-1]));
        c.lineTo(px(i),py(v));
      });
      c.stroke();c.setLineDash([]);
      const v=frame(r.frames,time).sigma;
      c.fillStyle=hues[j];c.beginPath();c.arc(px(time),py(v),4,0,Math.PI*2);c.fill();
      el('historyKey').children[j].querySelector('b').textContent=v.toFixed(1)+' m';
    });
    c.beginPath();c.moveTo(px(time),4);c.lineTo(px(time),h-18);c.strokeStyle='#102d35';c.lineWidth=1;c.stroke();
  }
  function paint(){
    if(el('lab').hidden||!runs.length)return;
    runs.forEach(paintMap);
    el('clock').value=time;el('clock').setAttribute('aria-valuetext',clock(time));
    el('timer').innerHTML='Now '+stamp(Math.floor(time*10+1e-7)/10)+' <span>/ '+clock(end)+'</span>';
    el('jumpPrev').disabled=time<=0;
    el('jumpNext').disabled=time>=steps().at(-1).t;
    if(inspecting!==focus+'-'+idx(steps(),time))inspect();
    observed();plot();
  }
  function pause(){
    cancelAnimationFrame(token);token=0;
    el('go').innerHTML='<svg viewBox="0 0 24 24"><path d="M6 3v18l15-9Z"/></svg>';
    el('go').setAttribute('aria-label',time>=end?'Replay':'Play');
  }
  function seek(t){
    time=Math.max(0,Math.min(t,end));pause();paint();
  }
  function tick(now){
    let next=time+Math.min(.15,(now-last)/1000)*Number(el('rate').value);
    last=now;
    const d=steps().find(v=>v.t>time+1e-7);
    if(el('stepPause').checked&&d&&next>=d.t){seek(d.t);return}
    if(next>=end){seek(end);return}
    time=next;paint();token=requestAnimationFrame(tick);
  }
  function playback(){
    if(token){pause();return}
    if(time>=end)seek(0);
    el('go').innerHTML='<svg viewBox="0 0 24 24"><path d="M5 4h5v16H5zM14 4h5v16h-5z"/></svg>';
    el('go').setAttribute('aria-label','Pause');
    last=performance.now();token=requestAnimationFrame(tick);
  }
  let maxSigma,bounds;
  function selectAgent(j){
    focus=j;
    el('inspectTabs').innerHTML=split?runs.map((r,k)=>`<button aria-pressed="${k===j}">${agents[r.mode]}</button>`).join(''):'';
    [...el('inspectTabs').children].forEach((b,k)=>b.onclick=()=>{pause();selectAgent(k)});
    el('ticks').innerHTML=runs.flatMap((r,k)=>r.decisions.map(d=>
      `<i class="${j===k?'':'alt'}" style="left:${d.t*100/end}%"></i>`)).join('');
    inspecting='';paint();
  }
  function loadLesson(reset){
    const name=el('lessonSelect').value,fix=name==='denied_launch_3';
    el('question').textContent=fix?'Is an earlier GPS fix worth the detour?':'Which cells can you sweep before time runs out?';
    el('lesson').textContent=fix?'Full flies north from K5 to K17. Early credit turns southeast for GPS. Compare when each one starts searching.':
      'Full and Goal-only both reach L14. Follow the next sweeps to see how each uses the remaining time.';
    const tour=fix?[[0,'Launch'],[93,'Early fix'],[232,'Full gets GPS'],[346.7,'Sweep K17'],[500.4,'Compare Early credit']]:
      [[0,'Launch'],[528.3,'Sweep L14'],[895,'Camera report'],[1342.6,'Compare Early credit']];
    el('moments').innerHTML=tour.map(([t,label],i)=>
      `<button ${i===tour.length-1?'data-early':''} data-t="${t}">${stamp(t)} · ${label}</button>`).join('');
    if(el('peer').value===el('pilot').value)el('peer').value=el('pilot').value==='full'?'goal_only':'full';
    el('peer').hidden=!split;
    for(const opt of el('peer').options)opt.disabled=opt.value===el('pilot').value;
    el('compareToggle').setAttribute('aria-pressed',split);
    el('compareToggle').textContent=split?'Single view':'Compare agents';
    runs=[el('pilot').value,...(split?[el('peer').value]:[])].map(a=>traces[name+'_'+a]);
    el('maps').className=split?'split':'';
    el('maps').innerHTML=runs.map(r=>`<div class="airMap">
     <canvas role="img"></canvas>
     <div class="mapHead"><b></b><span></span></div>
     <div class="camera"></div>
     <div class="mapFoot">${['Position error','Spread (1σ)','Wind estimate','Fuel used'].map(s=>`<div><small>${s}</small><b></b></div>`).join('')}</div>
    </div>`).join('');
    el('historyKey').innerHTML=runs.map((r,j)=>`<span><i style="background:${hues[j]}"></i>${agents[r.mode]} <b></b></span>`).join('')+
      '<span>Full clip · select to seek</span>';
    const xs=[],ys=[];
    for(const r of runs){
      const f=r.frames;
      r.changes=f.t.filter(i=>i>0&&f.gps[i]!==f.gps[i-1]);
      xs.push(...f.x,...f.mx);ys.push(...f.y,...f.my);
      r.sigmas=f.xx.map((x,i)=>spread(x,f.xy[i],f.yy[i]));
    }
    bounds={left:Math.min(...xs)-1700,right:Math.max(...xs)+1700,bottom:Math.min(...ys)-1500,top:Math.max(...ys)+1500};
    maxSigma=Math.max(6,2*Math.ceil(Math.max(...runs.flatMap(r=>r.sigmas))/2));
    end=Math.min(...runs.map(r=>r.frames.t.at(-1)));el('clock').max=end;
    time=reset?(fix?346.7:0):Math.min(time,end);
    pause();selectAgent(0);
  }
  function init(){
    for(const id of ['pilot','peer']){
      el(id).replaceChildren(...Object.entries(agents).map(([v,t])=>new Option(t,v)));
      el(id).onchange=()=>loadLesson(false);
    }
    el('moments').onclick=e=>{
      const button=e.target.closest('button');
      if(!button)return;
      const t=+button.dataset.t;
      const fix=el('lessonSelect').value==='denied_launch_3';
      const early=button.hasAttribute('data-early') || fix;
      split=true;el('pilot').value='full';el('peer').value=early?'full_early':'goal_only';
      loadLesson(false);
      selectAgent(button.hasAttribute('data-early') || (fix&&t===93)?1:0);
      seek(t);
    };
    el('peer').value='full_early';
    el('lessonSelect').onchange=()=>loadLesson(true);
    el('compareToggle').onclick=()=>{split=!split;loadLesson(false)};
    for(const id of ['truth','belief','heat'])el(id).onchange=paint;
    el('clock').oninput=e=>seek(+e.target.value);
    el('go').onclick=playback;
    el('jumpPrev').onclick=()=>seek(steps().findLast(d=>d.t<time-1e-7)?.t??0);
    el('jumpNext').onclick=()=>seek(steps().find(d=>d.t>time+1e-7)?.t??end);
    el('history').onclick=e=>seek((e.offsetX-36)/(e.target.clientWidth-46)*end);
    el('explain').onclick=()=>{pause();el('guide').showModal()};
    el('dismiss').onclick=()=>el('guide').close();
    const observer=new ResizeObserver(paint);
    observer.observe(el('maps'));
    observer.observe(el('history'));
    document.addEventListener('keydown',e=>{
      if(el('lab').hidden||el('guide').open||e.altKey||e.ctrlKey||e.metaKey||
         e.target.closest('input,select,textarea,[contenteditable]'))return;
      if(e.code==='Space'&&!e.target.closest('button')){e.preventDefault();playback()}
      if(e.key==='ArrowLeft'||e.key==='ArrowRight'){
        e.preventDefault();el(e.key==='ArrowLeft'?'jumpPrev':'jumpNext').click();
      }
    });
    document.addEventListener('visibilitychange',()=>{if(document.hidden)pause()});
    loadLesson(true);
    if(location.hash==='#early')el('moments').querySelector('[data-early]').click();
  }
  function openRecording(fixture,mode,t,peer){
    split=!!peer;
    el('lessonSelect').value=fixture;
    el('pilot').value=mode;
    if(peer)el('peer').value=peer;
    time=t;
    loadLesson(false);
  }
  return {init,pause,paint,openRecording,traces,agents,frame,cellName,stamp};
})();
