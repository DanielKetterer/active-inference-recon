// N6b. Standalone browser simulation. Python supplies fixtures, common inputs and test oracles.
function playModel(world){
  const {cos,sin,atan2,exp,sqrt,hypot,PI,abs,min,max,floor}=Math;
  const {nav:n,config:cfg,plane:g,gravity:G}=world;
  const {sensors:s,airframe:air,mission:M,limits:lim}=cfg;
  const tape=new Float32Array(Uint8Array.from(atob(world.inputs),c=>c.charCodeAt(0)).buffer);
  const clip=(x,a,b)=>max(a,min(b,x));
  const wrap=x=>x-2*PI*Math.ceil((x-PI)/(2*PI));
  const rot=([x,y],a)=>[cos(a)*x-sin(a)*y,sin(a)*x+cos(a)*y];
  const distance=(p,q)=>hypot(p[0]-q[0],p[1]-q[1]);
  const matrix=(r,c)=>Array.from({length:r},()=>new Float64Array(c));
  const identity=()=>matrix(8,8).map((r,i)=>{r[i]=1;return r});
  function dot(a,b){
    let v=0;for(let i=0;i<a.length;i++)v+=a[i]*b[i];return v;
  }
  function product(A,B){
    const out=matrix(A.length,B[0].length);
    for(let i=0;i<A.length;i++)for(let k=0;k<B.length;k++)if(A[i][k])
      for(let j=0;j<B[0].length;j++)out[i][j]+=A[i][k]*B[k][j];
    return out;
  }
  // A P A^T
  function project(A,P){
    const AP=product(A,P);
    return A.map((_,i)=>A.map(row=>dot(AP[i],row)));
  }
  function velocity(m,V,psi,flow=false){
    const k=1+m[5],v=V/k, a=flow?psi:m[4],c=cos(a),b=sin(a);
    const u=rot([cos(psi),sin(psi)],-a);
    const w=rot([m[2]+m[6],m[3]+m[7]],-a);
    const h=[v*u[0]+w[0],v*u[1]+w[1]];
    const H=[[0,0,c,b,flow?0:h[1],-v/k*u[0],c,b],
             [0,0,-b,c,flow?0:-h[0],-v/k*u[1],-b,c]];
    const J=[[u[0]/k,flow?w[1]:-v*u[1]],[u[1]/k,flow?-w[0]:v*u[0]]];
    return {h,H,R:project(J,[[n.sigma_V**2,0],[0,n.sigma_psi**2]])};
  }
  // Mirrors nav_ekf.py. Average inertial inputs between updates and use the
  // previous interval for linearization, independent of the new reading.
  class Filter{
    constructor(base){
      this.m=[...base,0,0,0,0,0,0];this.P=matrix(8,8);
      [n.init_pos,n.init_pos,n.init_wind,n.init_wind,n.init_bias,n.init_scale,n.sigma_gust,n.sigma_gust]
        .forEach((v,i)=>this.P[i][i]=v*v);
      this.t=this.count=this.V=this.c=this.s=0;
    }
    predict(t){
      const dt=t-this.t;this.t=t;
      if(dt<=1e-12||!this.count)return;
      const m=this.m;
      this.lin=[this.V/this.count,atan2(this.s,this.c)];
      const {h,H,R}=velocity(m,...this.lin),a=exp(-dt/n.T_gust),F=identity();
      for(let i=0;i<2;i++){
        m[i]+=dt*h[i];m[6+i]*=a;F[6+i][6+i]=a;
        for(let j=2;j<8;j++)F[i][j]=dt*H[i][j];
      }
      const P=project(F,this.P);
      for(let i=0;i<2;i++)for(let j=0;j<2;j++)P[i][j]+=dt*dt*R[i][j]/this.count;
      [n.q_wind,n.q_wind,n.q_bias,n.q_scale].forEach((q,i)=>P[2+i][2+i]+=q*dt);
      P[6][6]+=n.sigma_gust**2*(1-a*a);P[7][7]+=n.sigma_gust**2*(1-a*a);
      this.P=P;this.count=this.V=this.s=this.c=0;
    }
    add(V,p){
      this.lin??=[V,p];this.V+=V;this.c+=cos(p);this.s+=sin(p);this.count++;
    }
    update(t,z,std,kind,V,p){
      this.predict(t);
      const {m,P}=this;
      let H=identity().slice(0,2),h=m,R=matrix(2,2);
      if(kind){
        const flow=kind==='flow',lin=this.lin||[V,p];
        ({H,R}=velocity(m,...lin,flow));
        h=velocity(m,V,p,flow).h;
        if(flow)std=n.flow_rel*lin[0]/(1+m[5]);
      }
      const HP=product(H,P),S=project(H,P);
      for(let i=0;i<2;i++){
        R[i][i]+=std*std;
        for(let j=0;j<2;j++)S[i][j]+=R[i][j];
      }
      const [[a,b],[c,d]]=S,det=a*d-b*c;
      const K=matrix(8,2),A=identity(),dx=z[0]-h[0],dy=z[1]-h[1];
      for(let i=0;i<8;i++){
        const x=K[i][0]=(d*HP[0][i]-b*HP[1][i])/det;
        const y=K[i][1]=(a*HP[1][i]-c*HP[0][i])/det;
        m[i]+=x*dx+y*dy;
        for(let j=0;j<8;j++)A[i][j]-=x*H[0][j]+y*H[1][j];
      }
      const Q=project(A,P),B=project(K,R);
      for(let i=0;i<8;i++)for(let j=0;j<=i;j++)
        P[i][j]=P[j][i]=(Q[i][j]+B[i][j]+Q[j][i]+B[j][i])/2;
    }
  }

  // Exact circle/rectangle intersection via integrated circular segments.
  const r=s.camera_swath/2;
  const seg=x=>.5*(x*sqrt(max(0,r*r-x*x))+r*r*Math.asin(x/r));
  function quadrant(x,y){
    x=clip(x,-r,r);y=clip(y,-r,r);
    const a=sqrt(max(0,r*r-y*y)),u=min(x,a);
    return (y>=0?2*(seg(min(x,-a))-seg(-r)):0)+
      (x>-a?y*(u+a)+seg(u)-seg(-a):0)+(y>=0&&x>a?2*(seg(x)-seg(a)):0);
  }
  function area(x,y,h){
    return (quadrant(x+h,y+h)-quadrant(x,y+h)-quadrant(x+h,y)+quadrant(x,y))/(h*h);
  }
  const kernels=new Map();
  function kernel(h){
    if(!kernels.has(h)){
      const k=Math.ceil(r/h),list=[];
      for(let i=-k;i<=k;i++)for(let j=-k;j<=k;j++){
        const w=area((i-.5)*h,(j-.5)*h,h);
        if(w>0)list.push([i,j,w]);
      }
      kernels.set(h,list);
    }
    return kernels.get(h);
  }
  class Search{
    constructor(sc){
      this.cell=sc.cell;this.probs=sc.intel_prior.flat();
      this.k=cfg.search.sub_per_cell;
      this.Q=this.probs.map(p=>new Float64Array(this.k**2).fill(p/this.k**2));
      this.U=this.Q.map(a=>a.slice());
    }
    look(detect,[x,y],P){
      const k=this.k,sub=this.cell/k,xx=P[0][0],xy=P[0][1],yy=P[1][1];
      const d=hypot(xx-yy,2*xy),minor=sqrt(max(0,(xx+yy-d)/2));
      const reach=r+cfg.search.reach_sigmas*sqrt((xx+yy+d)/2);
      const lo=z=>max(0,floor((z-reach)/this.cell))*k;
      const hi=z=>min(20,1+floor((z+reach)/this.cell))*k;
      const x0=lo(x),y0=lo(y),x1=hi(x),y1=hi(y);
      const cells=new Map();
      function deposit(i,j,w){
        if(i<x0||i>=x1||j<y0||j>=y1||w<=0)return;
        const id=floor(j/k)*20+floor(i/k);
        if(!cells.has(id))cells.set(id,new Float64Array(k*k));
        cells.get(id)[(j%k)*k+i%k]+=w;
      }
      const h=[250,125,100,50].find(a=>a<=minor/3&&sub%a===0);
      if(!h){
        const l=sqrt(xx+1e-12),b=xy/l,c=sqrt(yy+1e-12-b*b);
        for(const [u,v,w] of world.gh){
          const X=x+l*u,Y=y+b*u+c*v;
          for(let i=floor((X-r)/sub);i<=(X+r)/sub;i++)
            for(let j=floor((Y-r)/sub);j<=(Y+r)/sub;j++)
              deposit(i,j,w*area(i*sub-X,j*sub-Y,sub));
        }
      }else{
        // Same raster as SearchMap, direct convolution rather than FFT.
        const per=sub/h,det=xx*yy-xy*xy,mask=kernel(h);
        for(let i=x0*per;i<x1*per;i++)for(let j=y0*per;j<y1*per;j++){
          const a=(i+.5)*h-x,b=(j+.5)*h-y;
          const mass=exp(-.5*(yy*a*a-2*xy*a*b+xx*b*b)/det)*h*h/(2*PI*sqrt(det)*per*per);
          if(mass>1e-17)for(const [u,v,w] of mask)deposit(floor((i+u)/per),floor((j+v)/per),mass*w);
        }
      }
      for(const [id,f] of cells){
        if(max(...f)<=1e-12)continue;
        const q=this.Q[id],u=this.U[id],empty=detect?s.camera_pfa:1-s.camera_pfa;
        let Z=(1-this.probs[id])*empty;
        for(let j=0;j<q.length;j++){
          const a=min(1,f[j]),p=a*s.camera_pd+(1-a)*s.camera_pfa;
          q[j]*=detect?p:1-p;Z+=q[j];
          u[j]*=detect?(1-a)*s.camera_pfa:1-p;
        }
        this.probs[id]=0;
        for(let j=0;j<q.length;j++){
          q[j]/=Z;this.probs[id]+=q[j];u[j]=min(q[j],u[j]/Z);
        }
      }
    }
  }
  const dirs=[[1,0],[1,1],[0,1],[-1,1],[-1,0],[-1,-1],[0,-1],[1,-1]];
  // All four N6b fixtures have axis-aligned rectangular outages.
  const zone=(sc,[x,y])=>sc.jammed.find(([[a,b],,[c,d]])=>x>=a&&x<c&&y>=b&&y<d);
  function primitive(sc,kind,[x,y,psi]){
    const cell=sc.cell,i=clip(floor(x/cell),0,19),j=clip(floor(y/cell),0,19);
    let target,turned=0,prev=psi,lane=-1,lanes;
    if(kind<8){
      const [u,v]=dirs[kind];
      if(i+u<0||i+u>=20||j+v<0||j+v>=20)return null;
      target=[(i+u+.5)*cell,(j+v+.5)*cell];
    }else if(kind===8){
      const cx=(i+.5)*cell,cy=(j+.5)*cell,d=y>cy?1:-1,o=d*M.sweep_lane_offset;
      const run=d*M.sweep_runout;
      lanes=[[cx-o,d,cy+run],[cx+o,-d,cy-run],[cx,d,cy+run]];
      target=[cx-o,cy-d*M.sweep_approach];
    }else if(kind===10){
      target=sc.landmarks.slice().sort((a,b)=>distance(a,[x,y])-distance(b,[x,y]))[0];
      if(!target||distance(target,[x,y])<M.landmark_min_dist)return null;
    }else if(kind===11){
      const z=zone(sc,[x,y]);
      if(!z)return null;
      const [[a,b],,[c,d]]=z;
      const q=[[x,b],[c,y],[x,d],[a,y]].sort((u,v)=>distance(u,[x,y])-distance(v,[x,y]))[0];
      const k=M.exit_margin/max(1e-9,distance(q,[x,y]));
      target=[q[0]+k*(q[0]-x),q[1]+k*(q[1]-y)];
    }else if(kind===12)target=sc.base;
    else if(kind!==9)return null;
    function command([x,y,p]){
      const bank=(a,cap)=>clip(1.5*wrap(a-p),-cap,cap);
      if(kind===9){
        turned+=abs(wrap(p-prev));prev=p;return [M.orbit_bank,false,turned>=2*PI];
      }
      if(kind===8&&lane>=0){
        if(lanes[lane][1]*(y-lanes[lane][2])>0&&++lane===3)return [0,false,true];
        const [lx,d]=lanes[lane];
        return [bank(d*(PI/2+Math.atan((x-lx)/500)),M.orbit_bank),true,false];
      }
      if(distance([x,y],target)<M.arrive_radius){
        if(kind===8){lane=0;return command([x,y,p])}
        return [0,false,true];
      }
      return [bank(atan2(target[1]-y,target[0]-x),M.goto_bank),false,false];
    }
    return {command,target};
  }
  function power(V,phi,fuel){
    const q=.5*g.rho*V*V*g.S,cl=(air.mass_mtow-fuel)*G/(cos(phi)*q);
    return q*V*(g.cdp+g.k_ind*cl*cl);
  }
  const burn=p=>min(g.p_avail,p)/cfg.propulsion.eta_prop*cfg.propulsion.bsfc;
  class Flight{
    constructor(name){
      this.sc=world.scenes[name];
      this.filter=new Filter(this.sc.base);this.map=new Search(this.sc);
      this.speed=air.v_cruise/(1+this.sc.scale);
      this.state=[...this.sc.base,this.speed,PI/2,0,0];
      this.i=this.exposure=this.nextLook=this.nextFix=this.fixes=this.looks=this.reports=0;
      // Truth counters are for debrief only, never part of snapshot or forecast.
      this.covered=0;this.realReports=0;
      this.history=[];this.turns=[];this.end='';this.observe(false);
    }
    observe(camera){
      const [x,y,V,p,phi]=this.state,{i,sc,filter:f}=this,t=i/10,k=i*14;
      if(k>=tape.length)throw Error('Input tape exhausted');
      const [u,v]=rot([V+tape[k],tape[k+1]],p);
      this.ground=[u+sc.steady[0],v+sc.steady[1]];
      const Vm=V*(1+sc.scale)+s.airspeed_noise*tape[k+2];
      this.pm=wrap(p+sc.bias+s.heading_noise*tape[k+3]);
      const read=(a,off,std,kind)=>f.update(t,[a[0]+std*tape[k+off],a[1]+std*tape[k+off+1]],std,kind,Vm,this.pm);
      this.gps=!zone(sc,[x,y]);
      if(i%10===0&&this.gps){
        read([x,y],4,n.gps_pos);read(this.ground,6,n.gps_vel,'gps');
      }
      if(i%20===0&&abs(phi)<=s.flow_max_bank&&tape[k+12]>=s.flow_dropout)
        read(rot(this.ground,-p),8,s.flow_rel_std*V,'flow');
      if(i>=this.nextFix&&sc.landmarks.some(a=>distance(a,[x,y])<=s.landmark_range)){
        this.fixes++;this.nextFix=i+s.landmark_interval*10;read([x,y],10,n.landmark);
      }
      if(camera&&i>=this.nextLook){
        this.nextLook=i+s.camera_look_interval*10;
        const hit=sc.targets.some(a=>distance(a,[x,y])<=r);
        const detect=tape[k+13]<(hit?s.camera_pd:s.camera_pfa);
        if(hit){this.covered++;if(detect)this.realReports++}
        f.predict(t);this.map.look(detect,f.m,f.P);this.looks++;this.reports+=+detect;
      }
      if(t+1e-9>=f.t+cfg.nav.predict_dt)f.predict(t);
      f.add(Vm,this.pm);
    }
    step(bank,camera){
      const [x,y,V,p,phi,fuel]=this.state,dt=.1,mass=air.mass_mtow-fuel;
      const [vx,vy]=this.ground;
      this.bankEstimate=(this.bankEstimate||0)+(bank-(this.bankEstimate||0))*(1-exp(-dt/lim.tau_phi));
      const cap=min(lim.bank_max,Math.acos(1/lim.load_factor_max));
      bank=clip(bank,-cap,cap);
      const stall=sqrt(2*mass*G/(cos(max(abs(phi),abs(bank)))*g.rho*g.S*cfg.aero.C_L_max));
      const cmd=max(stall*lim.stall_margin,min(air.v_max_tas,this.speed));
      const pow=power(V,phi,fuel),dv=min((cmd-V)*(1-exp(-dt/lim.tau_V)),(g.p_avail-pow)/(mass*V)*dt);
      if(this.sc.threats.some(([a,r])=>distance([x,y],a)<=r))this.exposure++;
      this.state=[x+dt*vx,y+dt*vy,V+dv,wrap(p+G*Math.tan(phi)/V*dt),
                  phi+(bank-phi)*(1-exp(-dt/lim.tau_phi)),fuel+burn(pow)*dt];
      this.i++;this.observe(camera);
    }
    view(){
      const {m,t}=this.filter,dt=this.i/10-t,p=this.pm-m[4],V=air.v_cruise/(1+m[5]);
      const [wx,wy]=rot([m[2],m[3]],-m[4]);
      return [m[0]+dt*(V*cos(p)+wx),m[1]+dt*(V*sin(p)+wy),p];
    }
    snapshot(){
      const {m,P}=this.filter,[x,y,heading]=this.view(),c=cos(m[4]),b=sin(m[4]);
      const wind=rot([m[2],m[3]],-m[4]);
      const W=project([[0,0,c,b,wind[1],0,0,0],[0,0,-b,c,-wind[0],0,0,0]],P);
      const xx=P[0][0],xy=P[0][1],yy=P[1][1];
      const fuel=this.state[5],dist=distance([x,y],this.sc.base),V=air.v_cruise/(1+m[5]);
      const along=((this.sc.base[0]-x)*wind[0]+(this.sc.base[1]-y)*wind[1])/max(1,dist);
      const flow=burn(power(V,0,fuel));
      return {i:this.i,x,y,heading,wind,windSD:sqrt((W[0][0]+W[1][1])/2),xx,xy,yy,
        sigma:max(0,xx*yy-xy*xy)**.25,gps:this.gps,fuel,looks:this.looks,reports:this.reports,
        fixes:this.fixes,home:dist/max(1,V+along)*flow,flow,probs:this.map.probs.slice()};
    }
    option(kind){return primitive(this.sc,kind,this.view())}
    // Fly a short mean-only forecast. No future noise, hidden wind or target positions.
    forecast(kind){
      const op=this.option(kind);
      if(!op)return null;
      let [x,y,p]=this.view(),phi=this.bankEstimate||0;
      const {wind,fuel}=this.snapshot(),V=air.v_cruise/(1+this.filter.m[5]);
      const path=[[x,y]];
      let used=0,seconds=0;
      for(;seconds<M.primitive_timeout;seconds++){
        const [bank,,done]=op.command([x,y,p]);
        if(done)break;
        x+=V*cos(p)+wind[0];y+=V*sin(p)+wind[1];
        used+=burn(power(V,phi,fuel+used));
        p=wrap(p+G*Math.tan(phi)/V);phi+=(bank-phi)*(1-exp(-1/lim.tau_phi));
        if(seconds%3===0)path.push([x,y]);
      }
      path.push([x,y]);
      const dist=distance([x,y],this.sc.base);
      const along=((this.sc.base[0]-x)*wind[0]+(this.sc.base[1]-y)*wind[1])/max(dist,1);
      const home=kind===12?0:dist/max(1,V+along)*burn(power(V,0,fuel+used));
      return {seconds,used,home,path,margin:this.sc.fuel_budget*(1-M.fuel_reserve)-fuel-used-home};
    }
    save(){
      const [x,y,p]=this.view();
      this.history.push({i:this.i,x,y,p,truth:this.state.slice(0,2),fuel:this.state[5]});
    }
    fly(kind){
      const op=this.option(kind);
      if(!op||this.end)throw Error('Unavailable move');
      const start=this.i;
      let [bank,cam]=op.command(this.view());
      for(;;){
        this.step(bank,cam);
        const [next,on,done]=op.command(this.view());
        if(this.state[5]>=this.sc.fuel_budget)this.end='Out of fuel';
        if(done||this.i-start>M.primitive_timeout*10||this.end){
          if(!this.end&&kind===12)this.end=done?'Returned':'Return timed out';
          this.filter.predict(this.i/10);this.save();break;
        }
        if(this.i%10===0)this.save();
        bank=next;cam=on;
      }
      const now=this.snapshot();
      this.turns.push({kind,start,now});
      return now;
    }
    approach(){
      for(let j=0;j<8;j++)this.fly(2);
      this.initial=this.snapshot();this.start=this.i;this.turns=[];this.history=this.history.slice(-1);
      return this.snapshot();
    }
  }
  return {Flight,zone,Search};
}
if(typeof module!=='undefined')module.exports=playModel;
