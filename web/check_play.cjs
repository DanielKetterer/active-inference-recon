// Every turn boundary must match the exported Python fixture, including approach and return.
const assert=require('node:assert/strict');
const world=require('./play-data/world.json');
const {Flight}=require('./play-model.js')(world);
const near=(v,w,eps,label)=>assert.ok(Math.abs(v-w)<=eps,label+' '+v+' vs '+w);
let checks=0;
const used=new Set();
for(const name in world.scenes)for(const mode of ['full','full_early','goal_only','ce','script']){
  if(mode==='script'&&name!=='calibrate_edge')continue;
  const record=require('./play-data/'+name+'-'+mode+'.json');
  assert.equal(record.name,name);assert.equal(record.mode,mode);
  const f=new Flight(name);
  assert.equal(record.commands.length+1,record.log.length);
  record.log.forEach((step,i)=>{
    if(i){
      const k=record.commands[i-1];
      used.add(k);
      const prior=JSON.stringify(f.snapshot());
      const estimate=f.forecast(k);
      assert.ok(Number.isFinite(estimate.margin));
      assert.equal(JSON.stringify(f.snapshot()),prior);
      f.fly(k);
    }
    const key=[name,mode,i].join(' ');
    assert.equal(f.i,step.i,key);assert.equal(f.looks,step.looks);
    assert.equal(f.exposure,step.exposure);
    const check=(a,b,eps)=>b.forEach((v,j)=>near(a[j],v,eps,key+' element '+j));
    check(f.state,step.truth,1e-6);
    check(f.filter.m,step.m,1e-6);
    check(f.filter.P.flatMap(row=>Array.from(row)),step.P,1e-5);
    const prior=f.sc.intel_prior.flat();
    f.map.probs.forEach((p,j)=>near(p,step.cells[j]??prior[j],1e-8,key+' cell '+j));
    checks++;
  });
  assert.equal(f.end,'Returned');
}
assert.equal(used.size,13);
console.log('Matched '+checks+' Python checkpoints across 16 agent flights and one scripted flight.');

// Independently replay the five matched branches from the common approach.
const examples=require('./play-data/decisions.json');
const original=require('./play-data/reacquire_gps-full.json');
for(const c of Object.values(examples))for(const r of c.routes){
  const f=new Flight(original.name);
  f.approach();
  for(const k of original.commands.slice(8,8+c.turn-1))f.fly(k);
  const o=r.result, start=f.snapshot();
  near(65-start.fuel,c.fuel,1e-6,'fork fuel');
  const first=f.fly(o.moves[0]);
  near(first.fuel-start.fuel,o.first.fuel,1e-6,'first fuel');
  near(first.windSD,o.first.windSpread,1e-8,'wind spread');
  for(const k of o.moves.slice(1))f.fly(k);
  assert.equal(f.end,'Returned');
  assert.equal(f.covered,o.covered);
  assert.equal(f.realReports,o.genuine);
  assert.equal(f.exposure,0);
  assert.equal(o.false,0);
  near((f.i-start.i)/10,o.seconds,1e-6,'elapsed');
  near(65-f.state[5],o.fuel,1e-6,'fuel');
  for(const [j,label] of [[249,'J13'],[270,'K14']])
    near(f.map.probs[j],o.belief[label],1e-8,label);
}
console.log('Matched all five decision outcomes.');
