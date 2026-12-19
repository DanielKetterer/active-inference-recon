// Every turn boundary must match the exported Python fixture, including approach and return.
const assert=require('node:assert/strict');
const world=require('./play-data/world.json');
const {Flight}=require('./play-model.js')(world);
const near=(v,w,eps,label)=>assert.ok(Math.abs(v-w)<=eps,label+' '+v+' vs '+w);
let checks=0;
const used=new Set();
for(const name in world.scenes)for(const mode of ['full','goal_only','ce','script']){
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
console.log('Matched '+checks+' Python checkpoints across 12 agent flights and one scripted flight.');
