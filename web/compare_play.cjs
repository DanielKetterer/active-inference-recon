// Reproduce the paired N6b check from action IDs and one common input tape.
const world = require('./play-data/world.json');
const original = require('../documentation/results/play_original.json');
const {Flight} = require('./play-model.js')(world);
const assert = require('node:assert/strict');
const path = require('node:path');
const root = process.argv[2] ? path.resolve(process.argv[2]) : path.join(__dirname, 'play-data');
const results = [];
for(const scene in world.scenes)for(const agent of ['full','goal_only','ce']){
  const key = scene+'-'+agent;
  const record = require(path.join(root,key+'.json'));
  for(const [version, moves] of [['original',original[key]],['revised',record.commands.slice(8)]]){
    const f = new Flight(scene);
    f.approach();
    assert.ok(moves.length<=world.turns+1 && moves.at(-1)===12);
    for(const k of moves)f.fly(k);
    const trueCells = f.sc.targets.map(([x,y])=>Math.floor(y/f.sc.cell)*20+Math.floor(x/f.sc.cell));
    const confirmed = f.map.probs.map((p,j)=>p>=world.config.mission.confirm_threshold?j:-1).filter(j=>j>=0);
    const hits = confirmed.filter(j=>trueCells.includes(j)).length;
    const left = f.sc.fuel_budget-f.state[5];
    results.push({scene,agent,version,readings:f.looks,covered:f.covered,positive:f.realReports,
      confirmed:hits,falseConfirmations:confirmed.length-hits,exposure:f.exposure/10,
      fuelLeft:+left.toFixed(2),reserve:f.end==='Returned'&&left>=f.sc.fuel_budget*world.config.mission.fuel_reserve});
  }
}
console.log(Object.keys(results[0]).join(','));
for(const result of results)console.log(Object.values(result).join(','));
