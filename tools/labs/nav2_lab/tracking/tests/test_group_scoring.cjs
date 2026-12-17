'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const vm=require('node:vm');
const fs=require('node:fs');
const path=require('node:path');
const scorecard=require('../../../shared/batch_scorecard.js');
const app=fs.readFileSync(path.resolve(__dirname,'../web/app.js'),'utf8');
const begin=app.indexOf('const BATCH_METRICS=[');
const end=app.indexOf('function renderBatchTally(groups){',begin);
assert.ok(begin>=0 && end>begin,'Tracker scoring helpers missing');
const sandbox=vm.createContext({window:{SCBatchScorecard:scorecard}});
vm.runInContext(app.slice(begin,end),sandbox);
const tally=(groups)=>JSON.parse(JSON.stringify(sandbox.batchMetricTally(groups)));
const placement=(g)=>Object.fromEntries(
  [...sandbox.groupControllerPlacements(g)].map(([k,v])=>[k,{...v}]));
const metrics=['rmse_m','ise_m2_s','settling_sim_s',
               'heading_rmse_deg','heading_ise_rad2_s','heading_settling_sim_s'];
const run=(controller,value,status='success')=>({
  controller,status,...Object.fromEntries(metrics.map(k=>[k,value]))
});
function group(runs){return {runs,best:Object.fromEntries(metrics.map(k=>[
  k,Math.min(...runs.filter(r=>r.status==='success').map(r=>r[k]))]))};}

test('group awards 3/2/1 for ranks 1,2,3 and zero thereafter',()=>{
  const g=group([run('A',1),run('B',2),run('C',3),run('D',4),run('E',5)]);
  const p=placement(g);
  assert.equal(p.A.points,3);assert.equal(p.B.points,2);
  assert.equal(p.C.points,1);assert.equal(p.D.points,0);
  const rows=tally([g]);
  assert.deepEqual(rows.map(x=>[x.controller,x.score]),[['A',3],['B',2],['C',1],['D',0],['E',0]]);
});

test('aggregate per-group points rather than metric win count',()=>{
  const a=group([run('A',1),run('B',2),run('C',3)]);
  const b=group([run('A',2),run('B',1),run('C',3)]);
  const totals=tally([a,b]);
  assert.deepEqual(totals.map(x=>[x.controller,x.score,x.podium]),
    [['A',5,[1,1,0]],['B',5,[1,1,0]],['C',2,[0,0,2]]]);
});

test('ties share place, and next competition place is skipped',()=>{
  const g=group([run('A',1),run('B',1),run('C',2),run('D',3)]);
  const p=placement(g);
  assert.equal(p.A.points,3);
  assert.equal(p.B.points,3);
  assert.equal(p.C.place,3);
  assert.equal(p.C.points,1);
  assert.equal(p.D.points,0);
});

test('failed trials, duplicate runs and invalid metrics do not multiply score',()=>{
  const g=group([run('A',1),run('A',1),run('B',2),run('C',0,'error')]);
  const p=placement(g);
  assert.equal(p.A.points,3);
  assert.equal(p.B.points,2);
  assert.ok(!p.C);
  const totals=tally([g]);
  const a=totals.find(r=>r.controller==='A');
  assert.equal(a.score,3);
  assert.equal(a.successfulCases,1);
  assert.equal(a.attempted,2);
  assert.equal(a.wins.rmse_m,1);
  assert.equal(totals.find(r=>r.controller==='C').score,0);
});

test('different scale metrics rank by value, no fake points for unavailable',()=>{
  const a=run('A',1),b=run('B',2),c=run('C',3);
  for(const key of metrics){a[key]=NaN;b[key]=NaN;c[key]=NaN;}
  a.rmse_m=1;b.rmse_m=2;
  const g=group([a,b,c]);
  const p=placement(g);
  assert.equal(p.A.points,3);
  assert.equal(p.B.points,2);
  assert.ok(!p.C);
});
