'use strict';
// Pure scoring logic; callers supply the metric definitions.
(function(root){
function isBatchMetricBest(run,group,key){
  const value=run[key],heading=key.startsWith('heading_');
  const hasData=Number.isFinite(heading?run.heading_rmse_deg:run.rmse_m);
  return run.status==='success'&&hasData&&Number.isFinite(value)&&value===group.best[key];
}
function groupControllerPlacements(group,BATCH_METRICS){
  const candidates=new Map();
  for(const run of group.runs){
    if(run.status!=='success')continue;
    const controller=run.controller||'Unknown';
    if(!candidates.has(controller))candidates.set(controller,{
      controller,metricPoints:0,validMetrics:0,values:{}});
    const item=candidates.get(controller);
    for(const [key] of BATCH_METRICS){
      const heading=key.startsWith('heading_');
      if(!Number.isFinite(heading?run.heading_rmse_deg:run.rmse_m)||
         !Number.isFinite(run[key]))continue;
      if(!Number.isFinite(item.values[key])||run[key]<item.values[key])
        item.values[key]=run[key];
    }
  }
  for(const [key] of BATCH_METRICS){
    const valid=[...candidates.values()].filter(c=>Number.isFinite(c.values[key]))
      .sort((a,b)=>a.values[key]-b.values[key]);
    valid.forEach((item,i)=>{
      const place=1+valid.findIndex(other=>other.values[key]===item.values[key]);
      item.metricPoints+=Math.max(0,4-place);
      item.validMetrics++;
    });
  }
  const eligible=[...candidates.values()].filter(c=>c.validMetrics>0)
    .sort((a,b)=>b.metricPoints-a.metricPoints||
      b.validMetrics-a.validMetrics||a.controller.localeCompare(b.controller));
  const placements=new Map();
  eligible.forEach((item,i)=>{
    const place=1+eligible.findIndex(other=>other.metricPoints===item.metricPoints);
    placements.set(item.controller,{
      place,points:Math.max(0,4-place),
      metricPoints:item.metricPoints,validMetrics:item.validMetrics
    });
  });
  return placements;
}
function batchMetricTally(groups,BATCH_METRICS){
  const totals=new Map();
  for(const group of groups){
    const placements=groupControllerPlacements(group,BATCH_METRICS);
    const controllers=new Set();
    for(const run of group.runs){
      const controller=run.controller||'Unknown';
      if(!totals.has(controller))totals.set(controller,{
        controller,attempted:0,successful:0,cases:0,successfulCases:0,
        podium:[0,0,0],wins:Object.fromEntries(BATCH_METRICS.map(([key])=>[key,0])),score:0
      });
      const row=totals.get(controller);
      row.attempted++;
      if(run.status==='success')row.successful++;
      controllers.add(controller);
    }
    for(const controller of controllers){
      const row=totals.get(controller);
      const runs=group.runs.filter(run=>(run.controller||'Unknown')===controller);
      row.cases++;
      if(runs.some(run=>run.status==='success'))row.successfulCases++;
      for(const [key] of BATCH_METRICS)
        if(runs.some(run=>isBatchMetricBest(run,group,key)))row.wins[key]++;
      const placement=placements.get(controller);
      if(placement?.points){
        row.score+=placement.points;
        row.podium[placement.place-1]++;
      }
    }
  }
  const rows=[...totals.values()].sort((a,b)=>b.score-a.score||
    b.successfulCases-a.successfulCases||a.controller.localeCompare(b.controller));
  return rows.map(row=>({...row,rank:rows.findIndex(r=>r.score===row.score)+1}));
}

const api={isBatchMetricBest,groupControllerPlacements,batchMetricTally};
if(typeof module!=='undefined'&&module.exports)module.exports=api;
if(root)root.SCBatchScorecard=api;
})(typeof window!=='undefined'?window:null);
