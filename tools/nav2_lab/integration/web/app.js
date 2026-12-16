'use strict';
const $ = id => document.getElementById(id);
const SVG = 'http://www.w3.org/2000/svg';
const CASES = ['empty','static','dynamic'];
const PLANNERS = {NavFnAStar:'NavFn A*',SmacLattice:'SMAC Lattice',ThetaStar:'Theta*'};
const LABELS = {RPP:'RPP',SMC:'SMC'};
const UNITS = {
 goal_position_rmse_m:['Goal position RMSE','m',3],
 goal_position_ise_m2s:['Goal position ISE','m²·s',3],
 goal_heading_rmse_rad:['Goal heading RMSE','°',2],
 goal_heading_ise_rad2s:['Goal heading ISE','rad²·s',3],
 final_position_m:['Final position','m',3],final_heading_rad:['Final heading','°',2],
 distance_m:['Travel','m',2],completion_s:['Time','s',2],replans:['Replans','',0],
 initial_heading_s:['Initial align','s',2],terminal_heading_s:['Terminal align','s',2]
};
let settings=null, selected='empty', dirty=false, nextPoint='a', drag=null, requestBusy=false;
const n=id=>Number($(id).value);
async function api(path,body){
 const resp=await fetch(path,{cache:'no-store',...(body===undefined?{}:{
 method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)})});
 const data=await resp.json();if(!resp.ok)throw Error(data.error||'Request failed');return data;
}
function notice(message,error=false){
 const el=$('notice');el.textContent=message;el.hidden=false;el.classList.toggle('error',error);
 clearTimeout(notice.timeout);notice.timeout=setTimeout(()=>el.hidden=true,7000);
}
function log(message){$('integration-log').textContent += '\n'+new Date().toLocaleTimeString()+' · '+message;}
function markDirty(){dirty=true;$('environment-status').textContent='Unsaved changes';}
function tag(type,attributes={},text){
 const node=document.createElementNS(SVG,type);
 Object.entries(attributes).forEach(([key,value])=>node.setAttribute(key,String(value)));
 if(text!==undefined)node.textContent=text;return node;
}
const px=(x,y)=>[380+680*x/21,215-340*y/12];
const world=(x,y)=>[+(21*(x-380)/680).toFixed(2),+(12*(215-y)/340).toFixed(2)];
function addCircle(group,x,y,r,fill,stroke='#f7f7f7'){
 const [cx,cy]=px(x,y);group.append(tag('circle',{cx,cy,r,fill,stroke,'stroke-width':1.3}));return [cx,cy];
}
function plotLabel(group,x,y,text,color='#c9dce8'){
 const [pxx,pyy]=px(x,y);
 group.append(tag('text',{x:pxx+9,y:pyy-9,fill:color,'font-size':10,'font-weight':600},text));
}
function drawCourt(){
  const g=$('courtSurface');g.replaceChildren();
  g.append(tag('rect',{x:40,y:45,width:680,height:340,rx:7,fill:'#152b36',
                       stroke:'#456477','stroke-width':2}));
  const [left,top]=px(-7.7,3.6);
  const width=15.4*680/21,height=7.2*340/12;
  g.append(tag('rect',{x:left,y:top,width,height,fill:'#203e46',stroke:'#9bb7c7',
                       'stroke-width':2}));
  // Standard official court and service lines, selector only (not Nav2 map).
  for(const y of [-3.05,0,3.05]){
    const a=px(-7.7,y),b=px(7.7,y);
    g.append(tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],
                         stroke:'#9bb7c7','stroke-opacity':.65,'stroke-width':1}));
  }
  for(const x of [-7.7,-5.94,-1.98,0,1.98,5.94,7.7]){
    const a=px(x,-3.6),b=px(x,3.6);
    g.append(tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],
                         stroke:'#91a6b5','stroke-opacity':.42,'stroke-width':1}));
  }
  for(const y of [-3.05,3.05])addCircle(g,0,y,4,'#f1b77b','#815730');
  const [a,b]=px(-21/2,-12/2);
  g.append(tag('text',{x:47,y:38,fill:'#a6b6c4','font-size':10},
               'Court-fixed map coordinates (+Y up)'));
}
function readPose(prefix){return{x:n(prefix+'-x'),y:n(prefix+'-y'),yaw_deg:n(prefix+'-yaw')};}
function drawPose(group,pose,color,title){
 const [x,y]=addCircle(group,pose.x,pose.y,8,color);
 const yaw=pose.yaw_deg*Math.PI/180;
 group.append(tag('line',{x1:x,y1:y,x2:x+23*Math.cos(yaw),y2:y-23*Math.sin(yaw),stroke:color,'stroke-width':2.5,'stroke-linecap':'round'}));
 group.append(tag('text',{x:x+10,y:y-11,fill:'#d6e4ee','font-size':11},title));
}
function draw(){
 if(!settings)return;
 drawCourt();
 const obstacles=$('courtObstacles'),draft=$('courtDraft');
 obstacles.replaceChildren();draft.replaceChildren();
 for(const [index,item] of settings.cases[selected].entries()){
  if(item.kind==='box'){
   const [pxx,pyy]=px(item.x,item.y);
   obstacles.append(tag('rect',{x:pxx-item.size*680/21/2,y:pyy-item.size*340/12/2,
    width:item.size*680/21,height:item.size*340/12,fill:'#ba8154',
    stroke:'#f6d1a3','stroke-width':2}));
   plotLabel(obstacles,item.x,item.y,'Cube '+(index+1));
  }else{
   const [ax,ay]=px(item.point_a.x,item.point_a.y),[bx,by]=px(item.point_b.x,item.point_b.y);
   obstacles.append(tag('line',{x1:ax,y1:ay,x2:bx,y2:by,stroke:'#7aabfa',
    'stroke-width':3,'stroke-dasharray':'8 5'}));
   addCircle(obstacles,item.point_a.x,item.point_a.y,5,'#7aabfa');
   addCircle(obstacles,item.point_b.x,item.point_b.y,5,'#7aabfa');
   plotLabel(obstacles,item.point_a.x,item.point_a.y,'Cylinder '+(index+1));
  }
 }
 const robot=readPose('robot'),goal=readPose('goal');
 if(Object.values(robot).every(Number.isFinite))drawPose(draft,robot,'#f2bf71','Robot');
 if(Object.values(goal).every(Number.isFinite))drawPose(draft,goal,'#5bd7b6','Goal');
 if(selected!=='empty'){
  const [cx,cy]=px(n('obstacle-x'),n('obstacle-y')),size=n('box-size');
  if(Number.isFinite(cx+cy+size))draft.append(tag('rect',{
   x:cx-size*680/21/2,y:cy-size*340/12/2,width:size*680/21,height:size*340/12,
   fill:'none',stroke:'#f0c19b','stroke-width':1.5,'stroke-dasharray':'4 4'}));
 }
 if(selected==='dynamic'){
  const [ax,ay]=px(n('human-ax'),n('human-ay')),
        [bx,by]=px(n('human-bx'),n('human-by'));
  if(Number.isFinite(ax+ay+bx+by)){
   draft.append(tag('line',{x1:ax,y1:ay,x2:bx,y2:by,
    stroke:'#9ac0f8','stroke-width':1.5,'stroke-dasharray':'5 6'}));
   addCircle(draft,n('human-ax'),n('human-ay'),5,'#7aabfa');
   addCircle(draft,n('human-bx'),n('human-by'),5,'#7aabfa');
  }
 }
 $('court-coordinates').textContent='Venue 21.00 × 12.00 m · '+$('court-pick').selectedOptions[0].text;
 $('box-size-value').textContent=n('box-size').toFixed(2)+' m';
 $('human-speed-value').textContent=n('human-speed').toFixed(2)+' m/s';
 renderObstacles();
}
function renderObstacles(){
 const list=$('obstacle-list');list.replaceChildren();
 if(!settings.cases[selected].length){list.textContent='No obstacles in this case.';return;}
 settings.cases[selected].forEach((o,i)=>{
  const row=document.createElement('div');row.className='obstacle-row';
  const description=document.createElement('span');
  description.textContent=o.kind==='box'?'Cube '+(i+1)+' · '+o.size.toFixed(2)+' m':'Cylinder '+(i+1)+' · '+o.speed_mps.toFixed(2)+' m/s';
  const button=document.createElement('button');button.type='button';button.className='btn small danger';button.textContent='Remove';
  button.addEventListener('click',()=>{settings.cases[selected].splice(i,1);markDirty();draw();});
  row.append(description,button);list.append(row);
 });
}
function fill(){
 selected=$('environment').value;
 for(const prefix of ['robot','goal']){
  const pose=settings[prefix==='robot'?'start':'goal'];
  for(const [key,suffix] of [['x','x'],['y','y'],['yaw_deg','yaw']])$(prefix+'-'+suffix).value=pose[key];
 }
 $('controller-b').value=settings.controller_b;
 $('rpp-collision-detection').checked=Boolean(settings.rpp_collision_detection);
 $('completion-position').value=settings.completion_tolerance.position_m;
 $('completion-heading').value=settings.completion_tolerance.heading_deg;
 $('steady-timeout').value=settings.steady_state_timeout_s;
 syncCompletionSummary();
 const d=settings.disturbance;
 $('disturbance-enabled').checked=d.enabled;
 for(const [field,id] of [['delay_s','delay-s'],['duration_s','duration-s'],['force_n','force-n'],['direction_deg','direction-deg'],['torque_nm','torque-nm']])$(id).value=d[field];
 syncDisturbance();
 setCaseUI();draw();
}
function setCaseUI(){
 const cube=document.querySelector('#scene-panel .scene-cube');
 const cylinder=document.querySelector('#scene-panel .scene-cylinder');
 const cubeActive=selected!=='empty',cylinderActive=selected==='dynamic';
 for(const [element,active] of [[cube,cubeActive],[cylinder,cylinderActive]]){
  if(!element)continue;
  element.hidden=false;
  element.classList.toggle('scene-disabled',!active);
  for(const input of element.querySelectorAll('input,button'))input.disabled=!active;
 }
 $('court-pick').querySelector('option[value="box"]').disabled=!cubeActive;
 $('court-pick').querySelector('option[value="human"]').disabled=!cylinderActive;
 if($('court-pick').selectedOptions[0].disabled)$('court-pick').value='robot';
 const hint=$('court-pick').value==='human'
  ?'Next cylinder point: '+(nextPoint==='a'?'A':'B')+' · click to place'
  :'Place '+$('court-pick').selectedOptions[0].text+' · click to place, drag pose to orient';
 $('pick-next').textContent=hint;
 $('scene-warning').textContent=selected==='empty'
  ?'Empty case: obstacle placement is disabled.'
  :selected==='static'
  ?'Static case: add cubes; moving cylinders are disabled.'
  :'Dynamic case: cubes and moving cylinders are enabled.';
}
function syncCompletionSummary(){
 $('completion-summary').textContent='Both controllers target 0 m and 0°; completion requires ≤'+
   $('completion-position').value+' m position and ≤'+$('completion-heading').value+
   '° heading error. Steady outside tolerance for '+$('steady-timeout').value+
   ' simulated seconds: failed.';
}
function syncDisturbance(){
 const enabled=$('disturbance-enabled').checked;
 for(const id of ['delay-s','duration-s','force-n','direction-deg','torque-nm'])$(id).disabled=!enabled;
 const rad=n('direction-deg')*Math.PI/180;
 $('force-components').textContent='Fx '+(n('force-n')*Math.cos(rad)).toFixed(2)+' N · Fy '+(n('force-n')*Math.sin(rad)).toFixed(2)+' N';
}
function collect(){
 settings.start=readPose('robot');settings.goal=readPose('goal');
 settings.controller_b=$('controller-b').value;
 settings.rpp_collision_detection=$('rpp-collision-detection').checked;
 settings.completion_tolerance={position_m:n('completion-position'),heading_deg:n('completion-heading')};
 settings.steady_state_timeout_s=n('steady-timeout');
 settings.disturbance={enabled:$('disturbance-enabled').checked,delay_s:n('delay-s'),
  duration_s:n('duration-s'),force_n:n('force-n'),direction_deg:n('direction-deg'),torque_nm:n('torque-nm')};
 return settings;
}
function coordinate(event){
 const svg=$('courtMap'),mat=svg.getScreenCTM();if(!mat)return null;
 const point=svg.createSVGPoint();point.x=event.clientX;point.y=event.clientY;
 const local=point.matrixTransform(mat.inverse());
 if(local.x<40||local.x>720||local.y<45||local.y>385)return null;
 return world(local.x,local.y);
}
function place(mode,x,y){
 let fields;
 if(mode==='robot'||mode==='goal'){
  x=Math.max(-8.5,Math.min(8.5,x));y=Math.max(-4.5,Math.min(4.5,y));
  fields=[mode+'-x',mode+'-y'];
 }else if(mode==='box')fields=['obstacle-x','obstacle-y'];
 else if(mode==='human'){fields=['human-'+nextPoint+'x','human-'+nextPoint+'y'];nextPoint=nextPoint==='a'?'b':'a';}
 else return;
 $(fields[0]).value=x;$(fields[1]).value=y;
 collect();markDirty();draw();
}
$('courtMap').addEventListener('pointerdown',event=>{
 if(event.button!==0&&event.pointerType==='mouse')return;
 const pos=coordinate(event);if(!pos)return;
 const mode=$('court-pick').value;event.preventDefault();
 place(mode,...pos);
 if(mode==='robot'||mode==='goal'){drag={pointerId:event.pointerId,mode,x:pos[0],y:pos[1]};$('courtMap').setPointerCapture(event.pointerId);} else setCaseUI();
});
$('courtMap').addEventListener('pointermove',event=>{
 if(!drag||event.pointerId!==drag.pointerId)return;
 const pos=coordinate(event);if(!pos)return;
 const dx=pos[0]-drag.x,dy=pos[1]-drag.y;
 if(Math.hypot(dx,dy)>.08){$(drag.mode+'-yaw').value=(Math.atan2(dy,dx)*180/Math.PI).toFixed(1);collect();markDirty();draw();}
});
for(const type of ['pointerup','pointercancel'])$('courtMap').addEventListener(type,event=>{
 if(!drag||event.pointerId!==drag.pointerId)return;
 if($('courtMap').hasPointerCapture(event.pointerId))$('courtMap').releasePointerCapture(event.pointerId);
 drag=null;
});
$('courtMap').addEventListener('keydown',event=>{
 if(!['ArrowLeft','ArrowRight','ArrowUp','ArrowDown'].includes(event.key))return;
 event.preventDefault();
 const mode=$('court-pick').value;
 const prefix=mode==='human'?'human-'+nextPoint:mode;
 const ids=mode==='human'?[prefix+'x',prefix+'y']:{
  robot:['robot-x','robot-y'],goal:['goal-x','goal-y'],box:['obstacle-x','obstacle-y']
 }[mode];if(!ids)return;
 const dx=event.key==='ArrowLeft'?-.1:event.key==='ArrowRight'?.1:0;
 const dy=event.key==='ArrowDown'?-.1:event.key==='ArrowUp'?.1:0;
 place(mode,+(n(ids[0])+dx).toFixed(2),+(n(ids[1])+dy).toFixed(2));
});
$('court-pick').addEventListener('change',()=>{nextPoint='a';setCaseUI();});
$('environment').addEventListener('change',event=>{collect();selected=event.target.value;nextPoint='a';setCaseUI();draw();});
for(const id of ['robot-x','robot-y','robot-yaw','goal-x','goal-y','goal-yaw',
 'obstacle-x','obstacle-y','box-size','human-ax','human-ay','human-bx','human-by','human-speed',
 'controller-b','completion-position','completion-heading','steady-timeout','delay-s','duration-s','force-n','direction-deg','torque-nm']){
 $(id).addEventListener('input',()=>{collect();markDirty();syncDisturbance();syncCompletionSummary();draw();});
}
$('rpp-collision-detection').addEventListener('change',()=>{collect();markDirty();});
$('disturbance-enabled').addEventListener('change',()=>{collect();markDirty();syncDisturbance();});
$('add-box').addEventListener('click',()=>{
 if(selected==='empty')return;
 const o={kind:'box',x:n('obstacle-x'),y:n('obstacle-y'),size:n('box-size')};
 settings.cases[selected].push(o);markDirty();draw();
});
$('add-human').addEventListener('click',()=>{
 if(selected!=='dynamic')return;
 settings.cases[selected].push({kind:'human',point_a:{x:n('human-ax'),y:n('human-ay')},
 point_b:{x:n('human-bx'),y:n('human-by')},speed_mps:n('human-speed')});markDirty();draw();
});
$('clear-obstacles').addEventListener('click',()=>{settings.cases[selected]=[];markDirty();draw();});
$('load-settings').addEventListener('click',()=>{$('reload-environment').click();});
async function save(){
 if(requestBusy)return;requestBusy=true;
 try{const result=await api('/api/integration/save',collect());settings=result.settings;dirty=false;
 $('environment-status').textContent='All three environment cases saved in integration YAML';
 notice('Integration YAML saved.');log('Saved configuration and 3 environment presets.');
 }catch(e){notice(e.message,true);log('Save failed: '+e.message);}
 finally{requestBusy=false;}
}
$('save-environment').addEventListener('click',save);
$('save-settings').addEventListener('click',save);
$('reload-environment').addEventListener('click',async()=>{
 if(dirty&&!confirm('Discard unsaved integration changes?'))return;
 try{const result=await api('/api/integration/config');settings=result.settings;fill();dirty=false;
 $('environment-status').textContent=result.saved?'Loaded saved YAML':'Using default settings';notice('Integration configuration reloaded.');
 }catch(e){notice(e.message,true);}
});
for(const button of document.querySelectorAll('.section-tabs button')){
 button.addEventListener('click',()=>{const name=button.dataset.panel;
 for(const other of document.querySelectorAll('.section-tabs button'))other.classList.toggle('active',other===button);
 $('setup-panel').hidden=name!=='setup';$('experiments-panel').hidden=name!=='experiments';
 if(name==='experiments')refreshResults();
 });
}
function outcomeLabel(entry){
 if(entry.status==='failed'&&entry.failure_reason==='steady_state_timeout')
   return 'Failed · steady state';
 return entry.status||'unknown';
}
function failureInfo(entry){
 if(!entry||!['error','failed','cancelled','failure'].includes(entry.status))return null;
 const source=entry.failure_source||(entry.status==='cancelled'?'User':'Unknown source');
 const reason=entry.failure_label||(entry.failure_reason==='steady_state_timeout'
    ?'Steady state outside tolerance'
    :entry.error?'Reported error':'No cause reported');
 const raw=entry.failure_detail||entry.error||entry.follow_path_error_msg||
   'No diagnostic message was saved.';
 const codes=[];
 if(entry.follow_path_status!=null)codes.push('Nav2 action status: '+entry.follow_path_status);
 if(entry.follow_path_error_code!=null)codes.push('Nav2 FollowPath error code: '+
   entry.follow_path_error_code+(entry.follow_path_error_name?' ('+entry.follow_path_error_name+')':''));
 if(entry.follow_path_error_msg&&entry.follow_path_error_msg!==raw)
  codes.push('Nav2 message: '+entry.follow_path_error_msg);
 return {source,reason,detail:[raw,...codes].join('\n')};
}
function addFailureColumns(row,entry){
 const info=failureInfo(entry);
 for(const value of [info?.source||'—',info?.reason||'—']){
  const cell=document.createElement('td');
  cell.textContent=value;
  if(info){cell.title=info.detail;cell.className='failure-cell';}
  row.append(cell);
 }
}
function showFailure(panel,source,reason,detail,entry){
 const info=failureInfo(entry);
 $(panel).hidden=!info;
 if(!info)return;
 $(source).textContent='Error by: '+info.source;
 $(reason).textContent='Reason: '+info.reason;
 $(detail).textContent=info.detail;
}
function singularityLabel(entry){
 if(entry.controller_id==='RPP')return 'N/A';
 if(entry.singularity_events==null)return '—';
 return entry.singularity_events>0?'Yes · '+entry.singularity_events:'No · 0';
}
function collisionLabel(entry){
 if(entry?.collision_monitor_available===false)return "No sensor data";
 if(entry?.collision_count==null)return "—";
 return entry.collision_count>0?"Hit · "+entry.collision_count:"No · 0";
}
function addCollisionColumn(row,entry){
 const cell=document.createElement("td");
 cell.textContent=collisionLabel(entry);
 if(entry?.collision_count>0)cell.className="collision-hit";
 else if(entry?.collision_monitor_available===false)cell.className="collision-unverified";
 row.append(cell);
}
function metricValue(value,metric){
 if(typeof value!=='number'||!Number.isFinite(value))return '—';
 const [,,digits]=UNITS[metric];return ((metric==='final_heading_rad'||metric==='goal_heading_rmse_rad')?value*180/Math.PI:value).toFixed(digits);
}
let resultBatch=null;
async function refreshResults(){
 try{
  const url='/api/integration/results'+(resultBatch?'?batch='+encodeURIComponent(resultBatch):'');
  let data=await api(url);
  if(resultBatch && !data.batches.includes(resultBatch)){
   resultBatch=null;data=await api('/api/integration/results');
  }
  const picker=$('batch-select');const before=picker.value;
  picker.replaceChildren();
  if(!data.batches.length){
   const option=document.createElement('option');option.value='';
   option.textContent='No saved batches';picker.append(option);
  }else for(const batch of data.batches){
   const option=document.createElement('option');option.value=batch;option.textContent=batch;
   picker.append(option);
  }
  resultBatch=data.selected_batch;
  picker.value=resultBatch||'';
  picker.disabled=!data.batches.length;
  $('delete-batch').disabled=!resultBatch||Boolean(runtimeStatus?.batch_running);
  const tbody=$('scorecard-rows'),saved=$('saved-run-rows');
  tbody.replaceChildren();saved.replaceChildren();
  let paired=0;
  for(const group of data.groups){
   const complete=Boolean(group.runs.RPP&&group.runs.SMC);if(complete)paired++;
   for(const controller of ['RPP','SMC']){
    const entry=group.runs[controller];if(!entry)continue;
    const tr=document.createElement('tr');
    for(const [index,value] of [group.case,PLANNERS[group.planner],controller,outcomeLabel(entry)].entries()){
     const td=document.createElement('td');td.textContent=value;
     if(index===3&&group.wins[controller]?.includes('status'))td.className='best';
     tr.append(td);
    }
    addFailureColumns(tr,entry);
    addCells(tr,[singularityLabel(entry)]);
    addCollisionColumn(tr,entry);
    for(const key of data.metrics){
     const td=document.createElement('td');td.textContent=metricValue(entry[key],key);
     if(group.wins[controller]?.includes(key))td.className='best';
     tr.append(td);
    }
    tbody.append(tr);
    const row=document.createElement('tr');
    addCells(row,[group.case,PLANNERS[group.planner],controller,outcomeLabel(entry)]);
    addFailureColumns(row,entry);
    addCells(row,[singularityLabel(entry)]);
    addCollisionColumn(row,entry);
    addCells(row,[metricValue(entry.goal_position_rmse_m,'goal_position_rmse_m'),
      metricValue(entry.goal_heading_rmse_rad,'goal_heading_rmse_rad'),
      metricValue(entry.final_position_m,'final_position_m'),
      metricValue(entry.final_heading_rad,'final_heading_rad'),
      metricValue(entry.completion_s??entry.elapsed_s,'completion_s'),entry.replans??'—']);
    const cell=document.createElement('td');
    const inspect=document.createElement('button');
    inspect.className='btn outline small';inspect.textContent='Inspect';
    inspect.disabled=typeof entry.run_name!=='string';
    inspect.addEventListener('click',()=>inspectRun(entry.run_name,entry));
    cell.append(inspect);row.append(cell);saved.append(row);
   }
  }
  if(!tbody.children.length){
   const row=document.createElement('tr'),td=document.createElement('td');
   td.colSpan=19;td.textContent='No saved runs in selected batch.';
   row.append(td);tbody.append(row);
  }
  if(!saved.children.length){
   const row=document.createElement('tr'),td=document.createElement('td');
   td.colSpan=15;td.textContent='No saved runs.';row.append(td);saved.append(row);
  }
  $('rpp-wins').textContent=data.total_wins.RPP;
  $('smc-wins').textContent=data.total_wins.SMC;
  $('paired-cases').textContent=paired;
  $('results-state').textContent=data.runs+' saved runs in batch · '+
    paired+' RPP/SMC pairs · '+data.total_saved+' total saved runs.';
 }catch(e){$('results-state').textContent='Could not load scorecard: '+e.message;}
}
$('batch-select').addEventListener('change',()=>{
 resultBatch=$('batch-select').value||null;
 $('trace-inspector').hidden=true;
 refreshResults();
});
$('delete-batch').addEventListener('click',async()=>{
 if(!resultBatch||runtimeStatus?.batch_running)return;
 if(!confirm('Permanently delete all saved Integration runs in batch '+resultBatch+'?'))return;
 try{
  const deleted=await api('/api/integration/history/delete_batch',{batch_id:resultBatch});
  resultBatch=null;$('trace-inspector').hidden=true;
  notice('Deleted '+deleted.deleted+' run summaries and their traces.');
  refreshResults();
 }catch(e){notice(e.message,true);}
});
function linePath(values){
 return values.map((p,i)=>(i===0?'M':'L')+p[0].toFixed(2)+' '+p[1].toFixed(2)).join(' ');
}
function drawGrid(g,width,height){
 g.replaceChildren();
 for(let i=0;i<=6;i++){
  const x=16+i*(width-32)/6,y=10+i*(height-28)/6;
  g.append(tag('line',{x1:x,y1:10,x2:x,y2:height-18,
    stroke:'#304457','stroke-width':.6}));
  g.append(tag('line',{x1:16,y1:y,x2:width-16,y2:y,
    stroke:'#304457','stroke-width':.6}));
 }
}
// Shared Tracker-style Plotly inspector: native zoom, pan, hover and autoscale.
const inspectorPlotIds=['trace-map','trace-errors','trace-v','trace-w'];
const inspectorPlotConfig={responsive:true,displaylogo:false,scrollZoom:true,
 modeBarButtonsToRemove:['lasso2d','select2d']};
function inspectorAxis(title){
 return {title:{text:title,font:{size:10}},tickfont:{size:9},
  gridcolor:'#344457',zeroline:true,zerolinecolor:'#91a6b5',
  showline:true,linecolor:'#516b7b',automargin:true,showspikes:true,
  spikecolor:'#849daa',spikemode:'across',spikesnap:'cursor'};
}
function inspectorLayout(x,y,xy=false){
 return {autosize:true,margin:{l:54,r:14,t:48,b:45},
  paper_bgcolor:'rgba(0,0,0,0)',plot_bgcolor:'#101d2a',
  font:{family:'Inter, system-ui, sans-serif',size:10,color:'#edf5fa'},
  xaxis:inspectorAxis(x),yaxis:inspectorAxis(y),
  hovermode:xy?'closest':'x unified',dragmode:'zoom',
  hoverlabel:{bgcolor:'#1f2d3c',bordercolor:'#344457',font:{size:11,color:'#edf5fa'}},
  legend:{orientation:'h',x:0,y:1.02,yanchor:'bottom',font:{size:10}},
  showlegend:true,uirevision:'inspector'};
}
function inspectorLine(name,x,y,color,dash='solid'){
 return {type:'scatter',mode:'lines',name,x,y,connectgaps:false,
  line:{color,width:1.8,dash},hovertemplate:'%{x:.3f}, %{y:.4f}<extra>'+name+'</extra>'};
}
function renderInspectorPlot(id,traces,layout){
 const graph=$(id);
 if(!window.Plotly){graph.textContent='Plotly bundle unavailable';return Promise.resolve();}
 return window.Plotly.react(graph,traces,layout,inspectorPlotConfig).catch(error=>{
  console.error('Integration inspector Plotly:',id,error);
  graph.textContent='Unable to render plot: '+error.message;
 });
}
function drawTraceMap(trace){
 const series=trace.series||[],paths=trace.paths||[];
 const first=paths[0],latest=paths.at(-1),lines=[];
 if(first?.points?.length>1)lines.push(inspectorLine('First plan',
  first.points.map(p=>p[0]),first.points.map(p=>p[1]),'#38bdf8','dash'));
 if(latest&&latest!==first&&latest.points?.length>1)
  lines.push(inspectorLine('Latest plan',latest.points.map(p=>p[0]),
   latest.points.map(p=>p[1]),'#2dd4bf','dash'));
 if(series.length)lines.push(inspectorLine('Actual trajectory',
  series.map(p=>p.x),series.map(p=>p.y),'#f59e0b'));
 const contactPoints=(trace.contacts||[]).filter(p=>Number.isFinite(p.x)&&Number.isFinite(p.y));
 if(contactPoints.length)lines.push({type:'scatter',mode:'markers',name:'Physical contact',
  x:contactPoints.map(p=>p.x),y:contactPoints.map(p=>p.y),
  text:contactPoints.map(p=>p.obstacle+' · '+Number(p.t||0).toFixed(2)+' s'),
  marker:{color:'#ef6464',size:10,symbol:'x',line:{width:2}},
  hovertemplate:'%{text}<br>(%{x:.3f}, %{y:.3f})<extra>Collision</extra>'});
 const layout=inspectorLayout('X (m)','Y (m)',true);
 // Physical coordinates, independently zoomable axes, same as Tracker.
 layout.uirevision='inspector-map';
 return renderInspectorPlot('trace-map',lines,layout);
}
function addContactLines(layout,contacts){
 layout.shapes=(contacts||[]).filter(p=>Number.isFinite(p.t)).slice(0,100)
  .map(p=>({type:'line',xref:'x',yref:'paper',x0:p.t,x1:p.t,y0:0,y1:1,
   line:{color:'#ef6464',width:1,dash:'dot'}}));
}
function drawTraceError(trace){
 const series=trace.series||[],goal=trace.summary?.goal;
 const position=series.map(p=>Number.isFinite(p.goal_position_error_m)
  ?p.goal_position_error_m:goal?Math.hypot(p.x-goal.x,p.y-goal.y):null);
 const heading=series.map(p=>{
  if(Number.isFinite(p.goal_heading_error_rad))
   return p.goal_heading_error_rad*180/Math.PI;
  if(!goal)return null;
  const delta=p.yaw-goal.yaw_deg*Math.PI/180;
  return Math.abs(Math.atan2(Math.sin(delta),Math.cos(delta)))*180/Math.PI;
 });
 const t=series.map(p=>p.t);
 const traces=[inspectorLine('Position error (m)',t,position,'#38bdf8'),
  {...inspectorLine('Heading error (deg)',t,heading,'#f59e0b'),yaxis:'y2'}];
 const layout=inspectorLayout('Simulation time (s)','Position error (m)');
 layout.yaxis2={...inspectorAxis('Heading error (deg)'),overlaying:'y',
  side:'right',showgrid:false};
 layout.margin.r=57;
 layout.uirevision='inspector-error';
 addContactLines(layout,trace.contacts);
 return renderInspectorPlot('trace-errors',traces,layout);
}
function drawVelocityPlot(id,series,suffix,contacts=[]){
 const valid=(series||[]).filter(p=>Number.isFinite(p.t));
 const t=valid.map(p=>p.t);
 const lines=[
  inspectorLine('Commanded',t,valid.map(p=>Number.isFinite(p['cmd_'+suffix])
   ?p['cmd_'+suffix]:null),'#38bdf8'),
  inspectorLine('Actual',t,valid.map(p=>Number.isFinite(p['actual_'+suffix])
   ?p['actual_'+suffix]:null),'#f59e0b'),
  inspectorLine('SMC requested',t,valid.map(p=>Number.isFinite(p['smc_requested_'+suffix])
   ?p['smc_requested_'+suffix]:null),'#2dd4bf','dash')
 ];
 const layout=inspectorLayout('Simulation time (s)',
  suffix==='v'?'Linear velocity (m/s)':'Angular velocity (rad/s)');
 layout.uirevision='inspector-'+id;
 addContactLines(layout,contacts);
 if(!valid.length)layout.annotations=[{text:'No velocity telemetry saved',
  xref:'paper',yref:'paper',x:.5,y:.5,showarrow:false,
  font:{color:'#94a3b8',size:12}}];
 return renderInspectorPlot(id,lines,layout);
}
function describeHeadingStages(summary){
 const profile=summary?.heading_controller_profile||{};
 const phases=summary?.smc_phase_durations_s||{};
 const initial=metricValue(summary?.initial_heading_s,'initial_heading_s');
 const terminal=metricValue(summary?.terminal_heading_s,'terminal_heading_s');
 const controller=summary?.controller_id;
 const configured=controller==='RPP'
   ?'RPP native rotate-to-heading '+(profile.rpp_rotate_to_heading?'ON':'OFF')
   :'SMC initial '+(profile.smc_initial_enabled?'ON':'OFF')+
     ', terminal '+(profile.smc_terminal_enabled?'ON':'OFF');
 const observed=controller==='RPP'?'RPP has no SMC phase diagnostic':
   (summary?.smc_diag_samples
     ?'SMC reported initial '+Number(phases.initial_heading||0).toFixed(2)+
      ' s, terminal '+Number(phases.terminal_heading||0).toFixed(2)+
      ' s, legacy endpoint '+Number(phases.legacy_terminal||0).toFixed(2)+' s'
     :'SMC phase diagnostic unavailable');
 const singularity=controller==='RPP'?'No SMC singularity denominator':
   'Singularity guard '+singularityLabel(summary)+
   ' · clamps '+(summary?.singularity_clamps??'—')+
   ' · sign crossings '+(summary?.singularity_crossings??'—');
 return configured+' · '+singularity+' · Common GT initial '+initial+
   ' s / terminal '+terminal+' s · '+observed;
}
async function inspectRun(name,entry=null){
 $('trace-inspector').hidden=false;
 $('trace-name').textContent=name;
 const graphs=$('trace-inspector').querySelector('.trace-layout');
 graphs.hidden=true;
 showFailure('trace-failure-panel','trace-error-source',
   'trace-error-reason','trace-error-detail',entry);
 $('trace-meta').textContent='Loading saved run details…';
 $('trace-phase-meta').textContent='';
 $('trace-collision-meta').textContent='Loading physical collision events…';
 try{
  const data=await api('/api/integration/trace?name='+encodeURIComponent(name));
  graphs.hidden=false;
  // Reinitialize plot view for each selected run, then allow user zoom/pan.
  for(const id of inspectorPlotIds)if(window.Plotly&&$(id).data)
   window.Plotly.purge($(id));
  await Promise.all([
   drawTraceMap(data),drawTraceError(data),
   drawVelocityPlot('trace-v',data.velocity,'v',data.contacts),
   drawVelocityPlot('trace-w',data.velocity,'w',data.contacts)]);
  showFailure('trace-failure-panel','trace-error-source',
    'trace-error-reason','trace-error-detail',data.summary||entry);
  $('trace-meta').textContent='Status: '+outcomeLabel(data.summary)+
    ' · '+(data.series?.length||0)+' sampled points · '+
    (data.paths?.length||0)+' accepted path versions · '+
    'fixed-goal errors in simulation time.';
  $('trace-phase-meta').textContent=describeHeadingStages(data.summary);
  const contacts=data.contacts||[];
  const collisionSetting=data.summary?.rpp_collision_detection;
  $('trace-collision-meta').textContent='Gazebo physical contacts: '+
   collisionLabel(data.summary)+' · '+
   (contacts.length?contacts.map(p=>p.obstacle+' at '+Number(p.t||0).toFixed(2)+' s').join(' · ')
    :data.summary?.collision_monitor_available===false?'Sensor messages unavailable'
    :'No contact events recorded')+' · RPP predictive collision check '+
   (typeof collisionSetting==='boolean'?(collisionSetting?'ON':'OFF'):'not recorded')+'.';
 }catch(e){
  // Startup failures may have no trace folder. Preserve their saved error
  // cause rather than making the Inspect button useless.
  $('trace-meta').textContent='No trajectory available for this run. '+
    (entry?.error||e.message);
  $('trace-collision-meta').textContent='Gazebo physical contacts: '+collisionLabel(entry);
  $('trace-phase-meta').textContent=entry?.heading_controller_profile?
    describeHeadingStages(entry):'';
 }
}
$('refresh-results').addEventListener('click',refreshResults);

let runtimeStatus=null,remoteBusy=false,lastDone=-1,lastBatchId=null,refreshingStatus=false;
function addCells(tr,values){
 for(const value of values){const cell=document.createElement('td');cell.textContent=value;tr.append(cell);}
}
function displayLog(id,value,empty){
 const el=$(id);if(el)el.textContent=value||empty;
}
function displayStatus(data){
 runtimeStatus=data;
 const active=Boolean(data.stack_running),batch=Boolean(data.batch_running),
       busy=remoteBusy||batch,trial=Boolean(data.trial_running);
 $('action-state').textContent=batch
  ?'Batch '+data.batch_done+'/'+data.batch_total+' · '+(data.batch_case||'Preparing')+
    ' · '+(PLANNERS[data.batch_planner]||data.batch_planner||'')+
    ' · '+(data.batch_controller||'')
  :trial?'Integration trial running':active?'Integration simulator running':'Integration stopped';
 $('publish-state').textContent=data.batch_id
   ?'Batch '+data.batch_id+(data.last_error?' · '+data.last_error:'')
   :'RPP vs '+$('controller-b').selectedOptions[0].text+' · 18 runs';
 const modes={
  start:!active&&!batch,
  reset:!batch,run:!batch,cancel:batch||trial,
  stop:active||batch,
  'gz-toggle':active,'rviz-toggle':active,
  'load-settings':!batch,'save-settings':!batch,
  'save-environment':!batch,'reload-environment':!batch,
 };
 for(const [id,enabled]of Object.entries(modes)){
  const button=$(id);if(button)button.disabled=remoteBusy||!enabled;
 }
 const gz=Boolean(data.gazebo_gui?.running),rviz=Boolean(data.rviz_running);
 for(const [id,on]of [['gz-toggle',gz],['rviz-toggle',rviz]]){
  $(id).setAttribute('aria-pressed',String(on));
  $(id).title=(on?'Close ':'Open ')+(id==='gz-toggle'?'Gazebo':'RViz');
 }
 const meter=data.monitor||{},map=data.map_status||{},res=data.resources||{};
 const fmt=(x,d=1)=>typeof x==='number'&&Number.isFinite(x)?x.toFixed(d):'—';
 $('perf-rtf').textContent=meter.rtf==null?'—':fmt(meter.rtf,3)+'×';
 $('perf-clock').textContent=meter.simulation_time_s==null?'—':fmt(meter.simulation_time_s,1)+' s';
 const goalStatus=data.live||data.summary||{};
 $('perf-final-pos').textContent=goalStatus.final_position_m==null
   ?'—':fmt(goalStatus.final_position_m,3)+' m';
 $('perf-collisions').textContent=collisionLabel(goalStatus);
 $('perf-collisions').classList.toggle('collision-hit',goalStatus.collision_count>0);
 $('perf-final-heading').textContent=goalStatus.final_heading_rad==null
   ?'—':fmt(goalStatus.final_heading_rad*180/Math.PI,2)+'°';
 $('perf-cpu').textContent=res.totals?.cpu_percent_one_core==null?'—':fmt(res.totals.cpu_percent_one_core)+'%';
 $('perf-ram').textContent=res.totals?.rss_mb==null?'—':fmt(res.totals.rss_mb)+' MB';
 $('map-state').textContent=map.static_map?.received?'Ready':'Waiting';
 $('costmap-state').textContent=map.global_costmap?.received?'Ready':'Waiting';
 $('tf-state').textContent=map.tf?.map_to_base_footprint?'Ready':'Waiting';
 $('map-meta').textContent=map.static_map?.occupied_cells==null?'Integration scene':map.static_map.occupied_cells+' occupied cells';
 $('costmap-meta').textContent=map.global_costmap?.occupied_cells==null
  ?'Waiting for Nav2 global costmap':map.global_costmap.occupied_cells+' occupied cells';
 $('map-hint').textContent=map.hint||'Waiting for integrated Nav2 and Gazebo.';
 $('domain').textContent=data.ros_domain_id??'—';
 $('connection').textContent=active?'Live Gazebo / Nav2':'Simulation stopped';
 if(data.calibration){
  const container=$('calibration-list');container.replaceChildren();
  for(const [name,source]of Object.entries(data.calibration.sources||{})){
   const el=document.createElement('div');el.className='calibration-row';
   const label=document.createElement('strong');label.textContent=name;
   const desc=document.createElement('small');desc.textContent=source.source+
     ' · '+(source.path||'');
   el.append(label,desc);container.append(el);
  }
  $('calibration-warning').textContent=(data.calibration.warnings||[]).join(' · ');
 }
 const topicRows=$('topic-rate-rows');topicRows.replaceChildren();
 const source={...(map.topic_hz||{})};
 for(const [topic,value]of Object.entries(meter.topics||{})){
  source[topic]={wall_hz:value.wall_hz,sim_hz:value.sim_hz,
                 age_s:value.last_age_s,received:value.received};
 }
 if(!Object.keys(source).length){
  const tr=document.createElement('tr');const td=document.createElement('td');
  td.colSpan=4;td.textContent='Start Gazebo to measure topics.';tr.append(td);topicRows.append(tr);
 }else for(const [topic,info]of Object.entries(source)){
  const tr=document.createElement('tr');
  addCells(tr,[topic,info.latched?(info.received?'Event':'—'):fmt(info.wall_hz),
    info.latched?(info.received?'Event':'—'):fmt(info.sim_hz),fmt(info.age_s)]);
  topicRows.append(tr);
 }
 $('host-cpu').textContent=fmt(res.system?.cpu_percent)+'%';
 $('host-ram').textContent=res.system?.ram_percent==null?'RAM unavailable':
  'RAM '+fmt(res.system.ram_percent)+'%';
 const processRows=$('process-rows');processRows.replaceChildren();
 if(!res.processes?.length){
  const tr=document.createElement('tr'),td=document.createElement('td');
  td.colSpan=4;td.textContent='No integration processes measured.';
  tr.append(td);processRows.append(tr);
 }else for(const p of res.processes){
  const tr=document.createElement('tr');
  addCells(tr,[p.name,fmt(p.cpu_percent),fmt(p.rss_mb),(p.pids||[]).join(', ')]);
  processRows.append(tr);
 }
 const gpuRows=$('gpu-rows');gpuRows.replaceChildren();
 const devices=data.gpu_resources?.devices||[];
 if(!devices.length){
  const tr=document.createElement('tr'),td=document.createElement('td');
  td.colSpan=4;td.textContent='No GPU telemetry available';tr.append(td);gpuRows.append(tr);
 }else for(const device of devices){
  const tr=document.createElement('tr');
  addCells(tr,[device.name,fmt(device.utilization_percent),
    fmt(device.memory_used_mib)+' / '+fmt(device.memory_total_mib),device.source]);
  gpuRows.append(tr);
 }
 $('resource-note').textContent=data.gpu_resources?.note||
  'GPU counters unavailable; CPU/RAM are per-process samples.';
 displayLog('stack-log',data.stack_log,'Not started.');
 displayLog('run-log',data.trial_log,'No trial.');
 displayLog('gazebo-log',data.gazebo_log,'Closed.');
 displayLog('rviz-log',data.rviz_log,'Closed.');
 const live=data.live;
 showFailure('run-error-panel','run-error-heading',
   'run-error-reason','run-error-detail',
   live ? (['error','failed','cancelled','failure'].includes(live.status)?live:null)
        : (data.summary&&['error','failed','cancelled','failure'].includes(data.summary.status)
           ?data.summary:null));
 if(live){
  const desc='Current: '+outcomeLabel(live)+' · '+
   (live.case||'')+' / '+(PLANNERS[live.planner]||'')+' / '+
   (live.controller_id||'')+' · Goal pos RMSE '+fmt(live.goal_position_rmse_m,3)+
   ' m · Goal yaw RMSE '+fmt((live.goal_heading_rmse_rad??NaN)*180/Math.PI,2)+
   '° · Final pos '+fmt(live.final_position_m,3)+
   ' m · Final yaw '+fmt((live.final_heading_rad??NaN)*180/Math.PI,2)+
   '° · Replans '+(live.replans??0)+' · Collisions '+collisionLabel(live);
  $('results-state').textContent=desc;
 }
 if(data.last_error&&lastBatchId!==data.batch_id){
  log('Batch issue: '+data.last_error);
  lastBatchId=data.batch_id;
 }
 if(data.batch_done!==lastDone){
  lastDone=data.batch_done;
  if(lastDone>0)refreshResults();
 }
}
async function refreshStatus(){
 if(refreshingStatus)return;
 refreshingStatus=true;
 try{const state=await api('/api/integration/status');displayStatus(state);}
 catch(error){$('action-state').textContent='Server disconnected: '+error.message;}
 finally{refreshingStatus=false;}
}
async function command(route,body){
 if(remoteBusy)return;
 remoteBusy=true;
 try{
  const value=await api('/api/integration/'+route,body||{});
  if(value&&value.stack_running!==undefined)displayStatus(value);
  await refreshStatus();
  if(route==='run'){resultBatch=null;lastDone=-1;
     $('trace-inspector').hidden=true;
     notice('Batch started. 18 runs · 3 planners × 3 cases × 2 controllers.');
     await refreshResults();}
  else if(route==='start')notice('Integration simulator started.');
  else if(route==='abort')notice('Batch cancellation requested.');
  else if(route==='stop')notice('Integration simulation stopped.');
 }catch(error){notice(error.message,true);log(route+' failed: '+error.message);}
 finally{remoteBusy=false;refreshStatus();}
}
$('start').addEventListener('click',()=>command('start',{settings:collect(),case:selected}));
$('reset').addEventListener('click',()=>command('reset',{settings:collect(),case:selected}));
$('run').addEventListener('click',()=>command('run',{settings:collect()}));
$('cancel').addEventListener('click',()=>command('abort'));
$('stop').addEventListener('click',()=>command('stop'));
$('gz-toggle').addEventListener('click',()=>command(runtimeStatus?.gazebo_gui?.running?'gazebo/close':'gazebo/open'));
$('rviz-toggle').addEventListener('click',()=>command(runtimeStatus?.rviz_running?'rviz/close':'rviz/open'));

let trackerProfile=null,loadingTrackerProfile=false,trackerSignature='';
function renderTrackerProfile(profile){
 trackerProfile=profile;
 const head=profile.heading_smc||{},rpp=profile.rpp||{},shared=profile.shared||{};
 const mode=$('controller-b').value.toLowerCase(),smc=profile[mode]||{};
 const source=profile.saved?'Saved Tracker YAML':'Tracker Lab defaults (no YAML saved)';
 $('tracker-parameters').textContent=source+' · Integration reads these settings at every batch start. '+(profile.saved?'Save in Tracker Lab to update.':'Save YAML in Tracker Lab to make new tuning available.');
 const summary=[
  'RPP turn-to-heading '+(rpp.use_rotate_to_heading?'ON':'OFF')+
    ' · min approach '+Number(rpp.min_approach_linear_velocity??0).toFixed(2)+' m/s',
  'SMC initial '+(head.initial_enabled?'ON':'OFF')+
    ' · gain '+Number(head.initial_gain??0).toFixed(2)+
    ' · handoff '+Number(head.initial_tolerance_deg??0).toFixed(1)+'°',
  'SMC terminal '+(head.terminal_enabled?'ON':'OFF')+
    ' · gain '+Number(head.terminal_gain??0).toFixed(2),
  $('controller-b').selectedOptions[0]?.text+' · '+Object.entries(smc)
    .filter(([key,value])=>typeof value==='number'&&['lam','k_y','k_x','k_s','c_x','k_d','k_a'].includes(key))
    .map(([key,value])=>key+'='+Number(value).toFixed(2)).join(' · '),
  'Shared speed '+Number(shared.desired_speed_mps??0).toFixed(2)+' m/s',
 ];
 $('tracker-heading-modes').replaceChildren();
 for(const item of summary){
  const el=document.createElement('div');el.textContent=item;
  $('tracker-heading-modes').append(el);
 }
 $('tracker-sync-note').textContent=profile.batch_running?
   'Batch in progress: parameters are frozen from the saved Tracker YAML at batch start.':
   'Tracker YAML is read again when you press Start or Run batch; changes after saving are included in the next experiment.';
}
async function refreshTrackerProfile(){
 if(loadingTrackerProfile)return;
 loadingTrackerProfile=true;
 try{
  const profile=await api('/api/integration/tracker');
  const key=JSON.stringify(profile);
  if(key!==trackerSignature){trackerSignature=key;renderTrackerProfile(profile);}
 }catch(error){
  $('tracker-parameters').textContent='Tracker configuration unavailable: '+error.message;
 }finally{loadingTrackerProfile=false;}
}
$('controller-b').addEventListener('change',()=>{if(trackerProfile)renderTrackerProfile(trackerProfile);});
async function init(){
 try{
 const integration=await api('/api/integration/config');
 settings=integration.settings;fill();dirty=false;
 $('environment-status').textContent=integration.saved?'Saved integration YAML loaded':'Default environment; save to persist all three cases';
 await refreshTrackerProfile();
 log('Integration configuration loaded; saved Tracker controller parameters linked.');
 await refreshResults();
 await refreshStatus();
 setInterval(refreshStatus,1200);
 setInterval(refreshTrackerProfile,3000);
 }catch(e){notice('Startup: '+e.message,true);log('Startup failed: '+e.message);}
}
init();
