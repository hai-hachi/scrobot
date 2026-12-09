'use strict';
const $ = id => document.getElementById(id);
const SVG = 'http://www.w3.org/2000/svg';
const CASES = ['empty','static','dynamic'];
const PLANNERS = {NavFnAStar:'NavFn A*',SmacLattice:'SMAC Lattice',ThetaStar:'Theta*'};
const LABELS = {RPP:'RPP',SMC:'SMC'};
const UNITS = {
 crosstrack_rmse_m:['Cross RMSE','m',3],crosstrack_ise_m2s:['Cross ISE','m²·s',4],
 heading_rmse_rad:['Heading RMSE','°',2],heading_ise_rad2s:['Heading ISE','rad²·s',4],
 distance_m:['Travel','m',2],completion_s:['Time','s',2],replans:['Replans','',0],
 final_position_m:['Final pos','m',3],final_heading_rad:['Final yaw','°',2]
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
function syncDisturbance(){
 const enabled=$('disturbance-enabled').checked;
 for(const id of ['delay-s','duration-s','force-n','direction-deg','torque-nm'])$(id).disabled=!enabled;
 const rad=n('direction-deg')*Math.PI/180;
 $('force-components').textContent='Fx '+(n('force-n')*Math.cos(rad)).toFixed(2)+' N · Fy '+(n('force-n')*Math.sin(rad)).toFixed(2)+' N';
}
function collect(){
 settings.start=readPose('robot');settings.goal=readPose('goal');
 settings.controller_b=$('controller-b').value;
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
 'controller-b','delay-s','duration-s','force-n','direction-deg','torque-nm']){
 $(id).addEventListener('input',()=>{collect();markDirty();syncDisturbance();draw();});
}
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
function metricValue(value,metric){
 if(typeof value!=='number'||!Number.isFinite(value))return '—';
 const [,,digits]=UNITS[metric];return ((metric==='heading_rmse_rad'||metric==='final_heading_rad')?value*180/Math.PI:value).toFixed(digits);
}
async function refreshResults(){
 try{
 const data=await api('/api/integration/results');const tbody=$('scorecard-rows');tbody.replaceChildren();
 let paired=0;
 for(const group of data.groups){
  const complete=Boolean(group.runs.RPP&&group.runs.SMC);if(complete)paired++;
  for(const controller of ['RPP','SMC']){
   const entry=group.runs[controller];if(!entry)continue;
   const tr=document.createElement('tr');
   for(const value of [group.case,PLANNERS[group.planner],controller]){
    const td=document.createElement('td');td.textContent=value;tr.append(td);
   }
   for(const key of data.metrics){
    const td=document.createElement('td');td.textContent=metricValue(entry[key],key);
    if(group.wins[controller]?.includes(key))td.className='best';
    tr.append(td);
   }
   tbody.append(tr);
  }
 }
 if(!tbody.children.length){const row=document.createElement('tr');const td=document.createElement('td');
 td.colSpan=12;td.textContent='No integration runs recorded. Setup is ready; the physical runner is not connected.';
 row.append(td);tbody.append(row);}
 $('rpp-wins').textContent=data.total_wins.RPP;
 $('smc-wins').textContent=data.total_wins.SMC;
 $('paired-cases').textContent=paired;
 $('results-state').textContent=data.groups.length+' grouped saved results · '+paired+' paired comparisons.';
 }catch(e){$('results-state').textContent='Could not load scorecard: '+e.message;}
}
$('refresh-results').addEventListener('click',refreshResults);
async function init(){
 try{
 const [integration,tracker]=await Promise.all([api('/api/integration/config'),api('/api/tracker/config')]);
 settings=integration.settings;fill();dirty=false;
 $('environment-status').textContent=integration.saved?'Saved integration YAML loaded':'Default environment; save to persist all three cases';
 $('tracker-parameters').textContent='Tracker YAML loaded · RPP, SMC gains, heading phases, physical limits and goal tolerances are owned by Tracker Lab. Controller B: '+$('controller-b').selectedOptions[0].text;
 log('Integration configuration loaded; Tracker Lab parameters available.');
 await refreshResults();
 }catch(e){notice('Startup: '+e.message,true);log('Startup failed: '+e.message);}
}
init();
