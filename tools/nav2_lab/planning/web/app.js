'use strict';
const $=id=>document.getElementById(id);
const SVG_NS='http://www.w3.org/2000/svg';
let saved=null,scene=null,status=null,calibration=null,busy=false;
let productionPlannerStatus=null;
const PUBLISH_PLANNERS={NavFnAStar:'NavFn A*',SmacLattice:'Smac State Lattice',ThetaStar:'Theta*'};
let venue={x:21,y:12},historyReady=false;

async function api(route,body){
  const opts=body===undefined?{}:{method:'POST',
    headers:{'Content-Type':'application/json'},body:JSON.stringify(body)};
  const response=await fetch(route,{...opts,cache:'no-store'});
  const data=await response.json();
  if(!response.ok)throw new Error(data.error||('HTTP '+response.status));
  return data;
}
function notify(text,error=false){
  const n=$('notice');n.hidden=false;n.textContent=text;n.classList.toggle('error',error);
  clearTimeout(notify.timer);notify.timer=setTimeout(()=>n.hidden=true,error?14000:7500);
}
const n=id=>Number($(id).value);
const fmt=(v,d=2)=>typeof v==='number'&&Number.isFinite(v)?v.toFixed(d):'—';
function readRobot(){return{x:n('robot-x'),y:n('robot-y'),yaw_deg:n('robot-yaw')};}
function readGoal(){return{x:n('goal-x'),y:n('goal-y'),yaw_deg:n('goal-yaw')};}
let poseTimer=null,poseQueue=Promise.resolve();
function syncPoses(){
  clearTimeout(poseTimer);poseTimer=null;
  const ids=['robot-x','robot-y','robot-yaw','goal-x','goal-y','goal-yaw'];
  if(ids.some(id=>$(id).value===''||!$(id).validity.valid))return Promise.reject(Error('Invalid start or goal'));
  const payload={robot:readRobot(),goal:readGoal()};
  const request=poseQueue.catch(()=>{}).then(()=>api('/api/scene/poses',payload));
  poseQueue=request.then(data=>{scene=data.scene;});
  return poseQueue;
}
function schedulePoses(){
  clearTimeout(poseTimer);
  poseTimer=setTimeout(()=>syncPoses().catch(e=>notify(e.message,true)),180);
}
function populateScene(payload){
  scene=structuredClone(payload.scene||payload);
  $('robot-x').value=scene.robot.x;$('robot-y').value=scene.robot.y;
  $('robot-yaw').value=scene.robot.yaw_deg;
  if(payload.goal){$('goal-x').value=payload.goal.x;$('goal-y').value=payload.goal.y;$('goal-yaw').value=payload.goal.yaw_deg;}
  showScene();
}
function populatePlan(config){
  saved=structuredClone(config);const p=saved.planning;
  $('planner').value=p.planner;$('timeout').value=p.timeout_s;
  $('resolution').value=String(p.resolution_m);
  $('goal-x').value=p.goal.x;$('goal-y').value=p.goal.y;
  $('goal-yaw').value=p.goal.yaw_deg;
  $('domain').textContent=config.simulation.ros_domain_id;
}
function formPlan(){
  const p=structuredClone(saved.planning);
  p.planner=$('planner').value;p.timeout_s=n('timeout');
  p.depth_obstacles=false;p.resolution_m=n('resolution');
  p.goal={x:n('goal-x'),y:n('goal-y'),yaw_deg:n('goal-yaw')};
  return {planning:p};
}
async function savePlan(){
  await syncPoses();
  const result=await api('/api/save',formPlan());
  saved=result.config;
}
function setBusy(v){busy=v;setButtons();}
async function operation(callback){
  if(busy)return;
  setBusy(true);
  try{await callback();await refresh();}
  catch(e){notify(e.message,true);}
  finally{setBusy(false);}
}
function setButtons(){
  const live=Boolean(status?.stack_running),running=Boolean(status?.trial_running);
  const liveTrial=running&&status?.trial_mode==='live';
  const buttons={
    start:!live,stop:live,plan:live&&!running,cancel:running,save:true,
    'publish-main':Boolean(productionPlannerStatus)&&Object.hasOwn(PUBLISH_PLANNERS,$('publish-default').value),
    'clear-history':!running,
    'scene-save':!running||liveTrial,'scene-load':!running||liveTrial,
    'gui-open':live&&!status?.gazebo_gui?.running,
    'gui-close':live&&Boolean(status?.gazebo_gui?.running),
    'rviz-open':live&&!status?.rviz_running,
    'rviz-close':live&&status?.rviz_running,
    'add-box':!running||liveTrial,'add-human':!running||liveTrial,
    'clear-obstacles':!running||liveTrial
  };
  for(const[key,enabled]of Object.entries(buttons))$(key).disabled=busy||!enabled;
  for(const id of ['robot-x','robot-y','robot-yaw','goal-x','goal-y','goal-yaw','court-pick'])$(id).disabled=busy||(running&&!liveTrial);
  $('planning-mode').disabled=busy||running;
  $('planner').disabled=busy||running||$('planning-mode').value==='live';
  $('live-interval').disabled=busy||running||$('planning-mode').value!=='live';
  $('publish-default').disabled=busy||!productionPlannerStatus;
  $('gui-open').hidden=Boolean(status?.gazebo_gui?.running);
  $('gui-close').hidden=!status?.gazebo_gui?.running;
  $('rviz-open').hidden=Boolean(status?.rviz_running);
  $('rviz-close').hidden=!status?.rviz_running;
  $('plan').textContent=$('planning-mode').value==='live'?
    'Run live':'Run comparison';
  $('cancel').textContent=liveTrial?'Stop live':'Cancel';
}
function renderProductionPlanners(data,initializeSelection=false){
  productionPlannerStatus=data;
  if(initializeSelection&&Object.hasOwn(PUBLISH_PLANNERS,data.default))
    $('publish-default').value=data.default;
  const defaultName=PUBLISH_PLANNERS[data.default]||data.default||'Unknown';
  $('publish-state').textContent='Main: '+defaultName;
  $('publish-state').title='Current production GridBased planner. Rebuild/source navigation and restart Nav2 after publishing.';
  setButtons();
}
async function refreshProductionPlanners(initializeSelection=false){
  renderProductionPlanners(await api('/api/planners/production'),initializeSelection);
}
function tag(name,attrs={},text=''){
  const element=document.createElementNS(SVG_NS,name);
  for(const[k,v]of Object.entries(attrs))element.setAttribute(k,String(v));
  if(text)element.textContent=text;
  return element;
}
// One scale for both axes: circles, cubes and heading arrows retain geometry.
function courtScale(){return Math.min(680/venue.x,340/venue.y);}
function worldToPixel(x,y){
  const scale=courtScale();
  return [380+scale*x,215-scale*y];
}
function pixelToWorld(x,y){
  const scale=courtScale();
  return [+((x-380)/scale).toFixed(2),+((215-y)/scale).toFixed(2)];
}
function plotCircle(g,x,y,r,fill,stroke='#f7f7f7'){
  const [px,py]=worldToPixel(x,y);
  g.append(tag('circle',{cx:px,cy:py,r,fill,stroke,'stroke-width':1.3}));
  return [px,py];
}
function plotLabel(g,x,y,text,color='#c9dce8'){
  const [px,py]=worldToPixel(x,y);
  g.append(tag('text',{x:px+9,y:py-9,fill:color,'font-size':11,
                       'font-weight':600},text));
}
function createCourt(){
  const g=$('courtSurface');g.replaceChildren();
  const scale=courtScale();
  const [vx,vy]=worldToPixel(-venue.x/2,venue.y/2);
  g.append(tag('rect',{x:vx,y:vy,width:venue.x*scale,height:venue.y*scale,rx:3,fill:'#172934',
                       stroke:'#496275','stroke-width':1}));
  const [left,top]=worldToPixel(-7.7,3.6);
  const width=15.4*scale,height=7.2*scale;
  g.append(tag('rect',{x:left,y:top,width,height,fill:'#233e49',stroke:'#b9cdd6',
                       'stroke-width':1.5}));
  // Standard official court and service lines, selector only (not Nav2 map).
  for(const y of [-3.05,0,3.05]){
    const a=worldToPixel(-7.7,y),b=worldToPixel(7.7,y);
    g.append(tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],
                         stroke:'#b9cdd6','stroke-opacity':.65,'stroke-width':1}));
  }
  for(const x of [-7.7,-5.94,-1.98,0,1.98,5.94,7.7]){
    const a=worldToPixel(x,-3.6),b=worldToPixel(x,3.6);
    g.append(tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],
                         stroke:'#9cb4c1','stroke-opacity':.42,'stroke-width':1}));
  }
  for(const y of [-3.05,3.05])plotCircle(g,0,y,4,'#f1b77b','#815730');
  g.append(tag('text',{x:vx,y:vy-8,fill:'#a6b6c4','font-size':11},'X → · Y ↑ · m'));
}
function showScene(){
  if(!scene)return;
  createCourt();
  const obstacles=$('courtObstacles'),draft=$('courtDraft');
  obstacles.replaceChildren();draft.replaceChildren();
  const active=scene.obstacles||[];
  for(const [index,item]of active.entries()){
    if(item.kind==='box'){
      const [px,py]=worldToPixel(item.x,item.y);
      obstacles.append(tag('rect',{x:px-item.size*courtScale()/2,
        y:py-item.size*courtScale()/2,width:item.size*courtScale(),
        height:item.size*courtScale(),fill:'#cc8c4d',stroke:'#f6d1a3',
        'stroke-width':2}));
      plotLabel(obstacles,item.x,item.y,'Cube '+(index+1));
    }else{
      const [ax,ay]=worldToPixel(item.point_a.x,item.point_a.y);
      const [bx,by]=worldToPixel(item.point_b.x,item.point_b.y);
      obstacles.append(tag('line',{x1:ax,y1:ay,x2:bx,y2:by,
        stroke:'#599ef2','stroke-width':3,'stroke-dasharray':'8 5'}));
      plotCircle(obstacles,item.point_a.x,item.point_a.y,5,'#599ef2');
      plotCircle(obstacles,item.point_b.x,item.point_b.y,5,'#599ef2');
      plotLabel(obstacles,item.point_a.x,item.point_a.y,'Cylinder '+(index+1));
    }
  }
  // Show editable robot pose instead of an unrelated imaginary start position.
  const robot=readRobot();
  if(Number.isFinite(robot.x)&&Number.isFinite(robot.y)&&Number.isFinite(robot.yaw_deg)){
    const [x,y]=plotCircle(draft,robot.x,robot.y,8,'#ffba47');
    const yaw=robot.yaw_deg*Math.PI/180;
    draft.append(tag('line',{x1:x,y1:y,x2:x+22*Math.cos(yaw),
      y2:y-22*Math.sin(yaw),stroke:'#ffba47','stroke-width':4,'stroke-linecap':'round'}));
    plotLabel(draft,robot.x,robot.y,'Start');
  }
  const [gx,gy]=plotCircle(draft,n('goal-x'),n('goal-y'),7,'#47ccff');
  const goalYaw=n('goal-yaw')*Math.PI/180;
  draft.append(tag('line',{x1:gx,y1:gy,x2:gx+22*Math.cos(goalYaw),
    y2:gy-22*Math.sin(goalYaw),stroke:'#47ccff','stroke-width':4,
    'stroke-linecap':'round'}));
  plotLabel(draft,n('goal-x'),n('goal-y'),'Goal');
  const [cx,cy]=worldToPixel(n('obstacle-x'),n('obstacle-y'));
  const size=n('box-size');
  draft.append(tag('rect',{x:cx-size*courtScale()/2,y:cy-size*courtScale()/2,
    width:size*courtScale(),height:size*courtScale(),fill:'none',
    stroke:'#f0c19b','stroke-width':1.5,'stroke-dasharray':'4 4'}));
  const a=worldToPixel(n('human-ax'),n('human-ay'));
  const b=worldToPixel(n('human-bx'),n('human-by'));
  draft.append(tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],
    stroke:'#599ef2','stroke-width':1.5,'stroke-dasharray':'5 6'}));
  plotCircle(draft,n('human-ax'),n('human-ay'),5,'#599ef2');
  plotCircle(draft,n('human-bx'),n('human-by'),5,'#599ef2');
}
// Same drag-to-orient interaction used by the YOLO Lab.
let pointerDrag=null;
let nextRoutePoint='a';
function modeHint(){
  const mode=$('court-pick').value;
  const hints={
    robot:'Start pose',
    goal:'Goal pose',
    box:'Cube center',
    human:'Next: '+(nextRoutePoint==='a'?'A':'B')
  };
  $('pick-next').textContent=hints[mode]||'';
}
function svgToWorld(event){
  const svg=$('courtMap'),matrix=svg.getScreenCTM();
  if(!matrix)return null;
  const point=svg.createSVGPoint();
  point.x=event.clientX;point.y=event.clientY;
  const local=point.matrixTransform(matrix.inverse());
  const [left,top]=worldToPixel(-venue.x/2,venue.y/2);
  const [right,bottom]=worldToPixel(venue.x/2,-venue.y/2);
  if(local.x<left||local.x>right||local.y<top||local.y>bottom)return null;
  return pixelToWorld(local.x,local.y);
}
function placed(x,y,mode){
  const ids={
    robot:['robot-x','robot-y'],goal:['goal-x','goal-y'],
    box:['obstacle-x','obstacle-y'],
    'human-a':['human-ax','human-ay'],
    'human-b':['human-bx','human-by']
  }[mode];
  if(!ids)return;
  if(mode==='robot'||mode==='goal'){
    x=Math.max(-8.5,Math.min(8.5,x));y=Math.max(-4.5,Math.min(4.5,y));
  }
  $(ids[0]).value=x;$(ids[1]).value=y;
  showScene();
}
$('courtMap').addEventListener('pointerdown',event=>{
  if(event.button!==0&&event.pointerType==='mouse')return;
  const p=svgToWorld(event);
  if(!p||busy||(status?.trial_running&&status?.trial_mode!=='live'))return;
  event.preventDefault();
  const mode=$('court-pick').value;
  if(mode==='human'){
    const endpoint=nextRoutePoint;
    placed(p[0],p[1],'human-'+endpoint);
    // Reuse the same pending A/B pair. Never spawn on a court click;
    // Add cylinder, like Add cube, is the only creation action.
    nextRoutePoint=endpoint==='a'?'b':'a';
    modeHint();
    return;
  }
  placed(p[0],p[1],mode);
  if(mode==='robot'||mode==='goal'){
    pointerDrag={id:event.pointerId,mode,x:p[0],y:p[1]};
    $('courtMap').setPointerCapture(event.pointerId);
  }
});
$('courtMap').addEventListener('pointermove',event=>{
  if(!pointerDrag||pointerDrag.id!==event.pointerId)return;
  const p=svgToWorld(event);
  if(!p)return;
  const dx=p[0]-pointerDrag.x,dy=p[1]-pointerDrag.y;
  if(Math.hypot(dx,dy)>.08){
    $(pointerDrag.mode+'-yaw').value=(
      Math.atan2(dy,dx)*180/Math.PI).toFixed(1);
    showScene();
  }
});
function releaseCourtPointer(event){
  if(!pointerDrag||pointerDrag.id!==event.pointerId)return;
  if($('courtMap').hasPointerCapture(event.pointerId)){
    $('courtMap').releasePointerCapture(event.pointerId);
  }
  pointerDrag=null;
  schedulePoses();
}
$('courtMap').addEventListener('pointerup',releaseCourtPointer);
$('courtMap').addEventListener('pointercancel',releaseCourtPointer);
$('court-pick').addEventListener('change',()=>{nextRoutePoint='a';modeHint();});
$('courtMap').addEventListener('keydown',event=>{
  if(!['ArrowLeft','ArrowRight','ArrowUp','ArrowDown'].includes(event.key))return;
  event.preventDefault();
  const mode=$('court-pick').value;
  const key=mode==='human'?'human-'+nextRoutePoint:mode;
  const ids={
    robot:['robot-x','robot-y'],goal:['goal-x','goal-y'],
    box:['obstacle-x','obstacle-y'],
    'human-a':['human-ax','human-ay'],'human-b':['human-bx','human-by']
  }[key];
  if(!ids)return;
  let x=n(ids[0]),y=n(ids[1]);
  if(event.key==='ArrowLeft')x-=.1;
  if(event.key==='ArrowRight')x+=.1;
  if(event.key==='ArrowUp')y+=.1;
  if(event.key==='ArrowDown')y-=.1;
  placed(+x.toFixed(2),+y.toFixed(2),key);
  if(key==='robot'||key==='goal')schedulePoses();
});
modeHint();
for(const id of ['robot-x','robot-y','robot-yaw','goal-x','goal-y','goal-yaw',
   'obstacle-x','obstacle-y','human-ax','human-ay','human-bx','human-by']){
  $(id).addEventListener('input',()=>{showScene();if(id.startsWith('robot-')||id.startsWith('goal-'))schedulePoses();});
}
for(const [slider,label]of [['box-size','box-size-value'],['human-speed','human-speed-value']]){
  $(slider).addEventListener('input',()=>{
    $(label).textContent=fmt(n(slider),2)+' m'+(slider==='human-speed'?'/s':'');
    showScene();
  });
}
function renderObstacles(items){
  const list=$('obstacle-list');list.replaceChildren();
  if(!items?.length){const p=document.createElement('p');
    p.className='muted';p.textContent='No obstacles.';list.append(p);return;}
  items.forEach((o,i)=>{
    const row=document.createElement('div');row.className='obstacle-row';
    const info=document.createElement('div');
    const title=document.createElement('strong');
    title.textContent=o.kind==='box'?'Cube '+(i+1):'Cylinder '+(i+1);
    const detail=document.createElement('small');
    detail.textContent=o.kind==='box'?
      '('+fmt(o.x)+', '+fmt(o.y)+') m · '+fmt(o.size)+' m side':
      'A ('+fmt(o.point_a.x)+', '+fmt(o.point_a.y)+') → B ('+
      fmt(o.point_b.x)+', '+fmt(o.point_b.y)+') m · '+fmt(o.speed_mps)+' m/s';
    info.append(title,detail);
    const remove=document.createElement('button');
    remove.className='btn small danger';remove.textContent='Remove';
    remove.disabled=busy||(Boolean(status?.trial_running)&&status?.trial_mode!=='live');
    remove.onclick=()=>operation(async()=>{
      await syncPoses();
      const updated=await api('/api/obstacles/remove',{index:i});
      scene=updated.scene;renderObstacles(scene.obstacles);showScene();
    });
    row.append(info,remove);list.append(row);
  });
}
function renderCalibration(data){
  calibration=data;
  const block=$('calibration-list');block.replaceChildren();
  const labels={
    lighting:['Lighting',data.lighting.light_rows+'×'+data.lighting.light_cols+
      ' fixtures · '+data.lighting.shadow_count+' shadows'],
    camera:['Camera',data.camera.color+' @ '+data.camera.color_fps+' Hz RGB · '+
      data.camera.depth+' @ '+data.camera.depth_fps+' Hz depth'],
    apriltags:['AprilTags','Edge '+data.apriltags.size_m+' m · height '+data.apriltags.height_m+' m'],
    mobility:['Mobility','Wheel contact '+data.mobility.physics.wheel_collision_width+' m'],
    odometry:['Odometry','Wheel '+data.odometry.wheel_odom_hz+' Hz · IMU '+
      data.odometry.imu_hz+' Hz · EKF '+data.odometry.ekf_hz+' Hz']
  };
  for(const [key,value]of Object.entries(labels)){
    const row=document.createElement('div');row.className='calibration-row';
    const name=document.createElement('div');const title=document.createElement('strong');
    title.textContent=value[0];const desc=document.createElement('small');
    desc.textContent=value[1];name.append(title,desc);
    const badge=document.createElement('span');badge.className='calibration-origin';
    badge.textContent=data.sources[key].source==='saved_lab_yaml'?'Saved YAML':'Fallback';
    badge.title=data.sources[key].path;
    if(data.sources[key].source!=='saved_lab_yaml')badge.classList.add('fallback');
    row.append(name,badge);block.append(row);
  }
  $('depth-mode').textContent='Virtual';
  $('depth-rate').textContent='Occupancy map';
  venue={x:15.4+2*data.lighting.venue.clearance_x,
         y:7.2+2*data.lighting.venue.clearance_y};
  $('court-coordinates').textContent=fmt(venue.x,2)+' × '+fmt(venue.y,2)+' m · equal X/Y scale';
  const warn=[...(data.warnings||[])];
  if(data.restart_required)warn.unshift('A saved upstream calibration changed: restart simulation.');
  $('calibration-warning').textContent=warn.join(' ');
  showScene();
}
async function refreshCalibration(){
  try{renderCalibration(await api('/api/calibration'));}
  catch(error){$('calibration-warning').textContent=error.message;}
}
function updateMapStatus(health){
  const label=(id,value)=>{$(id).textContent=value?'Ready':'Waiting';$(id).classList.toggle('is-ready',Boolean(value));};
  if(!health){
    for(const id of ['map-state','costmap-state','tf-state'])label(id,false);
    $('map-hint').textContent='Waiting for Nav2.';
    return;
  }
  const m=health.static_map||{},c=health.global_costmap||{};
  label('map-state',Boolean(m.received));
  label('costmap-state',Boolean(c.received));
  label('tf-state',Boolean(health.tf?.map_to_base_footprint));
  $('map-meta').textContent=m.received?
    m.width+' × '+m.height+' cells · '+m.occupied_cells+' occupied':
    'No virtual occupancy received';
  const u=health.global_costmap_updates||{};
  $('costmap-meta').textContent=c.received?
    c.width+' × '+c.height+' cells · '+c.occupied_cells+' occupied · '+
    (u.received?'updates observed':'no incremental updates yet'):
    'No global costmap message received';
  $('map-hint').textContent=health.hint||'Checking ROS topics…';
}
const TOPIC_LABELS={
  '/clock':'Gazebo time',
  '/map':'Static court',
  '/nav2_lab/scene_map':'Virtual occupancy',
  '/global_costmap/costmap':'Full costmap snapshot (event)',
  '/global_costmap/costmap_updates':'Incremental costmap updates (event)'
};
function renderRates(rateData){
  const rows=$('topic-rate-rows');rows.replaceChildren();
  for(const [topic,meaning]of Object.entries(TOPIC_LABELS)){
    const record=rateData?.[topic];
    const tr=document.createElement('tr');
    const values=[topic,
      record?.latched?(record.received?'Event':'—'):
        (record?.wall_hz==null?'—':fmt(record.wall_hz,1)),
      record?.latched?(record.received?'Event':'—'):
        (record?.sim_hz==null?'—':fmt(record.sim_hz,1)),
      record?.age_s==null?'No data':fmt(record.age_s,1)+' s ago',
      meaning];
    values.forEach((v,i)=>{
      const td=document.createElement('td');td.textContent=v;
      if(i===1)td.className=record?.received?'pass':'error';
      tr.append(td);
    });
    rows.append(tr);
  }
}
function renderProcessResources(resources,health,inputs,appliedRtfCap){
  const processRows=$('process-rows');
  processRows.replaceChildren();
  const rtf=health?.real_time_factor;
  $('rtf-value').textContent=typeof rtf==='number'?fmt(rtf,2)+'×':'—';
  $('fps-estimate').textContent=appliedRtfCap==null?'Cap —':'Cap '+fmt(appliedRtfCap,2)+'×';
  $('sim-time').textContent=typeof health?.sim_time_s==='number'?fmt(health.sim_time_s,1):'—';
  $('lab-cpu').textContent=typeof resources?.totals?.cpu_percent_one_core==='number'?
    fmt(resources.totals.cpu_percent_one_core,1):'—';
  $('lab-ram').textContent=typeof resources?.totals?.rss_mb==='number'?
    fmt(resources.totals.rss_mb,1):'—';
  $('host-cpu').textContent=typeof resources?.system?.cpu_percent==='number'?
    fmt(resources.system.cpu_percent,1)+'%':'—';
  $('host-ram').textContent=resources?.system?
    'RAM '+fmt(resources.system.ram_percent,1)+'% ('+
    fmt(resources.system.ram_used_mb/1024,1)+' / '+
    fmt(resources.system.ram_total_mb/1024,1)+' GiB)':
    'Whole-system CPU/RAM unavailable';
  if(!resources?.available){
    const row=document.createElement('tr'),cell=document.createElement('td');
    cell.colSpan=4;cell.textContent=resources?.hint||'Start the simulator to sample CPU and RAM.';
    row.append(cell);processRows.append(row);
  }else if(!resources.processes?.length){
    const row=document.createElement('tr'),cell=document.createElement('td');
    cell.colSpan=4;cell.textContent='No Planner Lab processes currently running.';
    row.append(cell);processRows.append(row);
  }else{
    for(const p of resources.processes){
      const row=document.createElement('tr');
      [
        p.name,
        typeof p.cpu_percent==='number'?fmt(p.cpu_percent,1)+'%':'Sampling…',
        fmt(p.rss_mb,1),
        (p.pids||[]).join(', ')
      ].forEach(value=>{
        const td=document.createElement('td');td.textContent=value;row.append(td);
      });
      processRows.append(row);
    }
  }
  $('depth-diagnosis').textContent=resources?.system?.cpu_percent>=90?'High host CPU utilization.':'';
  $('resource-note').textContent='Process CPU: one logical core. RSS may count shared pages more than once. GPU: whole-device utilization, not lab-only.';
}
function renderGpu(gpu){
  const measured=(gpu?.devices||[]).filter(d=>typeof d.utilization_percent==='number'&&Number.isFinite(d.utilization_percent));
  const peak=measured.reduce((best,d)=>!best||d.utilization_percent>best.utilization_percent?d:best,null);
  $('gpu-peak').textContent=peak?fmt(peak.utilization_percent,1):'—';
  $('gpu-peak-device').textContent=peak?peak.name+' · host':'';
  const rows=$('gpu-rows');rows.replaceChildren();
  if(!gpu?.devices?.length){
    const tr=document.createElement('tr'),td=document.createElement('td');
    td.colSpan=4;td.textContent='GPU telemetry unavailable';tr.append(td);rows.append(tr);
  }else for(const device of gpu.devices){
    const tr=document.createElement('tr');
    const used=device.memory_used_mib==null?'—':fmt(device.memory_used_mib,0);
    const total=device.memory_total_mib==null?'—':fmt(device.memory_total_mib,0);
    for(const value of [device.name,device.utilization_percent==null?'—':fmt(device.utilization_percent,1)+'%',used+' / '+total,device.source]){
      const td=document.createElement('td');td.textContent=value;tr.append(td);
    }
    rows.append(tr);
  }
  $('gpu-note').textContent=gpu?.note||'Waiting for GPU telemetry.';
}
function renderResults(summary){
  const rows=$('results');rows.replaceChildren();
  for(const [name,result]of Object.entries(summary?.results||{})){
    const row=document.createElement('tr');
    const values=[name,result.status,
      fmt(typeof result.planning_nav2_s==='number'?result.planning_nav2_s*1000:NaN,1),
      fmt(typeof result.planning_wall_s==='number'?result.planning_wall_s*1000:NaN,1),
      fmt(typeof result.planning_sim_s==='number'?result.planning_sim_s*1000:NaN,1),
      fmt(result.path_length_m),fmt(result.min_costmap_lethal_clearance_m),
      fmt(typeof result.planner_process_cpu_s==='number'?result.planner_process_cpu_s*1000:NaN,1),
      fmt(result.planner_process_rss_mb,1),fmt(result.planner_process_rss_delta_mb)];
    values.forEach((v,i)=>{const td=document.createElement('td');td.textContent=v;
      if(i===0){td.className='planner-name';td.textContent=PUBLISH_PLANNERS[name]||name;td.style.color=({NavFnAStar:'#52a2ef',SmacLattice:'#36d69a',ThetaStar:'#c387f0'})[name]||'';}
      if(i===1)td.className=result.status==='success'?'pass':'error';row.append(td);});
    rows.append(row);
    if(result.error){const extra=document.createElement('tr'),td=document.createElement('td');
      td.colSpan=10;td.className='error';td.textContent=name+': '+result.error;
      extra.append(td);rows.append(extra);}
  }
  $('result-note').textContent=summary?
    summary.status+' · '+(summary.map_frame||'—')+
    (summary.costmap_consistent===false?' · costmap changed between planners':''):
    'No run.';
  $('live-state').textContent=summary?.mode==='live'?
    'Cycle '+(summary.cycle||0)+' · completed '+(summary.completed_cycles||0)+
    ' · '+fmt(summary.last_cycle_wall_s,2)+' wall s/cycle · interval '+fmt(summary.interval_s,1)+' sim s':
    (summary?'Single run.':'');
  $('live-state').title='Live planners run sequentially; moving obstacles can change the costmap between requests.';
}
async function refreshHistory(){
  try{
    const records=await api('/api/history');
    const area=$('history');area.replaceChildren();
    if(!records.length){area.textContent='No saved experiments yet.';return;}
    const table=document.createElement('table'),header=document.createElement('tr');
    ['Run','Status','Plans passed','Planning time (ms)','Delete'].forEach(v=>{
      const th=document.createElement('th');th.textContent=v;header.append(th);
    });table.append(header);
    for(const row of records){
      const results=Object.values(row.summary.results||{});
      const times=results.filter(v=>v.status==='success').map(v=>1000*v.planning_nav2_s);
      const vals=[row.name,row.summary.status,
        results.filter(v=>v.status==='success').length+'/'+results.length,
        times.length?fmt(Math.min(...times),1)+'…'+fmt(Math.max(...times),1):'—'];
      const tr=document.createElement('tr');
      vals.forEach(v=>{const td=document.createElement('td');td.textContent=v;tr.append(td);});
      const action=document.createElement('td');
      const deleteButton=document.createElement('button');
      deleteButton.className='btn small danger';
      deleteButton.textContent='Delete';
      deleteButton.disabled=busy||Boolean(status?.trial_running);
      deleteButton.title='Permanently delete this Planner Lab experiment folder';
      deleteButton.onclick=()=>{
        if(!window.confirm('Permanently delete experiment '+row.name+'? This cannot be undone.'))return;
        operation(async()=>{
          await api('/api/history/delete',{name:row.name});
          await refreshHistory();
          notify('Deleted experiment '+row.name+'.');
        });
      };
      action.append(deleteButton);tr.append(action);
      table.append(tr);
    }
    area.append(table);
  }catch(e){}
}
async function refresh(){
  try{
    status=await api('/api/status');
    $('connection').textContent='Local service connected';
    $('stack-dot').classList.toggle('on',status.stack_running);
    $('stack-state').textContent=status.stack_running?'Simulation running':'Simulation stopped';
    $('action-state').textContent=status.trial_running?
      (status.trial_mode==='live'?'Live planning':'Planning…'):
      status.stack_running?'Simulation ready':'Simulation stopped';
    $('scene-warning').textContent='';
    $('move-error').textContent=status.moving_obstacle_error||'';
    $('log').textContent=status.stack_log||'No stack output.';
    $('navTrialLog').textContent=status.trial_log||'No trial output.';
    $('navGuiLog').textContent=status.gui_log||'Gazebo UI not opened.';
    $('navRvizLog').textContent=status.rviz_log||'RViz not opened.';
    $('run-name').textContent=status.run_name||'No experiment';
    updateMapStatus(status.map_status);
    renderRates(status.map_status?.topic_hz);
    renderProcessResources(status.process_resources,status.map_status,calibration,status.applied_max_rtf);
    renderGpu(status.gpu_resources);
    renderResults(status.trial_running&&status.summary?.mode==='live'&&status.summary.scene_revision!==status.scene_revision?null:status.summary);
    setButtons();
  }catch(e){$('connection').textContent='Disconnected';$('action-state').textContent=e.message;}
}
$('clear-history').onclick=()=>{
  if(busy||status?.trial_running)return;
  if(!window.confirm('Permanently delete ALL saved Planner Lab experiments? '+
                     'The scene YAML and calibration files will be kept.'))return;
  operation(async()=>{
    const result=await api('/api/history/clear',{confirm:true});
    await refreshHistory();
    notify('Deleted '+result.deleted.length+' saved Planner Lab experiment(s).');
  });
};
$('save').onclick=()=>operation(async()=>{
  await savePlan();notify('Saved Nav2 planner settings to shared lab YAML.');
});
$('publish-default').onchange=setButtons;
$('publish-main').onclick=()=>{
  const defaultPlanner=$('publish-default').value;
  if(!productionPlannerStatus||!Object.hasOwn(PUBLISH_PLANNERS,defaultPlanner)){
    notify('Select one production planner.',true);return;
  }
  const enabled=[defaultPlanner];
  const note='Publish '+PUBLISH_PLANNERS[defaultPlanner]+
    ' as the only production planner (GridBased)? Other Nav2 settings remain unchanged. Rebuild/source and restart the main Nav2 stack.';
  if(!window.confirm(note))return;
  operation(async()=>{
    const result=await api('/api/planners/publish',{
      enabled,default:defaultPlanner,
      expected_sha256:productionPlannerStatus.sha256,confirm:true
    });
    renderProductionPlanners(result,false);
    notify(result.changed?
      'Published planners to src/scrobot_navigation/config/nav2_params.yaml. '+
      'Backup saved. Rebuild/source scrobot_navigation and restart the main Nav2 stack.':
      'Main simulation already has these planner settings; no changes made.');
  });
};

$('scene-save').onclick=()=>operation(async()=>{
  await syncPoses();
  const data=await api('/api/scene/save',{});
  scene=data.scene;showScene();
  notify('Scene YAML saved.');
});
$('scene-load').onclick=()=>operation(async()=>{
  clearTimeout(poseTimer);poseTimer=null;
  await poseQueue.catch(()=>{});
  const data=await api('/api/scene/load',{});
  populateScene(data);renderObstacles(scene.obstacles);notify('Saved scene loaded.');
});
$('add-box').onclick=()=>operation(async()=>{
  await syncPoses();
  const result=await api('/api/obstacles/add',{obstacle:{
    kind:'box',x:n('obstacle-x'),y:n('obstacle-y'),size:n('box-size')}});
  scene=result.scene;renderObstacles(scene.obstacles);showScene();
  notify('Cube added to virtual scene.');
});
$('add-human').onclick=()=>operation(async()=>{
  await syncPoses();
  const result=await api('/api/obstacles/add',{obstacle:{
    kind:'human',point_a:{x:n('human-ax'),y:n('human-ay')},
    point_b:{x:n('human-bx'),y:n('human-by')},speed_mps:n('human-speed')}});
  scene=result.scene;renderObstacles(scene.obstacles);showScene();
  notify('One moving cylinder added. Further A/B clicks only edit the next preview.');
});
$('clear-obstacles').onclick=()=>operation(async()=>{
  await syncPoses();
  const result=await api('/api/obstacles/clear',{});
  scene=result.scene;renderObstacles(scene.obstacles);showScene();notify('All obstacles cleared.');
});
$('start').onclick=()=>operation(async()=>{
  await savePlan();await api('/api/start',{});
  if($('planning-mode').value==='live')await api('/api/plan',{mode:'live',interval_s:n('live-interval')});
  await refreshCalibration();
  notify('Virtual planning started.');
});
$('stop').onclick=()=>operation(async()=>{await api('/api/stop',{});notify('Stopping lab simulation.');});
$('planning-mode').onchange=()=>{
  const liveMode=$('planning-mode').value==='live';
  $('live-interval').disabled=!liveMode;
  if(liveMode)$('planner').value='all';
  setButtons();
};
$('planning-mode').onchange();
$('plan').onclick=()=>operation(async()=>{
  await savePlan();
  const mode=$('planning-mode').value;
  const interval_s=Number($('live-interval').value);
  await api('/api/plan',{mode,interval_s});
  notify(mode==='live'?
    'Live replanning started.':
    'Single comparison started.');
});
$('cancel').onclick=()=>operation(async()=>{await api('/api/cancel',{});notify('Cancel requested.');});
$('gui-open').onclick=()=>operation(async()=>{await api('/api/gazebo-gui/open',{});notify('Opening Gazebo GUI.');});
$('gui-close').onclick=()=>operation(async()=>{await api('/api/gazebo-gui/close',{});notify('Closed Gazebo GUI.');});
$('rviz-open').onclick=()=>operation(async()=>{await api('/api/rviz/open',{});notify('RViz opening with court-fixed map frame.');});
$('rviz-close').onclick=()=>operation(async()=>{await api('/api/rviz/close',{});notify('RViz closed.');});
const plannerFooter=document.querySelector('.actionbar');
function measureFooter(){document.body.style.setProperty('--planner-footer-height',plannerFooter.offsetHeight+'px');}
measureFooter();
if(typeof ResizeObserver!=='undefined')new ResizeObserver(measureFooter).observe(plannerFooter);
window.addEventListener('resize',measureFooter);
(async()=>{
  try{
    populatePlan(await api('/api/config'));
    populateScene(await api('/api/scene'));
    await refreshProductionPlanners(true);
    renderObstacles(scene.obstacles);
    await refreshCalibration();await refresh();await refreshHistory();
  }catch(e){notify(e.message,true);}
  setInterval(refresh,2300);
  setInterval(refreshHistory,15000);
  setInterval(refreshCalibration,15000);
})();
