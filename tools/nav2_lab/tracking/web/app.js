'use strict';
// SCROBOT Tracker UI. All side effects require explicit server actions.
const $=id=>document.getElementById(id);
const API='/api/tracker';
const TOPICS={
  '/clock':'Gazebo clock',
  '/evaluation/ground_truth_odom':'Independent ground truth',
  '/diff_drive_controller/odom':'Wheel odometry',
  '/joint_states':'Physical wheel joints',
  '/tracker/cmd_vel_safe':'Saturated controller command'
};
let settings=null,defaultSettings=null,preview=null,live=null,lastStatus=null,busy=false;
let lastHistoryRefresh=0,lastPreviewKey='',initializing=true,drag=null,previewSequence=0;
let shownControllerError=null;
let shownFallbackDomain=null;
const plotRuns=new Map();

const MAX_PLOT_RUNS=8;
let comparisonKey=null,comparisonRequest=0;
let convergenceRefreshTimer=null;
const PLOT_PALETTE=['#55C9F6','#B89BFF','#50DDB9','#FF86A2',
  '#E8D46C','#8CACFF','#DE96CE','#82E3E6'];
// Identity colors follow the controller, not saved-run order.
const CONTROLLER_COLORS={RPP:'#55C9F6',SMC_EY_1ST:'#F4BB66',
  SMC_EY_2ND:'#FF86A2',SMC_EX_1ST:'#B89BFF',SMC_EX_2ND:'#50DDB9'};
function controllerColor(controller,index=0){
  return CONTROLLER_COLORS[controller]||PLOT_PALETTE[index%PLOT_PALETTE.length];
}
function markController(cell,controller){
  cell.classList.add('controller-key');
  cell.style.setProperty('--controller-color',controllerColor(controller));
  return cell;
}
function markRunStatus(cell,status){
  if(['success','error','cancelled'].includes(status))cell.classList.add('run-status-'+status);
  return cell;
}
const LIVE_PLOT_COLOR='#F4BB66';
const timelineOverlays=new Map();
const timelineSelected=new Set();
const timelineFailures=new Map();
const groupRunColors=new Map();
let inspectionSeq=0;
let analysisData=null,analysisName='',analysisSeq=0;
let timelineData=null;
let timelineName='';
let physicalLimits=null;


function showPhysicalLimits(limits){
  physicalLimits=limits;
  $('physical-wheel-diameter').textContent=limits.wheel_diameter_m.toFixed(3)+' m';
  $('physical-wheelbase').textContent=limits.wheel_separation_m.toFixed(3)+' m';
  $('physical-max-rpm').textContent=limits.wheel_max_rpm.toFixed(1)+' RPM';
  $('physical-max-linear').textContent=limits.max_linear_mps.toFixed(4)+' m/s';
  $('physical-max-angular').textContent=limits.max_angular_radps.toFixed(4)+' rad/s';
  $('physical-wheel-ramp').textContent=limits.wheel_max_rpm.toFixed(0)+
    ' RPM / '+limits.wheel_full_speed_time_s.toFixed(2)+' s';
  $('physical-wheel-accel').textContent=
    limits.max_wheel_accel_mps2.toFixed(4)+' m/s²';
  $('physical-max-linear-accel').textContent=
    limits.max_linear_accel_mps2.toFixed(4)+' m/s²';
  $('physical-max-angular-accel').textContent=
    limits.max_angular_accel_radps2.toFixed(4)+' rad/s²';
  const h=limits.wheel_half_separation_m.toFixed(3);
  const v=limits.max_wheel_mps.toFixed(4);
  $('physical-coupled-envelope').textContent=
    'Each wheel is limited to '+limits.wheel_max_rpm.toFixed(0)+
    ' RPM: |v − '+h+'ω| ≤ '+v+
    ' and |v + '+h+'ω| ≤ '+v+' m/s. '+
    'Equivalently, |v| + '+h+'|ω| ≤ '+v+' m/s.';
  const a=limits.max_wheel_accel_mps2.toFixed(4);
  $('physical-coupled-accel').textContent=
    '100 RPM in 0.25 sim-s means |Δv − '+h+'Δω| ≤ '+a+
    'Δt and |Δv + '+h+'Δω| ≤ '+a+
    'Δt (wheel speed in m/s, Δt in simulated seconds).';
  for(const id of ['desired-speed','rpp-p-regulated_linear_scaling_min_speed',
                   'rpp-p-min_approach_linear_velocity']){
    $(id).max=String(limits.max_linear_mps);
  }
  $('rpp-p-rotate_to_heading_angular_vel').max=String(limits.max_angular_radps);
  $('rpp-p-max_angular_accel').max=String(limits.max_angular_accel_radps2);
  updateTurningAllowance();
}
function updateTurningAllowance(){
  if(!physicalLimits)return;
  const v=Math.abs(num('desired-speed'));
  const remaining=physicalLimits.max_wheel_mps-v;
  const omega=Math.max(0,remaining)/physicalLimits.wheel_half_separation_m;
  $('physical-turning-allowance').textContent=
    'At requested forward speed '+fmt(v,3)+' m/s, wheel RPM allows '+
    fmt(omega,3)+' rad/s simultaneous rotation. '+
    'At v = 0, the physical maximum is '+
    fmt(physicalLimits.max_angular_radps,3)+' rad/s. '+
    'The coupled wheel limiter scales both v and ω when necessary; '+
    'a final 100 sim-Hz motor ramp also limits each wheel acceleration.';
}

async function api(path,body){
  const opts=body===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},
                                body:JSON.stringify(body)};
  const resp=await fetch(API+path,{...opts,cache:'no-store'});
  const data=await resp.json();
  if(!resp.ok)throw new Error(data.error||'HTTP '+resp.status);
  return data;
}
const fmt=(x,d=2)=>typeof x==='number'&&Number.isFinite(x)?x.toFixed(d):'—';
const num=id=>Number($(id).value);
function notify(message,error=false){
  const n=$('notice');n.textContent=message;n.hidden=false;
  n.classList.toggle('error',error);
  clearTimeout(notify.timer);
  notify.timer=setTimeout(()=>n.hidden=true,error?15000:8500);
}
async function operate(task){
  if(busy)return;
  busy=true;setButtons();
  try{await task();await refresh();}
  catch(e){notify(e.message,true);}
  finally{busy=false;setButtons();}
}
function setButtons(){
  const stack=Boolean(lastStatus?.stack_running),trial=Boolean(lastStatus?.trial_running);
  const controls={
    'save-settings':!trial&&!batchRunning,'load-settings':!trial&&!batchRunning,
    'reset-shared':!trial,'reset-rpp':!trial,
    'reset-smc_ey_1st':!trial,'reset-smc_ey_2nd':!trial,
    'reset-smc_ex_1st':!trial,'reset-smc_ex_2nd':!trial,
    'new-seed':!trial,
    'start':!stack&&!trial&&!batchRunning,
    'run':!trial&&!batchRunning&&!lastStatus?.controller_error&&
          batchEntries().length>0&&batchControllers().length>0,
    'cancel':trial||batchRunning,
    'stop':stack&&!batchRunning,'reset':!trial&&!batchRunning,
    'gz-toggle':stack,
    'rviz-toggle':stack,
    'publish-main':!trial&&!batchRunning,
    'clear-history':!trial&&!batchRunning,
  };
  for(const [id,available] of Object.entries(controls))$(id).disabled=busy||!available;
  for(const [id,label,open] of [
    ['gz-toggle','Gazebo',Boolean(lastStatus?.gazebo_gui?.running)],
    ['rviz-toggle','RViz',Boolean(lastStatus?.rviz_running)]
  ]){
    const button=$(id);
    button.setAttribute('aria-pressed',String(open));
    button.title=(open?'Close ':'Open ')+label;
  }
  // Keep RPP inputs read-only during an active trial to avoid changing
  // the visible experimental tuning without applying it to Nav2.
  if($('rpp-tuning-sections')?.children.length)updateRppEditor();
  if($('card-smc_ey_1st')?.querySelector('.smc-tab-root'))updateSmcSaturation();
}

// Exact Nav2 Jazzy RPP parameter names. The ROS default is independent of
// our lab baseline and is used only for the gray-vs-white value styling.
// Each entry: key, math symbol, ROS default, unit, one-line description,
// optional dependency, lower limit, upper limit.
const RPP_GROUPS=[
  {id:'look',title:'Lookahead',
   formula:'L = clamp(|v| · t_L, L_min, L_max)  /  fixed: L = L_fixed',
   note:'The main carrot controls steering. A separate curvature carrot only affects curvature-based speed regulation.',
   params:[
    ['desired_linear_vel','v_d',.5,'m/s','Shared target forward speed; edit in Shared settings.'],
    ['use_velocity_scaled_lookahead_dist','',false,'','Enable lookahead that scales with robot speed.'],
    ['lookahead_dist','L',.6,'m','Fixed carrot distance L, set in Shared settings.','fixed',.10,1.5],
    ['min_lookahead_dist','L_min',.3,'m','Lower clamp for speed-scaled lookahead.','adaptive',.10,1.5],
    ['max_lookahead_dist','L_max',.9,'m','Upper clamp for speed-scaled lookahead.','adaptive',.10,2.0],
    ['lookahead_time','t_L',1.5,'s','Speed-to-lookahead time multiplier.','adaptive',.10,3.0],
    ['max_robot_pose_search_dist','s_search',null,'m','Path search horizon; blank uses costmap-derived Jazzy default.',null,-1,1000],
    ['transform_tolerance','t_TF',.1,'s','Transform timing tolerance.',null,.001,5]
  ]},
  {id:'curve',title:'Curvature',
   formula:'κ = 2 y_L / L²,     R = 1 / |κ|',
   note:'The fixed curvature lookahead is separate from the steering carrot and only changes regulated speed.',
   params:[
    ['use_fixed_curvature_lookahead','',false,'','Use separate curvature lookahead.'],
    ['curvature_lookahead_dist','L_κ',.6,'m','Separate curvature lookahead distance.','fixedcurve',.01,20],
    ['interpolate_curvature_after_goal','',false,'','Extend curvature carrot beyond the path endpoint.','fixedcurve'],
    ['use_regulated_linear_velocity_scaling','',true,'','Reduce linear speed for tight turns.'],
    ['regulated_linear_scaling_min_radius','R_min',.9,'m','Radius below which curvature regulation reduces speed.','curvereg',.10,3.0],
    ['regulated_linear_scaling_min_speed','v_min,κ',.25,'m/s','Minimum curvature-regulated forward speed.','curvereg',.03,.523599]
  ]},
  {id:'cost',title:'Cost regulation',
   formula:'v_cmd = min(v_desired, v_curvature, v_cost)',
   note:'An empty obstacle costmap provides no useful obstacle-proximity slowdown. Inflation factor should match the costmap.',
   params:[
    ['use_cost_regulated_linear_velocity_scaling','',true,'','Reduce speed near inflated obstacle costs.'],
    ['cost_scaling_dist','d_cost',.6,'m','Obstacle-proximity distance for slowdown.','cost',.001,20],
    ['cost_scaling_gain','k_cost',1,'','Strength of cost speed regulation (0 to 1).','cost',0,1],
    ['inflation_cost_scaling_factor','k_inflation',3,'','Match the local costmap inflation scaling factor.','cost',.001,100]
  ]},
  {id:'heading',title:'Heading',
   formula:'|e_θ| > θ_rot  ⇒  v = 0,   |ω| ≤ ω_rot',
   note:'Rotate-to-heading and allow_reversing cannot both be enabled in Jazzy.',
   params:[
    ['use_rotate_to_heading','',true,'','Permit rotation in place to align heading.'],
    ['rotate_to_heading_angular_vel','ω_rot',1.8,'rad/s','Target angular speed for heading alignment.','rotate',.10,2.49333],
    ['rotate_to_heading_min_angle','θ_rot',.785,'rad','Heading-error threshold to start rotation.','rotate',.0174533,3.141593],
    ['max_angular_accel','α_max',3.2,'rad/s²','Angular acceleration limit for heading rotation.',null,.10,9.97331],
    ['allow_reversing','',false,'','Allow backwards path following.'],
    ['stateful','',true,'','Maintain XY goal reached state during heading correction.']
  ]},
  {id:'goal',title:'Goal approach',
   formula:'v_approach ≈ v_desired · d_remaining / d_scaling',
   note:'Final slowdown occurs near the endpoint. Cancel deceleration applies only when the action is canceled.',
   params:[
    ['min_approach_linear_velocity','v_min,goal',.05,'m/s','Lower speed floor on final approach.',null,.02,.523599],
    ['approach_velocity_scaling_dist','d_scaling',.6,'m','Path-end distance at which slowing starts.',null,.01,20],
    ['use_cancel_deceleration','',false,'','Decelerate progressively when canceling FollowPath.'],
    ['cancel_deceleration','a_cancel',3.2,'m/s²','Braking deceleration when canceling.','cancel',.01,20]
  ]},
  {id:'safety',title:'Collision',
   formula:'T_check = min(T_max, L / |v|)',
   note:'The Tracker world is obstacle-free; the collision toggle is forwarded to Nav2 but the costmap contains no obstacle observations.',
   params:[
    ['use_collision_detection','',true,'','Enable forward collision prediction.'],
    ['max_allowed_time_to_collision_up_to_carrot','T_max',1,'s','Maximum simulated forward collision-check time.','collision',.01,20]
  ]}
];
const RPP_FIELDS=RPP_GROUPS.flatMap(group=>group.params);
const RPP_DEFAULTS=Object.fromEntries(
  RPP_FIELDS.filter(p=>p[0]!=='desired_linear_vel').map(p=>[p[0],p[2]]));
let rppActiveGroup='look';
function rppInput(key){return $('rpp-p-'+key);}
function readRppForm(){
  const result={};
  for(const p of RPP_FIELDS){
    if(p[0]==='desired_linear_vel')continue;
    const input=rppInput(p[0]);
    result[p[0]]=typeof p[2]==='boolean'?input.checked:
      (p[0]==='max_robot_pose_search_dist'&&!input.value.trim()?
        null:Number(input.value));
  }
  result.lookahead_dist=num('carrot-radius');
  return result;
}
function setRppForm(cfg){
  for(const p of RPP_FIELDS){
    if(p[0]==='desired_linear_vel')continue;
    const input=rppInput(p[0]);
    const value=p[0]==='lookahead_dist'?Number($('carrot-radius').value):cfg[p[0]];
    if(typeof p[2]==='boolean')input.checked=Boolean(value);
    else input.value=value===null||value===undefined?'':String(value);
  }
  updateRppEditor();
}
function rppDependent(p){
  const c=p[5];
  if(c==='fixed')return !rppInput('use_velocity_scaled_lookahead_dist').checked;
  if(c==='adaptive')return rppInput('use_velocity_scaled_lookahead_dist').checked;
  if(c==='fixedcurve')return rppInput('use_fixed_curvature_lookahead').checked;
  if(c==='curvereg')return rppInput('use_regulated_linear_velocity_scaling').checked;
  if(c==='cost')return rppInput('use_cost_regulated_linear_velocity_scaling').checked;
  if(c==='rotate')return rppInput('use_rotate_to_heading').checked;
  if(c==='cancel')return rppInput('use_cancel_deceleration').checked;
  if(c==='collision')return rppInput('use_collision_detection').checked;
  return true;
}
function chooseRppGroup(id){
  rppActiveGroup=id;
  for(const group of RPP_GROUPS){
    $('rpp-section-'+group.id).hidden=group.id!==id;
    const b=$('rpp-group-'+group.id);
    b.classList.toggle('is-selected',group.id===id);
    b.setAttribute('aria-pressed',String(group.id===id));
  }
  const equation=$('rpp-group-equation');
  equation.dataset.formula='rpp-'+id;
  window.TrackerMath?.render(Boolean(window.katex));
  updateRppEditor();
}
function updateRppEditor(){
  if(!rppInput('lookahead_dist'))return;
  const visible=$('rpp-description').checked;
  $('card-rpp').classList.toggle('rpp-hide-descriptions',!visible);
  $('rpp-p-desired_linear_vel').value=$('desired-speed').value;
  rppInput('lookahead_dist').value=$('carrot-radius').value;
  for(const p of RPP_FIELDS){
    const row=$('rpp-row-'+p[0]),input=rppInput(p[0]);
    if(!row||!input)continue;
    const enabled=rppDependent(p);
    const shared=p[0]==='desired_linear_vel'||p[0]==='lookahead_dist';
    input.disabled=shared||!enabled||Boolean(lastStatus?.trial_running);
    const value=shared?Number(p[0]==='lookahead_dist'?
      $('carrot-radius').value:$('desired-speed').value):
      (typeof p[2]==='boolean'?input.checked:
        (p[2]===null&&input.value===''?null:Number(input.value)));
    const edited=value!==p[2];
    row.classList.toggle('rpp-is-default',!edited);
    row.classList.toggle('rpp-is-edited',edited);
    row.classList.toggle('rpp-is-inactive',!enabled);
    if(shared)row.title=p[0]==='lookahead_dist'?
      'Fixed carrot L is controlled by Shared lookahead.':
      'Reference speed is controlled by Shared velocity.';
    else row.title='';
  }
  const group=RPP_GROUPS.find(g=>g.id===rppActiveGroup);
  $('rpp-group-title').textContent=group.title;
  $('rpp-group-note').textContent=group.note;
  const v=Number($('desired-speed').value);
  const t=Number(rppInput('lookahead_time').value);
  const min=Number(rppInput('min_lookahead_dist').value);
  const max=Number(rppInput('max_lookahead_dist').value);
  const adaptive=rppInput('use_velocity_scaled_lookahead_dist').checked;
  const raw=v*t;
  const lookahead=adaptive?Math.min(Math.max(raw,min),max):
    Number(rppInput('lookahead_dist').value);
  const demo=$('rpp-live-example');
  demo.replaceChildren();
  if(rppActiveGroup==='look'){
    const label=document.createElement('strong');
    label.textContent='Live example · L = '+lookahead.toFixed(3)+' m';
    demo.append(label);
    const details=document.createElement('p');
    details.textContent=adaptive?
      'At v = '+v.toFixed(2)+' m/s, t_L = '+t.toFixed(2)+
      ' s: L_raw = '+raw.toFixed(3)+' m, clamped to ['+
      min.toFixed(2)+', '+max.toFixed(2)+'] m.':
      'Fixed lookahead mode: L = '+lookahead.toFixed(3)+' m from Shared.';
    demo.append(details);
    demo.hidden=false;
  }else demo.hidden=true;
  $('rpp-dependency-note').textContent=group.params.filter(p=>
    p[0]!=='desired_linear_vel'&&!rppDependent(p)).length+
    ' parameters inactive under current toggle settings. '+
    (rppActiveGroup==='cost'?'Local costmap inflation scaling factor: 5.0.':'');
}
function buildRppEditor(){
  const tabs=$('rpp-groups'),root=$('rpp-tuning-sections');
  const make=(tag,cls,text)=>{
    const el=document.createElement(tag);
    if(cls)el.className=cls;
    if(text!==undefined)el.textContent=text;
    return el;
  };
  for(const group of RPP_GROUPS){
    const button=make('button','btn outline small rpp-group-button',group.title);
    button.id='rpp-group-'+group.id;
    button.type='button';
    button.onclick=()=>chooseRppGroup(group.id);
    tabs.append(button);
    const section=make('section','rpp-section');
    section.id='rpp-section-'+group.id;
    section.hidden=group.id!==rppActiveGroup;
    for(const p of group.params){
      const [key,symbol,def,unit,description,dep,min,max]=p;
      const row=make('div','rpp-field');
      row.id='rpp-row-'+key;
      const labelbox=make('div','rpp-field-label');
      const label=make('label','rpp-key',key);
      label.htmlFor='rpp-p-'+key;
      labelbox.append(label);
      if(symbol)labelbox.append(make('span','rpp-symbol','('+symbol+')'));
      const desc=make('p','rpp-desc rpp-field-description',description);
      labelbox.append(desc);
      const control=make('div','rpp-control');
      const input=make('input',typeof def==='boolean'?'rpp-switch':'rpp-number');
      input.id='rpp-p-'+key;
      if(typeof def==='boolean'){
        input.type='checkbox';
        input.checked=def;
      }else{
        input.type='number';input.step='any';
        if(min!==undefined)input.min=String(min);
        if(max!==undefined)input.max=String(max);
        if(def!==null)input.value=String(def);
        if(def===null)input.placeholder='Auto (costmap)';
      }
      input.addEventListener('change',()=>{
        // Explicitly resolve the two Jazzy-incompatible modes.
        if(key==='allow_reversing'&&input.checked)
          rppInput('use_rotate_to_heading').checked=false;
        if(key==='use_rotate_to_heading'&&input.checked)
          rppInput('allow_reversing').checked=false;
        if(key==='use_fixed_curvature_lookahead'&&!input.checked)
          rppInput('interpolate_curvature_after_goal').checked=false;
        updateRppEditor();
        lastPreviewKey='';guardedPreview();
      });
      input.addEventListener('input',updateRppEditor);
      control.append(input);
      if(unit)control.append(make('small','rpp-unit',unit));
      row.append(labelbox,control);
      section.append(row);
    }
    root.append(section);
  }
  $('rpp-description').checked=false;
  $('rpp-description').onchange=updateRppEditor;
  chooseRppGroup(rppActiveGroup);
}
buildRppEditor();

/* SMC tuning reuses RPP's tab → equations → parameter-list pattern.
   Single shows the longitudinal/surface-1 channel; Coupled shows the
   lateral-heading/surface-2 channel and shared controller limits. */
const SMC_TABS={
  smc_ey_1st:{
    id:'smc_ey_1st',
    single:['k_y','eta1','phi1'],
    coupled:['lam','k_s','singular_guard','eta2','phi2'],
    saturation:{single:['eta1','phi1'],coupled:['eta2','phi2']},
    math:{single:['ey1-single','ey1-s1-rate','ey1-omega'],
      coupled:['ey1-coupled','ey1-s2-rate','ey1-guard','ey1-v']},
    symbols:{k_y:'kᵧ',eta1:'η₁',phi1:'φ₁',lam:'λ',k_s:'kₛ',
      singular_guard:'δ_D',eta2:'η₂',phi2:'φ₂'}
  },
  smc_ey_2nd:{
    id:'smc_ey_2nd',
    single:['c_y','k_d','eta1','phi1'],
    coupled:['lam','k_a','singular_guard','eta2','phi2'],
    saturation:{single:['eta1','phi1'],coupled:['eta2','phi2']},
    math:{single:['ey2-single','ey2-dey','ey2-fy','ey2-wdot'],
      coupled:['ey2-coupled','ey2-s2-rate','ey2-guard','ey2-v']},
    symbols:{c_y:'cᵧ',k_d:'k_d',eta1:'η₁',phi1:'φ₁',lam:'λ',
      k_a:'kₐ',singular_guard:'δ_D',eta2:'η₂',phi2:'φ₂'}
  },
  smc_ex_1st:{
    id:'smc_ex_1st',
    single:['k_x','eta1','phi1'],
    coupled:['lam','k_s','singular_guard','eta2','phi2'],
    saturation:{single:['eta1','phi1'],coupled:['eta2','phi2']},
    math:{single:['ex1-single','ex1-v'],coupled:['ex1-coupled','ex-omega']},
    symbols:{k_x:'kₓ',eta1:'η₁',phi1:'φ₁',lam:'λ',k_s:'kₛ',
      singular_guard:'δ_D',eta2:'η₂',phi2:'φ₂'}
  },
  smc_ex_2nd:{
    id:'smc_ex_2nd',
    single:['c_x','k_d','eta1','phi1'],
    coupled:['lam','k_a','singular_guard','eta2','phi2'],
    saturation:{single:['eta1','phi1'],coupled:['eta2','phi2']},
    math:{single:['ex2-single','ex2-v'],coupled:['ex2-coupled','ex-omega']},
    symbols:{c_x:'cₓ',k_d:'k_d',eta1:'η₁',phi1:'φ₁',lam:'λ',
      k_a:'kₐ',singular_guard:'δ_D',eta2:'η₂',phi2:'φ₂'}
  }
};
function updateSmcSaturation(){
  for(const [name,spec] of Object.entries(SMC_TABS)){
    const real=$(spec.id+'-'+'use_saturation');
    if(!real)return;
    const on=real.checked;
    for(const proxy of document.querySelectorAll('[data-smc-sat-proxy="'+name+'"]')){
      proxy.checked=on;
      proxy.disabled=Boolean(lastStatus?.trial_running);
    }
    real.disabled=Boolean(lastStatus?.trial_running);
    for(const el of $('card-'+name).querySelectorAll('.smc-sat-fields input[type="number"]')){
      el.disabled=!on||Boolean(lastStatus?.trial_running);
      el.closest('.field')?.classList.toggle('smc-sat-off',!on);
    }
  }
}
function buildSmcTabs(){
  for(const [name,spec] of Object.entries(SMC_TABS)){
    const card=$('card-'+name);
    const original=card.querySelector('.tuning-fields');
    const originalMath=card.querySelector('.math-equations');
    const idByKey=key=>spec.id+'-'+key;
    const fields=new Map();
    for(const input of original.querySelectorAll('input')){
      fields.set(input.id,input.closest('.field')||input.closest('.tuning-check'));
    }
    const real=fields.get(idByKey('use_saturation'));
    if(!real)throw new Error('Missing SMC saturation toggle: '+name);
    const root=document.createElement('div');
    root.className='smc-tab-root tuning-fields';
    const nav=document.createElement('nav');
    nav.className='smc-param-tabs';
    nav.setAttribute('aria-label',name+' parameter categories');
    const sections=[];
    for(const tab of ['single','coupled']){
      const button=document.createElement('button');
      button.type='button';
      button.className='btn outline smc-tab-button'+(tab==='single'?' is-selected':'');
      button.textContent=tab==='single'?'s₁':'s₂';
      button.title=tab==='single'?(name.startsWith('smc_ey_')?'Lateral surface':'Longitudinal surface'):'Coupled surface';
      button.setAttribute('aria-pressed',String(tab==='single'));
      button.dataset.smcTab=name+'-'+tab;
      nav.append(button);
      const section=document.createElement('section');
      section.className='smc-tab-panel';
      section.dataset.smcPanel=name+'-'+tab;
      section.hidden=tab!=='single';
      const equations=document.createElement('div');
      equations.className='math-equations smc-tab-equations';
      for(const key of spec.math[tab]){
        const equation=document.createElement('div');
        equation.className='math-eq';
        equation.dataset.formula=key;
        equations.append(equation);
      }
      const guide=document.createElement('aside');
      guide.className='smc-equation-guide';
      const title=document.createElement('h3');
      title.textContent='Control law';
      guide.append(title,equations);
      section.append(guide);
      const pane=document.createElement('div');
      pane.className='smc-parameter-pane';
      const paneTitle=document.createElement('h3');
      paneTitle.textContent='Parameters';
      pane.append(paneTitle);
      const regular=document.createElement('div');
      regular.className='smc-tuning-params';
      const saturated=document.createElement('div');
      saturated.className='smc-tuning-params smc-sat-fields';
      for(const key of spec[tab]){
        const field=fields.get(idByKey(key));
        if(!field)throw new Error('SMC parameter not found: '+idByKey(key));
        const label=field.querySelector('label');
        if(label&&spec.symbols[key]){
          const symbol=document.createElement('span');
          symbol.className='smc-param-symbol';
          const mathSymbol=spec.symbols[key];
          if(mathSymbol.includes('_')){
            const [base,index]=mathSymbol.split('_');
            const sub=document.createElement('sub');
            sub.textContent=index;
            symbol.append('(',base,sub,')');
          }else symbol.textContent='('+mathSymbol+')';
          label.append(' ',symbol);
        }
        if(spec.saturation[tab].includes(key))saturated.append(field);
        else regular.append(field);
      }
      pane.append(regular);
      const satBlock=document.createElement('div');
      satBlock.className='smc-saturation-block';
      const satToggle=tab==='single'?real:real.cloneNode(true);
      if(tab==='coupled'){
        const proxy=satToggle.querySelector('input');
        proxy.id='';
        proxy.dataset.smcSatProxy=name;
        proxy.addEventListener('change',()=>{
          const checkbox=real.querySelector('input');
          checkbox.checked=proxy.checked;
          updateSmcSaturation();
          lastPreviewKey='';guardedPreview();
        });
      }
      satBlock.append(satToggle,saturated);
      pane.append(satBlock);
      section.append(pane);
      root.append(section);
      sections.push({tab,button,section});
      button.onclick=()=>{
        for(const item of sections){
          const selected=item.tab===tab;
          item.section.hidden=!selected;
          item.button.classList.toggle('is-selected',selected);
          item.button.setAttribute('aria-pressed',String(selected));
        }
        window.TrackerMath?.render(Boolean(window.katex));
      };
    }
    const realCheckbox=real.querySelector('input');
    realCheckbox.addEventListener('change',updateSmcSaturation);
    root.prepend(nav);
    originalMath.remove();
    original.replaceWith(root);
  }
  updateSmcSaturation();
  window.TrackerMath?.render(Boolean(window.katex));
}
buildSmcTabs();

const physicalSMCLimits=()=>({
  max_angular_cmd:physicalLimits?.max_angular_radps??2.4933275,
  max_linear_accel:physicalLimits?.max_linear_accel_mps2??2.0943951,
  max_angular_accel:physicalLimits?.max_angular_accel_radps2??9.973310,
});
const exControllerKeys={
  smc_ey_1st:['lam','k_y','k_s','eta1','phi1','eta2','phi2','singular_guard'],
  smc_ey_2nd:['c_y','lam','k_d','k_a','eta1','phi1','eta2','phi2','singular_guard'],
  smc_ex_1st:['lam','k_x','k_s','eta1','phi1','eta2','phi2',
    'singular_guard'],
  smc_ex_2nd:['c_x','lam','k_d','k_a','eta1','phi1','eta2','phi2',
    'singular_guard']
};
function readExSMC(name){
  const out=Object.fromEntries(exControllerKeys[name].map(key=>[
    key,num(name+'-'+key)]));
  out.use_saturation=$(name+'-use_saturation').checked;
  if(name==='smc_ey_1st')out.ignore_singularity=true;
  return {...out,...physicalSMCLimits()};
}
function setExSMC(name,config){
  for(const [key,value] of Object.entries(config)){
    const control=$(name+'-'+key);
    if(!control)continue;
    if(key==='use_saturation')control.checked=value;
    else control.value=value;
  }
}
function readForm(){
  if(!settings)return null;
  return {
    path:$('path-kind').value,
    controller:$('controller-select').value,
    spawn_mode:$('spawn-mode').value,
    progress:num('start-progress'),
    lateral_m:num('lateral-offset'),heading_deg:num('heading-error'),
    seed:num('seed'),random_lateral_m:num('random-lateral'),
    random_heading_deg:num('random-heading'),
    pose:{x:num('pose-x'),y:num('pose-y'),yaw_deg:num('pose-yaw')},
    pose_presets:structuredClone(posePresets),
    shared:{
      desired_speed_mps:num('desired-speed'),
      max_sim_duration_s:num('max-duration'),
      goal_xy_tolerance_m:num('goal-xy'),
      goal_yaw_tolerance_deg:num('goal-yaw'),
      progress_radius_m:num('progress-radius'),
      progress_timeout_sim_s:num('progress-timeout'),
      lookahead_radius_m:num('carrot-radius'),
      curvature_window_m:num('curvature-window')
    },
    heading_smc:{
      initial_enabled:$('heading-initial-enabled').checked,
      initial_tolerance_deg:num('heading-initial-tolerance'),
      terminal_enabled:$('heading-terminal-enabled').checked,
      initial_gain:num('heading-initial-gain'),
      terminal_gain:num('heading-terminal-gain'),
      initial_boundary_rad:num('heading-initial-boundary'),
      terminal_boundary_rad:num('heading-terminal-boundary'),
      initial_switch_radps:num('heading-initial-switch'),
      terminal_switch_radps:num('heading-terminal-switch')
    },
    rpp:readRppForm(),
    smc_ey_1st:readExSMC('smc_ey_1st'),
    smc_ey_2nd:readExSMC('smc_ey_2nd'),
    smc_ex_1st:readExSMC('smc_ex_1st'),
    smc_ex_2nd:readExSMC('smc_ex_2nd')
  };
}
function setForm(x,{mergeBrowserPresets=false}={}){
  // First startup imports legacy browser poses; Load YAML replaces them.
  posePresets=mergeBrowserPresets?
    mergeSavedPoses(x.pose_presets||{},posePresets):
    structuredClone(x.pose_presets||{});
  saveStoredPoses();
  refreshPosePresets();
  settings=structuredClone({...x,pose_presets:posePresets});
  const shared=x.shared,rpp=x.rpp;
  const fields={
    'path-kind':x.path,'controller-select':x.controller,
    'spawn-mode':'manual','start-progress':x.progress,
    'lateral-offset':x.lateral_m,'heading-error':x.heading_deg,
    'seed':x.seed,'random-lateral':x.random_lateral_m,
    'random-heading':x.random_heading_deg,
    'pose-x':x.spawn_mode==='manual'?x.pose.x:0,
    'pose-y':x.spawn_mode==='manual'?x.pose.y:.4,
    'pose-yaw':x.spawn_mode==='manual'?x.pose.yaw_deg:12,
    'desired-speed':shared.desired_speed_mps,
    'max-duration':shared.max_sim_duration_s,
    'goal-xy':shared.goal_xy_tolerance_m,
    'goal-yaw':shared.goal_yaw_tolerance_deg,
    'progress-radius':shared.progress_radius_m,
    'progress-timeout':shared.progress_timeout_sim_s,
    'carrot-radius':shared.lookahead_radius_m,
    'curvature-window':shared.curvature_window_m,
    'heading-initial-gain':x.heading_smc.initial_gain,
    'heading-initial-tolerance':x.heading_smc.initial_tolerance_deg,
    'heading-terminal-gain':x.heading_smc.terminal_gain,
    'heading-initial-boundary':x.heading_smc.initial_boundary_rad,
    'heading-terminal-boundary':x.heading_smc.terminal_boundary_rad,
    'heading-initial-switch':x.heading_smc.initial_switch_radps,
    'heading-terminal-switch':x.heading_smc.terminal_switch_radps,

  };
  for(const [id,v] of Object.entries(fields))$(id).value=v;
  $('heading-initial-enabled').checked=x.heading_smc.initial_enabled;
  $('heading-terminal-enabled').checked=x.heading_smc.terminal_enabled;
  updateHeadingSmc();
  setRppForm(rpp);
  setExSMC('smc_ey_1st',x.smc_ey_1st);
  setExSMC('smc_ey_2nd',x.smc_ey_2nd);
  setExSMC('smc_ex_1st',x.smc_ex_1st);
  setExSMC('smc_ex_2nd',x.smc_ex_2nd);
  updateSmcSaturation();
  window.TrackerMath?.refresh();
  updateTurningAllowance();
  spawnVisible();
  const matching=document.querySelector('.controller-run-check[value="'+x.controller+'"]');
  if(initializing){
    for(const check of document.querySelectorAll('.controller-run-check'))
      check.checked=check===matching;
  }else if(matching){
    matching.checked=true;
  }
  highlightActiveController();
  if(typeof updateBatchSelectionCount==='function'&&typeof posePresets!=='undefined'&&posePresets)
    updateBatchSelectionCount();
}
function updateHeadingSmc(){
  for(const phase of ['initial','terminal']){
    const enabled=$('heading-'+phase+'-enabled').checked;
    const card=$('heading-'+phase+'-enabled').closest('.heading-smc-card');
    card.classList.toggle('is-disabled',!enabled);
    for(const input of card.querySelectorAll('input[type="number"]'))
      input.disabled=!enabled||Boolean(lastStatus?.trial_running);
  }
}
for(const phase of ['initial','terminal']){
  $('heading-'+phase+'-enabled').addEventListener('change',()=>{
    updateHeadingSmc();lastPreviewKey='';guardedPreview();
  });
}
function highlightActiveController(){
  const selected=$('controller-select').value;
  for(const name of ['rpp','smc_ey_1st','smc_ey_2nd','smc_ex_1st','smc_ex_2nd']){
    const card=$('card-'+name);
    card.hidden=false;
    card.classList.toggle('is-active',selected.toLowerCase()===name);
    card.classList.toggle('is-inactive',false);
  }
  for(const check of document.querySelectorAll('.controller-run-check')){
    check.closest('label')?.classList.toggle('is-selected',check.checked);
    check.closest('label')?.classList.toggle('is-primary',check.value===selected);
  }
}

function spawnVisible(){
  // Setup presents only explicit X/Y/theta; keep old config keys for migration.
  $('spawn-mode').value='manual';
  $('relative-fields').hidden=true;
  $('random-fields').hidden=true;
  $('manual-fields').hidden=false;
}
let mapTool='place',mapGesture=null;
function setMapTool(tool,apply=true){
  mapTool=tool;
  const button=$('map-place');
  button.classList.toggle('is-selected',tool==='place');
  button.setAttribute('aria-pressed',String(tool==='place'));
  const graph=$('tracker-map');
  if(apply&&graph._fullLayout)window.Plotly.relayout(graph,{dragmode:tool==='place'?false:tool});
}
function draw(){
  const graph=$('tracker-map'),pts=preview?.points||[],trace=live?.trace||[];
  const data=[];
  if(pts.length){
    data.push({type:'scatter',mode:'lines+markers',name:'Reference path',
      x:pts.map(p=>p[0]),y:pts.map(p=>p[1]),line:{color:'#42d0c2',width:1.5},
      marker:{size:3,color:'#a5f3e5'}});
    data.push({type:'scatter',mode:'markers',showlegend:false,hoverinfo:'skip',
      x:[pts[0][0],pts.at(-1)[0]],y:[pts[0][1],pts.at(-1)[1]],
      marker:{size:8,color:['#67e4cb','#e6f2fc']}});
  }
  if(trace.length)data.push({type:'scatter',mode:'lines',name:'Robot trajectory',
    x:trace.map(p=>p.x),y:trace.map(p=>p.y),line:{color:'#f4bb66',width:1.75}});
  const pose=(p,yaw,color,name)=>{
    if(!p||![p.x,p.y,yaw].every(Number.isFinite))return;
    data.push({type:'scatter',mode:'markers+lines',name,
      x:[p.x,p.x+.35*Math.cos(yaw)],y:[p.y,p.y+.35*Math.sin(yaw)],
      line:{color,width:1.5},marker:{size:[9,0],color}});
  };
  if(preview?.pose)pose(preview.pose,preview.pose.yaw_deg*Math.PI/180,'#7da9ff','Start pose');
  if(live?.last_truth)pose(live.last_truth,live.last_truth.yaw,'#f4bb66','Robot');
  renderPlot(graph,data,{...plotLayout('X (m)','Y (m)',true),
    dragmode:mapTool==='place'?false:mapTool});
}
async function refreshPreview(){
  const x=readForm();if(!x)return;
  const key=JSON.stringify(x);
  if(key===lastPreviewKey)return;
  const sequence=++previewSequence;
  const response=await api('/preview',x);
  if(sequence!==previewSequence)return;
  preview=response;lastPreviewKey=key;
  const p=response.pose;
  $('pose-label').textContent=
    'Resolved initial pose: x '+fmt(p.x,3)+' m · y '+fmt(p.y,3)+
    ' m · yaw '+fmt(p.yaw_deg,1)+'° · '+response.points.length+
    ' reference waypoints (≤ 0.05 m spacing).';
  draw();
}
function guardedPreview(){
  clearTimeout(guardedPreview.timer);
  guardedPreview.timer=setTimeout(async()=>{
    try{await refreshPreview();}
    catch(e){$('pose-label').textContent=e.message;}
  },100);
}
// Native Plotly SVG scatter renderer for every Tracker plot.
const plotStates=new Map(),timeGroups=new Map(),syncedRanges=new Map(),linkingGroups=new Set();
let revisionCounter=0;
function plotState(id){
  if(!plotStates.has(id))plotStates.set(id,{revision:++revisionCounter,last:null});
  return plotStates.get(id);
}
function resetPlotViews(prefix){
  for(const [id,state] of plotStates)if(id.startsWith(prefix)){
    state.revision=++revisionCounter;state.last=null;
  }
  if(prefix==='plot-')syncedRanges.delete('comparison');
  if(prefix==='analysis-')syncedRanges.delete('analysis');
}
function plotLayout(xLabel,yLabel,xy=false){
  const axis=title=>({title:{text:title,font:{size:10}},tickfont:{size:9},
    gridcolor:'#344457',zeroline:true,zerolinecolor:'#91a6b5',zerolinewidth:1,
    showline:true,linecolor:'#516b7b',automargin:true,showspikes:true,
    spikecolor:'#849daa',spikethickness:1,spikemode:'across',spikesnap:'cursor',autorange:true});
  const xaxis=axis(xLabel),yaxis=axis(yLabel);
  // All Tracker plots, including XY maps, permit independent X/Y zoom.
  // The plotted geometry stays in physical metres, but the viewport is
  // never forced to 1:1; Plotly box zoom and wheel zoom work freely.
  xaxis.fixedrange=false;yaxis.fixedrange=false;
  xaxis.constrain='range';yaxis.constrain='range';
  return {autosize:true,margin:{l:48,r:12,t:42,b:36},
    paper_bgcolor:'rgba(0,0,0,0)',plot_bgcolor:'#101d2a',
    font:{family:'Inter, system-ui, sans-serif',size:10,color:'#edf5fa'},xaxis,yaxis,
    hovermode:xy?'closest':'x unified',dragmode:'zoom',
    hoverlabel:{bgcolor:'#1f2d3c',bordercolor:'#344457',font:{color:'#edf5fa',size:11}},
    legend:{orientation:'h',x:0,y:1.02,yanchor:'bottom',font:{size:10}},showlegend:true};
}
// The trajectory inspector is a metric map: one metre must have the same
// pixel length and grid interval on both axes, including after zoom/pan.
function squareTrajectoryLayout(layout){
  layout.yaxis.scaleanchor='x';
  layout.yaxis.scaleratio=1;
  layout.xaxis.tick0=layout.yaxis.tick0=0;
  layout.xaxis.dtick=layout.yaxis.dtick=plotState('timeline-map').gridStep||1;
  return layout;
}
function syncTrajectoryGrid(graph){
  if(graph.id!=='timeline-map'||!graph._fullLayout)return;
  const xa=graph._fullLayout.xaxis,ya=graph._fullLayout.yaxis;
  if(!xa?.range||!ya?.range)return;
  const span=Math.max(Math.abs(xa.range[1]-xa.range[0]),
                      Math.abs(ya.range[1]-ya.range[0]));
  if(!(span>0&&Number.isFinite(span)))return;
  // Denser shared metric ticks (~18-36 intervals across the larger span).
  // Snap down to a 1/2/5 interval, so zooming reveals finer square cells.
  const rough=span/18,power=10**Math.floor(Math.log10(rough));
  const ratio=rough/power;
  const step=(ratio>=5?5:ratio>=2?2:1)*power;
  const state=plotState(graph.id);
  if(state.gridStep===step&&graph.layout?.xaxis?.dtick===step&&
     graph.layout?.yaxis?.dtick===step)return;
  state.gridStep=step;
  return window.Plotly.relayout(graph,{'xaxis.dtick':step,'yaxis.dtick':step});
}
function visiblePlot(graph){return !graph.closest('.tracker-view[hidden]');}
function linked(group){return group&&Boolean($(group==='comparison'?'link-comparison-time':'link-analysis-time')?.checked);}
function syncTimeRange(graph,group,event){
  if(!linked(group)||linkingGroups.has(group))return;
  const range=event['xaxis.range']||
    (event['xaxis.range[0]']!==undefined&&event['xaxis.range[1]']!==undefined?
      [event['xaxis.range[0]'],event['xaxis.range[1]']]:null);
  const fit=event['xaxis.autorange']===true;
  if(!range&&!fit)return;
  if(fit)syncedRanges.delete(group);else syncedRanges.set(group,range.slice());
  linkingGroups.add(group);
  const updates=[];
  for(const [id,targetGroup] of timeGroups){
    if(targetGroup!==group||id===graph.id)continue;
    const target=$(id);if(!target?._fullLayout||!visiblePlot(target))continue;
    updates.push(window.Plotly.relayout(target,fit?{'xaxis.autorange':true}:{'xaxis.range':range,'xaxis.autorange':false}));
  }
  Promise.allSettled(updates).finally(()=>linkingGroups.delete(group));
}
function refreshManifolds(graph,state){
  if(!state.slopes?.length||state.updatingGuides||!graph._fullLayout)return;
  const range=graph._fullLayout.xaxis.range;
  if(!range?.every(Number.isFinite))return;
  const updates={};
  for(const item of state.slopes){
    const y0=item.slope*range[0]+item.intercept,y1=item.slope*range[1]+item.intercept;
    const shape=graph.layout.shapes?.[item.index];
    if(shape?.y0!==y0||shape?.y1!==y1){
      updates['shapes['+item.index+'].y0']=y0;updates['shapes['+item.index+'].y1']=y1;
    }
  }
  if(!Object.keys(updates).length)return;
  state.updatingGuides=true;
  Promise.resolve(window.Plotly.relayout(graph,updates)).catch(console.error)
    .finally(()=>state.updatingGuides=false);
}
function renderPlot(graph,data,layout,options={}){
  if(!graph||!visiblePlot(graph))return;
  const P=window.Plotly;
  if(!P){graph.textContent='Local Plotly bundle unavailable. Pull and restart Nav2 Lab.';return;}
  const state=plotState(graph.id);
  layout.uirevision=String(state.revision);
  // Observe the actual container, not just browser-window resize. Grid
  // changes, tab switches and sidebar changes must refit Plotly's canvas.
  if(!state.resizeObserver&&typeof ResizeObserver!=='undefined'){
    state.resizeObserver=new ResizeObserver(()=>{
      if(!visiblePlot(graph)||!graph._fullLayout||state.resizeQueued)return;
      state.resizeQueued=true;
      requestAnimationFrame(()=>{
        state.resizeQueued=false;
        if(!visiblePlot(graph)||!graph._fullLayout)return;
        const w=graph.clientWidth,h=graph.clientHeight;
        if(w>0&&h>0&&(w!==Math.round(graph._fullLayout.width)||h!==Math.round(graph._fullLayout.height)))
          Promise.resolve(P.Plots.resize(graph)).catch(()=>{});
      });
    });
    state.resizeObserver.observe(graph);
  }
  if(options.timeGroup)timeGroups.set(graph.id,options.timeGroup);
  const range=linked(options.timeGroup)&&syncedRanges.get(options.timeGroup);
  if(range)layout.xaxis={...layout.xaxis,range:range.slice(),autorange:false};
  const key=JSON.stringify([data,layout]);
  if(state.last===key&&!state.running)return;
  state.pending={data,layout,options,key};
  if(state.running)return;
  const renderNext=()=>{
    const next=state.pending;state.pending=null;
    if(!next||!visiblePlot(graph))return;
    state.running=true;state.slopes=next.options.slopes||[];
    Promise.resolve(P.react(graph,next.data,next.layout,{responsive:true,displaylogo:false,
      displayModeBar:true,scrollZoom:true,doubleClick:'reset+autosize',
      modeBarButtonsToRemove:['select2d','lasso2d'],
      toImageButtonOptions:{format:'png',filename:'tracker-'+graph.id,scale:2}}))
      .then(()=>{
        state.last=next.key;
        if(!state.events){
          graph.on('plotly_relayout',event=>{
            if(graph.id==='tracker-map'&&Object.hasOwn(event,'dragmode'))
              setMapTool(event.dragmode===false?'place':event.dragmode,false);
            syncTimeRange(graph,timeGroups.get(graph.id),event);
            if(graph.id==='timeline-map')syncTrajectoryGrid(graph);
            if('xaxis.range' in event||'xaxis.range[0]' in event||
               'xaxis.range[1]' in event||'xaxis.autorange' in event)refreshManifolds(graph,state);
          });state.events=true;
        }
        refreshManifolds(graph,state);
        if(graph.id==='timeline-map')syncTrajectoryGrid(graph);
      }).catch(error=>{state.last=null;console.error('Tracker Plotly:',graph.id,error);})
      .finally(()=>{state.running=false;if(state.pending)renderNext();});
  };renderNext();
}
function renderMultiLineChart(graph,series,yLabel,guideLines=[],options={}){
  if(!graph)return;
  const valid=series.map(line=>({...line,points:(line.points||[]).filter(p=>
    Number.isFinite(p.t)&&(Number.isFinite(p.y)||p.y===null))})).filter(l=>l.points.some(p=>Number.isFinite(p.y)));
  const all=valid.flatMap(l=>l.points).filter(p=>Number.isFinite(p.y));
  const xLabel=options.xLabel||'Time (s)',layout=plotLayout(xLabel,yLabel);
  layout.hovermode=options.phase?'closest':'x unified';
  if(options.phase){
    // Square drawing area inside the square container: both axes remain
    // independently scalable because their physical units differ.
    layout.margin={l:48,r:12,t:36,b:24};
    layout.legend={orientation:'h',x:0,y:1.02,yanchor:'bottom',font:{size:9}};
  }
  const shapes=[],slopes=[],xmax=Math.max(.01,...all.map(p=>Math.abs(p.t)));
  const initialX=options.phase?[-1.1*xmax,1.1*xmax]:[0,Math.max(1,xmax)];
  const guideStyle=boundary=>({color:boundary?'#f3c779':'#65d9c9',width:1,dash:boundary?'dot':'dash'});
  // A translucent tolerance region, independent of curve colors and zoom.
  const band=options.toleranceBand;
  if(Array.isArray(band)&&band.length===2&&band.every(Number.isFinite)&&band[0]<band[1])
    shapes.push({type:'rect',xref:'paper',x0:0,x1:1,yref:'y',
      y0:band[0],y1:band[1],line:{width:0},fillcolor:'rgba(75,216,177,0.10)',layer:'below'});
  for(const value of guideLines)if(Number.isFinite(value))shapes.push({
    type:'line',xref:'paper',x0:0,x1:1,yref:'y',y0:value,y1:value,line:guideStyle(true),layer:'below'});
  for(const guide of options.manifolds||[]){
    if(Number.isFinite(guide.vertical))shapes.push({type:'line',xref:'x',x0:guide.vertical,x1:guide.vertical,
      yref:'paper',y0:0,y1:1,line:guideStyle(guide.boundary),layer:'below'});
    else if(Number.isFinite(guide.slope)){
      const intercept=guide.intercept||0;
      slopes.push({index:shapes.length,slope:guide.slope,intercept});
      shapes.push({type:'line',xref:'paper',x0:0,x1:1,yref:'y',
        y0:guide.slope*initialX[0]+intercept,y1:guide.slope*initialX[1]+intercept,
        line:guideStyle(guide.boundary),layer:'below'});
    }
  }
  layout.shapes=shapes;
  if(!all.length)layout.annotations=[{xref:'paper',yref:'paper',x:.5,y:.5,
    text:options.empty||'No saved telemetry selected',showarrow:false,font:{size:11,color:'#9bb7c7'}}];
  const traces=[];
  for(const [i,line] of valid.entries()){
    const color=line.color||'#55C9F6',name=line.name||yLabel,uid=graph.id+'-'+i+'-'+name;
    traces.push({type:'scatter',mode:line.points.filter(p=>Number.isFinite(p.y)).length===1?'markers':'lines',uid,name,legendgroup:uid,
      x:line.points.map(p=>p.t),y:line.points.map(p=>p.y),connectgaps:false,
      line:{color,width:1.2},hovertemplate:xLabel+' %{x:.4g}<br>'+yLabel+' %{y:.4g}<extra>%{fullData.name}</extra>'});
    if(options.phase){
      const finite=line.points.filter(p=>Number.isFinite(p.y)),a=finite[0],b=finite.at(-1);
      traces.push({type:'scatter',mode:'markers',name,legendgroup:uid,showlegend:false,
        x:[a.t,b.t],y:[a.y,b.y],marker:{color,size:7,symbol:['circle-open','circle']},
        text:['Start','End'],hovertemplate:'%{text}<br>%{x:.4g}, %{y:.4g}<extra>%{fullData.name}</extra>'});
    }
  }
  renderPlot(graph,traces,layout,{slopes,timeGroup:options.phase?null:graph.id.startsWith('plot-')?'comparison':'analysis'});
}
function sharedErrorTolerance(key){
  const epsilon=key==='etheta'?num('goal-yaw')*Math.PI/180:num('goal-xy');
  return Number.isFinite(epsilon)&&epsilon>0?[-epsilon,epsilon]:[];
}
function renderErrorOverlays(){
  for(const [key,label] of [
    ['cross-track','Cross-track error (m)'],['ex','eₓ (m)'],
    ['ey','eᵧ (m)'],['etheta','eθ (rad)']]){
    // Cross-track points are the independent GT signed path error stream
    // used by full-run RMSE/ISE, not the carrot-relative e_y telemetry.
    const series=[...plotRuns.values()].map(run=>({
      color:run.color,name:compactRunLabel(run.name,run),
      points:key==='cross-track'?
        (run.points||[]).map(p=>({t:p.t,y:p.e})):
        (run.errors||[]).map(p=>({t:p.t,y:p[key]}))
    }));
    const band=sharedErrorTolerance(key);
    renderMultiLineChart($('plot-'+key),series,label,band,
      {toleranceBand:band,empty:key==='cross-track'?'No saved cross-track samples selected':undefined});
  }
}
function renderChart(skipComparison=false){
  const paths=new Set(),poses=new Set();
  for(const run of plotRuns.values()){
    if(run.path)paths.add(run.path);
    if(run.start_pose)poses.add(JSON.stringify(run.start_pose));
  }
  const cautions=[];
  if(paths.size>1)cautions.push('different paths');
  if(poses.size>1)cautions.push('different start poses');
  $('plot-status').hidden=!cautions.length;
  $('plot-status').textContent=cautions.length?cautions.join(' · '):'';
  renderErrorOverlays();
  if(!skipComparison)refreshCommonComparison();
}
async function refreshCommonComparison(){
  const selected=[...plotRuns].filter(([,run])=>run.points?.length>=2).map(([name])=>name).sort();
  const tolerance=num('goal-xy');
  const key=JSON.stringify([selected,tolerance]);
  if(comparisonKey===key)return;
  comparisonKey=key;
  const request=++comparisonRequest;
  const view=$('common-rmse');view.replaceChildren();
  if(!selected.length){
    view.textContent='Choose a pose–path group above.';
    return;
  }
  view.textContent='Calculating full-run metrics…';
  try{
    const query=selected.map(n=>'name='+encodeURIComponent(n)).join('&')+
      '&tolerance_m='+encodeURIComponent(tolerance.toFixed(2));
    const response=await api('/history/comparison?'+query);
    if(request!==comparisonRequest)return;
    view.replaceChildren();
    const scroll=document.createElement('div');
    scroll.className='comparison-table-scroll';
    const table=document.createElement('table');
    table.className='comparison-table';
    const head=document.createElement('thead');
    const top=document.createElement('tr');
    const column=(text,span=1,rowSpan=1)=>{
      const th=document.createElement('th');
      th.textContent=text;th.colSpan=span;th.rowSpan=rowSpan;top.append(th);
    };
    column('Controller',1,2);column('Path',1,2);column('Pose',1,2);
    column('Cross-track',3,1);column('Heading',3,1);
    column('Init (s)',1,2);column('Track (s)',1,2);
    column('Term (s)',1,2);column('Total (s)',1,2);column('Status',1,2);
    head.append(top);
    const units=document.createElement('tr');
    for(const title of [
      'RMSE (m)','ISE (m²·s)','Settle (s)',
      'RMSE (°)','ISE (rad²·s)','Settle (s)']){
      const th=document.createElement('th');th.textContent=title;units.append(th);
    }
    head.append(units);table.append(head);
    const body=document.createElement('tbody');
    for(const metric of response.runs){
      const row=document.createElement('tr');
      const color=groupRunColors.get(metric.name)||plotRuns.get(metric.name)?.color;
      if(color)row.style.borderLeft='3px solid '+color;
      const label=controllerDisplayName(metric.controller);
      const pose=metric.initial_pose_label||
        (metric.start_pose?[
          fmt(metric.start_pose.x,2),fmt(metric.start_pose.y,2),
          fmt(metric.start_pose.yaw_deg,1)+'°'].join('/'):'—');
      const recordedHeading=Number.isFinite(metric.heading_rmse_deg);
      const formatSettle=(value,hasData=true)=>!hasData?'—':
        value==null?'Not settled':fmt(value,2);
      const values=[
        label,SHORT_PATHS[metric.path]||metric.path||'—',pose,
        fmt(metric.rmse_m,4),fmt(metric.ise_m2_s,5),
        formatSettle(metric.settling_sim_s),
        fmt(metric.heading_rmse_deg,3),
        fmt(metric.heading_ise_rad2_s,5),
        formatSettle(metric.heading_settling_sim_s,recordedHeading),
        fmt(metric.initial_heading_sim_s,2),fmt(metric.follow_path_sim_s,2),
        fmt(metric.terminal_heading_sim_s,2),fmt(metric.duration_sim_s,2),
        metric.status||'—',
      ];
      for(const [index,value] of values.entries()){
        const td=document.createElement('td');
        td.textContent=value;
        if(index===0)markController(td,metric.controller);
        if(index===values.length-1)markRunStatus(td,metric.status);
        row.append(td);
      }
      row.title=compactRunLabel(metric.name,metric,
        {pose:metric.initial_pose_label});
      body.append(row);
    }
    table.append(body);scroll.append(table);view.append(scroll);
    const note=document.createElement('p');note.className='fineprint';
    note.textContent='RMSE/ISE use full simulated run samples, including enabled '+
      'SMC heading phases. Cross-track settling uses Shared XY tolerance ±'+
      tolerance.toFixed(2)+' m. Heading settling uses each saved run’s '+
      'heading tolerance and path-tangent error; missing legacy heading '+
      'samples display —.';
    view.append(note);
    if(!response.same_path||!response.same_start_pose){
      const caution=document.createElement('p');
      caution.className='fineprint';
      caution.textContent='Runs have different paths or initial poses; '+
        'compare task difficulty as well as raw errors.';
      view.append(caution);
    }
  }catch(e){
    if(request===comparisonRequest)
      view.textContent='Comparison unavailable: '+e.message;
  }
}
function drawTimeline(){
  const graph=$('timeline-map'),layout=squareTrajectoryLayout(plotLayout('X (m)','Y (m)',true)),traces=[];
  const selected=[...timelineSelected].filter(id=>timelineOverlays.get(id)?.frames?.length);
  if(!selected.length){
    $('timeline-time').textContent='— s';
    layout.annotations=[{xref:'paper',yref:'paper',x:.5,y:.5,
      text:activeBatchGroup?'No recorded trajectory samples in this group':'Select a saved pose–path group',
      showarrow:false,font:{size:11,color:'#9bb7c7'}}];
    renderPlot(graph,traces,layout);return;
  }
  const focus=selected.includes(timelineName)?timelineName:selected[0],focusData=timelineOverlays.get(focus),frames=focusData.frames;
  const index=Math.min(Math.max(0,Number($('timeline-slider').value)||0),frames.length-1);
  const frame=frames[index],currentTime=frame.t;
  const selectedData=selected.map(id=>timelineOverlays.get(id));
  const allPoints=selectedData.flatMap(data=>data.reference?.points||[]);
  const allFrames=selectedData.flatMap(data=>data.frames||[]);
  const path=focusData.reference?.points||[];
  if(path.length)traces.push({type:'scatter',mode:'lines',name:'Reference',
    x:path.map(p=>p[0]),y:path.map(p=>p[1]),line:{color:'#849daa',width:.9,dash:'dash'}});
  const world=window.TrackerTimelineGeometry.geometry(allPoints,allFrames);
  traces.push({type:'scatter',mode:'markers',showlegend:false,hoverinfo:'skip',
    x:[world.visible.minX,world.visible.maxX],y:[world.visible.minY,world.visible.maxY],marker:{opacity:0,size:1}});
  for(const name of selected){
    const data=timelineOverlays.get(name),color=groupRunColors.get(name)||plotRuns.get(name)?.color||'#55C9F6';
    const prior=data.frames.filter(f=>f.t<=currentTime),label=compactRunLabel(name,{controller:data.controller}),isFocus=name===focus;
    traces.push({type:'scatter',mode:prior.length===1?'markers':'lines',uid:name+'-track',name:label,legendgroup:name,
      x:prior.map(f=>f.x),y:prior.map(f=>f.y),customdata:prior.map(f=>f.t),
      line:{color,width:isFocus?1.55:1.15},hovertemplate:'t %{customdata:.2f} s<br>X %{x:.3f} m<br>Y %{y:.3f} m<extra>%{fullData.name}</extra>'});
    const current=prior.at(-1),ref=current?.ref||{},robot=current?[current.x,current.y]:[null,null];
    const carrot=Number.isFinite(ref.x)&&Number.isFinite(ref.y)?[ref.x,ref.y]:[null,null];
    traces.push({type:'scatter',mode:'lines+markers',uid:name+'-carrot',name:label,legendgroup:name,showlegend:false,
      x:[robot[0],carrot[0]],y:[robot[1],carrot[1]],line:{color,width:1,dash:'dot'},
      marker:{size:[0,7],symbol:['circle','circle-open'],color},
      hovertemplate:'Carrot X %{x:.3f} m<br>Y %{y:.3f} m<extra>%{fullData.name}</extra>'});
    traces.push({type:'scatter',mode:'markers+lines',uid:name+'-robot',name:label,legendgroup:name,showlegend:false,
      x:[robot[0],current?current.x+.25*Math.cos(current.yaw):null],
      y:[robot[1],current?current.y+.25*Math.sin(current.yaw):null],
      marker:{color,size:[isFocus?10:8,0]},line:{color,width:1.5},hoverinfo:'skip'});
    const circleX=[],circleY=[];
    if(isFocus&&current&&Number.isFinite(ref.radius)&&ref.radius>0){
      for(let i=0;i<=64;i++){const a=2*Math.PI*i/64;circleX.push(current.x+ref.radius*Math.cos(a));circleY.push(current.y+ref.radius*Math.sin(a));}
    }
    traces.push({type:'scatter',mode:'lines',uid:name+'-radius',name:label,legendgroup:name,showlegend:false,
      x:circleX,y:circleY,line:{color,width:1,dash:'dot'},opacity:.35,hoverinfo:'skip'});
  }
  renderPlot(graph,traces,layout);
  $('timeline-time').textContent=fmt(currentTime,2)+' s';
  const e=frame.errors||{},surface=frame.surfaces||{};
  const phaseLabel={initial_heading:'Init',follow_path:'Tracking',terminal_heading:'Term',dispatching:'Dispatch',complete:'Complete'};
  $('timeline-fields').textContent=controllerDisplayName(focusData.controller)+' · '+(phaseLabel[frame.phase]||'Tracking')+' · '+
    'eₓ '+fmt(e.ex,3)+' m · eᵧ '+fmt(e.ey,3)+' m · eθ '+fmt(e.etheta,3)+' rad · '+
    's₁ '+fmt(surface.s1,3)+' · s₂ '+fmt(surface.s2,3)+' · D '+fmt(surface.D,3)+' · v '+fmt(frame.v,3)+' m/s · ω '+fmt(frame.w,3)+' rad/s';
}
async function loadTimeline(name){
  timelineName=name;
  timelineData=null;
  $('timeline-slider').disabled=true;
  $('timeline-fields').textContent=name?'Loading…':'Select a pose–path group.';
  drawTimeline();
  renderTrajectoryRunList();
  if(!name)return;
  try{
    const response=timelineOverlays.get(name)||
      await api('/history/timeline?name='+encodeURIComponent(name));
    timelineOverlays.set(name,response);
    if(timelineName!==name)return;
    timelineData=response;
    $('timeline-slider').min='0';
    $('timeline-slider').max=String(response.frames.length-1);
    $('timeline-slider').value='0';
    $('timeline-slider').disabled=!response.frames.length;
    drawTimeline();
    renderTrajectoryRunList();
  }catch(e){
    if(timelineName===name){
      $('timeline-fields').textContent=e.message;
      notify('Could not open trajectory: '+e.message,true);
    }
  }
}
function renderTrajectoryRunList(){
  const list=$('trajectory-run-list');list.replaceChildren();
  const group=savedBatchGroups.get(activeBatchGroup);
  const rows=group?.runs||[];
  $('trajectory-run-count').textContent=rows.length+' runs';
  if(!rows.length){
    const empty=document.createElement('p');
    empty.className='fineprint';
    empty.textContent='Choose a pose–path group above.';
    list.append(empty);
    return;
  }
  for(const row of rows){
    const name=row.name,selected=timelineSelected.has(name);
    const color=groupRunColors.get(name)||controllerColor(row.summary?.controller);
    const button=document.createElement('button');
    button.type='button';
    button.className='trajectory-run-item';
    button.disabled=!selected;
    button.setAttribute('aria-pressed',String(name===timelineName&&selected));
    const failure=timelineFailures.get(name);
    const reason=row.summary?.error||failure||
      (row.summary?.status==='running'?'Run in progress':
       row.has_timeline?'Timeline not loaded or empty':'No recorded trajectory samples');
    button.title=selected?'Focus '+name:reason;
    const swatch=document.createElement('span');
    swatch.className='trajectory-run-swatch';
    swatch.style.backgroundColor=color;
    const column=document.createElement('span');
    column.className='trajectory-run-description';
    const heading=document.createElement('strong');
    heading.textContent=controllerDisplayName(row.summary?.controller);
    const caption=document.createElement('small');
    caption.textContent=compactRunLabel(name,row.summary,row.batch,true).split(' · ').slice(1).join(' · ');
    const status=document.createElement('small');
    status.className='trajectory-run-status';
    markRunStatus(status,row.summary?.status);
    status.textContent=selected?(row.summary?.status||'Saved'):
      row.summary?.error?'Failed · '+row.summary.error:
      failure?'Timeline unavailable · '+failure:
      row.has_timeline?'Timeline not loaded':'No recorded samples';
    column.append(heading,caption,status);
    button.append(swatch,column);
    button.onclick=()=>loadTimeline(name);
    list.append(button);
  }
}
async function loadAnalysis(name){
  const generation=++analysisSeq;
  if(analysisName!==name)resetPlotViews('analysis-');
  analysisName=name;analysisData=null;
  let label=name||'Select a run';
  for(const button of document.querySelectorAll('.saved-run-select')){
    const selected=button.dataset.run===name;
    button.setAttribute('aria-pressed',String(selected));
    if(selected)label=button.textContent;
  }
  $('analysis-selected-label').textContent=label;
  renderSingleRunSeries();
  if(!name)return;
  try{
    const data=timelineOverlays.get(name)||
      await api('/history/timeline?name='+encodeURIComponent(name));
    if(generation!==analysisSeq)return;
    timelineOverlays.set(name,data);
    analysisData=data;
    renderSingleRunSeries();
  }catch(e){if(generation===analysisSeq)notify('Analysis run unavailable: '+e.message,true);}
}
function renderPhasePortraits(data){
  const mode=data?.controller;
  const cfg=data?.config?.[mode?.toLowerCase()]||{};
  const frames=(data?.frames||[]).filter(f=>!f.phase||f.phase==='follow_path');
  const legacy=mode==='SMC_1S',first=mode==='SMC_EX_1ST',second=mode==='SMC_EX_2ND';
  const lateralSecond=mode==='SMC_EY_2ND',lateral=mode==='SMC_EY_1ST'||lateralSecond;
  const smc=legacy||lateral||first||second;
  const lam=legacy?cfg.lambda_y:cfg.lam;
  const corrected=legacy&&Number.isFinite(cfg.lambda_x);
  const angularLabel=corrected?'eθ + λₓeₓ (rad)':'eθ (rad)';
  const angular=frames.map(f=>{
    const e=f.errors||{};
    return {t:lateral?e.ex:e.ey,y:corrected?e.etheta+cfg.lambda_x*e.ex:e.etheta};
  });
  const angularGuides=[];
  const angularKnown=smc&&Number.isFinite(lam)&&(!legacy||corrected);
  if(angularKnown){
    angularGuides.push({slope:-lam});
    const phi=legacy?cfg.phi:cfg.phi2;
    if(cfg.use_saturation&&Number.isFinite(phi)&&phi>0)
      for(const sign of [-1,1])angularGuides.push({slope:-lam,intercept:sign*phi,boundary:true});
  }
  const angularText=angularKnown?(legacy?'s = eθ + λᵧeᵧ + λₓeₓ = 0':lateral?'s₂ = eθ + λeₓ = 0':'s₂ = eθ + λeᵧ = 0'):
    smc?'Saved manifold parameters unavailable':mode?'No SMC manifold for this controller':'Select a saved run';
  $('analysis-phase-angular-label').textContent=angularText;
  renderMultiLineChart($('analysis-phase-angular'),[{color:'#55C9F6',points:angular}],
    angularLabel,[],{phase:true,xLabel:lateral?'eₓ (m)':'eᵧ (m)',manifolds:angularGuides});
  const longitudinal=[];
  const longitudinalGuides=[];
  const secondKnown=(second&&Number.isFinite(cfg.c_x))||
    (lateralSecond&&Number.isFinite(cfg.c_y));
  // Second-order s1 uses the exact derivative recorded by the plugin.
  if(secondKnown){
    const c=second?cfg.c_x:cfg.c_y;
    for(const f of frames){
      const e=second?f.errors?.ex:f.errors?.ey,s1=f.surfaces?.s1;
      if(Number.isFinite(e)&&Number.isFinite(s1))
        longitudinal.push({t:e,y:s1-c*e});
    }
    longitudinalGuides.push({slope:-c});
    if(cfg.use_saturation&&Number.isFinite(cfg.phi1)&&cfg.phi1>0)
      for(const sign of [-1,1])longitudinalGuides.push({slope:-c,
        intercept:sign*cfg.phi1,boundary:true});
  }else if(!second&&!lateralSecond){
    for(let i=1;i<frames.length;i++){
      const a=frames[i-1],b=frames[i],dt=b.t-a.t;
      const ex=lateral?a.errors?.ey:a.errors?.ex,next=lateral?b.errors?.ey:b.errors?.ex;
      if(dt>1e-6&&Number.isFinite(ex)&&Number.isFinite(next))
        longitudinal.push({t:next,y:(next-ex)/dt});
    }
    if(legacy||lateral||first){
      longitudinalGuides.push({vertical:0});
      const phi=legacy?cfg.phi_x:cfg.phi1;
      if(cfg.use_saturation&&Number.isFinite(phi)&&phi>0)
        for(const sign of [-1,1])longitudinalGuides.push({vertical:sign*phi,boundary:true});
    }
  }
  $('analysis-phase-longitudinal-label').textContent=secondKnown?
    (second?'s₁ = ėₓ + cₓeₓ = 0 · controller derivative':
            's₁ = ėᵧ + cᵧeᵧ = 0 · controller derivative'):
    second||lateralSecond?'Saved coefficient or controller telemetry unavailable':
    legacy?'Longitudinal reaching target eₓ = 0 · sampled derivative':
    lateral?'s₁ = eᵧ = 0 · sampled derivative':
    first?'s₁ = eₓ = 0 · sampled derivative':
    mode?'Sampled derivative · no SMC manifold':'Select a saved run';
  renderMultiLineChart($('analysis-phase-longitudinal'),
    [{color:'#F4BB66',points:longitudinal}],lateral?'ėᵧ (m/s)':'ėₓ (m/s)',[],
    {phase:true,xLabel:lateral?'eᵧ (m)':'eₓ (m)',manifolds:longitudinalGuides});
  $('analysis-phase-legend').hidden=!mode;
  $('analysis-phase-longitudinal-title').textContent=lateral?'Lateral phase':'Longitudinal phase';
}
function renderHeadingPhases(data){
  const frames=data?.frames||[], phases=data?.phases||{};
  const types=[['initial_heading','Initial','#55C9F6'],['terminal_heading','Terminal','#F4BB66']];
  const status=[];
  const errors=[],portraits=[],guides=[{vertical:0}];
  for(const [key,label,color] of types){
    const record=phases[key]||{};
    const selected=frames.filter(f=>f.phase===key&&Number.isFinite(f.heading?.s));
    const boundary=selected[0]?.heading?.boundary;
    if(Number.isFinite(boundary)&&boundary>0){
      for(const sign of [-1,1])guides.push({vertical:sign*boundary,boundary:true});
    }
    if(selected.length){
      errors.push({color,name:label,points:selected.map(f=>({t:f.t,y:f.heading.s}))});
      portraits.push({color,name:label,points:selected.map(f=>({t:f.heading.s,y:f.heading.ds}))});
    }
    status.push(label+': '+(record.status||'not recorded')+
      (record.enabled&&Number.isFinite(record.duration_sim_s)?' · '+fmt(record.duration_sim_s,2)+' s':''));
  }
  $('analysis-heading-phase-label').textContent=data?status.join(' · '):'Select a saved run';
  renderMultiLineChart($('analysis-heading-phase-error'),errors,'eθ (rad)',[],
    {empty:'No heading-phase telemetry; older runs must be repeated'});
  renderMultiLineChart($('analysis-heading-phase-portrait'),portraits,'ėθ (rad/s)',[],
    {phase:true,xLabel:'eθ (rad)',manifolds:guides,
     empty:'No heading-phase telemetry'});
}
function renderSingleRunSeries(){
  const frames=analysisData?.frames||[];
  const series=(key,group='errors')=>frames.map(f=>({
    t:f.t,y:f[group]?.[key]
  })).filter(p=>Number.isFinite(p.t)&&Number.isFinite(p.y));
  // Command = /tracker/cmd_vel_safe (after wheel limits).
  // Actual = independent ground-truth odometry twist, in robot frame.
  // Legacy frames have v/w commands but no measured GT velocities.
  const velocitySeries=(key,legacyKey)=>frames.map(f=>{
    const v=f.velocity;
    return {t:f.t,y:v&&typeof v==='object'?v[key]:
      legacyKey?f[legacyKey]:undefined};
  }).filter(p=>Number.isFinite(p.t)&&Number.isFinite(p.y));
  // Older timelines contain GT poses, but not GT twist. Recover an
  // explicitly labelled pose-difference estimate rather than hiding Actual.
  // Do not confuse this estimate with a directly measured odometry twist.
  const estimatedVelocity=(angular)=>frames.slice(1).map((f,i)=>{
    const prev=frames[i],dt=f.t-prev.t;
    if(!Number.isFinite(dt)||dt<=1e-5||dt>1||
       ![f.x,f.y,f.yaw,prev.x,prev.y,prev.yaw].every(Number.isFinite))
      return null;
    const dyaw=Math.atan2(Math.sin(f.yaw-prev.yaw),Math.cos(f.yaw-prev.yaw));
    const heading=prev.yaw+dyaw/2;
    const dx=f.x-prev.x,dy=f.y-prev.y;
    return {t:(f.t+prev.t)/2,y:angular?dyaw/dt:
      (dx*Math.cos(heading)+dy*Math.sin(heading))/dt};
  }).filter(Boolean);
  const directV=velocitySeries('actual_v'),directW=velocitySeries('actual_w');
  const estimatedV=directV.length?[]:estimatedVelocity(false);
  const estimatedW=directW.length?[]:estimatedVelocity(true);
  const hasActual=directV.length>0||directW.length>0;
  const hasEstimate=estimatedV.length>0||estimatedW.length>0;
  $('analysis-velocity-label').textContent=!frames.length?
    'Wheel-safe command / independent Gazebo ground truth · timeline sampled at 10 sim-Hz':
    hasActual?'Commanded: wheel-safe output · Actual: ground-truth odometry · sampled at 10 sim-Hz':
    hasEstimate?'Commanded: wheel-safe output · Actual: estimated from saved ground-truth poses (older run; finite differences)':
    'Actual velocity unavailable: no recorded ground-truth twist or enough pose samples.';
  const plots=[
    ['analysis-ex','eₓ (m)',[{color:'#55C9F6',points:series('ex')}],sharedErrorTolerance('ex')],
    ['analysis-ey','eᵧ (m)',[{color:'#F4BB66',points:series('ey')}],sharedErrorTolerance('ey')],
    ['analysis-etheta','eθ (rad)',[{color:'#BB99F7',points:series('etheta')}],sharedErrorTolerance('etheta')],
    ['analysis-linear-velocity','v (m/s)',[
      {color:'#55C9F6',name:'Commanded · safe',points:velocitySeries('cmd_v','v')},
      {color:'#F4BB66',name:directV.length?'Actual · GT':'Actual · pose estimate',points:directV.length?directV:estimatedV}],[]],
    ['analysis-angular-velocity','ω (rad/s)',[
      {color:'#55C9F6',name:'Commanded · safe',points:velocitySeries('cmd_w','w')},
      {color:'#F4BB66',name:directW.length?'Actual · GT':'Actual · pose estimate',points:directW.length?directW:estimatedW}],[]],
    ['analysis-surfaces','s₁ / s₂',[
      {color:'#55C9F6',name:'s₁',points:series('s1','surfaces')},
      {color:'#F4BB66',name:'s₂',points:series('s2','surfaces')}],[]],
    ['analysis-singularity',['SMC_EY_1ST','SMC_EY_2ND'].includes(analysisData?.controller)?'D = eₓ (m)':'D',[
      {color:'#F4BB66',points:series('D','surfaces')}],[]],
    ['analysis-rates','ds/dt',[],[]],
  ];
  const mode=analysisData?.controller;
  const cfg=analysisData?.config?.[mode?.toLowerCase()]||{};
  const guard=Number(cfg.singular_guard);
  if(Number.isFinite(guard)&&guard>0)plots[6][3]=[-guard,guard];
  for(const key of ['s1','s2']){
    const data=series(key,'surfaces');
    const derivative=data.slice(1).map((p,i)=>{
      const previous=data[i],dt=p.t-previous.t;
      return {t:p.t,y:dt>1e-6?(p.y-previous.y)/dt:NaN};
    }).filter(p=>Number.isFinite(p.y));
    plots[7][2].push({name:key==='s1'?'ds₁/dt':'ds₂/dt',color:key==='s1'?'#55C9F6':'#F4BB66',
                      points:derivative});
  }
  for(const [id,label,lines,guards] of plots){
    const isError=['analysis-ex','analysis-ey','analysis-etheta'].includes(id);
    renderMultiLineChart($(id),lines,label,guards,
      isError?{toleranceBand:guards}:{});
  }
  renderPhasePortraits(analysisData);
  renderHeadingPhases(analysisData);
}
function phaseProgress(stat){
  const summary=stat.summary||{},live=stat.live||{};
  const stage=summary.status==='initial_heading'||summary.status==='terminal_heading'||
    summary.status==='dispatching'?summary.status:
    summary.follow_path_start_sim_s!=null?'follow_path':summary.status;
  const phase=live.phases?.[stage]||summary.phases?.[stage];
  if(stage==='initial_heading'||stage==='terminal_heading'){
    const label=stage==='initial_heading'?'Init':'Term';
    return label+(phase? ' · '+fmt(phase.duration_sim_s,2)+' s · eθ '+fmt(phase.heading_error_rad,3)+' rad':'');
  }
  return stage==='follow_path'?'Tracking':stage==='dispatching'?'Dispatching':'Starting';
}
function showStatus(s){
  lastStatus=s;
  const running=s.stack_running,trial=s.trial_running;
  $('stack-dot').classList.toggle('on',running);
  $('stack-state').textContent=running?'Simulation running':'Simulation stopped';
  $('action-state').textContent=s.controller_error?
    'NAV2 CONTROLLER FAILED · Stop and restart Tracker':
    trial?phaseProgress(s)+' · '+compactRunLabel(s.run_name,s.summary||s.live||{})+' · ROS '+(s.ros_domain_id??'—'):
    running?'Gazebo ready · ROS domain '+(s.ros_domain_id??'—')+
      ' · start a FollowPath trial':'Tracking simulator stopped';
  if(running&&s.ros_domain_id!==78&&
      s.ros_domain_id!==shownFallbackDomain){
    shownFallbackDomain=s.ros_domain_id;
    const busy=Object.keys(s.occupied_ros_domains||{}).join(', ');
    notify('A previous ROS participant was found in domain '+(busy||'78')+
      '. This Tracker session is isolated in domain '+s.ros_domain_id+
      '. Existing processes were not terminated; stop old sessions to free resources.');
  }
  if(!running)shownFallbackDomain=null;
  if(s.controller_error&&s.controller_error!==shownControllerError){
    shownControllerError=s.controller_error;
    notify(s.controller_error,true);
  }
  if(!s.controller_error)shownControllerError=null;
  $('stack-log').textContent=s.stack_log||'No stack log.';
  $('run-log').textContent=s.trial_log||'No tracking log.';
  $('gazebo-log').textContent=s.gazebo_log||'Gazebo UI closed.';
  $('rviz-log').textContent=s.rviz_log||'RViz closed.';
  const health=s.health||{};
  $('perf-rtf').textContent=fmt(health.rtf,3)+'×';
  $('perf-clock').textContent=fmt(health.simulation_time_s,1)+' s';
  const current=s.summary?.status==='success'||s.summary?.status==='error'||
    s.summary?.status==='cancelled'?s.summary:s.live||s.summary;
  live=s.live||null;
  const result=current?.results||{};
  draw();renderChart();
  const resources=s.resources||{};
  $('perf-cpu').textContent=fmt(resources?.totals?.cpu_percent_one_core,1)+'%';
  $('perf-ram').textContent=fmt(resources?.totals?.rss_mb,1)+' MB';
  const tbody=$('topic-body');tbody.replaceChildren();
  for(const [topic,label]of Object.entries(TOPICS)){
    const record=health.topics?.[topic]||{};
    addRow(tbody,[topic+' · '+label,fmt(record.wall_hz,1),
      fmt(record.sim_hz,1),record.last_age_s==null?'—':fmt(record.last_age_s,1)+' s']);
  }
  const rp=$('resources-body');rp.replaceChildren();
  for(const row of resources.processes||[])
    addRow(rp,[row.name,fmt(row.cpu_percent,1),fmt(row.rss_mb,1),
               (row.pids||[]).join(', ')]);
  if(!rp.children.length)addRow(rp,['No processes sampled.','—','—','—']);
  setButtons();
}
function addRow(body,values){
  const tr=document.createElement('tr');
  for(const value of values){const td=document.createElement('td');td.textContent=value;tr.append(td);}
  body.append(tr);return tr;
}
let savedBatchGroups=new Map();
let activeBatchGroup='';
let performanceBatchId='',performanceKey=null,performanceRequest=0;
const BATCH_METRICS=[
  ['rmse_m','RMSE (m)',4],['ise_m2_s','ISE (m²·s)',5],['settling_sim_s','Settle (s)',2],
  ['heading_rmse_deg','RMSE (°)',3],['heading_ise_rad2_s','ISE (rad²·s)',5],
  ['heading_settling_sim_s','Settle (s)',2]
];
function refreshPerformanceOptions(){
  const select=$('batch-performance-select');
  const batches=new Map();
  for(const group of savedBatchGroups.values()){
    if(!group.runs.some(row=>row.batch?.id===group.id))continue;
    if(!batches.has(group.id))batches.set(group.id,[]);
    batches.get(group.id).push(...group.runs);
  }
  if(!batches.has(performanceBatchId))performanceBatchId=batches.keys().next().value||'';
  const key=JSON.stringify([...batches].map(([id,rows])=>[id,rows.length]));
  if(select.dataset.optionsKey!==key){
    select.replaceChildren();
    for(const [id,rows] of batches){
      const option=document.createElement('option');option.value=id;
      option.textContent=shortBatch(id)+' · '+rows.length+' runs';option.title=id;select.append(option);
    }
    if(!batches.size){
      const option=document.createElement('option');option.value='';option.textContent='No saved batches';select.append(option);
    }
    select.dataset.optionsKey=key;
  }
  select.value=performanceBatchId;select.disabled=!batches.size;
  return batches.get(performanceBatchId)||[];
}
// Build one fair six-metric ordering per pose/path/initial-pose group.
// Lower errors and settling times are better. Every successful controller's
// best finite result per metric participates once (duplicate runs do not
// multiply points). A metric gives 3/2/1 provisional ranking points; the
// combined group ordering then awards ONLY 3/2/1 final points to the top 3.
// Equal provisional totals share a place; competition ranking skips places.
function isBatchMetricBest(run,group,key){
  const value=run[key],heading=key.startsWith('heading_');
  const hasData=Number.isFinite(heading?run.heading_rmse_deg:run.rmse_m);
  return run.status==='success'&&hasData&&Number.isFinite(value)&&value===group.best[key];
}
function groupControllerPlacements(group){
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
function batchMetricTally(groups){
  const totals=new Map();
  for(const group of groups){
    const placements=groupControllerPlacements(group);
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
function renderBatchTally(groups){
  const rows=batchMetricTally(groups);
  const section=document.createElement('section');section.className='batch-tally';
  const title=document.createElement('h3');title.textContent='Tally · group podium points';section.append(title);
  const scroll=document.createElement('div');scroll.className='comparison-table-scroll';
  const table=document.createElement('table');table.className='comparison-table batch-tally-table';
  const head=document.createElement('thead'),top=document.createElement('tr'),sub=document.createElement('tr');
  const column=(label,span=1,rows=1)=>{
    const th=document.createElement('th');th.textContent=label;th.colSpan=span;th.rowSpan=rows;top.append(th);
  };
  column('Rank',1,2);column('Controller',1,2);column('Success',1,2);
  column('Podium',3);column('CT wins',3);column('Heading wins',3);column('Total pts',1,2);
  for(const label of ['1st · 3pt','2nd · 2pt','3rd · 1pt','RMSE','ISE','Settle','RMSE','ISE','Settle']){
    const th=document.createElement('th');th.textContent=label;sub.append(th);
  }
  head.append(top,sub);table.append(head);
  const body=document.createElement('tbody'),maximum=groups.length*3;
  for(const row of rows){
    const tr=document.createElement('tr');
    const cell=(text,cls='')=>{
      const td=document.createElement('td');td.textContent=text;
      if(cls)td.className=cls;tr.append(td);return td;
    };
    const leading=row.rank===1&&row.score>0;
    cell(row.score>0?String(row.rank):'—',leading?'batch-metric-best':'');
    markController(cell(controllerDisplayName(row.controller),'batch-tally-controller'),row.controller);
    const completed=cell(row.successfulCases+'/'+groups.length,'batch-tally-success');
    completed.title=row.successful+'/'+row.attempted+' successful runs; tested in '+row.cases+'/'+groups.length+' cases';
    for(const count of row.podium)cell(String(count),'batch-tally-count');
    for(const [key] of BATCH_METRICS)cell(String(row.wins[key]),'batch-tally-count');
    cell(row.score+'/'+maximum,leading?'batch-metric-best':'batch-tally-total');
    body.append(tr);
  }
  table.append(body);scroll.append(table);section.append(scroll);
  const note=document.createElement('p');note.className='fineprint';
  note.textContent='Each pose–path group ranks controllers across the six metrics (lower is better). Metrics provisionally award 3/2/1 to the best three; their sum determines group places. Each group then awards 3/2/1 final points to 1st/2nd/3rd. Equal metric totals share a place and points; skipped places receive no score. Only successful runs with valid metrics qualify. Duplicate controller runs cannot multiply points. The controller with the highest total wins overall.';
  section.append(note);
  return section;
}
function renderBatchPerformance(data){
  const view=$('batch-performance');view.replaceChildren();
  const order=['RPP','SMC_EY_1ST','SMC_EY_2ND','SMC_EX_1ST','SMC_EX_2ND'];
  const groups=data.groups.slice().sort((a,b)=>
    String(a.pose).localeCompare(String(b.pose),undefined,{numeric:true})||
    BATCH_PATHS.findIndex(p=>p[0]===a.path)-BATCH_PATHS.findIndex(p=>p[0]===b.path));
  const all=groups.flatMap(g=>g.runs);
  const summary=document.createElement('p');summary.className='fineprint';
  summary.textContent=groups.length+' cases · '+all.filter(r=>r.status==='success').length+
    '/'+all.length+' successful';
  view.append(summary,renderBatchTally(groups));
  const scroll=document.createElement('div');scroll.className='comparison-table-scroll';
  const table=document.createElement('table');table.className='comparison-table batch-performance-table';
  const head=document.createElement('thead'),top=document.createElement('tr'),sub=document.createElement('tr');
  const column=(label,span=1,rows=1)=>{
    const th=document.createElement('th');th.textContent=label;th.colSpan=span;th.rowSpan=rows;top.append(th);
  };
  column('Pose',1,2);column('Path',1,2);column('Controller',1,2);
  column('Cross-track',3);column('Heading',3);column('Group pts',1,2);column('Status',1,2);
  for(const [,label] of BATCH_METRICS){
    const th=document.createElement('th');th.textContent=label;sub.append(th);
  }
  head.append(top,sub);table.append(head);
  for(const group of groups){
    const placements=groupControllerPlacements(group);
    const body=document.createElement('tbody');
    const runs=group.runs.slice().sort((a,b)=>order.indexOf(a.controller)-order.indexOf(b.controller));
    const awardedControllers=new Set();
    for(const [index,run] of runs.entries()){
      const tr=document.createElement('tr');
      const cell=(text,cls='')=>{
        const td=document.createElement('td');td.textContent=text;
        if(cls)td.className=cls;tr.append(td);return td;
      };
      if(index===0){
        const pose=cell(group.pose?shortPose(group.pose):'—','batch-performance-group');
        const path=cell(SHORT_PATHS[group.path]||group.path||'—','batch-performance-group');
        pose.rowSpan=runs.length;path.rowSpan=runs.length;
        if(group.start_pose)pose.title=JSON.stringify(group.start_pose);
      }
      markController(cell(controllerDisplayName(run.controller),'batch-performance-controller'),run.controller);
      for(const [key,,digits] of BATCH_METRICS){
        const value=run[key],heading=key.startsWith('heading_');
        const hasData=Number.isFinite(heading?run.heading_rmse_deg:run.rmse_m);
        const settling=key.endsWith('settling_sim_s');
        const text=hasData&&Number.isFinite(value)?fmt(value,digits):
          settling&&hasData?'Not settled':'—';
        const td=cell(text,'batch-performance-metric');
        if(isBatchMetricBest(run,group,key)){
          td.classList.add('batch-metric-best');td.title='Lowest successful value in this pose–path group';
        }
      }
      const award=placements.get(run.controller||'Unknown');
      const showAward=run.status==='success'&&award?.points&&
        !awardedControllers.has(run.controller);
      if(showAward)awardedControllers.add(run.controller);
      const scoreCell=cell(showAward?award.points+' pt':'—',
        showAward?'batch-metric-best':'batch-performance-metric');
      scoreCell.title=award?'Group place '+award.place+' · provisional metric score '+award.metricPoints:'No qualifying metrics';
      const status=markRunStatus(cell(run.status||'—','batch-performance-status'),run.status);
      if(run.status==='error'||run.status==='cancelled')status.classList.add('batch-metric-failed');
      tr.title=run.error||run.metrics_error||run.name;
      body.append(tr);
    }
    table.append(body);
  }
  scroll.append(table);view.append(scroll);
  const note=document.createElement('p');note.className='fineprint';
  note.textContent='Green marks best metric results and qualifying group podium scores (3/2/1). Failed runs cannot score. Full-run GT metrics; cross-track settling uses current Shared XY tolerance ±'+
    data.tolerance_m.toFixed(2)+' m, heading settling uses each saved yaw tolerance. — = unavailable.';
  view.append(note);
}
async function refreshBatchPerformance(){
  const rows=refreshPerformanceOptions(),view=$('batch-performance');
  if(!performanceBatchId){
    ++performanceRequest;performanceKey=null;view.textContent='Run or select a saved batch.';return;
  }
  // Avoid repeatedly calculating all full-rate samples during active trials.
  if(batchRunning||lastStatus?.trial_running)return;
  const tolerance=num('goal-xy');
  if(!Number.isFinite(tolerance)||tolerance<.01||tolerance>.50)return;
  const key=JSON.stringify([performanceBatchId,tolerance.toFixed(2),
    rows.map(r=>[r.name,r.summary?.status,r.has_trace]).sort()]);
  if(key===performanceKey)return;
  performanceKey=key;
  const request=++performanceRequest;
  view.textContent='Calculating full-batch metrics…';
  try{
    const data=await api('/history/batch-performance?batch='+encodeURIComponent(performanceBatchId)+
      '&tolerance_m='+encodeURIComponent(tolerance.toFixed(2)));
    if(request!==performanceRequest)return;
    renderBatchPerformance(data);
  }catch(e){
    if(request===performanceRequest){
      view.textContent='Batch comparison unavailable: '+e.message;performanceKey=null;
    }
  }
}
$('batch-performance-select').onchange=()=>{
  performanceBatchId=$('batch-performance-select').value;
  refreshBatchPerformance();
};
function savedGroupKey(row){
  const metadata=row.batch;
  if(metadata?.id&&metadata?.pose&&metadata?.path)
    return metadata.id+'|'+metadata.pose+'|'+metadata.path;
  const summary=row.summary||{},p=summary.start_pose||{};
  const pose=[p.x,p.y,p.yaw_deg].map(v=>Number.isFinite(v)?Number(v).toFixed(3):'?').join(',');
  return 'older|'+pose+'|'+(summary.path||'unknown');
}
function shortPose(pose){return pose==='Current'?'M':(pose||'M');}
function shortBatch(id){return id==='Older runs'?'Legacy':String(id||'').replace(/^batch_/,'');}
function savedGroupLabel(group){
  return (SHORT_PATHS[group.path]||group.path)+' · '+shortPose(group.pose);
}
function renderBatchGroups(rows){
  const groups=new Map();
  for(const row of rows){
    const key=savedGroupKey(row);
    if(!groups.has(key)){
      const batch=row.batch||{};
      groups.set(key,{key,id:batch.id||'Older runs',
        pose:batch.pose||'Pose '+(row.summary?.start_pose?
          Object.values(row.summary.start_pose).map(v=>fmt(v,2)).join('/'):'?'),
        path:batch.path||row.summary?.path||'unknown',runs:[]});
    }
    groups.get(key).runs.push(row);
  }
  savedBatchGroups=groups;
  if(activeBatchGroup&&!groups.has(activeBatchGroup)){
    ++inspectionSeq;
    activeBatchGroup='';
    groupRunColors.clear();
    timelineSelected.clear();
    plotRuns.clear();
    timelineData=null;timelineName='';
  }
  const browser=$('batch-group-browser');
  // Preserve expanded batches during polling / history refreshes.
  const expanded=new Set([...browser.querySelectorAll('.batch-group-batch[open]')]
    .map(entry=>entry.dataset.batch));
  const batches=new Map();
  for(const group of groups.values()){
    if(!batches.has(group.id))
      batches.set(group.id,{id:group.id,groups:[],runCount:0,successCount:0});
    const batch=batches.get(group.id);
    batch.groups.push(group);
    batch.runCount+=group.runs.length;
    batch.successCount+=group.runs.filter(r=>r.summary?.status==='success').length;
  }
  const pathOrder={straight:0,circle:1,right_angles:2,curve:3};
  for(const batch of batches.values()){
    batch.groups.sort((a,b)=>
      (pathOrder[a.path]??99)-(pathOrder[b.path]??99)||
      String(a.pose).localeCompare(String(b.pose),undefined,{numeric:true}));
  }
  browser.replaceChildren();
  $('batch-group-count').textContent=batches.size+' batches · '+groups.size+' groups';
  $('inspected-group-label').textContent=groups.has(activeBatchGroup)?
    savedGroupLabel(groups.get(activeBatchGroup)):'Select a group';
  const selectedBatch=groups.get(activeBatchGroup)?.id;
  for(const [index,batch] of [...batches.values()].entries()){
    const entry=document.createElement('details');
    entry.className='batch-group-batch';
    entry.dataset.batch=batch.id;
    entry.open=expanded.has(batch.id)||batch.id===selectedBatch||
      (!expanded.size&&!selectedBatch&&index===0);
    const summary=document.createElement('summary');
    summary.className='batch-group-heading';
    const title=document.createElement('strong');
    title.textContent=batch.id==='Older runs'?'Older runs':'Batch '+shortBatch(batch.id);
    title.title=batch.id;
    const count=document.createElement('span');
    count.textContent=batch.successCount+'/'+batch.runCount+' successful · '+
      batch.groups.length+' group'+(batch.groups.length===1?'':'s');
    summary.append(title,count);
    entry.append(summary);
    const children=document.createElement('div');
    children.className='batch-group-children';
    for(const group of batch.groups){
      const button=document.createElement('button');
      button.type='button';button.className='batch-group-card';
      button.classList.toggle('is-selected',group.key===activeBatchGroup);
      button.setAttribute('aria-pressed',String(group.key===activeBatchGroup));
      const title=document.createElement('strong');
      title.textContent=savedGroupLabel(group);
      const count=document.createElement('span');
      const complete=group.runs.filter(x=>x.summary?.status==='success').length;
      count.textContent=complete+'/'+group.runs.length+' successful';
      const controllers=document.createElement('small');
      controllers.textContent=[...new Set(group.runs.map(
        r=>controllerDisplayName(r.summary?.controller||'Unknown')))].join(' · ');
      button.append(title,count,controllers);
      button.onclick=()=>inspectBatchGroup(group.key);
      children.append(button);
    }
    entry.append(children);
    browser.append(entry);
  }
}
async function inspectBatchGroup(key){
  const group=savedBatchGroups.get(key);
  if(!group)return;
  const generation=++inspectionSeq;
  resetPlotViews('plot-');resetPlotViews('timeline-map');
  activeBatchGroup=key;
  if(group.runs.some(row=>row.batch?.id===group.id)){
    performanceBatchId=group.id;refreshBatchPerformance();
  }
  timelineSelected.clear();groupRunColors.clear();timelineFailures.clear();
  plotRuns.clear();
  timelineName='';timelineData=null;
  for(const [index,row] of group.runs.entries())
    groupRunColors.set(row.name,controllerColor(row.summary?.controller,index));
  renderChart(true);
  renderTrajectoryRunList();
  $('timeline-fields').textContent='Loading '+savedGroupLabel(group)+'…';
  // All plots in this inspector are strictly scoped to the clicked group.
  // Fetch independently so a missing legacy trace cannot block other runs.
  const selected=group.runs.filter(row=>row.has_trace||row.has_timeline).slice(0,8);
  const results=await Promise.all(selected.map(async row=>{
    let trace=null,trajectory=null,timelineError=null;
    if(row.has_trace){
      try{trace=await api('/history/trace?name='+encodeURIComponent(row.name));}
      catch(e){notify(compactRunLabel(row.name,row.summary,row.batch)+': '+e.message,true);}
    }
    if(row.has_timeline){
      try{trajectory=timelineOverlays.get(row.name)||
        await api('/history/timeline?name='+encodeURIComponent(row.name));}
      catch(e){timelineError=e.message;}
    }
    return {row,trace,trajectory,timelineError};
  }));
  if(generation!==inspectionSeq)return;
  for(const {row,trace,trajectory,timelineError} of results){
    // Body-frame errors can be inspected even if the independent full-rate
    // cross-track file is missing, or the trial stopped after one sample.
    const errors=trace?.errors?.length?trace.errors:(trajectory?.frames||[])
      .filter(f=>Number.isFinite(f.t)&&f.errors)
      .map(f=>({t:f.t,...f.errors,phase:f.phase}));
    if(trace?.points?.length>=2||errors.length)plotRuns.set(row.name,{
      name:row.name,controller:row.summary?.controller,path:row.summary?.path,
      start_pose:row.summary?.start_pose,...trace,errors,color:groupRunColors.get(row.name)});
    if(trajectory?.frames?.length){
      timelineOverlays.set(row.name,trajectory);
      timelineSelected.add(row.name);
    }else if(timelineError)timelineFailures.set(row.name,timelineError);
  }
  
  const first=group.runs.find(row=>timelineSelected.has(row.name));
  if(first)await loadTimeline(first.name);
  else {
    await loadTimeline('');
    const reason=group.runs.find(row=>row.summary?.error)?.summary.error||
      [...timelineFailures.values()][0]||'No recorded trajectory samples in this group.';
    $('timeline-fields').textContent=reason;
  }
  if(generation!==inspectionSeq)return;
  renderTrajectoryRunList();
  await history();
  if(generation!==inspectionSeq)return;
  renderChart();
  if(!batchRunning&&(!$('batch-progress').textContent.startsWith('Batch finished')&&
      !$('batch-progress').textContent.startsWith('Batch cancelled')))
    $('batch-progress').textContent=savedGroupLabel(group)+' · '+group.runs.length+' runs';
  if(group.runs.length>8)notify('Only the first eight runs can be overlaid.',true);
  $('timeline-map').scrollIntoView({behavior:'smooth',block:'nearest'});
}

function renderSavedRunsManager(rows){
  const panel=$('saved-batch-list');
  const expanded=new Set([...panel.querySelectorAll('.saved-batch-entry[open]')]
    .map(entry=>entry.dataset.batch));
  panel.replaceChildren();
  $('saved-manager-count').textContent=rows.length+' runs';
  const batches=new Map();
  for(const row of rows){
    const id=row.batch?.id||'legacy:'+row.name;
    if(!batches.has(id))batches.set(id,{id,rows:[]});
    batches.get(id).rows.push(row);
  }
  if(!batches.size){
    const empty=document.createElement('p');
    empty.className='fineprint';empty.textContent='No saved experiments.';
    panel.append(empty);return;
  }
  for(const batch of batches.values()){
    const details=document.createElement('details');
    details.className='saved-batch-entry';
    details.dataset.batch=batch.id;
    details.open=expanded.has(batch.id)||batch.rows.some(row=>row.name===analysisName);
    const summary=document.createElement('summary');
    const batchTitle=document.createElement('strong');
    const realBatch=!batch.id.startsWith('legacy:');
    batchTitle.textContent=realBatch?
      'Batch '+shortBatch(batch.id):
      'Older run · '+compactRunLabel(batch.rows[0].name,
                                     batch.rows[0].summary,batch.rows[0].batch);
    const count=document.createElement('span');
    count.textContent=batch.rows.length+' runs · '+
      batch.rows.filter(r=>r.summary?.status==='success').length+' successful';
    summary.append(batchTitle,count);
    if(realBatch){
      const deleteBatch=document.createElement('button');
      deleteBatch.type='button';deleteBatch.className='btn small danger';
      deleteBatch.textContent='Delete batch';
      deleteBatch.disabled=busy||batchRunning||Boolean(lastStatus?.trial_running);
      deleteBatch.onclick=event=>{
        event.preventDefault();event.stopPropagation();
        const title=batch.id+' ('+batch.rows.length+' runs)';
        if(!confirm('Permanently delete the entire '+title+'?'))return;
        operate(async()=>{
          const result=await api('/history/delete_batch',{
            batch_id:batch.id,confirm:true
          });
          for(const row of batch.rows)evictSavedRun(row.name);
          await history();renderChart();
          notify('Deleted batch '+result.batch_id+
            ' · '+result.deleted+' runs.');
        });
      };
      summary.append(deleteBatch);
    }
    details.append(summary);
    const wrap=document.createElement('div');wrap.className='table-wrap';
    const table=document.createElement('table');
    table.className='saved-batch-table';
    const head=document.createElement('thead'),headRow=document.createElement('tr');
    for(const text of ['Run','Status','Time (s)','']){
      const th=document.createElement('th');th.textContent=text;headRow.append(th);
    }
    head.append(headRow);table.append(head);
    const body=document.createElement('tbody');
    for(const row of batch.rows){
      const data=row.summary||{},result=data.results||{};
      const tr=document.createElement('tr');
      const runCell=document.createElement('td');
      const select=document.createElement('button');
      select.type='button';select.className='saved-run-select';
      select.dataset.run=row.name;
      select.textContent=compactRunLabel(row.name,data,row.batch,true);markController(select,data.controller);
      select.disabled=!row.has_timeline;
      select.title=row.has_timeline?'Inspect '+row.name:'No saved timeline telemetry';
      select.setAttribute('aria-pressed',String(row.name===analysisName));
      select.onclick=()=>loadAnalysis(row.name);
      runCell.append(select);tr.append(runCell);
      for(const [index,value] of [
        data.status||'—',
        fmt(data.total_duration_sim_s??result.elapsed_sim_s??result.duration_sim_s,2)
      ].entries()){
        const td=document.createElement('td');td.textContent=value;
        if(index===0)markRunStatus(td,data.status);
        tr.append(td);
      }
      const action=document.createElement('td');
      const remove=document.createElement('button');
      remove.className='btn small danger';remove.type='button';
      remove.textContent='Delete';
      remove.disabled=busy||batchRunning||Boolean(lastStatus?.trial_running);
      remove.onclick=()=>{
        if(!confirm('Permanently delete '+row.name+'?'))return;
        operate(async()=>{
          await api('/history/delete',{name:row.name,confirm:true});
          evictSavedRun(row.name);
          await history();renderChart();
          notify('Run deleted.');
        });
      };
      action.append(remove);tr.append(action);body.append(tr);
    }
    table.append(body);wrap.append(table);details.append(wrap);
    panel.append(details);
  }
}
function evictSavedRun(name){
  plotRuns.delete(name);
  timelineSelected.delete(name);
  timelineOverlays.delete(name);
  groupRunColors.delete(name);
  if(timelineName===name){timelineName='';timelineData=null;}
  if(analysisName===name)loadAnalysis('');
}
async function history(){
  const rows=await api('/history');
  renderBatchGroups(rows);
  refreshBatchPerformance();
  renderSavedRunsManager(rows);
  if(analysisName&&!rows.some(x=>x.name===analysisName&&x.has_timeline)){
    await loadAnalysis('');
  }
  renderTrajectoryRunList();
}
async function refresh(){
  const data=await api('/status');
  showStatus(data);
}
const CONTROLLER_LABELS={
  RPP:'RPP',SMC_1S:'SMC-1s (Legacy)',SMC_EY_1ST:'SMC-y1',SMC_EY_2ND:'SMC-y2',SMC_EX_1ST:'SMC-x1',
  SMC_EX_2ND:'SMC-x2',SMC_2S:'SMC-2s (old)'
};
const SHORT_PATHS={straight:'Str',circle:'Arc',right_angles:'Rect',curve:'Sine'};
function controllerDisplayName(name){
  return CONTROLLER_LABELS[name]||name||'—';
}
function compactRunLabel(name,summary={},batch=null,withId=false){
  const match=String(name||'').match(
    /^(rpp|sy1|ey1|ey2|sx1|sx2)-(str|arc|rect|sine)-(M|[A-Z]{1,3})-([0-9]{12})-([0-9a-f]{4})$/);
  if(match){
    const controller={rpp:'RPP',sy1:'SMC-1s (Legacy)',ey1:'SMC-y1',ey2:'SMC-y2',sx1:'SMC-x1',sx2:'SMC-x2'}[match[1]];
    const path={str:'Str',arc:'Arc',rect:'Rect',sine:'Sine'}[match[2]];
    return controller+' · '+path+' · '+match[3]+(withId?' · '+match[5]:'');
  }
  if(!name)return '—';
  const controller=controllerDisplayName(summary.controller||'Run');
  const path=SHORT_PATHS[summary.path]||summary.path||'?';
  const pose=shortPose(batch?.pose);
  return controller+' · '+path+' · '+pose+(withId?' · '+String(name).slice(-5):'');
}
function activate(view){
  for(const b of document.querySelectorAll('.section-tabs [data-view]'))
    b.classList.toggle('active',b.dataset.view===view);
  for(const area of document.querySelectorAll('.tracker-view'))
    area.hidden=area.dataset.view!==view;
  if(view==='setup')draw();
  if(view==='experiments'){renderChart();drawTimeline();}
  if(view==='analysis')renderSingleRunSeries();
  requestAnimationFrame(()=>{
    for(const graph of document.querySelectorAll('.tracker-plot'))
      if(graph._fullLayout&&visiblePlot(graph))window.Plotly.Plots.resize(graph).catch(()=>{});
  });
}
for(const button of document.querySelectorAll('.section-tabs [data-view]'))
  button.onclick=()=>activate(button.dataset.view);
for(const check of document.querySelectorAll('.controller-run-check')){
  check.addEventListener('change',()=>{
    const selected=[...document.querySelectorAll('.controller-run-check:checked')];
    if(!selected.length){check.checked=true;notify('Select at least one controller.',true);return;}
    if(check.checked)$('controller-select').value=check.value;
    else if($('controller-select').value===check.value)
      $('controller-select').value=selected[0].value;
    highlightActiveController();
    updateBatchSelectionCount();
    lastPreviewKey='';guardedPreview();
  });
}

for(const id of [
  'path-kind','controller-select','pose-x','pose-y','pose-yaw',
  'heading-initial-gain','heading-terminal-gain','heading-initial-tolerance',
  'heading-initial-boundary','heading-terminal-boundary',
  'heading-initial-switch','heading-terminal-switch',
  ...Array.from(document.querySelectorAll('.tuning-fields input')).map(el=>el.id).filter(Boolean)
]){
  $(id).addEventListener('change',()=>{
    if(id==='controller-select')highlightActiveController();
    if(id==='path-kind')resetPlotViews('tracker-map');
    window.TrackerMath?.refresh();
    if(id==='desired-speed'){updateTurningAllowance();updateRppEditor();}
    lastPreviewKey='';guardedPreview();
  });
}
$('desired-speed').addEventListener('input',()=>{updateTurningAllowance();updateRppEditor();});
$('carrot-radius').addEventListener('input',updateRppEditor);
$('new-seed').onclick=()=>{}; // compatibility only, no random pose UI.
// Named poses are included in Save YAML; localStorage is a legacy/session cache.
// No simulator respawn or controller restart is required for pose edits.
const POSE_STORAGE_KEY='scrobot-tracker-initial-poses-v1';
let posePresets={};
function getSavedPoses(){
  try{
    const value=JSON.parse(localStorage.getItem(POSE_STORAGE_KEY)||'{}');
    return value&&typeof value==='object'&&!Array.isArray(value)?value:{};
  }catch(_){return {};}
}
function saveStoredPoses(){
  try{localStorage.setItem(POSE_STORAGE_KEY,JSON.stringify(posePresets));return true;}
  catch(e){notify('Could not save browser presets: '+e.message,true);return false;}
}
function labelFromIndex(n){
  let result='';
  do{result=String.fromCharCode(65+n%26)+result;n=Math.floor(n/26)-1;}while(n>=0);
  return result;
}
function mergeSavedPoses(yamlPresets,browserPresets){
  const merged=structuredClone(yamlPresets);
  for(const [name,pose] of Object.entries(browserPresets||{})){
    if(!/^[A-Z]{1,3}$/.test(name)||!pose||typeof pose!=='object'||
       Object.keys(pose).sort().join(',')!=='x,y,yaw_deg'||
       !Number.isFinite(pose.x)||!Number.isFinite(pose.y)||
       !Number.isFinite(pose.yaw_deg)||Math.abs(pose.x)>7||
       Math.abs(pose.y)>6||Math.abs(pose.yaw_deg)>360)continue;
    if(!Object.hasOwn(merged,name)){merged[name]=structuredClone(pose);continue;}
    if(['x','y','yaw_deg'].every(key=>merged[name][key]===pose[key]))continue;
    // Preserve both versions if a browser pose differs from YAML.
    let i=0;while(Object.hasOwn(merged,labelFromIndex(i)))i++;
    merged[labelFromIndex(i)]=structuredClone(pose);
  }
  return merged;
}
function refreshPosePresets(selection=''){
  const sel=$('pose-preset');
  sel.replaceChildren();
  for(const name of Object.keys(posePresets).sort((a,b)=>a.length-b.length||a.localeCompare(b))){
    const option=document.createElement('option');
    option.value=name;
    const p=posePresets[name];
    option.textContent=name+' · ('+fmt(p.x,2)+', '+fmt(p.y,2)+', '+fmt(p.yaw_deg,1)+'°)';
    sel.append(option);
  }
  if(selection&&posePresets[selection])sel.value=selection;
  if(!sel.options.length){
    const opt=document.createElement('option');opt.value='';opt.textContent='No saved poses';
    sel.append(opt);
  }
  $('load-pose').disabled=!sel.value;
  $('delete-pose').disabled=!sel.value;
  renderBatchMatrix();
}
const BATCH_PATHS=[
  ['straight','Str'],['circle','Arc'],
  ['right_angles','Rect'],['curve','Sine']
];
let batchSelected=new Set(['Current|straight']);
let batchRunning=false,batchCancel=false,batchItems=[];
function batchControllers(){
  return [...document.querySelectorAll('.controller-run-check:checked')].map(x=>x.value);
}
function batchEntries(){
  const entries=[];
  const keys=['Current',...Object.keys(posePresets).sort((a,b)=>
    a.length-b.length||a.localeCompare(b))];
  for(const pose of keys)for(const [path] of BATCH_PATHS)
    if(batchSelected.has(pose+'|'+path))
      entries.push({pose,path});
  return entries;
}
function renderBatchMatrix(){
  const head=$('batch-matrix-head'),body=$('batch-matrix-body');
  if(!head||!body)return;
  head.replaceChildren();body.replaceChildren();
  const corner=document.createElement('th');
  corner.textContent='Pose \\ Path';head.append(corner);
  for(const [id,label] of BATCH_PATHS){
    const th=document.createElement('th');th.textContent=label;th.title={straight:'Straight',circle:'Open circle',right_angles:'Rectilinear',curve:'Sine'}[id]||id;head.append(th);
  }
  const poses=[['Current',{x:num('pose-x'),y:num('pose-y'),yaw_deg:num('pose-yaw')}],
    ...Object.entries(posePresets).sort((a,b)=>a[0].length-b[0].length||
      a[0].localeCompare(b[0]))];
  const allowed=new Set(poses.flatMap(([name])=>BATCH_PATHS.map(([path])=>name+'|'+path)));
  batchSelected=new Set([...batchSelected].filter(key=>allowed.has(key)));
  for(const [name,pose] of poses){
    const tr=document.createElement('tr'),th=document.createElement('th');
    th.textContent=shortPose(name);
    th.title=(name==='Current'?'Manual pose · ':'')+'('+fmt(pose.x,2)+', '+fmt(pose.y,2)+', '+fmt(pose.yaw_deg,1)+'°)';
    tr.append(th);
    for(const [path] of BATCH_PATHS){
      const td=document.createElement('td'),box=document.createElement('input');
      const key=name+'|'+path;
      box.type='checkbox';box.checked=batchSelected.has(key);
      box.disabled=batchRunning;
      box.setAttribute('aria-label',name+' × '+path);
      box.onchange=()=>{
        if(box.checked)batchSelected.add(key);else batchSelected.delete(key);
        updateBatchSelectionCount();
      };
      td.append(box);tr.append(td);
    }
    body.append(tr);
  }
  updateBatchSelectionCount();
}
function updateBatchSelectionCount(){
  $('batch-matrix-count').textContent=batchEntries().length+' cases';
  $('batch-selection-summary').textContent=
    (batchEntries().length*batchControllers().length)+' planned runs';
  $('run').disabled=busy||batchRunning||Boolean(lastStatus?.trial_running)||
    Boolean(lastStatus?.controller_error)||!batchEntries().length||!batchControllers().length;
}
$('batch-all').onclick=()=>{
  batchSelected=new Set(['Current',...Object.keys(posePresets)].flatMap(
    name=>BATCH_PATHS.map(([path])=>name+'|'+path)));
  renderBatchMatrix();
};
$('batch-none').onclick=()=>{batchSelected.clear();renderBatchMatrix();};
async function runBatch(){
  if(batchRunning)return;
  const entries=batchEntries(),controllers=batchControllers();
  if(!entries.length||!controllers.length){
    notify('Select pose–path cells and at least one controller.',true);return;
  }
  const original=readForm();
  const batchId='batch_'+Date.now().toString(36)+'_'+
    Math.floor(Math.random()*1679616).toString(36);
  const planned=entries.flatMap(e=>controllers.map(controller=>({
    ...e,controller,poseValue:e.pose==='Current'?
      structuredClone(original.pose):structuredClone(posePresets[e.pose])
  })));
  if(planned.length>200){
    notify('Limit a batch to 200 trials.',true);return;
  }
  batchRunning=true;batchCancel=false;batchItems=[];
  $('run').disabled=true;setButtons();
  $('batch-results').replaceChildren();renderBatchMatrix();
  try{
    for(let i=0;i<planned.length;i++){
      if(batchCancel)break;
      const item=planned[i];
      const label=(i+1)+'/'+planned.length+' · '+controllerDisplayName(item.controller)+
        ' · '+(SHORT_PATHS[item.path]||item.path)+' · '+shortPose(item.pose);
      $('batch-progress').textContent=label;
      const line=document.createElement('div');
      line.className='batch-result-row';line.textContent=label+' · starting…';
      $('batch-results').append(line);
      try{
        const cfg=structuredClone(original);
        cfg.controller=item.controller;
        cfg.path=item.path;cfg.spawn_mode='manual';
        cfg.pose=structuredClone(item.poseValue);
        cfg.__batch={id:batchId,pose:item.pose,path:item.path};
        if(!cfg.pose)throw new Error('Saved pose '+item.pose+' was removed');
        const launched=await api('/run',cfg);
        const runId=launched.run_name;
        if(!runId)throw new Error('No run ID returned');
        while(!batchCancel){
          await new Promise(resolve=>setTimeout(resolve,1200));
          const stat=await api('/status');
          showStatus(stat);
          if(stat.run_name===runId&&stat.trial_running){
            const progress=label+' · '+phaseProgress(stat);
            line.textContent=progress;
            $('batch-progress').textContent=progress;
          }
          if(stat.run_name===runId&&!stat.trial_running){
            const summary=stat.summary||{};
            if(summary.status==='success'||summary.status==='error'||
               summary.status==='cancelled'){
              const phases=summary.phases||{};
              const timings=[['initial_heading','Init'],['terminal_heading','Term']]
                .filter(([key])=>phases[key]?.enabled)
                .map(([key,title])=>title+' '+phases[key].status+' '+fmt(phases[key].duration_sim_s,2)+' s');
              line.textContent=label+' · '+summary.status+
                (timings.length?' · '+timings.join(' · '):'')+
                (summary.error?' · '+summary.error:'');
              line.dataset.runStatus=summary.status;
              batchItems.push({item,runId,status:summary.status});
              break;
            }
          }
          if(!stat.trial_running&&stat.trial_exit_code!==null)
            throw new Error('Trial process exited without a finalized result');
          if(stat.controller_error)throw new Error(stat.controller_error);
          if(!stat.stack_running&&!stat.trial_running)
            throw new Error('Simulation stopped before trial completed');
        }
      }catch(error){
        line.textContent=label+' · error · '+error.message;
        line.dataset.runStatus='error';
        batchItems.push({item,status:'error',error:error.message});
        // Start each next run from an isolated fresh world, including after a failure.
      }
      await history();
    }
    $('batch-progress').textContent=batchCancel?
      'Batch cancelled · '+batchItems.length+'/'+planned.length+' completed':
      'Batch finished · '+batchItems.filter(x=>x.status==='success').length+
      '/'+planned.length+' successful';
  }finally{
    batchRunning=false;setButtons();
    performanceBatchId=batchId;
    renderBatchMatrix();await history();
    // Automatically inspect the first recorded group of this batch so a
    // completed trial does not leave the plots on an empty/older selection.
    const completed=[...savedBatchGroups.values()].filter(g=>g.id===batchId);
    const group=completed.find(g=>g.runs.some(row=>row.summary?.status==='success'&&(row.has_trace||row.has_timeline)))||
      completed.find(g=>g.runs.some(row=>row.has_timeline||row.has_trace))||completed[0];
    if(group)await inspectBatchGroup(group.key);else renderChart();
  }
}
function launchBatch(){
  if(batchRunning||busy||lastStatus?.trial_running)return;
  activate('experiments');
  runBatch().catch(e=>{
    batchRunning=false;batchCancel=true;renderBatchMatrix();setButtons();
    notify('Batch stopped: '+e.message,true);
  });
}

posePresets=getSavedPoses();
refreshPosePresets();
$('pose-preset').onchange=()=>refreshPosePresets($('pose-preset').value);
$('save-pose').onclick=()=>{
  if(lastStatus?.trial_running){notify('Stop the active trial before editing poses.',true);return;}
  const pose={x:num('pose-x'),y:num('pose-y'),yaw_deg:num('pose-yaw')};
  if(!Number.isFinite(pose.x)||!Number.isFinite(pose.y)||!Number.isFinite(pose.yaw_deg)||
     Math.abs(pose.x)>7||Math.abs(pose.y)>6||Math.abs(pose.yaw_deg)>360){
    notify('Invalid initial pose.',true);return;
  }
  let i=0;while(Object.hasOwn(posePresets,labelFromIndex(i)))i++;
  const name=labelFromIndex(i);
  posePresets[name]=pose;
  if(saveStoredPoses()){refreshPosePresets(name);notify('Pose '+name+' saved locally. Use Save YAML to persist all presets.');}
};
$('load-pose').onclick=()=>{
  if(lastStatus?.trial_running){notify('Stop the active trial before editing poses.',true);return;}
  const name=$('pose-preset').value,p=posePresets[name];
  if(!p)return;
  for(const [id,value]of [['pose-x',p.x],['pose-y',p.y],['pose-yaw',p.yaw_deg]])$(id).value=value;
  lastPreviewKey='';guardedPreview();notify('Loaded initial pose '+name+'.');
};
$('delete-pose').onclick=()=>{
  const name=$('pose-preset').value;
  if(!name||!posePresets[name])return;
  delete posePresets[name];
  if(saveStoredPoses()){refreshPosePresets();notify('Deleted pose '+name+'. Save YAML to keep the deletion.');}
};
// Custom pose placement uses the current Plotly axis transforms.
const setupGraph=$('tracker-map');
$('map-place').onclick=()=>setMapTool(mapTool==='place'?'pan':'place');
function mapDataPoint(event){
  const full=setupGraph._fullLayout;if(!full)return null;
  const rect=setupGraph.getBoundingClientRect(),xa=full.xaxis,ya=full.yaxis;
  const px=event.clientX-rect.left-xa._offset,py=event.clientY-rect.top-ya._offset;
  if(px<0||px>xa._length||py<0||py>ya._length)return null;
  const x=xa.p2d(px),y=ya.p2d(py);
  return Number.isFinite(x)&&Number.isFinite(y)?{x,y}:null;
}
setupGraph.addEventListener('pointerdown',event=>{
  if(mapTool!=='place'||event.button!==0||event.target.closest('.modebar,.legend'))return;
  const point=mapDataPoint(event);if(!point)return;
  event.preventDefault();event.stopImmediatePropagation();
  if(lastStatus?.trial_running){notify('Stop the trial before changing its starting pose.',true);return;}
  mapGesture={id:event.pointerId,start:point,screenX:event.clientX,screenY:event.clientY};
  setupGraph.setPointerCapture(event.pointerId);
},{capture:true});
setupGraph.addEventListener('pointermove',event=>{
  if(mapGesture?.id!==event.pointerId)return;
  event.preventDefault();event.stopImmediatePropagation();
  const point=mapDataPoint(event);
  if(point&&Math.hypot(event.clientX-mapGesture.screenX,event.clientY-mapGesture.screenY)>5)
    mapGesture.yaw=Math.atan2(point.y-mapGesture.start.y,point.x-mapGesture.start.x)*180/Math.PI;
},{capture:true});
function finishPlacement(event){
  if(mapGesture?.id!==event.pointerId)return;
  const gesture=mapGesture;mapGesture=null;
  if(setupGraph.hasPointerCapture(event.pointerId))setupGraph.releasePointerCapture(event.pointerId);
  if(event.type!=='pointerup')return;
  event.preventDefault();event.stopImmediatePropagation();
  if(lastStatus?.trial_running)return;
  spawnVisible();
  $('pose-x').value=Math.max(-7,Math.min(7,gesture.start.x)).toFixed(3);
  $('pose-y').value=Math.max(-6,Math.min(6,gesture.start.y)).toFixed(3);
  if(Number.isFinite(gesture.yaw))$('pose-yaw').value=gesture.yaw.toFixed(1);
  lastPreviewKey='';guardedPreview();
}
for(const type of ['pointerup','pointercancel','lostpointercapture'])
  setupGraph.addEventListener(type,finishPlacement,{capture:true});
for(const group of ['comparison','analysis']){
  $(group==='comparison'?'link-comparison-time':'link-analysis-time').onchange=()=>{
    syncedRanges.delete(group);
    if(group==='comparison')renderChart(true);else renderSingleRunSeries();
  };
}
for(const name of ['shared','rpp','smc_ey_1st','smc_ey_2nd','smc_ex_1st','smc_ex_2nd']){
  $('reset-'+name).onclick=()=>{
    if(!defaultSettings){notify('Tracker defaults have not loaded.',true);return;}
    const current=readForm();
    if(!current)return;
    // Reset exactly one category, leaving the other two, path, initial pose
    // and controller selection unchanged.
    current[name]=name==='rpp'?structuredClone(RPP_DEFAULTS):
      structuredClone(defaultSettings[name]);
    setForm(current);
    lastPreviewKey='';
    guardedPreview();
    notify('Reset '+name.toUpperCase()+
      ' parameters to baseline. Save Lab YAML to keep these values.');
  };
}
$('publish-main').onclick=()=>operate(async()=>{
  const controller=$('publish-controller').value;
  if(!confirm('Publish '+controllerDisplayName(controller)+
      ' with its current Tracker parameters as the production Nav2 FollowPath controller? '+
      'A backup will be created and Main must be restarted.'))return;
  const result=await api('/publish',{
    settings:readForm(),controller,confirm:true
  });
  notify('Published '+controllerDisplayName(result.published)+
    ' to main Nav2. Backup: '+result.backup+
    '. Restart Main simulation.'+
    (result.smc_plugin_rebuild_required?
      ' Rebuild scrobot_tracker_controller for the production SMC alias.':''));
});
$('save-settings').onclick=()=>operate(async()=>{
  await api('/save',readForm());
  notify('Saved tracking_lab.yaml with '+Object.keys(posePresets).length+' named poses (lab-only).');
});
$('load-settings').onclick=()=>operate(async()=>{
  const yaml=await api('/config');
  if(JSON.stringify(yaml.pose_presets||{})!==JSON.stringify(posePresets)&&
     !confirm('Load YAML will replace your current named pose presets, including any unsaved browser-only poses. Continue?'))return;
  setForm(yaml);
  lastPreviewKey='';await refreshPreview();
  notify('Loaded Tracker Lab YAML, including '+Object.keys(posePresets).length+' named poses.');
});
$('start').onclick=()=>operate(async()=>{
  await api('/start',readForm());
  notify('Starting headless tracking world and calibrated SCROBOT wheel physics.');
});
$('reset').onclick=()=>operate(async()=>{
  await api('/reset',readForm());
  notify('Respawning robot at the selected initial pose and resetting Gazebo physics.');
});
$('run').onclick=launchBatch;
$('cancel').onclick=()=>operate(async()=>{
  if(batchRunning)batchCancel=true;
  await api('/abort',{});
  notify(batchRunning?'Batch cancelled; current trial stopping.':
    'Requested trial cancellation; robot command stops.');
});
$('stop').onclick=()=>operate(async()=>{
  await api('/stop',{});notify('Tracker simulation stopped.');
});
$('gz-toggle').onclick=()=>operate(async()=>{
  const open=Boolean(lastStatus?.gazebo_gui?.running);
  await api(open?'/gazebo/close':'/gazebo/open',{});
  notify(open?'Gazebo closed.':'Opening Gazebo.');
});
$('rviz-toggle').onclick=()=>operate(async()=>{
  const open=Boolean(lastStatus?.rviz_running);
  await api(open?'/rviz/close':'/rviz/open',{});
  notify(open?'RViz closed.':'Opening RViz.');
});
// Shared goal XY tolerance also sets the convergence zone.
$('goal-xy').addEventListener('input',()=>{
  comparisonKey=null;comparisonRequest++;
  renderChart(true);
  renderSingleRunSeries();
  clearTimeout(convergenceRefreshTimer);
  convergenceRefreshTimer=setTimeout(()=>{
    refreshCommonComparison();refreshBatchPerformance();
  },140);
});
$('goal-xy').addEventListener('change',()=>{
  clearTimeout(convergenceRefreshTimer);comparisonKey=null;
  refreshCommonComparison();refreshBatchPerformance();
});
$('goal-yaw').addEventListener('input',()=>{
  renderChart(true);
  renderSingleRunSeries();
});
$('timeline-slider').oninput=drawTimeline;
$('clear-history').onclick=()=>{
  if(!confirm('Permanently delete ALL saved Tracker Lab experiments?'))return;
  operate(async()=>{const r=await api('/history/clear',{confirm:true});
    ++inspectionSeq;
    plotRuns.clear();
    timelineSelected.clear();groupRunColors.clear();timelineOverlays.clear();
    activeBatchGroup='';
    await loadAnalysis('');
    await loadTimeline('');
    await history();renderChart();
    notify('Deleted '+r.deleted+' tracking experiments.');});
};
(async()=>{
  try{
    defaultSettings=await api('/defaults');
    showPhysicalLimits(await api('/physical-limits'));
    const x=await api('/config');setForm(x,{mergeBrowserPresets:true});
    await refreshPreview();
    await refresh();await history();
    renderSingleRunSeries();
  }catch(e){notify(e.message,true);}
  initializing=false;
  setInterval(async()=>{
    if(busy)return;
    try{await refresh();}catch(e){$('action-state').textContent=e.message;}
  },1800);
  setInterval(async()=>{if(!busy)try{await history();}catch(e){}},9000);
})();
