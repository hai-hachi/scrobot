'use strict';
// SCROBOT Tracker UI. All side effects require explicit server actions.
const $=id=>document.getElementById(id);
const ns='http://www.w3.org/2000/svg';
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
const LIVE_PLOT_COLOR='#F4BB66';
const timelineOverlays=new Map();
const timelineSelected=new Set();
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
    'reset-shared':!trial,'reset-rpp':!trial,'reset-smc_1s':!trial,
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
  if($('card-smc_1s')?.querySelector('.smc-tab-root'))updateSmcSaturation();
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
  smc_1s:{
    id:'smc1',
    single:['k-x','eta-x','phi-x'],
    coupled:['lambda-y','lambda-x','k-s','singular-guard','eta','phi'],
    saturation:{single:['eta-x','phi-x'],coupled:['eta','phi']},
    math:{single:['smc1-single','smc1-v'],
      coupled:['smc1-s','smc1-coupled','smc1-omega']},
    symbols:{'k-x':'kₓ','eta-x':'ηₓ','phi-x':'φₓ',
      'lambda-y':'λᵧ','lambda-x':'λₓ','k-s':'kₛ',
      'singular-guard':'δ_D',eta:'η',phi:'φ'}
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
    const real=$(spec.id+'-'+(name==='smc_1s'?'use-saturation':'use_saturation'));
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
    const real=fields.get(idByKey(name==='smc_1s'?'use-saturation':'use_saturation'));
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
      button.textContent=tab==='single'?'Single':'Coupled';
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
      title.textContent='How it works';
      guide.append(title,equations);
      section.append(guide);
      const pane=document.createElement('div');
      pane.className='smc-parameter-pane';
      const paneTitle=document.createElement('h3');
      paneTitle.textContent=tab==='single'?'Single parameters':'Coupled parameters';
      pane.append(paneTitle);
      const regular=document.createElement('div');
      regular.className='smc-tuning-params';
      const saturated=document.createElement('div');
      saturated.className='smc-tuning-params smc-sat-fields';
      for(const key of spec[tab]){
        const field=fields.get(idByKey(key));
        if(!field)throw new Error('SMC parameter not found: '+idByKey(key));
        const label=field.querySelector('label');
        if(label){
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

const smcKeys=['lambda_y','k_s','k_x','eta','phi','eta_x','phi_x',
  'singular_guard'];
const physicalSMCLimits=()=>({
  max_angular_cmd:physicalLimits?.max_angular_radps??2.4933275,
  max_linear_accel:physicalLimits?.max_linear_accel_mps2??2.0943951,
  max_angular_accel:physicalLimits?.max_angular_accel_radps2??9.973310,
});
function smcInputId(group,key){
  return 'smc'+group+'-'+key.replaceAll('_','-');
}
function readFullSMC(group){
  const keys=group==='1'?[...smcKeys,'lambda_x']:smcKeys;
  const out=Object.fromEntries(keys.map(key=>[key,num(smcInputId(group,key))]));
  out.use_saturation=$(smcInputId(group,'use_saturation')).checked;
  return {...out,...physicalSMCLimits()};
}
function setFullSMC(group,config){
  for(const [key,value] of Object.entries(config)){
    const element=$(smcInputId(group,key));
    if(!element)continue;
    if(key==='use_saturation')element.checked=value;
    else element.value=value;
  }
}
const exControllerKeys={
  smc_ex_1st:['lam','k_x','k_s','eta1','phi1','eta2','phi2',
    'singular_guard'],
  smc_ex_2nd:['c_x','lam','k_d','k_a','eta1','phi1','eta2','phi2',
    'singular_guard']
};
function readExSMC(name){
  const out=Object.fromEntries(exControllerKeys[name].map(key=>[
    key,num(name+'-'+key)]));
  out.use_saturation=$(name+'-use_saturation').checked;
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
      terminal_enabled:$('heading-terminal-enabled').checked,
      initial_gain:num('heading-initial-gain'),
      terminal_gain:num('heading-terminal-gain'),
      initial_boundary_rad:num('heading-initial-boundary'),
      terminal_boundary_rad:num('heading-terminal-boundary'),
      initial_switch_radps:num('heading-initial-switch'),
      terminal_switch_radps:num('heading-terminal-switch')
    },
    rpp:readRppForm(),
    smc_1s:readFullSMC('1'),
    smc_ex_1st:readExSMC('smc_ex_1st'),
    smc_ex_2nd:readExSMC('smc_ex_2nd')
  };
}
function setForm(x){
  settings=structuredClone(x);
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
  setFullSMC('1',x.smc_1s);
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
  for(const name of ['rpp','smc_1s','smc_ex_1st','smc_ex_2nd']){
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
function shape(name,attrs){
  const item=document.createElementNS(ns,name);
  for(const[k,v]of Object.entries(attrs))item.setAttribute(k,String(v));
  return item;
}
// Equal meters per SVG unit on both axes. Fit the selected path + pose.
let mapViewport={scale:45,cx:4,cy:0};
let mapAutoFit=true,mapTool='place',mapGesture=null;
const MAP_MIN_SCALE=5,MAP_MAX_SCALE=1000;
function setMapTool(tool){
  mapTool=tool;
  const svg=$('tracker-map');
  svg.dataset.tool=tool;
  for(const button of document.querySelectorAll('[data-map-tool]')){
    const selected=button.dataset.mapTool===tool;
    button.classList.toggle('is-selected',selected);
    button.setAttribute('aria-pressed',String(selected));
  }
}
function changeMapScale(factor,screenX=450,screenY=225){
  const beforeX=wx(screenX),beforeY=wy(screenY);
  const scale=Math.max(MAP_MIN_SCALE,Math.min(MAP_MAX_SCALE,mapViewport.scale*factor));
  mapViewport.scale=scale;
  mapViewport.cx=beforeX-(screenX-450)/scale;
  mapViewport.cy=beforeY+(screenY-225)/scale;
  mapAutoFit=false;
  draw();
}
function autoscaleMap(){
  mapAutoFit=true;draw();
}
const px=x=>450+(x-mapViewport.cx)*mapViewport.scale;
const py=y=>225-(y-mapViewport.cy)*mapViewport.scale;
const wx=x=>(x-450)/mapViewport.scale+mapViewport.cx;
const wy=y=>mapViewport.cy-(y-225)/mapViewport.scale;
function fitSetupMap(){
  const samples=[...(preview?.points||[])];
  if(preview?.pose)samples.push([preview.pose.x,preview.pose.y]);
  if(live?.last_truth)samples.push([live.last_truth.x,live.last_truth.y]);
  if(!samples.length)samples.push([0,0],[8,0]);
  const xs=samples.map(p=>p[0]),ys=samples.map(p=>p[1]);
  const minX=Math.min(...xs)-.75,maxX=Math.max(...xs)+.75;
  const minY=Math.min(...ys)-.75,maxY=Math.max(...ys)+.75;
  mapViewport={cx:(minX+maxX)/2,cy:(minY+maxY)/2,
    scale:Math.min(840/Math.max(maxX-minX,1),390/Math.max(maxY-minY,1))};
}
function addLine(g,a,b,color,width=1,dash=''){
  const el=shape('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],
      stroke:color,'stroke-width':width});
  if(dash)el.setAttribute('stroke-dasharray',dash);
  g.append(el);
}
function draw(){
  const grid=$('map-grid'),p=$('map-path'),g=$('map-trace'),a=$('map-start');
  for(const item of [grid,p,g,a])item.replaceChildren();
  if(mapAutoFit)fitSetupMap();
  const x0=wx(0),x1=wx(900),y0=wy(450),y1=wy(0);
  // Draw minor 0.2 m grid first, beneath 1 m lines. Keep the tick
  // count bounded even when zoomed out to preserve SVG performance.
  for(let k=Math.ceil(x0*5);k<=Math.floor(x1*5);k++){
    if(k%5===0)continue;
    const x=k/5;
    addLine(grid,[px(x),10],[px(x),440],'#1a2b39',.35);
  }
  for(let k=Math.ceil(y0*5);k<=Math.floor(y1*5);k++){
    if(k%5===0)continue;
    const y=k/5;
    addLine(grid,[10,py(y)],[890,py(y)],'#1a2b39',.35);
  }
  for(let x=Math.ceil(x0);x<=Math.floor(x1);x++)
    addLine(grid,[px(x),10],[px(x),440],'#203444',.8);
  for(let y=Math.ceil(y0);y<=Math.floor(y1);y++)
    addLine(grid,[10,py(y)],[890,py(y)],'#203444',.8);
  if(px(0)>=0&&px(0)<=900)addLine(grid,[px(0),10],[px(0),440],'#3b596a',1.2);
  if(py(0)>=0&&py(0)<=450)addLine(grid,[10,py(0)],[890,py(0)],'#3b596a',1.2);
  const pts=preview?.points||[];
  if(pts.length){
    const data=pts.map(q=>px(q[0])+','+py(q[1])).join(' ');
    p.append(shape('polyline',{points:data,fill:'none',stroke:'#42d0c2',
      'stroke-width':1.5,'stroke-linejoin':'round','stroke-linecap':'round'}));
    // Show the discrete waypoints while keeping the reference polyline continuous.
    for(const point of pts){
      p.append(shape('circle',{cx:px(point[0]),cy:py(point[1]),r:1.5,
        fill:'#a5f3e5','fill-opacity':.9}));
    }
    for(const [i,col]of [[0,'#67e4cb'],[pts.length-1,'#e6f2fc']]){
      p.append(shape('circle',{cx:px(pts[i][0]),cy:py(pts[i][1]),
        r:6,fill:col,stroke:'#17333a','stroke-width':2}));
    }
  }
  const trace=live?.trace||[];
  if(trace.length>=2)g.append(shape('polyline',{
    points:trace.map(q=>px(q.x)+','+py(q.y)).join(' '),
    fill:'none',stroke:'#f4bb66','stroke-width':1.75,'stroke-linecap':'round'}));
  if(preview?.pose){
    const init=preview.pose,yaw=init.yaw_deg*Math.PI/180;
    const x=px(init.x),y=py(init.y);
    a.append(shape('circle',{cx:x,cy:y,r:13,
      fill:'#7da9ff','fill-opacity':.14,stroke:'#7da9ff',
      'stroke-width':1.6,'stroke-dasharray':'4 3'}));
    addLine(a,[x,y],[x+24*Math.cos(yaw),y-24*Math.sin(yaw)],'#7da9ff',3);
  }
  if(live?.last_truth){
    const r=live.last_truth,x=px(r.x),y=py(r.y);
    a.append(shape('circle',{cx:x,cy:y,r:8,
      fill:'#f4bb66',stroke:'#fff1d6','stroke-width':1.5}));
    addLine(a,[x,y],[x+18*Math.cos(r.yaw),y-18*Math.sin(r.yaw)],'#f4bb66',3);
  }
  const overlay=$('map-interaction');
  overlay.replaceChildren();
  if(mapGesture?.type==='zoom'){
    const start=mapGesture.start,end=mapGesture.current;
    overlay.append(shape('rect',{x:Math.min(start[0],end[0]),
      y:Math.min(start[1],end[1]),width:Math.abs(end[0]-start[0]),
      height:Math.abs(end[1]-start[1]),fill:'#76aaf8',
      'fill-opacity':.12,stroke:'#76aaf8','stroke-width':1.5,
      'stroke-dasharray':'5 4','pointer-events':'none'}));
  }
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
function chartText(group,content,attrs){
  const node=shape('text',attrs);
  node.textContent=content;
  group.append(node);
}
// Independent data-space viewports. SVG axes and text are redrawn at
// their original size; only the visible data domain changes.
const plotViewports=new Map();
function resetPlotViews(prefix){
  for(const [id,entry] of plotViewports)
    if(id.startsWith(prefix))entry.view=window.TrackerTimelineGeometry.fitViewport();
}
function plotViewport(svg,box,redraw){
  let entry=plotViewports.get(svg.id);
  if(entry){entry.redraw=redraw;return entry;}
  const geo=window.TrackerTimelineGeometry;
  entry={view:geo.fitViewport(),redraw,gesture:null,box};
  plotViewports.set(svg.id,entry);
  const tools=document.createElement('div');
  tools.className='chart-tools';
  tools.setAttribute('role','toolbar');
  tools.setAttribute('aria-label','Zoom and pan '+svg.id);
  function change(view){entry.view=view;entry.redraw();}
  for(const [label,title,action] of [
    ['−','Zoom out',()=>change(geo.zoomViewport(entry.view,.8))],
    ['+','Zoom in',()=>change(geo.zoomViewport(entry.view,1.25))],
    ['Fit','Fit all data',()=>change(geo.fitViewport())]
  ]){
    const button=document.createElement('button');
    button.type='button';button.className='btn outline small';
    button.textContent=label;button.title=title;
    button.setAttribute('aria-label',title);
    button.onclick=action;tools.append(button);
  }
  const hint=document.createElement('span');
  hint.className='chart-tool-hint';hint.textContent='Scroll to zoom · Drag to pan';
  tools.append(hint);svg.before(tools);
  svg.classList.add('interactive-plot');
  svg.setAttribute('tabindex','0');
  function point(event){
    const matrix=svg.getScreenCTM();
    if(!matrix)return null;
    const p=svg.createSVGPoint();p.x=event.clientX;p.y=event.clientY;
    const local=p.matrixTransform(matrix.inverse());
    return {x:(local.x-box.left)/(box.right-box.left),
      y:(local.y-box.top)/(box.bottom-box.top)};
  }
  const inside=p=>p&&p.x>=0&&p.x<=1&&p.y>=0&&p.y<=1;
  svg.addEventListener('wheel',event=>{
    const p=point(event);if(!inside(p))return;
    event.preventDefault();
    change(geo.zoomViewport(entry.view,event.deltaY<0?1.15:1/1.15,p.x,p.y));
  },{passive:false});
  svg.addEventListener('pointerdown',event=>{
    if(event.button!==0||entry.gesture)return;
    const p=point(event);if(!inside(p))return;
    event.preventDefault();
    entry.gesture={id:event.pointerId,start:p,view:entry.view};
    svg.setPointerCapture(event.pointerId);
    svg.classList.add('is-panning');
  });
  svg.addEventListener('pointermove',event=>{
    const g=entry.gesture;if(!g||g.id!==event.pointerId)return;
    const p=point(event);if(!p)return;
    change(geo.panViewport(g.view,p.x-g.start.x,p.y-g.start.y));
  });
  function finish(event){
    if(entry.gesture?.id!==event.pointerId)return;
    entry.gesture=null;svg.classList.remove('is-panning');
    if(svg.hasPointerCapture(event.pointerId))svg.releasePointerCapture(event.pointerId);
  }
  for(const type of ['pointerup','pointercancel','lostpointercapture'])
    svg.addEventListener(type,finish);
  svg.addEventListener('dblclick',event=>{event.preventDefault();change(geo.fitViewport());});
  svg.addEventListener('keydown',event=>{
    const key=event.key;
    if(!['+','=','-','0','ArrowLeft','ArrowRight','ArrowUp','ArrowDown'].includes(key))return;
    event.preventDefault();
    if(key==='0')change(geo.fitViewport());
    else if(key==='+'||key==='=')change(geo.zoomViewport(entry.view,1.25));
    else if(key==='-')change(geo.zoomViewport(entry.view,.8));
    else change(geo.panViewport(entry.view,key==='ArrowLeft'?.1:key==='ArrowRight'?-.1:0,
      key==='ArrowUp'?.1:key==='ArrowDown'?-.1:0));
  });
  return entry;
}
function plotClip(svg,box,id){
  const defs=shape('defs',{}),clip=shape('clipPath',{id});
  clip.append(shape('rect',{x:box.left,y:box.top,
    width:box.right-box.left,height:box.bottom-box.top}));
  defs.append(clip);svg.prepend(defs);
}
function renderMultiLineChart(svg,series,yLabel,guideLines=[],options={}){
  if(!svg)return;
  svg.replaceChildren();
  const valid=series.map(line=>({...line,points:(line.points||[]).filter(
    p=>Number.isFinite(p.t)&&Number.isFinite(p.y))})).filter(l=>l.points.length);
  const all=valid.flatMap(l=>l.points);
  const W=850,H=260,L=73,R=831,T=17,B=213;
  const box={left:L,right:R,top:T,bottom:B};
  const entry=plotViewport(svg,box,()=>renderMultiLineChart(svg,series,yLabel,guideLines,options));
  const xmax=Math.max(options.phase?.01:1,...all.map(p=>options.phase?Math.abs(p.t):p.t));
  const extent=Math.max(options.phase?.01:.1,...all.map(p=>Math.abs(p.y)),
    ...guideLines.map(x=>Math.abs(x)));
  const bounds=window.TrackerTimelineGeometry.viewBounds(
    {minX:options.phase?-1.1*xmax:0,maxX:options.phase?1.1*xmax:xmax,
      minY:options.phase?-1.1*extent:-extent,maxY:options.phase?1.1*extent:extent},entry.view);
  const spanX=bounds.maxX-bounds.minX,spanY=bounds.maxY-bounds.minY;
  const x=t=>L+(R-L)*(t-bounds.minX)/spanX;
  const y=v=>T+(B-T)*(bounds.maxY-v)/spanY;
  const tick=(v,step)=>{
    const digits=Math.max(0,Math.min(9,Math.ceil(-Math.log10(step))+1));
    return (Math.abs(v)<step*1e-8?0:v).toFixed(digits);
  };
  const clipId=svg.id+'-data-clip';
  plotClip(svg,box,clipId);
  const dataGroup=shape('g',{'clip-path':'url(#'+clipId+')'});
  for(let k=0;k<=5;k++){
    const t=bounds.minX+spanX*k/5;
    const px=x(t);
    addLine(svg,[px,T],[px,B],'#334958',.7,'3 5');
    chartText(svg,tick(t,spanX/5),{
      x:px,y:B+16,'text-anchor':'middle',class:'tick-label'});
  }
  for(let k=0;k<=4;k++){
    const v=bounds.minY+spanY*k/4;
    const py=y(v);
    addLine(svg,[L,py],[R,py],'#334958',.7,'3 5');
    chartText(svg,tick(v,spanY/4),{
      x:L-10,y:py+4,'text-anchor':'end',class:'tick-label'});
  }
  // A solid, neutral zero reference remains distinct from amber boundaries.
  if(bounds.minY<=0&&bounds.maxY>=0)
    addLine(dataGroup,[L,y(0)],[R,y(0)],'#91a6b5',.85);
  if(options.phase&&bounds.minX<=0&&bounds.maxX>=0)
    addLine(dataGroup,[x(0),T],[x(0),B],'#91a6b5',.85);
  for(const value of guideLines){
    addLine(dataGroup,[L,y(value)],[R,y(value)],'#f3c779',.6,'6 4');
  }
  for(const guide of options.manifolds||[]){
    const color=guide.boundary?'#f3c779':'#65d9c9';
    const dash=guide.boundary?'4 4':'7 3';
    if(Number.isFinite(guide.vertical)){
      addLine(dataGroup,[x(guide.vertical),T],[x(guide.vertical),B],color,.9,dash);
    }else{
      const m=guide.slope,b=guide.intercept||0;
      addLine(dataGroup,[L,y(m*bounds.minX+b)],[R,y(m*bounds.maxX+b)],color,.9,dash);
    }
  }
  addLine(svg,[L,T],[L,B],'#98b5c5',1.2);
  addLine(svg,[L,B],[R,B],'#98b5c5',1.2);
  chartText(svg,options.xLabel||'Time (s)',{
    x:(L+R)/2,y:H-9,'text-anchor':'middle',class:'axis-label'});
  chartText(svg,yLabel,{transform:'translate(15 112) rotate(-90)',
    x:0,y:0,'text-anchor':'middle',class:'axis-label'});
  if(!valid.length)chartText(svg,options.empty||'No saved telemetry selected',{
    x:(L+R)/2,y:110,'text-anchor':'middle',class:'empty-chart'});
  for(const line of valid){
    if(line.points.length>=2)dataGroup.append(shape('polyline',{
      points:line.points.map(p=>x(p.t).toFixed(2)+','+y(p.y).toFixed(2)).join(' '),
      fill:'none',stroke:line.color||'#55C9F6','stroke-width':1.2,
      'stroke-linejoin':'round','stroke-linecap':'round'
    }));
    if(options.phase){
      const first=line.points[0],last=line.points[line.points.length-1];
      dataGroup.append(shape('circle',{cx:x(first.t),cy:y(first.y),r:3,
        fill:'none',stroke:line.color||'#55C9F6','stroke-width':1}));
      dataGroup.append(shape('circle',{cx:x(last.t),cy:y(last.y),r:2.5,
        fill:line.color||'#55C9F6'}));
    }
  }
  svg.append(dataGroup);
}
function renderErrorOverlays(){
  for(const [key,label] of [
    ['ex','eₓ (m)'],['ey','eᵧ (m)'],['etheta','eθ (rad)']]){
    const series=[...plotRuns.values()].map(run=>({
      color:run.color,name:run.name,
      points:(run.errors||[]).map(p=>({t:p.t,y:p[key]}))
    }));
    const epsilon=key==='ey'?num('goal-xy'):null;
    renderMultiLineChart($('plot-'+key),series,label,
      epsilon===null?[]:[-epsilon,epsilon]);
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
  const selected=[...plotRuns.keys()].sort();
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
    column('Initial (s)',1,2);column('Tracking (s)',1,2);
    column('Terminal (s)',1,2);column('Total (s)',1,2);column('Status',1,2);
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
  const svg=$('timeline-map');
  const boxPixels={left:70,right:880,top:20,bottom:400};
  const entry=plotViewport(svg,boxPixels,drawTimeline);
  const grid=$('timeline-grid'),pathGroup=$('timeline-path'),
    traceGroup=$('timeline-trace'),markerGroup=$('timeline-carrot');
  for(const group of [grid,pathGroup,traceGroup,markerGroup])group.replaceChildren();
  const selected=[...timelineSelected].filter(id=>timelineOverlays.get(id)?.frames?.length);
  if(!selected.length){
    $('timeline-time').textContent='— s';
    return;
  }
  const focus=selected.includes(timelineName)?timelineName:selected[0];
  const focusData=timelineOverlays.get(focus);
  const frames=focusData.frames;
  const index=Math.min(Math.max(0,Number($('timeline-slider').value)||0),frames.length-1);
  const frame=frames[index],currentTime=frame.t;
  const selectedData=selected.map(id=>timelineOverlays.get(id));
  const allPoints=selectedData.flatMap(data=>data.reference?.points||[]);
  const allFrames=selectedData.flatMap(data=>data.frames||[]);
  const world=window.TrackerTimelineGeometry.geometry(allPoints,allFrames,entry.view);
  const {box,x,y,format}=world;
  const left=box.left,right=world.width-box.right,
    top=box.top,bottom=world.height-box.bottom;
  for(const v of world.xTicks){
    const at=x(v);
    addLine(grid,[at,top],[at,bottom],
      Math.abs(v)<1e-9?'#607985':'#263C4C',
      Math.abs(v)<1e-9?1.3:.7,'3 5');
    chartText(grid,format(v),{
      x:at,y:bottom+17,'text-anchor':'middle',class:'tick-label'});
  }
  for(const v of world.yTicks){
    const at=y(v);
    addLine(grid,[left,at],[right,at],
      Math.abs(v)<1e-9?'#607985':'#263C4C',
      Math.abs(v)<1e-9?1.3:.7,'3 5');
    chartText(grid,format(v),{
      x:left-8,y:at+3,'text-anchor':'end',class:'tick-label'});
  }
  addLine(grid,[left,top],[left,bottom],'#95AFBF',1.2);
  addLine(grid,[left,bottom],[right,bottom],'#95AFBF',1.2);
  chartText(grid,'X (m)',{x:(left+right)/2,y:world.height-8,
    'text-anchor':'middle',class:'axis-label'});
  chartText(grid,'Y (m)',{
    transform:'translate(18 '+(top+bottom)/2+') rotate(-90)',
    x:0,y:0,'text-anchor':'middle',class:'axis-label'});
  // Within a group, reference paths are identical: draw just one neutral
  // reference instead of four overlapping brightly colored copies.
  const path=focusData.reference?.points||[];
  if(path.length>1)pathGroup.append(shape('polyline',{
    points:path.map(p=>x(p[0])+','+y(p[1])).join(' '),
    fill:'none',stroke:'#849daa','stroke-width':.75,
    'stroke-dasharray':'5 5','stroke-opacity':'.75'
  }));
  for(const name of selected){
    const data=timelineOverlays.get(name);
    const color=groupRunColors.get(name)||plotRuns.get(name)?.color||'#55C9F6';
    const prior=data.frames.filter(f=>f.t<=currentTime);
    if(!prior.length)continue;
    const current=prior[prior.length-1],isFocus=name===focus;
    if(prior.length>1)traceGroup.append(shape('polyline',{
      points:prior.map(f=>x(f.x).toFixed(2)+','+y(f.y).toFixed(2)).join(' '),
      fill:'none',stroke:color,'stroke-width':isFocus?1.55:1.15,
      'stroke-opacity':isFocus?1:.82,'stroke-linecap':'round',
      'stroke-linejoin':'round'
    }));
    const rx=x(current.x),ry=y(current.y),ref=current.ref||{};
    if(Number.isFinite(ref.x)&&Number.isFinite(ref.y)){
      const cx=x(ref.x),cy=y(ref.y);
      // Carrot is a hollow marker in the SAME color as its robot.
      addLine(markerGroup,[rx,ry],[cx,cy],color,1.2,'3 3');
      if(isFocus&&Number.isFinite(ref.radius)&&ref.radius>0){
        markerGroup.append(shape('circle',{
          cx:rx,cy:ry,r:world.radius(ref.radius),
          fill:'none',stroke:color,'stroke-width':1,
          'stroke-dasharray':'4 5','stroke-opacity':'.30'
        }));
      }
      markerGroup.append(shape('circle',{
        cx,cy,r:isFocus?6.5:5.5,fill:'#101b26',
        stroke:color,'stroke-width':2.5
      }));
    }
    markerGroup.append(shape('circle',{
      cx:rx,cy:ry,r:isFocus?7.5:6.2,fill:color,
      stroke:isFocus?'#ffffff':color,'stroke-width':isFocus?1.4:.5
    }));
    addLine(markerGroup,[rx,ry],
      [rx+22*Math.cos(current.yaw),ry-22*Math.sin(current.yaw)],
      color,isFocus?2.5:1.8);
  }
  $('timeline-time').textContent=fmt(currentTime,2)+' s';
  const e=frame.errors||{},surface=frame.surfaces||{},ref=frame.ref||{};
  const phaseLabel={initial_heading:'Initial SMC',follow_path:'Tracking',
    terminal_heading:'Terminal SMC',dispatching:'Dispatch',complete:'Complete'};
  $('timeline-fields').textContent=
    controllerDisplayName(focusData.controller)+' · '+
    (phaseLabel[frame.phase]||'Tracking')+' · '+
    'eₓ '+fmt(e.ex,3)+' m · eᵧ '+fmt(e.ey,3)+' m · '+
    'eθ '+fmt(e.etheta,3)+' rad · '+
    's₁ '+fmt(surface.s1,3)+' · s₂ '+fmt(surface.s2,3)+
    ' · D '+fmt(surface.D,3)+' · '+
    'v '+fmt(frame.v,3)+' m/s · ω '+fmt(frame.w,3)+' rad/s';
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
    const color=groupRunColors.get(name)||'#7a929e';
    const button=document.createElement('button');
    button.type='button';
    button.className='trajectory-run-item';
    button.disabled=!selected;
    button.setAttribute('aria-pressed',String(name===timelineName&&selected));
    button.title=selected?'Focus '+name:'No trajectory telemetry for '+name;
    const swatch=document.createElement('span');
    swatch.className='trajectory-run-swatch';
    swatch.style.backgroundColor=color;
    const column=document.createElement('span');
    column.className='trajectory-run-description';
    const heading=document.createElement('strong');
    heading.textContent=controllerDisplayName(row.summary?.controller);
    const caption=document.createElement('small');
    caption.textContent=compactRunLabel(name,row.summary,row.batch).split(' · ').slice(1).join(' · ');
    const status=document.createElement('small');
    status.className='trajectory-run-status';
    status.textContent=selected?(row.summary?.status||'Saved'):'No trajectory';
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
  const smc=legacy||first||second;
  const lam=legacy?cfg.lambda_y:cfg.lam;
  const corrected=legacy&&Number.isFinite(cfg.lambda_x);
  const angularLabel=corrected?'eθ + λₓeₓ (rad)':'eθ (rad)';
  const angular=frames.map(f=>{
    const e=f.errors||{};
    return {t:e.ey,y:corrected?e.etheta+cfg.lambda_x*e.ex:e.etheta};
  });
  const angularGuides=[];
  const angularKnown=smc&&Number.isFinite(lam)&&(!legacy||corrected);
  if(angularKnown){
    angularGuides.push({slope:-lam});
    const phi=legacy?cfg.phi:cfg.phi2;
    if(cfg.use_saturation&&Number.isFinite(phi)&&phi>0)
      for(const sign of [-1,1])angularGuides.push({slope:-lam,intercept:sign*phi,boundary:true});
  }
  const angularText=angularKnown?(legacy?'s = eθ + λᵧeᵧ + λₓeₓ = 0':'s₂ = eθ + λeᵧ = 0'):
    smc?'Saved manifold parameters unavailable':mode?'No SMC manifold for this controller':'Select a saved run';
  $('analysis-phase-angular-label').textContent=angularText;
  renderMultiLineChart($('analysis-phase-angular'),[{color:'#55C9F6',points:angular}],
    angularLabel,[],{phase:true,xLabel:'eᵧ (m)',manifolds:angularGuides});
  const longitudinal=[];
  const longitudinalGuides=[];
  const secondKnown=second&&Number.isFinite(cfg.c_x);
  // x2 s1 is recorded by the controller. Recover its exact derivative
  // term rather than differentiating a moving/discontinuous PP carrot.
  if(secondKnown){
    for(const f of frames){
      const ex=f.errors?.ex,s1=f.surfaces?.s1;
      if(Number.isFinite(ex)&&Number.isFinite(s1))
        longitudinal.push({t:ex,y:s1-cfg.c_x*ex});
    }
    longitudinalGuides.push({slope:-cfg.c_x});
    if(cfg.use_saturation&&Number.isFinite(cfg.phi1)&&cfg.phi1>0)
      for(const sign of [-1,1])longitudinalGuides.push({slope:-cfg.c_x,
        intercept:sign*cfg.phi1,boundary:true});
  }else if(!second){
    for(let i=1;i<frames.length;i++){
      const a=frames[i-1],b=frames[i],dt=b.t-a.t;
      const ex=a.errors?.ex,next=b.errors?.ex;
      if(dt>1e-6&&Number.isFinite(ex)&&Number.isFinite(next))
        longitudinal.push({t:next,y:(next-ex)/dt});
    }
    if(legacy||first){
      longitudinalGuides.push({vertical:0});
      const phi=legacy?cfg.phi_x:cfg.phi1;
      if(cfg.use_saturation&&Number.isFinite(phi)&&phi>0)
        for(const sign of [-1,1])longitudinalGuides.push({vertical:sign*phi,boundary:true});
    }
  }
  $('analysis-phase-longitudinal-label').textContent=secondKnown?
    's₁ = ėₓ + cₓeₓ = 0 · controller derivative':
    second?'Saved cₓ or controller telemetry unavailable':
    legacy?'Longitudinal reaching target eₓ = 0 · sampled derivative':
    first?'s₁ = eₓ = 0 · sampled derivative':
    mode?'Sampled derivative · no SMC manifold':'Select a saved run';
  renderMultiLineChart($('analysis-phase-longitudinal'),
    [{color:'#F4BB66',points:longitudinal}],'ėₓ (m/s)',[],
    {phase:true,xLabel:'eₓ (m)',manifolds:longitudinalGuides});
  $('analysis-phase-legend').hidden=!mode;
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
      errors.push({color,points:selected.map(f=>({t:f.t,y:f.heading.s}))});
      portraits.push({color,points:selected.map(f=>({t:f.heading.s,y:f.heading.ds}))});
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
  const plots=[
    ['analysis-ex','eₓ (m)',[{color:'#55C9F6',points:series('ex')}],[]],
    ['analysis-ey','eᵧ (m)',[{color:'#F4BB66',points:series('ey')}],[]],
    ['analysis-etheta','eθ (rad)',[{color:'#BB99F7',points:series('etheta')}],[]],
    ['analysis-surfaces','s₁ / s₂',[
      {color:'#55C9F6',points:series('s1','surfaces')},
      {color:'#F4BB66',points:series('s2','surfaces')}],[]],
    ['analysis-singularity','D',[
      {color:'#F4BB66',points:series('D','surfaces')}],[]],
    ['analysis-rates','ds/dt',[],[]],
  ];
  const mode=analysisData?.controller;
  const cfg=analysisData?.config?.[mode?.toLowerCase()]||{};
  const guard=Number(cfg.singular_guard);
  if(Number.isFinite(guard)&&guard>0)plots[4][3]=[-guard,guard];
  for(const key of ['s1','s2']){
    const data=series(key,'surfaces');
    const derivative=data.slice(1).map((p,i)=>{
      const previous=data[i],dt=p.t-previous.t;
      return {t:p.t,y:dt>1e-6?(p.y-previous.y)/dt:NaN};
    }).filter(p=>Number.isFinite(p.y));
    plots[5][2].push({color:key==='s1'?'#55C9F6':'#F4BB66',
                      points:derivative});
  }
  for(const [id,label,lines,guards] of plots)
    renderMultiLineChart($(id),lines,label,guards);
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
    const label=stage==='initial_heading'?'Initial SMC':'Terminal SMC';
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
function savedGroupKey(row){
  const metadata=row.batch;
  if(metadata?.id&&metadata?.pose&&metadata?.path)
    return metadata.id+'|'+metadata.pose+'|'+metadata.path;
  const summary=row.summary||{},p=summary.start_pose||{};
  const pose=[p.x,p.y,p.yaw_deg].map(v=>Number.isFinite(v)?Number(v).toFixed(3):'?').join(',');
  return 'older|'+pose+'|'+(summary.path||'unknown');
}
function savedGroupLabel(group){
  return group.pose+' · '+(BATCH_PATHS.find(x=>x[0]===group.path)?.[1]||group.path);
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
  browser.replaceChildren();
  $('batch-group-count').textContent=groups.size+' groups';
  $('inspected-group-label').textContent=groups.has(activeBatchGroup)?
    savedGroupLabel(groups.get(activeBatchGroup)):'Select a group';
  for(const group of groups.values()){
    const button=document.createElement('button');
    button.type='button';button.className='batch-group-card';
    button.classList.toggle('is-selected',group.key===activeBatchGroup);
    button.setAttribute('aria-pressed',String(group.key===activeBatchGroup));
    const title=document.createElement('strong');
    title.textContent=savedGroupLabel(group);
    const count=document.createElement('span');
    const complete=group.runs.filter(x=>x.summary?.status==='success').length;
    count.textContent=group.runs.length+' runs · '+complete+' completed';
    const controllers=document.createElement('small');
    controllers.textContent=[...new Set(group.runs.map(
      r=>controllerDisplayName(r.summary?.controller||'Unknown')))].join(' · ');
    const batch=document.createElement('small');
    batch.textContent=group.id;
    button.append(title,count,controllers,batch);
    button.onclick=()=>inspectBatchGroup(group.key);
    browser.append(button);
  }
}
async function inspectBatchGroup(key){
  const group=savedBatchGroups.get(key);
  if(!group)return;
  const generation=++inspectionSeq;
  resetPlotViews('plot-');resetPlotViews('timeline-map');
  activeBatchGroup=key;
  timelineSelected.clear();groupRunColors.clear();
  plotRuns.clear();
  timelineName='';timelineData=null;
  for(const [index,row] of group.runs.entries())
    groupRunColors.set(row.name,PLOT_PALETTE[index%PLOT_PALETTE.length]);
  renderChart(true);
  renderTrajectoryRunList();
  $('timeline-fields').textContent='Loading '+savedGroupLabel(group)+'…';
  // All plots in this inspector are strictly scoped to the clicked group.
  // Fetch independently so a missing legacy trace cannot block other runs.
  const selected=group.runs.filter(row=>row.has_trace||row.has_timeline).slice(0,8);
  const results=await Promise.all(selected.map(async row=>{
    let trace=null,trajectory=null;
    if(row.has_trace){
      try{trace=await api('/history/trace?name='+encodeURIComponent(row.name));}
      catch(e){notify(compactRunLabel(row.name,row.summary,row.batch)+': '+e.message,true);}
    }
    if(row.has_timeline){
      try{trajectory=timelineOverlays.get(row.name)||
        await api('/history/timeline?name='+encodeURIComponent(row.name));}
      catch(e){notify(compactRunLabel(row.name,row.summary,row.batch)+': '+e.message,true);}
    }
    return {row,trace,trajectory};
  }));
  if(generation!==inspectionSeq)return;
  for(const {row,trace,trajectory} of results){
    if(trace?.points?.length>=2)plotRuns.set(row.name,{
      ...trace,color:groupRunColors.get(row.name)});
    if(trajectory?.frames?.length){
      timelineOverlays.set(row.name,trajectory);
      timelineSelected.add(row.name);
    }
  }
  
  const first=group.runs.find(row=>timelineSelected.has(row.name));
  if(first)await loadTimeline(first.name);
  else await loadTimeline('');
  if(generation!==inspectionSeq)return;
  renderTrajectoryRunList();
  await history();
  if(generation!==inspectionSeq)return;
  renderChart();
  $('batch-progress').textContent=savedGroupLabel(group)+' · '+
    group.runs.length+' runs';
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
      'Batch '+batch.id.replace(/^batch_/,''):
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
    for(const text of ['Run','Controller','Path','Pose','Status','Duration','']){
      const th=document.createElement('th');th.textContent=text;headRow.append(th);
    }
    head.append(headRow);table.append(head);
    const body=document.createElement('tbody');
    for(const row of batch.rows){
      const data=row.summary||{},result=data.results||{};
      const tr=document.createElement('tr');
      const pose=row.batch?.pose||(
        data.start_pose?[
          fmt(data.start_pose.x,2),fmt(data.start_pose.y,2),
          fmt(data.start_pose.yaw_deg,1)+'°'].join('/'):'—');
      const runCell=document.createElement('td');
      const select=document.createElement('button');
      select.type='button';select.className='saved-run-select';
      select.dataset.run=row.name;
      select.textContent=compactRunLabel(row.name,data,row.batch);
      select.disabled=!row.has_timeline;
      select.title=row.has_timeline?'Inspect '+row.name:'No saved timeline telemetry';
      select.setAttribute('aria-pressed',String(row.name===analysisName));
      select.onclick=()=>loadAnalysis(row.name);
      runCell.append(select);tr.append(runCell);
      for(const value of [
        controllerDisplayName(data.controller),
        SHORT_PATHS[data.path]||data.path||'—',
        pose,data.status||'—',
        fmt(data.total_duration_sim_s??result.elapsed_sim_s??result.duration_sim_s,2)+' s'
      ]){
        const td=document.createElement('td');td.textContent=value;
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
  RPP:'RPP',SMC_1S:'SMC-y1',SMC_EX_1ST:'SMC-x1',
  SMC_EX_2ND:'SMC-x2',SMC_2S:'SMC-2s (old)'
};
const SHORT_PATHS={straight:'Str',circle:'Arc',right_angles:'Rect',curve:'Sine'};
function controllerDisplayName(name){
  return CONTROLLER_LABELS[name]||name||'—';
}
function compactRunLabel(name,summary={},batch=null){
  const match=String(name||'').match(
    /^(rpp|sy1|sx1|sx2)-(str|arc|rect|sine)-(M|[A-Z]{1,3})-([0-9]{12})-([0-9a-f]{4})$/);
  if(match){
    const controller={rpp:'RPP',sy1:'SMC-y1',sx1:'SMC-x1',sx2:'SMC-x2'}[match[1]];
    const path={str:'Str',arc:'Arc',rect:'Rect',sine:'Sine'}[match[2]];
    return controller+' · '+path+' · '+match[3]+' · '+match[5];
  }
  if(!name)return '—';
  const controller=controllerDisplayName(summary.controller||'Run');
  const path=SHORT_PATHS[summary.path]||summary.path||'?';
  const pose=batch?.pose||'M';
  return controller+' · '+path+' · '+pose+' · '+String(name).slice(-5);
}
function activate(view){
  for(const b of document.querySelectorAll('.section-tabs [data-view]'))
    b.classList.toggle('active',b.dataset.view===view);
  for(const area of document.querySelectorAll('.tracker-view'))
    area.hidden=area.dataset.view!==view;
  if(view==='experiments'){renderChart();drawTimeline();}
  if(view==='analysis')renderSingleRunSeries();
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
  'heading-initial-gain','heading-terminal-gain',
  'heading-initial-boundary','heading-terminal-boundary',
  'heading-initial-switch','heading-terminal-switch',
  ...Array.from(document.querySelectorAll('.tuning-fields input')).map(el=>el.id).filter(Boolean)
]){
  $(id).addEventListener('change',()=>{
    if(id==='controller-select')highlightActiveController();
    if(id==='path-kind')mapAutoFit=true;
    window.TrackerMath?.refresh();
    if(id==='desired-speed'){updateTurningAllowance();updateRppEditor();}
    lastPreviewKey='';guardedPreview();
  });
}
$('desired-speed').addEventListener('input',()=>{updateTurningAllowance();updateRppEditor();});
$('carrot-radius').addEventListener('input',updateRppEditor);
$('new-seed').onclick=()=>{}; // compatibility only, no random pose UI.
// Browser-local named presets. No simulator respawn or controller restart.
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
  ['straight','Straight'],['circle','Open circle'],
  ['right_angles','Rectilinear'],['curve','Sine']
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
    const th=document.createElement('th');th.textContent=label;head.append(th);
  }
  const poses=[['Current',{x:num('pose-x'),y:num('pose-y'),yaw_deg:num('pose-yaw')}],
    ...Object.entries(posePresets).sort((a,b)=>a[0].length-b[0].length||
      a[0].localeCompare(b[0]))];
  const allowed=new Set(poses.flatMap(([name])=>BATCH_PATHS.map(([path])=>name+'|'+path)));
  batchSelected=new Set([...batchSelected].filter(key=>allowed.has(key)));
  for(const [name,pose] of poses){
    const tr=document.createElement('tr'),th=document.createElement('th');
    th.textContent=name;
    th.title='('+fmt(pose.x,2)+', '+fmt(pose.y,2)+', '+fmt(pose.yaw_deg,1)+'°)';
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
  $('batch-matrix-count').textContent=batchEntries().length+' combinations selected';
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
        ' · '+(SHORT_PATHS[item.path]||item.path)+' · '+item.pose;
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
              const timings=[['initial_heading','Initial'],['terminal_heading','Terminal']]
                .filter(([key])=>phases[key]?.enabled)
                .map(([key,title])=>title+' '+phases[key].status+' '+fmt(phases[key].duration_sim_s,2)+' s');
              line.textContent=label+' · '+summary.status+
                (timings.length?' · '+timings.join(' · '):'')+
                (summary.error?' · '+summary.error:'');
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
        line.textContent=label+' · ERROR: '+error.message;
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
    renderBatchMatrix();await history();renderChart();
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
  if(saveStoredPoses()){refreshPosePresets(name);notify('Saved initial pose '+name+'.');}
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
  if(saveStoredPoses()){refreshPosePresets();notify('Deleted pose '+name+'.');}
};
// Setup plot pointer interactions, preserving 1:1 coordinate scale.
function eventPoint(ev){
  const svg=$('tracker-map');
  const point=svg.createSVGPoint();
  point.x=ev.clientX;point.y=ev.clientY;
  const matrix=svg.getScreenCTM();
  if(!matrix)return [450,225];
  const local=point.matrixTransform(matrix.inverse());
  return [local.x,local.y];
}
function clampMapPoint(point){
  return [Math.max(0,Math.min(900,point[0])),
          Math.max(0,Math.min(450,point[1]))];
}
for(const button of document.querySelectorAll('[data-map-tool]'))
  button.onclick=()=>setMapTool(button.dataset.mapTool);
$('map-zoom-in').onclick=()=>changeMapScale(1.25);
$('map-zoom-out').onclick=()=>changeMapScale(1/1.25);
$('map-autoscale').onclick=autoscaleMap;
setMapTool('place');
$('tracker-map').addEventListener('wheel',ev=>{
  ev.preventDefault();
  const [x,y]=eventPoint(ev);
  changeMapScale(ev.deltaY<0?1.15:1/1.15,x,y);
},{passive:false});
$('tracker-map').addEventListener('pointerdown',ev=>{
  if(ev.button!==0)return;
  const point=clampMapPoint(eventPoint(ev));
  mapGesture={type:mapTool,start:point,current:point,
    initial:{...mapViewport}};
  $('tracker-map').setPointerCapture(ev.pointerId);
  if(mapTool!=='place'){draw();return;}
  if(lastStatus?.trial_running){
    mapGesture=null;notify('Stop the trial before changing its starting pose.',true);
    return;
  }
  const worldX=Math.max(-7,Math.min(7,wx(point[0])));
  const worldY=Math.max(-6,Math.min(6,wy(point[1])));
  $('spawn-mode').value='manual';
  spawnVisible();
  $('pose-x').value=worldX.toFixed(3);
  $('pose-y').value=worldY.toFixed(3);
  // A new pose must not reset the user's zoom.
  mapAutoFit=false;
  lastPreviewKey='';guardedPreview();
});
$('tracker-map').addEventListener('pointermove',ev=>{
  if(!mapGesture)return;
  const point=clampMapPoint(eventPoint(ev));
  mapGesture.current=point;
  if(mapGesture.type==='pan'){
    const [sx,sy]=mapGesture.start;
    const initial=mapGesture.initial;
    mapViewport={...initial,
      cx:initial.cx-(point[0]-sx)/initial.scale,
      cy:initial.cy+(point[1]-sy)/initial.scale};
    mapAutoFit=false;draw();return;
  }
  if(mapGesture.type==='zoom'){draw();return;}
  const [sx,sy]=mapGesture.start;
  const dx=point[0]-sx,dy=sy-point[1];
  if(Math.hypot(dx,dy)>5){
    $('pose-yaw').value=(Math.atan2(dy,dx)*180/Math.PI).toFixed(1);
    lastPreviewKey='';guardedPreview();
  }
});
function finishMapGesture(ev){
  if(!mapGesture)return;
  const gesture=mapGesture;
  mapGesture=null;
  if(gesture.type==='zoom'&&ev.type==='pointerup'){
    const [ax,ay]=gesture.start,[bx,by]=gesture.current;
    const width=Math.abs(ax-bx),height=Math.abs(ay-by);
    if(width>=8&&height>=8){
      const midX=(ax+bx)/2,midY=(ay+by)/2;
      // Rectangle selection is fit into the viewport uniformly,
      // preserving equal X/Y metres even for non-2:1 boxes.
      const factor=Math.min(840/width,390/height);
      const scale=Math.max(MAP_MIN_SCALE,Math.min(MAP_MAX_SCALE,
        mapViewport.scale*factor));
      mapViewport={scale,cx:wx(midX),cy:wy(midY)};
      mapAutoFit=false;
    }
  }
  draw();
}
for(const event of ['pointerup','pointercancel','lostpointercapture'])
  $('tracker-map').addEventListener(event,finishMapGesture);
for(const name of ['shared','rpp','smc_1s','smc_ex_1st','smc_ex_2nd']){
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
  notify('Saved tracking_lab.yaml (independent of production simulation).');
});
$('load-settings').onclick=()=>operate(async()=>{
  setForm(await api('/config'));
  lastPreviewKey='';await refreshPreview();
  notify('Loaded saved Tracker Lab YAML.');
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
  clearTimeout(convergenceRefreshTimer);
  convergenceRefreshTimer=setTimeout(refreshCommonComparison,140);
});
$('goal-xy').addEventListener('change',()=>{
  clearTimeout(convergenceRefreshTimer);comparisonKey=null;
  refreshCommonComparison();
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
    const x=await api('/config');setForm(x);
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
