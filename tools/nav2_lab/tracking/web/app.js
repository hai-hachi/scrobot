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
const pendingPlotRuns=new Set();
const MAX_PLOT_RUNS=8;
let comparisonKey=null,comparisonRequest=0;
let convergenceRefreshTimer=null;
const PLOT_PALETTE=['#55C9F6','#B89BFF','#50DDB9','#FF86A2',
  '#E8D46C','#8CACFF','#DE96CE','#82E3E6'];
const LIVE_PLOT_COLOR='#F4BB66';
const timelineOverlays=new Map();
const timelineSelected=new Set();
let analysisData=null,analysisName='';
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
    'preview-button':!trial,'new-seed':!trial,
    'start':!stack&&!trial&&!batchRunning,
    'run':!trial&&!batchRunning&&!lastStatus?.controller_error,'cancel':trial,
    'stop':stack&&!batchRunning,'reset':!trial&&!batchRunning,
    'gz-open':stack&&!lastStatus?.gazebo_gui?.running,
    'gz-close':stack&&Boolean(lastStatus?.gazebo_gui?.running),
    'rviz-open':stack&&!lastStatus?.rviz_running,
    'rviz-close':stack&&Boolean(lastStatus?.rviz_running),
    'publish-main':!trial&&!batchRunning,
    'clear-history':!trial&&!batchRunning,
    'clear-plot':plotRuns.size>0||pendingPlotRuns.size>0
  };
  for(const [id,available] of Object.entries(controls))$(id).disabled=busy||!available;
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
  highlightActiveController();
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
  for(const radio of document.querySelectorAll('input[name="controller-run-radio"]')){
    radio.checked=radio.value===selected;
    radio.closest('label')?.classList.toggle('is-selected',radio.checked);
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
      'stroke-width':3,'stroke-linejoin':'round','stroke-linecap':'round'}));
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
    fill:'none',stroke:'#f4bb66','stroke-width':3.5,'stroke-linecap':'round'}));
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
function renderMultiLineChart(svg,series,yLabel,guideLines=[]){
  if(!svg)return;
  svg.replaceChildren();
  const valid=series.map(line=>({...line,points:(line.points||[]).filter(
    p=>Number.isFinite(p.t)&&Number.isFinite(p.y))})).filter(l=>l.points.length);
  const all=valid.flatMap(l=>l.points);
  const W=850,H=260,L=73,R=831,T=17,B=213;
  const xmax=Math.max(1,...all.map(p=>p.t));
  const extent=Math.max(.1,...all.map(p=>Math.abs(p.y)),
    ...guideLines.map(x=>Math.abs(x)));
  const x=t=>L+(R-L)*t/xmax;
  const y=v=>T+(B-T)*(extent-v)/(2*extent);
  for(let k=0;k<=5;k++){
    const t=xmax*k/5;
    const px=x(t);
    addLine(svg,[px,T],[px,B],'#334958',.7,'3 5');
    chartText(svg,t.toFixed(xmax>30?0:1),{
      x:px,y:B+16,'text-anchor':'middle',class:'tick-label'});
  }
  for(let k=0;k<=4;k++){
    const v=-extent+2*extent*k/4;
    const py=y(v);
    addLine(svg,[L,py],[R,py],'#334958',.7,'3 5');
    chartText(svg,v.toFixed(extent>=10?1:3),{
      x:L-10,y:py+4,'text-anchor':'end',class:'tick-label'});
  }
  for(const value of guideLines){
    addLine(svg,[L,y(value)],[R,y(value)],'#f3c779',1.2,'6 4');
  }
  addLine(svg,[L,T],[L,B],'#98b5c5',1.2);
  addLine(svg,[L,B],[R,B],'#98b5c5',1.2);
  chartText(svg,'Elapsed simulation time (s)',{
    x:(L+R)/2,y:H-9,'text-anchor':'middle',class:'axis-label'});
  chartText(svg,yLabel,{transform:'translate(15 112) rotate(-90)',
    x:0,y:0,'text-anchor':'middle',class:'axis-label'});
  if(!valid.length)chartText(svg,'No saved telemetry selected',{
    x:(L+R)/2,y:110,'text-anchor':'middle',class:'empty-chart'});
  for(const line of valid){
    if(line.points.length<2)continue;
    svg.append(shape('polyline',{
      points:line.points.map(p=>x(p.t).toFixed(2)+','+y(p.y).toFixed(2)).join(' '),
      fill:'none',stroke:line.color||'#55C9F6','stroke-width':2.4,
      'stroke-linejoin':'round','stroke-linecap':'round'
    }));
  }
}
function renderErrorOverlays(){
  for(const [key,label] of [
    ['ex','eₓ (m)'],['ey','eᵧ (m)'],['etheta','eθ (rad)']]){
    const series=[...plotRuns.values()].map(run=>({
      color:run.color,name:run.name,
      points:(run.errors||[]).map(p=>({t:p.t,y:p[key]}))
    }));
    const epsilon=key==='ey'?Number($('convergence-tolerance').value):null;
    renderMultiLineChart($('plot-'+key),series,label,
      epsilon===null?[]:[-epsilon,epsilon]);
  }
}
function plotLines(){
  const lines=[];
  const absolute=$('plot-absolute').checked;
  const show=e=>absolute?Math.abs(e):e;
  const currentName=lastStatus?.run_name;
  // Avoid drawing the latest experiment twice if its complete saved trace
  // has already been chosen from the history table.
  if($('plot-live').checked&&!plotRuns.has(currentName)&&live?.trace?.length>=2){
    lines.push({
      name:'Current / latest '+controllerDisplayName(lastStatus?.summary?.controller||'trial')+
        (Number.isFinite(live?.results?.cross_track_rmse_m)?
          ' · cumulative RMSE '+fmt(live.results.cross_track_rmse_m,4)+' m':''),
      path:lastStatus?.summary?.path||null,
      color:LIVE_PLOT_COLOR,
      points:live.trace.map(p=>({t:p.t,e:show(p.e)}))
    });
  }
  for(const [name,run] of plotRuns){
    lines.push({
      name:run.controller+' · '+run.path+' · '+name+
        (typeof run.cross_track_rmse_m==='number'?
          ' · full-run RMSE '+run.cross_track_rmse_m.toFixed(4)+' m':'')+
        (Number.isFinite(run.duration_sim_s)?
          ' · '+fmt(run.duration_sim_s,1)+' s':'')+
        (run.full_resolution?'':' · legacy saved plot'),
      path:run.path,color:run.color,
      points:run.points.map(p=>({t:p.t,e:show(p.e)}))
    });
  }
  return lines;
}
function renderChart(skipComparison=false){
  const grid=$('error-grid'),plot=$('error-series');
  const legend=$('plot-legend');
  grid.replaceChildren();plot.replaceChildren();legend.replaceChildren();
  const lines=plotLines();
  const tolerance=Number($('convergence-tolerance').value);
  const isAbsolute=$('plot-absolute').checked;
  const bounds=[...lines,{points:[
    {t:0,e:tolerance},{t:0,e:isAbsolute?0:-tolerance}]}];
  const scales=window.TrackerChartScales.scales(bounds);
  const fmtAxis=window.TrackerChartScales.label;
  // SVG dimensions are fixed in viewBox; the browser scales it responsively.
  const L=77,R=824,T=18,B=196;
  const xTo=t=>L+(t-scales.xMin)/(scales.xMax-scales.xMin)*(R-L);
  const yTo=e=>B-(e-scales.yMin)/(scales.yMax-scales.yMin)*(B-T);
  // Explicit numeric ticks in simulated seconds and signed metres.
  for(const t of scales.xTicks){
    const x=xTo(t);
    addLine(grid,[x,T],[x,B],'#293F50',.8,'3 5');
    chartText(grid,fmtAxis(t,scales.xStep),
      {x,y:B+20,'text-anchor':'middle',class:'tick-label'});
  }
  for(const e of scales.yTicks){
    const y=yTo(e);
    addLine(grid,[L,y],[R,y],
      Math.abs(e)<1e-9?'#6B929F':'#293F50',Math.abs(e)<1e-9?1.5:.8,
      Math.abs(e)<1e-9?'':'3 5');
    chartText(grid,fmtAxis(e,scales.yStep),
      {x:L-10,y:y+4,'text-anchor':'end',class:'tick-label'});
  }
  // The actual same tolerance used by convergence_time() is shown in
  // either absolute mode (0..epsilon) or signed mode (-epsilon..+epsilon).
  const bandTop=Math.max(T,Math.min(B,yTo(tolerance)));
  const bandBottom=Math.max(T,Math.min(B,yTo(isAbsolute?0:-tolerance)));
  grid.insertBefore(shape('rect',{
    x:L,y:bandTop,width:R-L,height:Math.max(0,bandBottom-bandTop),
    fill:'#50DDB9','fill-opacity':'.10'
  }),grid.firstChild);
  const limits=isAbsolute?[tolerance]:[-tolerance,tolerance];
  for(const value of limits){
    addLine(grid,[L,yTo(value)],[R,yTo(value)],'#50DDB9',1.1,'5 5');
  }
  chartText(grid,'ε = '+tolerance.toFixed(2)+' m',
    {x:R-3,y:Math.max(T+9,Math.min(B-4,yTo(tolerance)-5)),
     'text-anchor':'end',class:'zone-label'});
  addLine(grid,[L,T],[L,B],'#839CAB',1.4);
  addLine(grid,[L,B],[R,B],'#839CAB',1.4);
  chartText(grid,'Elapsed simulation time (s)',
    {x:(L+R)/2,y:248,'text-anchor':'middle',class:'axis-label'});
  chartText(grid,$('plot-absolute').checked?
    'Absolute cross-track error |e| (m)':'Signed cross-track error e (m)',
    {transform:'translate(16 110) rotate(-90)',
     x:0,y:0,'text-anchor':'middle',class:'axis-label'});

  if(!lines.length){
    chartText(plot,'Select saved runs below or start a tracking trial',
      {x:(L+R)/2,y:(T+B)/2,'text-anchor':'middle',class:'empty-chart'});
  }
  for(const line of lines){
    const points=(line.points||[]).filter(p=>
      Number.isFinite(p.t)&&Number.isFinite(p.e)&&p.t>=0);
    if(points.length>=2){
      plot.append(shape('polyline',{
        points:points.map(p=>xTo(p.t).toFixed(2)+','+yTo(p.e).toFixed(2)).join(' '),
        fill:'none',stroke:line.color,'stroke-width':2.7,
        'stroke-linecap':'round','stroke-linejoin':'round'
      }));
    }
    const item=document.createElement('span');
    item.className='plot-legend-item';
    const swatch=document.createElement('span');
    swatch.className='plot-legend-swatch';
    swatch.style.borderColor=line.color;
    const label=document.createElement('span');
    label.className='plot-legend-name';
    label.textContent=line.name;
    item.append(swatch,label);
    legend.append(item);
  }
  if(!lines.length)legend.textContent='No curves visible.';
  const paths=new Set(lines.map(line=>line.path).filter(Boolean));
  const saved=[...plotRuns.values()];
  const poseKeys=new Set(saved.filter(p=>p.start_pose).map(p=>
    JSON.stringify([p.start_pose.x,p.start_pose.y,p.start_pose.yaw_deg])));
  const speeds=new Set(saved.filter(p=>Number.isFinite(p.requested_speed_mps))
    .map(p=>Number(p.requested_speed_mps).toFixed(4)));
  const cautions=[];
  if(paths.size>1)cautions.push('Different paths');
  if(poseKeys.size>1)cautions.push('different start poses');
  if(speeds.size>1)cautions.push('different reference speeds');
  $('plot-status').textContent=plotRuns.size+' saved run'+
    (plotRuns.size===1?'':'s')+' selected (max '+MAX_PLOT_RUNS+
    '). '+(cautions.length?
      'Comparison caution: '+cautions.join(', ')+'. ':
      '')+
    'Curves share the same axes and begin at t = 0; no time normalization. '+
    ($('plot-absolute').checked?
      'Showing |e| (the quantity squared for RMSE).':
      'Signed e: a curve lower on the chart can still have larger |e|.')+
    ' Historical saved RMSE values are preserved.';
  renderErrorOverlays();
  if(!skipComparison)refreshCommonComparison();
}
async function refreshCommonComparison(){
  const selected=[...plotRuns.keys()].sort();
  const tolerance=Number($('convergence-tolerance').value);
  const key=JSON.stringify([selected,tolerance]);
  if(comparisonKey===key)return;
  comparisonKey=key;
  const request=++comparisonRequest;
  const view=$('common-rmse');view.replaceChildren();
  if(!selected.length){
    view.textContent='Select saved runs below to compare RMSE, ISE and settling time.';
    return;
  }
  view.textContent='Computing independent full-run metrics…';
  try{
    const query=selected.map(n=>'name='+encodeURIComponent(n)).join('&')+
      '&tolerance_m='+encodeURIComponent(tolerance.toFixed(2));
    const response=await api('/history/comparison?'+query);
    if(request!==comparisonRequest)return;
    view.replaceChildren();
    const title=document.createElement('strong');
    title.textContent='Full-run comparison · RMSE / ISE / settling time';
    view.append(title);
    const desc=document.createElement('p');desc.className='fineprint';
    desc.textContent='Each trial uses its OWN full simulated duration. ISE = ∫e⊥²dt (m²·s), using signed ground-truth cross-track error; '+
      'RMSE = √(ISE/observed time). Settling is the first sustained entry into ±'+
      tolerance.toFixed(2)+' m with no later exit (≥1 sim-s).';
    view.append(desc);
    const header=document.createElement('div');
    header.className='comparison-metric-row comparison-head';
    for(const label of ['Run','RMSE (m)','ISE (m²·s)','Settling (sim-s)']){
      const cell=document.createElement('span');cell.textContent=label;header.append(cell);
    }
    view.append(header);
    for(const metric of response.runs){
      const row=document.createElement('div');row.className='comparison-metric-row';
      const rec=plotRuns.get(metric.name);
      const label=document.createElement('span');
      label.className='comparison-name';
      label.textContent=controllerDisplayName(metric.controller)+
        ' · '+metric.path+' · '+metric.name;
      const rmse=document.createElement('strong');
      rmse.textContent=fmt(metric.rmse_m,5);
      const ise=document.createElement('strong');ise.textContent=fmt(metric.ise_m2_s,5);
      const settle=document.createElement('strong');
      settle.textContent=metric.settling_sim_s==null?
        'Not settled':fmt(metric.settling_sim_s,2)+' s';
      row.append(label,rmse,ise,settle);
      if(rec)row.style.borderLeft='3px solid '+rec.color;
      view.append(row);
    }
    if(!response.same_path||!response.same_start_pose){
      const p=document.createElement('p');p.className='fineprint';
      p.textContent='Caution: paths or initial poses differ. Metrics use each run’s own trajectory '+
        'and are not normalized for path length, so compare task difficulty as well as magnitude.';
      view.append(p);
    }
  }catch(e){
    if(request===comparisonRequest)view.textContent='Comparison unavailable: '+e.message;
  }
}
function nextPlotColor(){
  const used=new Set([...plotRuns.values()].map(run=>run.color));
  return PLOT_PALETTE.find(color=>!used.has(color))||PLOT_PALETTE[0];
}
function syncPlotCheckboxes(){
  const reached=plotRuns.size+pendingPlotRuns.size>=MAX_PLOT_RUNS;
  for(const checkbox of document.querySelectorAll('.plot-checkbox')){
    const name=checkbox.dataset.plotName;
    checkbox.checked=plotRuns.has(name)||pendingPlotRuns.has(name);
    checkbox.disabled=!checkbox.dataset.hasTrace||
      pendingPlotRuns.has(name)||(reached&&!checkbox.checked);
    checkbox.closest('tr')?.classList.toggle('plot-selected',checkbox.checked);
  }
  $('clear-plot').disabled=busy||(!plotRuns.size&&!pendingPlotRuns.size);
}
async function selectSavedTrace(name,checked){
  if(!checked){
    pendingPlotRuns.delete(name);
    plotRuns.delete(name);
    syncPlotCheckboxes();renderChart();
    return;
  }
  if(plotRuns.has(name)||pendingPlotRuns.has(name))return;
  if(plotRuns.size+pendingPlotRuns.size>=MAX_PLOT_RUNS){
    notify('Only '+MAX_PLOT_RUNS+' comparison runs can be plotted at once.',true);
    syncPlotCheckboxes();
    return;
  }
  pendingPlotRuns.add(name);
  syncPlotCheckboxes();
  try{
    const trace=await api('/history/trace?name='+encodeURIComponent(name));
    if(!pendingPlotRuns.has(name))return; // cleared during an in-flight fetch
    if(!Array.isArray(trace.points)||trace.points.length<2)
      throw new Error('Saved experiment has no usable trace samples');
    plotRuns.set(name,{...trace,color:nextPlotColor()});
  }catch(e){
    notify('Could not load '+name+': '+e.message,true);
  }finally{
    pendingPlotRuns.delete(name);
    syncPlotCheckboxes();
    renderChart();
  }
}

function phaseAxes(svg,xlo,xhi,ylo,yhi,xLabel,yLabel){
  svg.replaceChildren();
  const L=39,R=311,T=17,B=189;
  const X=x=>L+(x-xlo)/(xhi-xlo)*(R-L);
  const Y=y=>B-(y-ylo)/(yhi-ylo)*(B-T);
  for(let i=0;i<=4;i++){
    const x=xlo+(xhi-xlo)*i/4,y=ylo+(yhi-ylo)*i/4;
    addLine(svg,[X(x),T],[X(x),B],'#304552',.55,'3 4');
    addLine(svg,[L,Y(y)],[R,Y(y)],'#304552',.55,'3 4');
    chartText(svg,x.toFixed(2),{x:X(x),y:204,'text-anchor':'middle',class:'tick-label'});
    chartText(svg,y.toFixed(2),{x:35,y:Y(y)+2,'text-anchor':'end',class:'tick-label'});
  }
  chartText(svg,xLabel,{x:172,y:218,'text-anchor':'middle',class:'axis-label'});
  chartText(svg,yLabel,{transform:'translate(8 105) rotate(-90)',
    x:0,y:0,'text-anchor':'middle',class:'axis-label'});
  if(xlo<=0&&xhi>=0)addLine(svg,[X(0),T],[X(0),B],'#68949C',.8);
  if(ylo<=0&&yhi>=0)addLine(svg,[L,Y(0)],[R,Y(0)],'#68949C',.8);
  return {X,Y,L,R,T,B};
}
function phaseTrace(svg,coords,axes,color='#F4BB66'){
  const points=coords.filter(p=>Number.isFinite(p[0])&&Number.isFinite(p[1]));
  if(points.length<2)return;
  svg.append(shape('polyline',{
    points:points.map(p=>axes.X(p[0]).toFixed(2)+','+
      axes.Y(p[1]).toFixed(2)).join(' '),
    fill:'none',stroke:color,'stroke-width':2
  }));
  const last=points[points.length-1];
  svg.append(shape('circle',{cx:axes.X(last[0]),cy:axes.Y(last[1]),
    r:3.4,fill:color}));
}
function polylineEquation(svg,xlo,xhi,axes,equation,color,dash=''){
  const coords=Array.from({length:151},(_,i)=>{
    const x=xlo+(xhi-xlo)*i/150;return [x,equation(x)];
  });
  const path=shape('polyline',{
    points:coords.map(([x,y])=>axes.X(x).toFixed(2)+','+
      axes.Y(y).toFixed(2)).join(' '),
    fill:'none',stroke:color,'stroke-width':1.5
  });
  if(dash)path.setAttribute('stroke-dasharray',dash);
  svg.append(path);
}
function verticalBoundary(svg,axes,min,max){
  const x1=axes.X(min),x2=axes.X(max);
  svg.insertBefore(shape('rect',{
    x:Math.min(x1,x2),y:axes.T,width:Math.abs(x2-x1),
    height:axes.B-axes.T,fill:'#59C9AE','fill-opacity':.10
  }),svg.firstChild);
}
function sat(x){return Math.max(-1,Math.min(1,x));}
function renderPhasePortraits(){
  const frames=analysisData?.frames||[];
  const which=analysisData?.controller||$('controller-select').value;
  const name=which==='SMC_EX_1ST'?'smc_ex_1st':
    which==='SMC_EX_2ND'?'smc_ex_2nd':
    which==='SMC_2S'?'smc_2s':'smc_1s';
  const params=analysisData?.config?.[name]||readForm()?.[name]||
    defaultSettings?.[name];
  if(!params||!frames.length){
    for(const id of ['phase-ey','phase-exey','phase-s','phase-ex','sat-plot'])$(id).replaceChildren();
    return;
  }
  const errors=frames.map(f=>f.errors||{});
  const xs=errors.map(e=>e.ex).filter(Number.isFinite);
  const ys=errors.map(e=>e.ey).filter(Number.isFinite);
  const hs=errors.map(e=>e.etheta).filter(Number.isFinite);
  const bound=Math.max(.6,...ys.map(Math.abs),...hs.map(Math.abs));
  const pxy=phaseAxes($('phase-ey'),-bound,bound,-bound,bound,'ey (m)','eθ (rad)');
  // Display s=0 slice at ex=0 and the angular boundary layer.
  const lambda=Number(params.lambda_y??params.lam??1);
  const angularGain=Number(params.k_s??params.k_a??1);
  const angularEta=Number(params.eta??params.eta2??0);
  const angularPhi=Number(params.phi??params.phi2??.2);
  const longitudinalGain=Number(params.k_x??params.k_d??1);
  const longitudinalEta=Number(params.eta_x??params.eta1??0);
  const longitudinalPhi=Number(params.phi_x??params.phi1??.2);
  const yline=x=>-lambda*x;
  const lines=Array.from({length:100},(_,i)=>{
    const x=-bound+2*bound*i/99;
    const base=yline(x);
    return [x,base+angularPhi,x,base-angularPhi];
  });
  if(which!=='RPP'){
    const band=shape('polygon',{
      points:[...lines.map(v=>[pxy.X(v[0]),pxy.Y(v[1])]),
        ...lines.slice().reverse().map(v=>[pxy.X(v[2]),pxy.Y(v[3])])]
        .map(v=>v.join(',')).join(' '),
      fill:'#59C9AE','fill-opacity':.12
    });
    $('phase-ey').insertBefore(band,$('phase-ey').firstChild);
    polylineEquation($('phase-ey'),-bound,bound,pxy,yline,'#55C9B7','5 3');
  }
  phaseTrace($('phase-ey'),errors.map(e=>[e.ey,e.etheta]),pxy);
  const pexey=phaseAxes($('phase-exey'),-bound,bound,-bound,bound,
    'ex (m)','ey (m)');
  phaseTrace($('phase-exey'),errors.map(e=>[e.ex,e.ey]),pexey);
  if(which==='RPP'){
    for(const [id,xl,yl] of [
      ['phase-s','s','ds/dt'],['phase-ex','ex (m)','dex/dt'],
      ['sat-plot','z','sat(z)']
    ]){
      const svg=$(id);
      phaseAxes(svg,-1,1,-1,1,xl,yl);
      chartText(svg,'SMC diagnostic · not applicable to RPP',
        {x:176,y:98,'text-anchor':'middle',class:'empty-chart'});
    }
    return;
  }

  const angular=frames.map(f=>({
    t:f.t,s:which==='SMC_1S'?f.surfaces?.s1:f.surfaces?.s2
  })).filter(f=>Number.isFinite(f.s));
  // I.3 reaches on s1=dot(ex)+cx*ex, not directly on ex.
  const isSecond=which==='SMC_EX_2ND';
  const dx=frames.map(f=>({t:f.t,x:isSecond?f.surfaces?.s1:f.errors?.ex}))
    .filter(f=>Number.isFinite(f.x));
  const deriv=data=>data.slice(1).map((b,i)=>{
    const a=data[i],dt=b.t-a.t;
    return dt>1e-6?[(a.s??a.x),((b.s??b.x)-(a.s??a.x))/dt]:
      [NaN,NaN];
  });
  const sRange=Math.max(.6,angularPhi*2,...angular.map(f=>Math.abs(f.s)));
  const q=s=>angularGain*s+(params.use_saturation?angularEta*sat(s/angularPhi):0);
  const rateRange=Math.max(1,...deriv(angular).map(p=>Math.abs(p[1])),
    q(sRange),q(-sRange));
  const ps=phaseAxes($('phase-s'),-sRange,sRange,-rateRange,rateRange,
    'angular surface s','ds/dt (1/s)');
  verticalBoundary($('phase-s'),ps,-angularPhi,angularPhi);
  polylineEquation($('phase-s'),-sRange,sRange,ps,s=>-q(s),'#59DDB9','5 3');
  phaseTrace($('phase-s'),deriv(angular),ps);

  const eRange=Math.max(.6,longitudinalPhi*2,...dx.map(f=>Math.abs(f.x)));
  const gx=x=>longitudinalGain*x+
    (params.use_saturation?longitudinalEta*sat(x/longitudinalPhi):0);
  const eRate=Math.max(1,...deriv(dx).map(p=>Math.abs(p[1])),
    gx(eRange),gx(-eRange));
  const pe=phaseAxes($('phase-ex'),-eRange,eRange,-eRate,eRate,
    isSecond?'s1 = dot(ex)+cx·ex':'ex (m)',
    isSecond?'ds1/dt':'dex/dt (m/s)');
  verticalBoundary($('phase-ex'),pe,-longitudinalPhi,longitudinalPhi);
  polylineEquation($('phase-ex'),-eRange,eRange,pe,x=>-gx(x),'#59DDB9','5 3');
  phaseTrace($('phase-ex'),deriv(dx),pe);
  const psat=phaseAxes($('sat-plot'),-2,2,-1.2,1.2,'z = s / φ','sat(z)');
  verticalBoundary($('sat-plot'),psat,-1,1);
  polylineEquation($('sat-plot'),-2,2,psat,sat,'#F4BB66');
}
function drawTimeline(){
  const grid=$('timeline-grid'),pathGroup=$('timeline-path'),
    traceGroup=$('timeline-trace'),carrotGroup=$('timeline-carrot');
  for(const el of [grid,pathGroup,traceGroup,carrotGroup])el.replaceChildren();
  if(!timelineData?.frames?.length)return;

  const frames=timelineData.frames;
  const points=timelineData.reference?.points||[];
  const allPoints=[...points,...[...timelineOverlays.values()].flatMap(run=>
    run.reference?.points||[])];
  const allFrames=[...frames,...[...timelineOverlays.values()].flatMap(run=>run.frames||[])];
  const world=window.TrackerTimelineGeometry.geometry(allPoints,allFrames);
  const {box,x,y,scale,format}=world;
  const left=box.left,right=world.width-box.right;
  const top=box.top,bottom=world.height-box.bottom;

  // Metre rulers, with the same world->pixel distance on BOTH axes.
  // The plot border is visible even when world origin (0,0) is offscreen.
  for(const value of world.xTicks){
    const at=x(value);
    addLine(grid,[at,top],[at,bottom],
      Math.abs(value)<1e-9?'#607985':'#263C4C',
      Math.abs(value)<1e-9?1.3:.7,'3 5');
    addLine(grid,[at,bottom],[at,bottom+4],'#A0BCCB',1);
    chartText(grid,format(value),{
      x:at,y:bottom+17,'text-anchor':'middle',class:'tick-label'});
  }
  for(const value of world.yTicks){
    const at=y(value);
    addLine(grid,[left,at],[right,at],
      Math.abs(value)<1e-9?'#607985':'#263C4C',
      Math.abs(value)<1e-9?1.3:.7,'3 5');
    addLine(grid,[left-4,at],[left,at],'#A0BCCB',1);
    chartText(grid,format(value),{
      x:left-8,y:at+3,'text-anchor':'end',class:'tick-label'});
  }
  addLine(grid,[left,top],[left,bottom],'#95AFBF',1.3);
  addLine(grid,[left,bottom],[right,bottom],'#95AFBF',1.3);
  chartText(grid,'X position (m)',{
    x:(left+right)/2,y:world.height-8,
    'text-anchor':'middle',class:'axis-label'});
  chartText(grid,'Y position (m)',{
    transform:'translate(18 '+(top+bottom)/2+') rotate(-90)',
    x:0,y:0,'text-anchor':'middle',class:'axis-label'});
  const frameIndex=Math.min(Math.max(0,Number($('timeline-slider').value)||0),
    frames.length-1);
  const frame=frames[frameIndex];
  const ref=frame.ref;
  if(points.length>1)pathGroup.append(shape('polyline',{
    points:points.map(p=>x(p[0])+','+y(p[1])).join(' '),
    fill:'none',stroke:'#42d0c2','stroke-width':3
  }));
  const trail=frames.slice(0,frameIndex+1);
  if(trail.length>1)traceGroup.append(shape('polyline',{
    points:trail.map(f=>x(f.x)+','+y(f.y)).join(' '),
    fill:'none',stroke:'#F4BB66','stroke-width':2.5
  }));
  // Show selected experiments at the same elapsed simulated time.
  // Their trajectory and path lengths may differ; no time warping.
  const focusTime=frame.t;
  for(const [id,run] of timelineOverlays){
    if(id===timelineName||!timelineSelected.has(id))continue;
    const runFrames=run.frames||[];
    if(!runFrames.length)continue;
    const entry=plotRuns.get(id);
    const color=entry?.color||PLOT_PALETTE[[...timelineSelected].indexOf(id)%PLOT_PALETTE.length];
    const rp=run.reference?.points||[];
    if(rp.length>1)pathGroup.append(shape('polyline',{
      points:rp.map(p=>x(p[0])+','+y(p[1])).join(' '),
      fill:'none',stroke:color,'stroke-width':1.4,'stroke-dasharray':'5 5',
      'stroke-opacity':'.65'
    }));
    const prior=runFrames.filter(f=>f.t<=focusTime);
    if(prior.length>1)traceGroup.append(shape('polyline',{
      points:prior.map(f=>x(f.x)+','+y(f.y)).join(' '),
      fill:'none',stroke:color,'stroke-width':2.5
    }));
    const last=prior[prior.length-1];
    if(last){
      carrotGroup.append(shape('circle',{
        cx:x(last.x),cy:y(last.y),r:6,fill:color
      }));
      addLine(carrotGroup,[x(last.x),y(last.y)],
        [x(last.x)+19*Math.cos(last.yaw),
         y(last.y)-19*Math.sin(last.yaw)],color,2);
    }
  }
  const rx=x(frame.x),ry=y(frame.y),cx=x(ref.x),cy=y(ref.y);
  const radius=Number.isFinite(ref.radius)&&ref.radius>0?
    world.radius(ref.radius):0;
  // Equal scale is now guaranteed; this is a true SVG CIRCLE.
  carrotGroup.append(shape('circle',{
    cx:rx,cy:ry,r:radius,stroke:'#E5A94A',
    'stroke-width':1.4,'stroke-dasharray':'6 4',fill:'none'
  }));
  addLine(carrotGroup,[rx,ry],[cx,cy],'#E5A94A',1.5,'5 3');
  carrotGroup.append(shape('circle',{cx,cy,r:6,fill:'#42d0c2'}));
  carrotGroup.append(shape('circle',{cx:rx,cy:ry,r:8,fill:'#F4BB66'}));
  addLine(carrotGroup,[rx,ry],
    [rx+24*Math.cos(frame.yaw),ry-24*Math.sin(frame.yaw)],'#F4BB66',2.5);
  addLine(carrotGroup,[cx,cy],
    [cx+20*Math.cos(ref.yaw),cy-20*Math.sin(ref.yaw)],'#42d0c2',2);
  chartText(carrotGroup,'Robot',{x:rx+10,y:ry-10,class:'map-tag'});
  chartText(carrotGroup,'Carrot',{x:cx+9,y:cy-10,class:'map-tag'});
  $('timeline-time').textContent=fmt(frame.t,2)+' s';
  const e=frame.errors||{},surface=frame.surfaces||{};
  $('timeline-fields').textContent=
    'Robot ('+fmt(frame.x,2)+', '+fmt(frame.y,2)+') m · '+
    'carrot ('+fmt(ref.x,2)+', '+fmt(ref.y,2)+') m · '+
    'range '+fmt(ref.radius,3)+' m · '+
    'nominal vR '+fmt(ref.v_ref,3)+' m/s · nominal ωR '+
    fmt(ref.w_ref,3)+' rad/s · '+
    'eₓ '+fmt(e.ex,3)+' m · eᵧ '+fmt(e.ey,3)+' m · '+
    'eθ '+fmt(e.etheta,3)+' rad · '+
    's₁ '+fmt(surface.s1,3)+' · s₂ '+fmt(surface.s2,3)+
    ' · D '+fmt(surface.D,3)+
    ' · applied v '+fmt(frame.v,3)+' m/s · ω '+fmt(frame.w,3)+
    ' rad/s · carrot source: '+(ref.source||'unknown')+
    (ref.fallback?' (intersection fallback)':'')+
    ' · equal-scale axes: 1 m on X = 1 m on Y';
}
async function loadTimeline(name){
  timelineName=name;
  timelineData=null;
  $('timeline-run').value=name;
  $('timeline-slider').disabled=true;
  $('timeline-fields').textContent=name?'Loading detailed timeline…':
    'Select a saved run with detailed telemetry.';
  drawTimeline();
  if(!name){renderPhasePortraits();return;}
  try{
    const response=timelineOverlays.get(name)||
      await api('/history/timeline?name='+encodeURIComponent(name));
    timelineOverlays.set(name,response);
    if(timelineName!==name)return;
    timelineData=response;
    $('timeline-slider').min='0';
    $('timeline-slider').max=String(response.frames.length-1);
    $('timeline-slider').value='0';
    $('timeline-slider').disabled=false;
    drawTimeline();renderPhasePortraits();
  }catch(e){
    if(timelineName===name){
      $('timeline-fields').textContent=e.message;
      notify('Could not open timeline: '+e.message,true);
    }
  }
}
async function toggleTimelineOverlay(name,checked){
  if(!checked){
    timelineSelected.delete(name);
    if(name===timelineName){
      const next=[...timelineSelected][0]||'';
      await loadTimeline(next);
    }
    if(plotRuns.has(name))await selectSavedTrace(name,false);
    drawTimeline();return;
  }
  if(timelineSelected.size>=8){notify('Maximum eight trajectories.',true);return;}
  try{
    const record=timelineOverlays.get(name)||
      await api('/history/timeline?name='+encodeURIComponent(name));
    timelineOverlays.set(name,record);
    timelineSelected.add(name);
    if(!plotRuns.has(name))await selectSavedTrace(name,true);
    if(!timelineName||!timelineSelected.has(timelineName))await loadTimeline(name);
    for(const label of $('timeline-run-checks').querySelectorAll('label')){
      const input=label.querySelector('input');
      if(input?.dataset.runName)input.checked=timelineSelected.has(input.dataset.runName);
    }
    drawTimeline();
  }catch(e){notify('Cannot inspect '+name+': '+e.message,true);}
}
async function loadAnalysis(name){
  analysisName=name;analysisData=null;
  if(!name){renderPhasePortraits();renderSingleRunSeries();return;}
  try{
    const data=timelineOverlays.get(name)||
      await api('/history/timeline?name='+encodeURIComponent(name));
    if(analysisName!==name)return;
    timelineOverlays.set(name,data);
    analysisData=data;
    renderPhasePortraits();renderSingleRunSeries();
  }catch(e){notify('Analysis run unavailable: '+e.message,true);}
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
  if(Number.isFinite(guard)&&guard>0)plots[2][3]=[-guard,guard];
  for(const key of ['s1','s2']){
    const data=series(key,'surfaces');
    const derivative=data.slice(1).map((p,i)=>{
      const previous=data[i],dt=p.t-previous.t;
      return {t:p.t,y:dt>1e-6?(p.y-previous.y)/dt:NaN};
    }).filter(p=>Number.isFinite(p.y));
    plots[3][2].push({color:key==='s1'?'#55C9F6':'#F4BB66',
                      points:derivative});
  }
  for(const [id,label,lines,guards] of plots)
    renderMultiLineChart($(id),lines,label,guards);
}
function showStatus(s){
  lastStatus=s;
  const running=s.stack_running,trial=s.trial_running;
  $('stack-dot').classList.toggle('on',running);
  $('stack-state').textContent=running?'Simulation running':'Simulation stopped';
  $('action-state').textContent=s.controller_error?
    'NAV2 CONTROLLER FAILED · Stop and restart Tracker':
    trial?'Tracking '+s.run_name+' · ROS '+(s.ros_domain_id??'—'):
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
  $('perf-detail-rtf').textContent=$('perf-rtf').textContent;
  $('perf-detail-clock').textContent=$('perf-clock').textContent;
  const current=s.summary?.status==='success'||s.summary?.status==='error'||
    s.summary?.status==='cancelled'?s.summary:s.live||s.summary;
  live=s.live||null;
  const result=current?.results||{};
  $('trial-details').textContent=current?
    'Status: '+current.status+
    (current.error?' · '+current.error:'')+
    ' · Ground-truth samples: '+(current.ground_truth_samples??0)+
    ' · Wheel-odom samples: '+(current.wheel_odom_samples??0)+
    (current.status==='initializing'?
      ' · FollowPath endpoint: '+(current.action_server_ready?'available':'unavailable')+
      ' · Controller lifecycle: '+(current.controller_lifecycle_state||'unknown')+
      ' · Ready to dispatch: '+(current.controller_active&&
        current.action_server_ready?'yes':'no'):'')+
    (current.goal_rejections?' · Rejected goal attempts: '+current.goal_rejections:'')+
    ' · Raw commands requiring wheel-envelope clipping: '+
    (current.raw_limit_requests??0)+
    ' · Path distance: '+fmt(result.reference_length_m,2)+' m':
    'Run a controller to record ground-truth error, path and heading metrics.';
  draw();renderChart();
  const resources=s.resources||{};
  $('perf-cpu').textContent=fmt(resources?.totals?.cpu_percent_one_core,1)+'%';
  $('perf-ram').textContent=fmt(resources?.totals?.rss_mb,1)+' MB';
  $('perf-detail-cpu').textContent=$('perf-cpu').textContent;
  $('perf-detail-ram').textContent=$('perf-ram').textContent;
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
async function history(){
  const rows=await api('/history');
  const table=$('history-body');table.replaceChildren();
  for(const item of rows){
    const data=item.summary||{},result=data.results||{};
    const tr=addRow(table,[item.name,data.path||'—',controllerDisplayName(data.controller||'—'),
      data.seed??'—',data.status||'—',fmt(result.cross_track_rmse_m,4),
      fmt(result.heading_rmse_deg,2),fmt(result.duration_sim_s,1)]);
    const checkCell=document.createElement('td');
    checkCell.className='plot-checkbox-cell';
    const checkbox=document.createElement('input');
    checkbox.type='checkbox';checkbox.className='plot-checkbox';
    checkbox.dataset.plotName=item.name;
    if(item.has_trace)checkbox.dataset.hasTrace='yes';
    checkbox.title=item.has_trace?
      'Add/remove this saved experiment from the comparison plot':
      'No finalized trace yet; this run cannot be plotted';
    checkbox.setAttribute('aria-label','Plot saved experiment '+item.name);
    checkbox.checked=plotRuns.has(item.name)||pendingPlotRuns.has(item.name);
    checkbox.addEventListener('change',()=>selectSavedTrace(item.name,checkbox.checked));
    checkCell.append(checkbox);tr.insertBefore(checkCell,tr.firstChild);
    const replayCell=document.createElement('td');
    const replayButton=document.createElement('button');
    replayButton.type='button';
    replayButton.textContent='Inspect';
    replayButton.className='btn small outline';
    replayButton.disabled=!item.has_timeline;
    replayButton.title=item.has_timeline?
      'Load this saved run into the timeline inspector':
      'Detailed timeline unavailable: recorded before the telemetry update';
    replayButton.onclick=()=>{
      toggleTimelineOverlay(item.name,true);
      $('timeline-run').scrollIntoView({behavior:'smooth',block:'center'});
    };
    replayCell.append(replayButton);
    tr.insertBefore(replayCell,tr.children[1]);

    const td=document.createElement('td'),b=document.createElement('button');
    b.className='btn small danger';b.textContent='Delete';
    b.disabled=busy||Boolean(lastStatus?.trial_running);
    b.onclick=()=>{
      if(!confirm('Permanently delete tracking experiment '+item.name+'?'))return;
      operate(async()=>{
        await api('/history/delete',{name:item.name,confirm:true});
        plotRuns.delete(item.name);pendingPlotRuns.delete(item.name);
        if(timelineName===item.name)await loadTimeline('');
        await history();renderChart();
        notify('Experiment deleted.');
      });
    };
    td.append(b);tr.append(td);
  }
  if(!rows.length){
    const tr=document.createElement('tr'),td=document.createElement('td');
    td.colSpan=11;td.textContent='No saved tracking runs yet.';
    tr.append(td);table.append(tr);
  }
  syncPlotCheckboxes();
  const analysisPicker=$('analysis-run');
  const priorAnalysis=analysisName;
  analysisPicker.replaceChildren();
  const noAnalysis=document.createElement('option');
  noAnalysis.value='';noAnalysis.textContent='Choose saved experiment…';
  analysisPicker.append(noAnalysis);
  for(const item of rows){
    if(!item.has_timeline)continue;
    const option=document.createElement('option');option.value=item.name;
    option.textContent=controllerDisplayName(item.summary?.controller)+
      ' · '+item.summary?.path+' · '+item.name;
    analysisPicker.append(option);
  }
  if(priorAnalysis&&rows.some(x=>x.name===priorAnalysis&&x.has_timeline))
    analysisPicker.value=priorAnalysis;
  const trajectoryChecks=$('timeline-run-checks');
  trajectoryChecks.replaceChildren();
  for(const item of rows.filter(x=>x.has_timeline)){
    const label=document.createElement('label');
    const check=document.createElement('input');
    check.type='checkbox';check.checked=timelineSelected.has(item.name);
    check.dataset.runName=item.name;
    check.onchange=()=>toggleTimelineOverlay(item.name,check.checked);
    label.append(check,' ',controllerDisplayName(item.summary?.controller)+
      ' · '+item.summary?.path+' · '+item.name);
    trajectoryChecks.append(label);
  }
  const picker=$('timeline-run');
  const previous=timelineName;
  picker.replaceChildren();
  const empty=document.createElement('option');
  empty.value='';empty.textContent='Choose a recorded experiment…';
  picker.append(empty);
  for(const item of rows){
    if(!item.has_timeline)continue;
    const option=document.createElement('option');
    option.value=item.name;
    option.textContent=controllerDisplayName(item.summary?.controller||'—')+
      ' · '+(item.summary?.path||'—')+' · '+item.name;
    picker.append(option);
  }
  picker.value=rows.some(x=>x.name===previous&&x.has_timeline)?
    previous:'';
  if(previous&&!picker.value)loadTimeline('');
}
async function refresh(){
  const data=await api('/status');
  showStatus(data);
}
function controllerDisplayName(name){
  return name==='SMC_1S'?'SMC eᵧ 1st order':
    name==='SMC_EX_1ST'?'SMC eₓ 1st order':
    name==='SMC_EX_2ND'?'SMC eₓ 2nd order':
    name==='SMC_2S'?'SMC-2s Legacy (historical)':name;
}
function activate(view){
  for(const b of document.querySelectorAll('.section-tabs [data-view]'))
    b.classList.toggle('active',b.dataset.view===view);
  for(const area of document.querySelectorAll('.tracker-view'))
    area.hidden=area.dataset.view!==view;
  if(view==='experiments'){renderChart();drawTimeline();}
  if(view==='analysis')renderPhasePortraits();
}
for(const button of document.querySelectorAll('.section-tabs [data-view]'))
  button.onclick=()=>activate(button.dataset.view);
for(const radio of document.querySelectorAll('input[name="controller-run-radio"]')){
  radio.addEventListener('change',()=>{
    if(!radio.checked)return;
    $('controller-select').value=radio.value;
    highlightActiveController();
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
$('preview-button').onclick=()=>{lastPreviewKey='';guardedPreview();};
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
  return [...document.querySelectorAll('.batch-controller:checked')].map(x=>x.value);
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
  $('batch-controller-count').textContent=batchControllers().length+' controller(s) selected';
  $('batch-start').disabled=batchRunning||!batchEntries().length||!batchControllers().length;
}
$('batch-all').onclick=()=>{
  batchSelected=new Set(['Current',...Object.keys(posePresets)].flatMap(
    name=>BATCH_PATHS.map(([path])=>name+'|'+path)));
  renderBatchMatrix();
};
$('batch-none').onclick=()=>{batchSelected.clear();renderBatchMatrix();};
for(const box of document.querySelectorAll('.batch-controller'))
  box.onchange=updateBatchSelectionCount;
async function runBatch(){
  if(batchRunning)return;
  const entries=batchEntries(),controllers=batchControllers();
  if(!entries.length||!controllers.length){
    notify('Select pose–path cells and at least one controller.',true);return;
  }
  const original=readForm();
  const planned=entries.flatMap(e=>controllers.map(controller=>({
    ...e,controller,poseValue:e.pose==='Current'?
      structuredClone(original.pose):structuredClone(posePresets[e.pose])
  })));
  if(planned.length>200){
    notify('Limit a batch to 200 trials.',true);return;
  }
  batchRunning=true;batchCancel=false;batchItems=[];
  $('batch-stop').disabled=false;$('batch-start').disabled=true;
  $('batch-results').replaceChildren();renderBatchMatrix();
  try{
    for(let i=0;i<planned.length;i++){
      if(batchCancel)break;
      const item=planned[i];
      const label=(i+1)+'/'+planned.length+' · '+item.pose+' · '+
        item.path+' · '+controllerDisplayName(item.controller);
      $('batch-progress').textContent=label;
      const line=document.createElement('div');
      line.className='batch-result-row';line.textContent=label+' · starting…';
      $('batch-results').append(line);
      try{
        const cfg=structuredClone(original);
        cfg.controller=item.controller;
        cfg.path=item.path;cfg.spawn_mode='manual';
        cfg.pose=structuredClone(item.poseValue);
        if(!cfg.pose)throw new Error('Saved pose '+item.pose+' was removed');
        const launched=await api('/run',cfg);
        const runId=launched.run_name;
        if(!runId)throw new Error('No run ID returned');
        while(!batchCancel){
          await new Promise(resolve=>setTimeout(resolve,1200));
          const stat=await api('/status');
          showStatus(stat);
          if(stat.run_name===runId&&!stat.trial_running){
            const summary=stat.summary||{};
            if(summary.status==='success'||summary.status==='error'||
               summary.status==='cancelled'){
              line.textContent=label+' · '+summary.status+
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
    batchRunning=false;$('batch-stop').disabled=true;
    renderBatchMatrix();await history();renderChart();
  }
}
$('batch-start').onclick=()=>{runBatch().catch(e=>{
  batchRunning=false;batchCancel=true;
  $('batch-stop').disabled=true;renderBatchMatrix();
  notify('Batch stopped: '+e.message,true);
});};
$('batch-stop').onclick=async()=>{
  batchCancel=true;$('batch-stop').disabled=true;
  try{await api('/abort',{});}catch(e){notify(e.message,true);}
};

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
$('map-reset-view').onclick=()=>{mapAutoFit=true;setMapTool('place');draw();};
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
$('run').onclick=()=>operate(async()=>{
  await api('/run',readForm());
  activate('experiments');
  notify('Started real Nav2 FollowPath with '+controllerDisplayName($('controller-select').value)+
    '. Each comparison starts from an identical fresh world.');
});
$('cancel').onclick=()=>operate(async()=>{
  await api('/abort',{});notify('Requested cancellation; robot command stops.');
});
$('stop').onclick=()=>operate(async()=>{
  await api('/stop',{});notify('Tracker simulation stopped.');
});
for(const [id,path,message]of [
  ['gz-open','/gazebo/open','Opening Gazebo UI.'],
  ['gz-close','/gazebo/close','Gazebo UI closed.'],
  ['rviz-open','/rviz/open','Opening RViz with odom fixed frame.'],
  ['rviz-close','/rviz/close','RViz closed.']
]){
  $(id).onclick=()=>operate(async()=>{await api(path,{});notify(message);});
}
$('plot-live').onchange=renderChart;
$('plot-absolute').onchange=renderChart;
$('convergence-tolerance').oninput=()=>{
  const value=Number($('convergence-tolerance').value);
  $('convergence-value').textContent='±'+value.toFixed(2)+' m';
  // Redraw the threshold immediately. Debounce expensive saved-file
  // integration until the user finishes dragging the slider.
  comparisonRequest++;
  comparisonKey=null;
  renderChart(true);
  clearTimeout(convergenceRefreshTimer);
  convergenceRefreshTimer=setTimeout(refreshCommonComparison,140);
};
$('convergence-tolerance').onchange=()=>{
  clearTimeout(convergenceRefreshTimer);
  refreshCommonComparison();
};
$('timeline-run').onchange=()=>{
  const name=$('timeline-run').value;
  if(name)toggleTimelineOverlay(name,true);
  else loadTimeline('');
};
$('analysis-run').onchange=()=>loadAnalysis($('analysis-run').value);
$('timeline-slider').oninput=drawTimeline;
$('clear-plot').onclick=()=>{
  plotRuns.clear();pendingPlotRuns.clear();
  syncPlotCheckboxes();renderChart();
};
$('clear-history').onclick=()=>{
  if(!confirm('Permanently delete ALL saved Tracker Lab experiments?'))return;
  operate(async()=>{const r=await api('/history/clear',{confirm:true});
    plotRuns.clear();pendingPlotRuns.clear();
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
    renderPhasePortraits();
  }catch(e){notify(e.message,true);}
  initializing=false;
  setInterval(async()=>{
    if(busy)return;
    try{await refresh();}catch(e){$('action-state').textContent=e.message;}
  },1800);
  setInterval(async()=>{if(!busy)try{await history();}catch(e){}},9000);
})();
