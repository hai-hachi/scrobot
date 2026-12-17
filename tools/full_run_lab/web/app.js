"use strict";
const $=id=>document.getElementById(id);
const NS="http://www.w3.org/2000/svg";
const FIELDS=["xy_tolerance_m","yaw_tolerance_deg","stable_sec","timeout_sim_sec","sample_count","search_omega","maintenance_sec","rtf"];
let settings={},presets=[],selectedPreset="a",history=[],selectedBatch="",selectedTrace=null,selectedRun=null,selectedTraceData=null,latest={},activeYaml="lab";
const MAP={cx:390,cy:205,scale:44}; // uniform metres-to-pixels for X and Y
let courtGeometry={
  court_length_m:13.40,court_width_m:6.10,singles_half_width_m:2.59,
  short_service_x_m:1.98,long_service_x_m:5.94,mat_length_m:15.4,mat_width_m:7.2,
  tag_plates:[]
};
const X=x=>MAP.cx+x*MAP.scale,Y=y=>MAP.cy-y*MAP.scale;
function presetLetter(n){
  let value=n+1,label="";
  while(value>0){value--;label=String.fromCharCode(65+value%26)+label;value=Math.floor(value/26);}
  return label;
}
async function loadGeometry(){
  try{
    courtGeometry=await request("/api/geometry");
    const g=courtGeometry;
    $("court-dimensions").textContent=g.court_length_m.toFixed(2)+" × "+g.court_width_m.toFixed(2)+" m · 1:1 axes";
    renderSpawnCourt();
    court($("court"),[],{truth:latest.live?.truth,estimate:latest.live?.estimate,odom:latest.live?.odom});
    court($("heatmap"),[]);
  }catch(e){notice("Court/tag geometry: "+e.message);}
}

const request=async(path,body)=>{
  const opts=body===undefined?{}:{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(body)};
  const response=await fetch(path,opts);
  const data=await response.json();
  if(!response.ok)throw Error(data.error||response.statusText);
  return data;
};
const esc=x=>String(x??"").replace(/[&<>"']/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]));
function notice(error){$("notice").hidden=!error;$("notice").textContent=error||""}
const clamp=(v,lo,hi)=>Math.max(lo,Math.min(hi,v));
function readSettings(){
  updatePoseFromFields();
  const result={};
  for(const name of FIELDS)result[name]=Number($(name).value);
  result.presets=presets.map(p=>({...p}));
  result.selected_preset=selectedPreset;
  return result;
}
function applySettings(s){
  settings=s;
  presets=s.presets.map(p=>({...p}));
  selectedPreset=s.selected_preset;
  for(const name of FIELDS)$(name).value=s[name];
  $("rtf-value").textContent=Number(s.rtf).toFixed(2)+"×";
  renderPresets();
}
function currentPreset(){return presets.find(p=>p.id===selectedPreset)||presets[0];}
function updatePoseFromFields(){
  const p=currentPreset();
  if(!p)return;
  const x=Number($("fixed_x").value),y=Number($("fixed_y").value),yaw=Number($("fixed_yaw_deg").value);
  if([x,y,yaw].every(Number.isFinite)){
    p.x=clamp(x,-6.05,6.05);p.y=clamp(y,-2.4,2.4);
    p.yaw_deg=clamp(yaw,-180,180);
  }
  const label=$("preset-name").value.trim();
  if(label)p.name=label;
}
function renderPresets(){
  const selected=currentPreset();
  if(!selected)return;
  $("preset-name").value=selected.name;
  $("fixed_x").value=selected.x;
  $("fixed_y").value=selected.y;
  $("fixed_yaw_deg").value=selected.yaw_deg;
  $("preset-count").textContent=presets.filter(p=>p.enabled).length+" checked / "+presets.length+" presets";
  $("preset-list").replaceChildren();
  for(const [i,p] of presets.entries()){
    const item=document.createElement("div");
    item.className="preset-entry"+(p.id===selectedPreset?" active":"");
    const check=document.createElement("input");
    check.type="checkbox";check.checked=p.enabled;check.disabled=!!latest.busy;
    check.setAttribute("aria-label","Include "+p.name+" in batch");
    check.addEventListener("change",()=>{p.enabled=check.checked;renderPresets();});
    const pick=document.createElement("button");
    pick.type="button";pick.className="preset-pick";pick.textContent=p.name;
    pick.addEventListener("click",()=>{updatePoseFromFields();selectedPreset=p.id;renderPresets();});
    const meta=document.createElement("small");
    meta.textContent=[p.x,p.y,p.yaw_deg].map((v,k)=>Number(v).toFixed(k===2?0:2)).join(" / ")+"°";
    item.append(check,pick,meta);
    $("preset-list").append(item);
  }
  renderSpawnCourt();
}
function renderSpawnCourt(){
  const svg=$("spawn-court");
  if(!svg)return;
  const points=presets.map(p=>({kind:"pose",x:p.x,y:p.y,yaw_deg:p.yaw_deg,
    color:p.id===selectedPreset?"#42d0c2":p.enabled?"#7aa9e9":"#64748b",
    opacity:p.enabled?1:.48}));
  court(svg,points);
  const selected=currentPreset();
  if(selected){
    const cx=X(selected.x),cy=Y(selected.y);
    svg.append(tag("circle",{cx,cy,r:12,fill:"none",stroke:"#42d0c2","stroke-width":1.8}));
  }
}
function addPreset(){
  if(presets.length>=100)return notice("Maximum 100 spawn presets");
  updatePoseFromFields();
  const base=currentPreset()||{x:0,y:0,yaw_deg:0};
  let id="p"+Date.now().toString(36);
  while(presets.some(p=>p.id===id))id+="x";
  let letter=presetLetter(presets.length);
  let counter=presets.length;
  while(presets.some(existing=>existing.name===letter)){counter++;letter=presetLetter(counter);}
  const p={id,name:letter,x:base.x,y:base.y,yaw_deg:base.yaw_deg,enabled:true};
  presets.push(p);selectedPreset=id;renderPresets();
}
function deletePreset(){
  if(presets.length===1)return notice("Keep at least one spawn preset");
  presets=presets.filter(p=>p.id!==selectedPreset);selectedPreset=presets[0].id;renderPresets();notice(null);
}
function attachSpawnEditor(){
  const svg=$("spawn-court");let dragging=false,origin=null;
  function local(event){
    const pt=svg.createSVGPoint();pt.x=event.clientX;pt.y=event.clientY;
    const inv=svg.getScreenCTM()?.inverse();
    return inv?pt.matrixTransform(inv):{x:390,y:205};
  }
  function place(event,turn){
    const pt=local(event),p=currentPreset();if(!p)return;
    if(!turn){
      p.x=Math.round(clamp((pt.x-MAP.cx)/MAP.scale,-6.05,6.05)*100)/100;
      p.y=Math.round(clamp((MAP.cy-pt.y)/MAP.scale,-2.4,2.4)*100)/100;
      origin={x:X(p.x),y:Y(p.y)};
    }else if(origin){
      const dx=pt.x-origin.x,dy=origin.y-pt.y;
      if(Math.hypot(dx,dy)>7)p.yaw_deg=Math.round(Math.atan2(dy,dx)*180/Math.PI);
    }
    $("fixed_x").value=p.x;$("fixed_y").value=p.y;$("fixed_yaw_deg").value=p.yaw_deg;
    renderPresets();
  }
  svg.addEventListener("pointerdown",ev=>{if(latest.busy)return;dragging=true;svg.setPointerCapture(ev.pointerId);place(ev,false);});
  svg.addEventListener("pointermove",ev=>{if(dragging)place(ev,true);});
  svg.addEventListener("pointerup",ev=>{if(dragging){place(ev,true);dragging=false;}});
  svg.addEventListener("pointercancel",()=>{dragging=false;});
  svg.addEventListener("keydown",ev=>{
    if(latest.busy)return;
    const p=currentPreset();if(!p)return;
    const move={ArrowLeft:[-.1,0],ArrowRight:[.1,0],ArrowUp:[0,.1],ArrowDown:[0,-.1]}[ev.key];
    if(!move)return;
    ev.preventDefault();p.x=Math.round(clamp(p.x+move[0],-6.05,6.05)*100)/100;
    p.y=Math.round(clamp(p.y+move[1],-2.4,2.4)*100)/100;renderPresets();
  });
}
async function previewYaml(source=activeYaml){
  activeYaml=source;
  const preview=$("yaml-preview"),status=$("yaml-feedback");
  document.querySelectorAll(".source-select").forEach(el=>{
    const selected=el.dataset.source===source;
    el.classList.toggle("active",selected);
    el.setAttribute("aria-selected",String(selected));
  });
  preview.value="Loading YAML...";
  status.textContent="Loading source...";
  try{
    const data=await request("/api/preview?source="+encodeURIComponent(source));
    $("yaml-source-title").textContent=data.source;
    preview.value=data.text||"The selected YAML file is empty.";
    preview.scrollTop=0;
    status.textContent="Read-only · "+(data.text?.split("\n").length||0)+" lines. Click the preview to select text.";
  }catch(e){
    preview.value="Preview unavailable: "+e.message;
    status.textContent="Unable to read source: "+e.message;
  }
}
function tag(name,attrs={},text){
  const e=document.createElementNS(NS,name);
  Object.entries(attrs).forEach(([k,v])=>e.setAttribute(k,v));
  if(text!==undefined)e.textContent=text;
  return e;
}
function court(svg,points=[],flags={}){
  if(!svg)return;
  svg.replaceChildren();
  const g=courtGeometry;
  const halfX=g.court_length_m/2,halfY=g.court_width_m/2;
  svg.append(tag("rect",{x:2,y:2,width:776,height:406,fill:"#0c1827",rx:5}));
  // The Gazebo 15.4 × 7.2 m mat and actual 13.4 × 6.1 m court use
  // exactly the same X/Y pixel scale. No stretched court geometry.
  svg.append(tag("rect",{x:X(-g.mat_length_m/2),y:Y(g.mat_width_m/2),
    width:g.mat_length_m*MAP.scale,height:g.mat_width_m*MAP.scale,
    fill:"#14372e",stroke:"#254f45","stroke-width":1}));
  const lines=tag("g",{stroke:"#b9dad3","stroke-width":1.5,fill:"none"});
  lines.append(tag("rect",{x:X(-halfX),y:Y(halfY),width:g.court_length_m*MAP.scale,
    height:g.court_width_m*MAP.scale}));
  for(const y of [-g.singles_half_width_m,g.singles_half_width_m]){
    lines.append(tag("line",{x1:X(-halfX),y1:Y(y),x2:X(halfX),y2:Y(y)}));
  }
  for(const x of [-g.long_service_x_m,-g.short_service_x_m,
                    g.short_service_x_m,g.long_service_x_m]){
    lines.append(tag("line",{x1:X(x),y1:Y(halfY),x2:X(x),y2:Y(-halfY)}));
  }
  for(const [x1,x2] of [[-halfX,-g.short_service_x_m],[g.short_service_x_m,halfX]]){
    lines.append(tag("line",{x1:X(x1),y1:Y(0),x2:X(x2),y2:Y(0)}));
  }
  svg.append(lines);
  // Net and 25 mm radius posts are from Gazebo's net_assembly.
  svg.append(tag("line",{x1:X(0),y1:Y(halfY),x2:X(0),y2:Y(-halfY),
    stroke:"#a5c4d6","stroke-width":1.5,"stroke-dasharray":"5 3"}));
  for(const poleY of [halfY,-halfY]){
    svg.append(tag("circle",{cx:X(0),cy:Y(poleY),r:Math.max(1.2,.025*MAP.scale),
      fill:"#e0ba72",stroke:"#977951","stroke-width":.6}));
  }
  // Draw the real four vertical tag plates as horizontal-plane line segments.
  // Each segment is 0.20 m long for the current 0.15 m active tag.
  for(const t of g.tag_plates||[]){
    svg.append(tag("line",{x1:X(t.x1),y1:Y(t.y1),x2:X(t.x2),y2:Y(t.y2),
      stroke:"#ffb96b","stroke-width":2.1,"stroke-linecap":"butt",
      "data-tag-id":t.id}));
  }
  const plot=(p,color,opacity=1)=>{
    if(!p)return;
    const [px,py,yaw]=p;
    if(![px,py,yaw].every(Number.isFinite))return;
    const cx=X(px),cy=Y(py);
    svg.append(tag("circle",{cx,cy,r:5,fill:color,opacity}));
    svg.append(tag("line",{x1:cx,y1:cy,
      x2:cx+19*Math.cos(yaw),y2:cy-19*Math.sin(yaw),
      stroke:color,"stroke-width":2.5,"stroke-linecap":"round",opacity}));
  };
  for(const p of points){
    if(p.kind==="pose")plot([p.x,p.y,p.yaw_deg*Math.PI/180],p.color,p.opacity||1);
    else if(p.kind==="circle"&&Number.isFinite(p.x)&&Number.isFinite(p.y)){
      svg.append(tag("circle",{cx:X(p.x),cy:Y(p.y),r:Math.max(3,p.r||6),
        fill:p.color,opacity:.75}));
    }
  }
  plot(flags.odom,"#b7a1ff",.7);
  plot(flags.truth,"#f9c56c");
  plot(flags.estimate,"#52d8bc");
}

const PLOT_CFG={responsive:true,displaylogo:false,scrollZoom:true,
  modeBarButtonsToRemove:["lasso2d","select2d","toggleSpikelines"]};
const COLORS={truth:"#f9c56c",estimate:"#52d8bc",odom:"#b7a1ff",xy:"#5cd6e7",yaw:"#f6b769"};
function baseLayout(extra={}){
  return {paper_bgcolor:"#101d2a",plot_bgcolor:"#101d2a",font:{family:"Inter,system-ui,sans-serif",size:10,color:"#9db1c5"},
    margin:{l:52,r:58,t:14,b:40},hovermode:"x unified",showlegend:true,
    legend:{orientation:"h",x:0,y:1.17,font:{size:10}},
    xaxis:{title:"Sim time (s)",showgrid:true,gridcolor:"#304559",zeroline:false,autorange:true},
    yaxis:{showgrid:true,gridcolor:"#304559",zeroline:false,autorange:true},...extra};
}
function errorTraces(samples){
  const rows=samples.filter(s=>Number.isFinite(s.t));
  const x=rows.map(s=>s.t);
  return [
    {name:"XY error (m)",x,y:rows.map(s=>Number.isFinite(s.xy_error)?s.xy_error:null),
     type:"scatter",mode:"lines",connectgaps:false,line:{color:COLORS.xy,width:2},hovertemplate:"%{y:.3f} m<extra></extra>"},
    {name:"Yaw error (°)",x,y:rows.map(s=>Number.isFinite(s.yaw_error_rad)?
      Math.abs(s.yaw_error_rad)*180/Math.PI:null),type:"scatter",mode:"lines",connectgaps:false,
     yaxis:"y2",line:{color:COLORS.yaw,width:2},hovertemplate:"%{y:.2f}°<extra></extra>"}
  ];
}
function errorLayout(){
  return baseLayout({yaxis:{title:"Position (m)",showgrid:true,gridcolor:"#304559",zeroline:false,rangemode:"tozero"},
    yaxis2:{title:"Yaw (°)",overlaying:"y",side:"right",showgrid:false,zeroline:false,rangemode:"tozero"}});
}
function renderChart(node,samples){
  if(!window.Plotly){node.textContent="Plotly asset unavailable";return;}
  window.Plotly.react(node,errorTraces(samples),errorLayout(),PLOT_CFG);
}
function renderTrace(trace){
  const node=$("trajectory-plot"),err=$("run-error-plot");
  if(!window.Plotly){node.textContent=err.textContent="Plotly asset unavailable";return;}
  const rows=(trace?.samples||[]).filter(s=>Number.isFinite(s.t));
  const line=(key,name,color)=>{
    const coords=rows.map(s=>s[key]).filter(p=>Array.isArray(p)&&p.length>=2&&Number.isFinite(p[0])&&Number.isFinite(p[1]));
    return {type:"scatter",mode:"lines",name,x:coords.map(p=>p[0]),y:coords.map(p=>p[1]),
      line:{color,width:2},hovertemplate:"X %{x:.2f} m · Y %{y:.2f} m<extra></extra>"};
  };
  const curves=[
    line("truth","Ground truth",COLORS.truth),line("estimated","Global estimate",COLORS.estimate),
    line("odom","Local odometry",COLORS.odom)
  ];
  const courtShapes=[
    {type:"rect",x0:-6.7,x1:6.7,y0:-3.05,y1:3.05,line:{color:"#43606f",width:1.1}},
    {type:"line",x0:0,x1:0,y0:-3.05,y1:3.05,line:{color:"#43606f",width:1}},
    ...[-2.59,2.59].map(y=>({type:"line",x0:-6.7,x1:6.7,y0:y,y1:y,
      line:{color:"#43606f",width:1}}))
  ];
  window.Plotly.react(node,curves,baseLayout({margin:{l:49,r:15,t:12,b:44},hovermode:"closest",
      xaxis:{title:"X (m)",showgrid:true,gridcolor:"#304559",zeroline:false,range:[-7.1,7.1]},
      yaxis:{title:"Y (m)",showgrid:true,gridcolor:"#304559",zeroline:false,range:[-3.5,3.5]},
      shapes:courtShapes}),PLOT_CFG);
  window.Plotly.react(err,errorTraces(rows),errorLayout(),PLOT_CFG);
}
const showNum=(v,n=2)=>Number.isFinite(v)?Number(v).toFixed(n):"—";
const STATUS_STEPS=["startup","searching","approaching","localizing","validating","converged","maintenance"];
function renderLive(status){
  latest=status;
  const live=status.live||{};
  $("state").textContent=status.phase||"Idle";
  $("action-detail").textContent=status.detail||"Case A · Ready";
  $("rtf-metric").textContent=Number.isFinite(Number($("rtf").value))?Number($("rtf").value).toFixed(2)+"×":"—";
  $("stack-state").textContent=status.busy?"Simulation running":"Simulation stopped";
  $("stack-dot").classList.toggle("on",!!status.busy);
  $("progress").textContent=(status.index||0)+" / "+(status.total||0);
  $("phase").textContent=status.detail||status.phase||"Idle";
  $("time").textContent=showNum(live.sim_time,1);
  const sample=live.last||{};
  $("xy").textContent=showNum(sample.xy_error,3);
  $("yaw").textContent=showNum(sample.yaw_error_rad===null?null:Math.abs(sample.yaw_error_rad)*180/Math.PI,2);
  $("tags").textContent=(live.tags||[]).join(", ")||"—";
  $("run").disabled=!!status.busy;
  $("batch").disabled=!!status.busy;
  $("save").disabled=!!status.busy;
  for(const id of ["add-preset","delete-preset"])$(id).disabled=!!status.busy;
  $("stop").disabled=!status.busy;
  $("gazebo").disabled=!status.busy;
  $("gazebo").textContent=status.gui_open?"Close Gazebo UI":"Open Gazebo UI";
  $("live-state").textContent=live.detail||status.detail||"Waiting";
  $("timeline").innerHTML=STATUS_STEPS.map((name,i)=>{
    let ix=STATUS_STEPS.indexOf(live.phase),active=ix===i;
    return '<div class="phase '+(active?"active":ix>i?"done":"")+'">'+esc(name)+'</div>';
  }).join("");
  const preview=$("camera-preview");
  if(live.camera_jpeg){preview.src="data:image/jpeg;base64,"+live.camera_jpeg;preview.hidden=false;$("camera-state").textContent="Live camera frame · sampled at ≤ 2 wall Hz";}
  else {preview.hidden=true;$("camera-state").textContent="Waiting for RGB frames (OpenCV required for preview)";}
  $("telemetry").textContent=[
    "Run: "+(status.run?status.run.index:"—")+" · "+(status.batch||"—"),
    "Localization: "+(live.committed?"committed":"not acquired"),
    "First tag: "+showNum(live.first_tag_time)+" sim s",
    "Pose committed: "+showNum(live.commit_time)+" sim s",
    "Travel: "+showNum(live.distance_m)+" m",
    "GT: "+(live.truth||[]).map(x=>showNum(x,3)).join("  "),
    "Estimate: "+(live.estimate||[]).map(x=>showNum(x,3)).join("  "),
    "Feedback: "+JSON.stringify(live.feedback||{}),
  ].join("\n");
  court($("court"),[],{truth:live.truth,estimate:live.estimate,odom:live.odom});
  if(!$("live").hidden)renderChart($("error-chart"),live.samples||[]);
  $("diag").textContent=JSON.stringify({state:status.phase,detail:status.detail,run:status.run,live:{...live,samples:undefined,camera_jpeg:undefined}},null,2);
}
function renderHistory(){
  const select=$("batch-select");
  const old=selectedBatch||select.value;
  select.replaceChildren(new Option("Select saved batch",""));
  for(const b of history)select.add(new Option(b.name+" · "+b.runs.length+" runs",b.name));
  const next=history.some(b=>b.name===old)?old:(history[0]?.name||"");
  if(next!==selectedBatch){selectedRun=null;selectedTrace=null;selectedTraceData=null;$("trace-panel").hidden=true;}
  selectedBatch=next;
  select.value=selectedBatch;
  const batch=history.find(b=>b.name===selectedBatch);
  $("analysis-batch-label").textContent=selectedBatch||"No batch selected";
  const rows=batch?.runs||[];
  $("runs").innerHTML=rows.length?rows.map((r,i)=>{
    const pose=r.pose||{};
    const cls=r.status==="success"?"ok":"bad";
    return '<tr><td>'+esc(pose.index||i+1)+'</td><td>'+showNum(pose.x)+'</td><td>'+
    showNum(pose.y)+'</td><td>'+showNum(pose.yaw_deg,1)+'</td><td class="'+cls+'">'+esc(r.status)+
    '</td><td>'+showNum(r.first_detection_sim_sec)+'</td><td>'+showNum(r.localization_time_sim_sec)+
    '</td><td>'+showNum(r.xy_rmse_m,3)+'</td><td>'+showNum(r.yaw_rmse_deg,2)+
    '</td><td>'+showNum(r.final_xy_error_m,3)+'</td><td>'+showNum(r.final_yaw_error_deg,2)+
    '</td><td>'+showNum(r.travel_m,2)+'</td><td><button data-inspect="'+i+'">Inspect</button></td></tr>';
  }).join(""):'<tr><td colspan="13">No finished trials in selected batch</td></tr>';
  $("runs").querySelectorAll("[data-inspect]").forEach(el=>el.addEventListener("click",()=>{
    const pos=Number(el.dataset.inspect);
    inspectRun(rows[pos]).catch(e=>notice(e.message));
  }));
  const success=rows.filter(r=>r.status==="success");
  const failed=rows.filter(r=>r.status==="error");
  $("successful").textContent=success.length;
  $("failed").textContent=failed.length;
  $("success-rate").textContent=rows.length?((success.length/rows.length)*100).toFixed(1)+"%":"—";
  const times=success.map(r=>r.localization_time_sim_sec).filter(Number.isFinite);
  $("mean-time").textContent=times.length?showNum(times.reduce((a,b)=>a+b,0)/times.length,2)+" s":"—";
  const points=rows.map(r=>({kind:"circle",x:r.pose?.x,y:r.pose?.y,r:7,color:
    r.status==="success"?"#52d8bc":r.status==="error"?"#fa8798":"#7ec4ff"}));
  court($("heatmap"),points);
}

async function inspectRun(result){
  if(!result?.pose?.index||!selectedBatch)throw Error("Run reference unavailable");
  const run=Number(result.pose.index);
  const url="/api/trace?batch="+encodeURIComponent(selectedBatch)+"&run="+run;
  selectedRun=run;selectedTrace=result;selectedTraceData=await request(url);
  $("trace-title").textContent=selectedBatch+" · Run "+run+" · "+(result.status||"unknown");
  $("inspected").textContent=JSON.stringify(result,null,2);
  $("trace-panel").hidden=false;
  renderTrace(selectedTraceData);
  selectTab("experiments");
  $("trace-panel").scrollIntoView({behavior:"smooth",block:"start"});
}
async function refreshLogs(){
  const current=latest.run?.index;
  const run=selectedRun??current;
  const batch=selectedRun!==null?selectedBatch:latest.batch;
  if(!batch||!run){
    $("log-lines").textContent="Select a saved run from Experiments or start a new trial.";
    return;
  }
  const source=$("log-source").value;
  try {
    const resp=await request("/api/log?batch="+encodeURIComponent(batch)+"&run="+run+"&source="+source);
    $("log-lines").textContent=resp.text||"Log is empty";
    $("logs-info").textContent=batch+" · run_"+String(run).padStart(3,"0")+" · "+source+".log";
  } catch(e){$("log-lines").textContent=e.message;}
}
async function refreshHistory(){
  try{history=await request("/api/results");renderHistory()}catch(e){notice(e.message)}
}
function selectTab(name){
  document.querySelectorAll(".section-tabs button").forEach(t=>{
    const active=t.dataset.tab===name;t.classList.toggle("active",active);
    t.setAttribute("aria-selected",String(active));
  });
  document.querySelectorAll(".tab-content").forEach(t=>{
    const active=t.id===name;t.classList.toggle("active",active);t.hidden=!active;
  });
  if(name==="experiments"&&selectedTraceData)renderTrace(selectedTraceData);

  if(name==="live")renderChart($("error-chart"),latest.live?.samples||[]);
}
async function load(){
  try{
    const data=await request("/api/config");
    applySettings(data.settings);
    const sources=[["lab",{sha256:"",bytes:0}],...Object.entries(data.provenance)];
    $("provenance").replaceChildren();
    for(const [path,detail] of sources){
      const btn=document.createElement("button");
      btn.type="button";btn.className="source source-select";btn.dataset.source=path;
      btn.setAttribute("role","option");
      btn.setAttribute("aria-selected",String(path===activeYaml));
      btn.title=path;
      const title=document.createElement("strong");
      title.textContent=path==="lab"?"Case A lab YAML":path.split("/").pop();
      const meta=document.createElement("small");
      meta.textContent=detail.missing?"Missing from source tree":detail.sha256?detail.sha256.slice(0,16)+" · SHA-256":"Saved experiment settings";
      btn.append(title,meta);
      $("provenance").append(btn);
    }
    $("source-count").textContent=sources.length+" files";
    await previewYaml(sources.some(([path])=>path===activeYaml)?activeYaml:"lab");
    notice(null);
  }catch(e){notice(e.message)}
}
async function execute(mode){
  try{
    notice(null);
    let data={settings:readSettings()};
    data.single=mode==="single";
    await request("/api/start",data);
    selectTab("live");
    await poll();
  }catch(e){notice(e.message)}
}
let prevBusy=false,prevBatch="";
async function poll(){
  try{
    const status=await request("/api/status");
    renderLive(status);
    if((prevBusy&&!status.busy)||(status.batch&&!prevBatch)){
      await refreshHistory();
    }
    prevBusy=status.busy;
    prevBatch=status.batch||"";
  }catch(e){notice(e.message)}
}
document.querySelectorAll(".section-tabs button").forEach(t=>t.addEventListener("click",()=>selectTab(t.dataset.tab)));
$("rtf").addEventListener("input",ev=>{$("rtf-value").textContent=Number(ev.target.value).toFixed(2)+"×";});
$("add-preset").addEventListener("click",addPreset);
$("delete-preset").addEventListener("click",deletePreset);
$("preset-name").addEventListener("input",ev=>{const p=currentPreset();if(p){p.name=ev.target.value;const active=$("preset-list").querySelector(".preset-entry.active .preset-pick");if(active)active.textContent=p.name;}});
for(const id of ["fixed_x","fixed_y","fixed_yaw_deg"]){
  $(id).addEventListener("change",()=>{updatePoseFromFields();renderPresets();});
}
$("provenance").addEventListener("click",event=>{
  const source=event.target.closest(".source-select");
  if(source&&$("provenance").contains(source))previewYaml(source.dataset.source);
});
$("refresh-yaml").addEventListener("click",()=>previewYaml(activeYaml));
$("copy-yaml").addEventListener("click",async()=>{
  const preview=$("yaml-preview");
  preview.focus();preview.select();
  if(navigator.clipboard&&window.isSecureContext){
    try{await navigator.clipboard.writeText(preview.value);$("yaml-feedback").textContent="Copied YAML.";return;}
    catch(error){/* leave text selected to copy manually */}
  }
  $("yaml-feedback").textContent="YAML selected. Press Ctrl+C to copy.";
});
attachSpawnEditor();
$("refresh-logs").addEventListener("click",refreshLogs);
$("log-source").addEventListener("change",refreshLogs);
$("run").addEventListener("click",()=>execute("single"));
$("batch").addEventListener("click",()=>execute("batch"));
$("stop").addEventListener("click",async()=>{try{await request("/api/stop",{});await poll()}catch(e){notice(e.message)}});
$("gazebo").addEventListener("click",async()=>{try{await request("/api/gazebo",{});await poll()}catch(e){notice(e.message)}});
$("save").addEventListener("click",async()=>{
  try{const resp=await request("/api/config",{settings:readSettings()});applySettings(resp.settings);await previewYaml("lab");notice(null)}
  catch(e){notice(e.message)}
});
$("reload").addEventListener("click",load);
$("refresh").addEventListener("click",refreshHistory);
$("batch-select").addEventListener("change",ev=>{selectedBatch=ev.target.value;selectedRun=null;selectedTrace=null;selectedTraceData=null;$("trace-panel").hidden=true;renderHistory()});
loadGeometry();
load().then(refreshHistory).then(poll);
setInterval(poll,1000);
setInterval(()=>{if($("diagnostics").open)refreshLogs();},3000);
