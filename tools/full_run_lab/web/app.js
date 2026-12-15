"use strict";
const $=id=>document.getElementById(id);
const NS="http://www.w3.org/2000/svg";
const FIELDS=["spawn_mode","search_strategy","count","seed","xy_tolerance_m","yaw_tolerance_deg","stable_sec","timeout_sim_sec","sample_count","search_omega","maintenance_sec","rtf"];
const NUM=new Set(FIELDS.filter(x=>!["spawn_mode","search_strategy"].includes(x)));
let settings={},history=[],selectedBatch="",selectedTrace=null,latest={};
const request=async(path,body)=>{
  const opts=body===undefined?{}:{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(body)};
  const response=await fetch(path,opts);
  const data=await response.json();
  if(!response.ok)throw Error(data.error||response.statusText);
  return data;
};
const esc=x=>String(x??"").replace(/[&<>"']/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]));
function notice(error){$("notice").hidden=!error;$("notice").textContent=error||""}
function readSettings(){
  let result={};
  for(const name of FIELDS)result[name]=NUM.has(name)?Number($(name).value):$(name).value;
  result.fixed_pose={x:Number($("fixed_x").value),y:Number($("fixed_y").value),yaw_deg:Number($("fixed_yaw_deg").value)};
  return result;
}
function applySettings(s){
  settings=s;
  for(const name of FIELDS)$(name).value=s[name];
  $("fixed_x").value=s.fixed_pose.x;
  $("fixed_y").value=s.fixed_pose.y;
  $("fixed_yaw_deg").value=s.fixed_pose.yaw_deg;
}
function tag(name,attrs={},text){
  const e=document.createElementNS(NS,name);
  Object.entries(attrs).forEach(([k,v])=>e.setAttribute(k,v));
  if(text!==undefined)e.textContent=text;
  return e;
}
function court(svg,points=[],flags={}){
  svg.replaceChildren();
  const X=x=>390+x*23.5,Y=y=>205-y*46;
  svg.append(tag("rect",{x:4,y:4,width:772,height:402,fill:"#0c1827",rx:5}));
  const c=tag("g",{stroke:"#678b96","stroke-width":"1.2",fill:"none"});
  c.append(tag("rect",{x:X(-6.7),y:Y(3.05),width:2*6.7*23.5,height:2*3.05*46}));
  c.append(tag("path",{d:"M"+X(0)+" "+Y(3.05)+"V"+Y(-3.05)}));
  for(const x of [-5.94,5.94])c.append(tag("path",{d:"M"+X(x)+" "+Y(3.05)+"V"+Y(-3.05)}));
  for(const y of [-2.59,2.59])c.append(tag("path",{d:"M"+X(-6.7)+" "+Y(y)+"H"+X(6.7)}));
  svg.append(c);
  for(const [x,y,id] of [[0,3.05,0],[0,-3.05,2]]){
    for(let offset of [-.12,.12]){
      const cx=X(x+offset),cy=Y(y);
      svg.append(tag("rect",{x:cx-4,y:cy-4,width:8,height:8,fill:"#56a9dc",opacity:.5}));
    }
  }
  const plot=(p,color,opacity=1)=>{
    if(!p)return;
    const [x,y,yaw]=p;
    if(![x,y,yaw].every(Number.isFinite))return;
    const cx=X(x),cy=Y(y),theta=-yaw;
    svg.append(tag("circle",{cx,cy,r:5,fill:color,opacity}));
    svg.append(tag("path",{d:"M"+cx+" "+cy+"L"+(cx+20*Math.cos(theta))+" "+(cy+20*Math.sin(theta)),
                           stroke:color,"stroke-width":2.5,"stroke-linecap":"round",opacity}));
  };
  for(const p of points){
    if(p.kind==="pose"){
      plot([p.x,p.y,p.yaw_deg*Math.PI/180],p.color,p.opacity||1);
    }else if(p.kind==="circle"){
      svg.append(tag("circle",{cx:X(p.x),cy:Y(p.y),r:Math.max(3,p.r||6),fill:p.color,opacity:.7}));
    }
  }
  plot(flags.odom,"#b7a1ff",.7);
  plot(flags.truth,"#f9c56c");
  plot(flags.estimate,"#52d8bc");
  svg.append(tag("text",{x:390,y:395,fill:"#8da7ba","font-size":11,"text-anchor":"middle"},"Court coordinates · X (length) / Y (width) · meters"));
}
function renderChart(svg,samples){
  svg.replaceChildren();
  const w=350,h=190,margin=27;
  svg.append(tag("rect",{x:0,y:0,width:w,height:h,fill:"#0c1928"}));
  for(let i=0;i<=4;i++){
    const y=12+(h-12-margin)*i/4;
    svg.append(tag("line",{x1:margin,y1:y,x2:w-5,y2:y,stroke:"#2e4156"}));
  }
  const series=[{key:"xy_error",color:"#5cd6e7"},{key:"yaw_error_rad",color:"#f6b769",transform:v=>Math.abs(v)*180/Math.PI}];
  const end=Math.max(1,...samples.map(s=>s.t||0));
  const maxVal=Math.max(.1,...samples.map(s=>Math.max(s.xy_error||0,Math.abs(s.yaw_error_rad||0)*180/Math.PI)));
  for(const s of series){
    let d="",open=false;
    for(const p of samples){
      const v=p[s.key];
      if(v===null||v===undefined||!Number.isFinite(v)){open=false;continue}
      const val=s.transform?s.transform(v):v;
      const x=margin+(w-margin-5)*p.t/end;
      const y=h-margin-val/maxVal*(h-margin-12);
      d+=(open?" L":" M")+x.toFixed(1)+" "+y.toFixed(1);
      open=true;
    }
    svg.append(tag("path",{d,fill:"none",stroke:s.color,"stroke-width":2}));
  }
  svg.append(tag("text",{x:w/2,y:h-4,fill:"#9ab0c3","text-anchor":"middle","font-size":10},"Simulation time (s)"));
  svg.append(tag("text",{x:margin+3,y:20,fill:"#8fd9e8","font-size":10},"XY m"));
  svg.append(tag("text",{x:margin+56,y:20,fill:"#f6b769","font-size":10},"Yaw °"));
  svg.append(tag("text",{x:3,y:16,fill:"#97aabe","font-size":10},maxVal.toFixed(2)));
}
const showNum=(v,n=2)=>Number.isFinite(v)?Number(v).toFixed(n):"—";
const STATUS_STEPS=["startup","searching","approaching","localizing","validating","converged","maintenance"];
function renderLive(status){
  latest=status;
  const live=status.live||{};
  $("state").textContent=status.phase||"Idle";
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
  renderChart($("error-chart"),live.samples||[]);
  $("diag").textContent=JSON.stringify({state:status.phase,detail:status.detail,run:status.run,live:{...live,samples:undefined,camera_jpeg:undefined}},null,2);
  $("logs-info").textContent=status.batch
    ?"Results: evaluation_results/full_run_lab/"+status.batch+"/run_NNN/ (stack.log, localizer.log, trial.log)"
    :"ROS/Gazebo logs will be saved with each experiment.";
}
function renderHistory(){
  const select=$("batch-select");
  const old=selectedBatch||select.value;
  select.replaceChildren(new Option("Select saved batch",""));
  for(const b of history)select.add(new Option(b.name+" · "+b.runs.length+" runs",b.name));
  selectedBatch=history.some(b=>b.name===old)?old:(history[0]?.name||"");
  select.value=selectedBatch;
  const batch=history.find(b=>b.name===selectedBatch);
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
    selectedTrace=rows[Number(el.dataset.inspect)];
    $("inspected").textContent=JSON.stringify(selectedTrace,null,2);
    selectTab("analysis");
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
async function refreshHistory(){
  try{history=await request("/api/results");renderHistory()}catch(e){notice(e.message)}
}
function selectTab(name){
  document.querySelectorAll(".tabs button").forEach(t=>t.classList.toggle("active",t.dataset.tab===name));
  document.querySelectorAll(".tab-content").forEach(t=>t.classList.toggle("active",t.id===name));
}
async function load(){
  try{
    const data=await request("/api/config");
    applySettings(data.settings);
    $("provenance").innerHTML=Object.entries(data.provenance).map(([path,detail])=>
      '<div class="source '+(detail.missing?"missing":"")+'">'+esc(path)+
      '<small>'+esc(detail.missing?"Missing from checked-out workspace":detail.sha256.slice(0,16)+" · SHA-256")+"</small></div>").join("");
    notice(null);
  }catch(e){notice(e.message)}
}
async function execute(mode){
  try{
    notice(null);
    let data={settings:readSettings()};
    if(mode==="single")data.index=0;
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
document.querySelectorAll(".tabs button").forEach(t=>t.addEventListener("click",()=>selectTab(t.dataset.tab)));
$("run").addEventListener("click",()=>execute("single"));
$("batch").addEventListener("click",()=>execute("batch"));
$("stop").addEventListener("click",async()=>{try{await request("/api/stop",{});await poll()}catch(e){notice(e.message)}});
$("gazebo").addEventListener("click",async()=>{try{await request("/api/gazebo",{});await poll()}catch(e){notice(e.message)}});
$("save").addEventListener("click",async()=>{
  try{const resp=await request("/api/config",{settings:readSettings()});applySettings(resp.settings);notice(null)}
  catch(e){notice(e.message)}
});
$("reload").addEventListener("click",load);
$("refresh").addEventListener("click",refreshHistory);
$("batch-select").addEventListener("change",ev=>{selectedBatch=ev.target.value;renderHistory()});
load().then(refreshHistory).then(poll);
setInterval(poll,1000);
