(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const venue = {x:21,y:12};
  let settings = null, savedSpeed = null, speedDirty = false, speedSaving = false;
  const fields = {
    "spawn-x":["spawn","x"],"spawn-y":["spawn","y"],
    "search-speed":["localization","search_angular_speed"],"timeout-s":["localization","timeout_s"],
    "stable-duration":["localization","stable_duration_s"],"stable-samples":["localization","stable_samples"],
    "position-tolerance":["localization","position_tolerance_m"],"heading-tolerance":["localization","heading_tolerance_deg"],
    "batch-trials":["batch","trials"]
  };
  async function request(path,body) {
    const options = body === undefined ? {} : {method:"POST",headers:{"Content-Type":"application/json","X-SCROBOT-LAB":"mission"},body:JSON.stringify(body)};
    const response = await fetch(path,options), data = await response.json();
    if (!response.ok) throw new Error(data.error || ("HTTP " + response.status));
    return data;
  }
  function setConnection(ok,message) {
    window.__scConnection = {ok:ok,message:message || ""};
    window.dispatchEvent(new CustomEvent("scrobot:connection"));
  }
  function inform(message) { $("action-state").textContent = message; }
  function yawDegrees(radians) { return radians*180/Math.PI; }
  function populate() {
    for (const [id,path] of Object.entries(fields)) $(id).value = settings[path[0]][path[1]];
    $("spawn-yaw").value = yawDegrees(settings.spawn.yaw);
    drawSpawn();
  }
  function collect() {
    const next = JSON.parse(JSON.stringify(settings));
    for (const [id,path] of Object.entries(fields)) next[path[0]][path[1]] = Number($(id).value);
    next.spawn.yaw = Number($("spawn-yaw").value)*Math.PI/180;
    return next;
  }
  function svgNode(name,attrs) {
    const node = document.createElementNS("http://www.w3.org/2000/svg",name);
    for (const [key,value] of Object.entries(attrs || {})) node.setAttribute(key,String(value));
    return node;
  }
  function plotCircle(group,x,y,radius,fill,stroke) {
    group.append(svgNode("circle",{cx:x,cy:y,r:radius,fill:fill,stroke:stroke,"stroke-width":1.5}));
  }
  function drawCourt() {
    if (!window.SCCourtMap || !$("courtSurface")) return;
    window.SCCourtMap.drawSurface($("courtSurface"),venue,svgNode,plotCircle);
    drawSpawn();
  }
  function drawSpawn() {
    const group = $("courtSpawn");
    if (!group || !window.SCCourtMap) return;
    group.replaceChildren();
    const x=Number($("spawn-x").value), y=Number($("spawn-y").value), yaw=Number($("spawn-yaw").value)*Math.PI/180;
    if (![x,y,yaw].every(Number.isFinite)) return;
    const point=window.SCCourtMap.toPixel(x,y,venue);
    const end=window.SCCourtMap.toPixel(x+0.38*Math.cos(yaw),y+0.38*Math.sin(yaw),venue);
    group.append(svgNode("line",{x1:point[0],y1:point[1],x2:end[0],y2:end[1],stroke:"#4ae0b0","stroke-width":5,"stroke-linecap":"round"}));
    group.append(svgNode("circle",{cx:point[0],cy:point[1],r:8,fill:"#4ae0b0",stroke:"#0d2028","stroke-width":3}));
  }
  function eventToWorld(event) {
    const rect=$("courtMap").getBoundingClientRect();
    return window.SCCourtMap.toWorld(40+(event.clientX-rect.left)*680/rect.width,45+(event.clientY-rect.top)*340/rect.height,venue);
  }
  function bindPositioner() {
    const svg=$("courtMap"); if (!svg || !window.SCCourtMap) return;
    let pointerStart=null;
    svg.addEventListener("pointerdown",event=>{
      if(event.button!==0)return;
      pointerStart={clientX:event.clientX,clientY:event.clientY};
      const point=eventToWorld(event);
      $("spawn-x").value=point[0];$("spawn-y").value=point[1];drawSpawn();
      svg.setPointerCapture(event.pointerId);
    });
    svg.addEventListener("pointermove",event=>{
      if(!pointerStart)return;
      const dx=event.clientX-pointerStart.clientX,dy=event.clientY-pointerStart.clientY;
      if(Math.hypot(dx,dy)<4)return;
      $("spawn-yaw").value=(Math.atan2(-dy,dx)*180/Math.PI).toFixed(1);
      drawSpawn();
    });
    const stop=()=>{pointerStart=null;};
    svg.addEventListener("pointerup",stop);svg.addEventListener("pointercancel",stop);
    ["spawn-x","spawn-y","spawn-yaw"].forEach(id=>$(id).addEventListener("input",drawSpawn));
  }
  function renderRuntime(runtime,logText) {
    const state=runtime.state || "stopped";
    $("metric-runtime").textContent=state.toUpperCase();
    $("metric-domain").textContent=runtime.ros_domain_id || "81";
    $("metric-partition").textContent=runtime.gazebo_partition || "—";
    $("metric-pid").textContent=runtime.pid || "—";
    const badge=$("mission-runtime-badge");
    badge.dataset.state=state==="running"?"running":state==="failed"?"failed":"stopped";
    badge.textContent=state==="running"?"ROS launch running":state==="failed"?"Runtime failed":"Simulation stopped";
    $("start-runtime").disabled=state==="running";$("stop-runtime").disabled=state!=="running";
    $("action-detail").textContent=state==="running"?"Simulation process is alive; ROS node/topic/TF readiness is not yet verified.":state==="failed"?(runtime.error || "Inspect runtime logs."):"Case A · no active experiment";
    const statusCard=document.querySelector(".sc-infrastructure-status");
    if(statusCard){
      const lines=state==="running"?["Mission Lab owns ROS launch PID "+runtime.pid+".","ROS_DOMAIN_ID="+runtime.ros_domain_id+" · GZ_PARTITION="+runtime.gazebo_partition+".","Process liveness is not a readiness or localization pass."]:state==="failed"?[runtime.error || "ROS launch failed."]:["Simulation is stopped. Start launches the production stack in Mission Lab's isolated ROS and Gazebo domains."];
      statusCard.replaceChildren(...lines.map(line=>{const p=document.createElement("p");p.className="sc-infrastructure-message";p.textContent=line;return p;}));
    }
    $("runtime-log").textContent=logText || "No runtime output yet.";
    if(state==="running")inform("Simulation started · Case A runner pending");
    else if(state==="failed")inform("Simulation failed · inspect Diagnostics");
    else inform("Mission Lab setup · simulation stopped");
  }
  async function refresh() {
    try {const data=await request("/api/status");setConnection(true);renderRuntime(data.runtime,data.log);}
    catch(error){setConnection(false,error.message);$("mission-runtime-badge").dataset.state="failed";$("mission-runtime-badge").textContent="Backend unavailable";const card=document.querySelector(".sc-infrastructure-status");if(card)card.textContent=error.message;inform("Mission Lab backend unavailable");}
  }
  async function saveConfig() {
    try {const candidate=collect(),result=await request("/api/config/save",{settings:candidate});settings=candidate;$("config-message").textContent="Saved "+result.path;$("action-detail").textContent="Configuration saved · experiment has not run";inform("Case A configuration saved");}
    catch(error){$("config-message").textContent=error.message;inform("Configuration validation failed");}
  }
  async function loadConfig() {
    try {const result=await request("/api/config");settings=result.settings;populate();$("config-message").textContent="Loaded saved Case A YAML";inform("Case A configuration loaded");}
    catch(error){$("config-message").textContent=error.message;inform("Could not load configuration");}
  }
  function showSpeed() {
    const value=Number($("lab-rtf-slider").value);
    $("lab-rtf-value").textContent=value.toFixed(2)+"×";
    const dirty=speedDirty && savedSpeed!==null && Math.abs(value-savedSpeed)>1e-6;
    $("lab-rtf-save").disabled=speedSaving || !dirty || savedSpeed===null;
    $("lab-rtf-note").textContent=(dirty?"Unsaved slider setting. ":"")+"30 simulated Hz corresponds to up to "+(30*value).toFixed(2)+" wall Hz at this cap; actual wall rates depend on measured RTF. Save then restart this lab to apply.";
  }
  async function refreshSpeed() {
    try {const result=await request("/api/speed");savedSpeed=Number(result.max_rtf);if(!speedDirty)$("lab-rtf-slider").value=String(savedSpeed);else if(Math.abs(Number($("lab-rtf-slider").value)-savedSpeed)<=1e-6)speedDirty=false;showSpeed();}
    catch(error){$("lab-rtf-note").textContent="Unable to read Mission Lab speed cap: "+error.message;}
  }
  async function saveSpeed() {
    if(speedSaving)return;speedSaving=true;showSpeed();
    try {const result=await request("/api/speed/save",{value:Number($("lab-rtf-slider").value)});savedSpeed=Number(result.max_rtf);speedDirty=false;$("lab-rtf-slider").value=String(savedSpeed);$("lab-rtf-note").textContent="Saved "+savedSpeed.toFixed(2)+"× for Mission Lab. Restart the Mission Lab simulator to apply the new world cap.";inform("Mission Lab speed cap saved");}
    catch(error){$("lab-rtf-note").textContent="Unable to save Mission Lab speed cap: "+error.message;inform("Speed cap save failed");}
    finally{speedSaving=false;showSpeed();}
  }
  function bindTabs() {
    document.querySelectorAll(".section-tabs [data-view]").forEach(button=>button.addEventListener("click",()=>{
      document.querySelectorAll(".section-tabs [data-view]").forEach(tab=>{const active=tab===button;tab.classList.toggle("active",active);tab.setAttribute("aria-selected",String(active));});
      document.querySelectorAll(".planner-view[data-view]").forEach(panel=>{panel.hidden=panel.dataset.view!==button.dataset.view;});
    }));
  }
  function bindActions() {
    $("save-config").addEventListener("click",saveConfig);$("load-config").addEventListener("click",loadConfig);
    $("start-runtime").addEventListener("click",async()=>{
      try{inform("Starting the isolated production stack…");const result=await request("/api/runtime/start",{});renderRuntime(result.runtime,"");inform("ROS launch requested · waiting for runtime output");}
      catch(error){inform(error.message);await refresh();}
    });
    $("stop-runtime").addEventListener("click",async()=>{
      try{inform("Stopping the Mission Lab-owned process group…");const result=await request("/api/runtime/stop",{});renderRuntime(result.runtime,"");inform("Mission Lab simulation stopped");}
      catch(error){inform(error.message);}
    });
    $("refresh-runtime").addEventListener("click",refresh);
    $("lab-rtf-slider").addEventListener("input",()=>{speedDirty=true;showSpeed();});
    $("lab-rtf-save").addEventListener("click",saveSpeed);
  }
  async function init() {
    bindTabs();bindActions();drawCourt();bindPositioner();
    try{const [config,speed]=await Promise.all([request("/api/config"),request("/api/speed")]);settings=config.settings;populate();savedSpeed=Number(speed.max_rtf);$("lab-rtf-slider").value=String(savedSpeed);showSpeed();setConnection(true);}
    catch(error){setConnection(false,error.message);inform(error.message);}
    await refresh();
    window.setInterval(()=>{if(document.visibilityState==="visible")refresh();},2000);
    window.addEventListener("focus",refreshSpeed);
  }
  if(document.readyState==="loading")document.addEventListener("DOMContentLoaded",init,{once:true});else init();
})();
