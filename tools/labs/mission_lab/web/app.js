(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const venue = {x:21,y:12};
  let settings = null;
  let refreshInFlight = false;
  const fields = {
    "spawn-x":["spawn","x"],"spawn-y":["spawn","y"],
    "search-speed":["localization","search_angular_speed"],"timeout-s":["localization","timeout_s"],
    "stable-duration":["localization","stable_duration_s"],"stable-samples":["localization","stable_samples"],
    "position-tolerance":["localization","position_tolerance_m"],"heading-tolerance":["localization","heading_tolerance_deg"],
    "batch-trials":["batch","trials"]
  };

  async function request(path,body) {
    const options = body === undefined ? {} : {
      method:"POST",
      headers:{"Content-Type":"application/json","X-SCROBOT-LAB":"mission"},
      body:JSON.stringify(body)
    };
    const response = await fetch(path,options);
    const data = await response.json();
    if (!response.ok) throw new Error(data.error || ("HTTP " + response.status));
    return data;
  }

  function setConnection(ok,message) {
    window.__scConnection = {ok:ok,message:message || ""};
    window.dispatchEvent(new CustomEvent("scrobot:connection"));
  }

  function inform(message) {
    $("action-state").textContent = message;
  }

  function yawDegrees(radians) {
    return radians*180/Math.PI;
  }

  function populate() {
    for (const [id,path] of Object.entries(fields)) {
      $(id).value = settings[path[0]][path[1]];
    }
    $("spawn-yaw").value = yawDegrees(settings.spawn.yaw);
    drawSpawn();
  }

  function collect() {
    const next = JSON.parse(JSON.stringify(settings));
    for (const [id,path] of Object.entries(fields)) {
      next[path[0]][path[1]] = Number($(id).value);
    }
    next.spawn.yaw = Number($("spawn-yaw").value)*Math.PI/180;
    return next;
  }

  function svgNode(name,attrs) {
    const node = document.createElementNS("http://www.w3.org/2000/svg",name);
    for (const [key,value] of Object.entries(attrs || {})) {
      node.setAttribute(key,String(value));
    }
    return node;
  }

  // SCCourtMap.drawSurface supplies these points in world coordinates,
  // matching the Nav2 Planner plotCircle contract.
  function plotCircle(group,x,y,radius,fill,stroke) {
    const point=window.SCCourtMap.toPixel(x,y,venue);
    group.append(svgNode("circle",{
      cx:point[0],cy:point[1],r:radius,fill:fill,
      stroke:stroke || "#f7f7f7","stroke-width":1.5
    }));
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
    const x=Number($("spawn-x").value);
    const y=Number($("spawn-y").value);
    const yaw=Number($("spawn-yaw").value)*Math.PI/180;
    if (![x,y,yaw].every(Number.isFinite)) return;
    window.SCCourtMap.drawPoseMarker(
      group,x,y,Number($("spawn-yaw").value),venue,svgNode,"#4ae0b0"
    );
  }

  function eventToWorld(event) {
    const svg=$("courtMap");
    const matrix=svg.getScreenCTM();
    if(!matrix)return null;
    const point=svg.createSVGPoint();
    point.x=event.clientX;
    point.y=event.clientY;
    const local=point.matrixTransform(matrix.inverse());
    if(local.x<40||local.x>720||local.y<45||local.y>385)return null;
    return window.SCCourtMap.toWorld(local.x,local.y,venue);
  }

  function bindPositioner() {
    const svg=$("courtMap");
    if (!svg || !window.SCCourtMap) return;
    let pointerStart=null;
    svg.addEventListener("pointerdown",event=>{
      if(event.button!==0) return;
      const point=eventToWorld(event);
      if(!point)return;
      pointerStart={clientX:event.clientX,clientY:event.clientY};
      $("spawn-x").value=point[0];
      $("spawn-y").value=point[1];
      drawSpawn();
      svg.setPointerCapture(event.pointerId);
    });
    svg.addEventListener("pointermove",event=>{
      if(!pointerStart) return;
      const point=eventToWorld(event);
      if(!point)return;
      const start=eventToWorld({
        clientX:pointerStart.clientX,clientY:pointerStart.clientY
      });
      if(!start)return;
      const dx=point[0]-start[0];
      const dy=point[1]-start[1];
      if(Math.hypot(dx,dy)<0.08)return;
      $("spawn-yaw").value=(Math.atan2(dy,dx)*180/Math.PI).toFixed(1);
      drawSpawn();
    });
    const stop=()=>{pointerStart=null;};
    svg.addEventListener("pointerup",stop);
    svg.addEventListener("pointercancel",stop);
    ["spawn-x","spawn-y","spawn-yaw"].forEach(id=>{
      $(id).addEventListener("input",drawSpawn);
    });
  }

  function renderRuntime(runtime,logText) {
    const state=runtime.state || "stopped";
    $("metric-runtime").textContent=state.toUpperCase();
    $("metric-domain").textContent=runtime.ros_domain_id || "81";
    $("metric-partition").textContent=runtime.gazebo_partition || "—";
    $("metric-pid").textContent=runtime.pid || "—";

    // These source nodes are consumed by lab_components.js to create the
    // standard Simulation and ROS infrastructure badges.
    $("stack-state").textContent=state==="running"?"Simulation running":
      state==="failed"?"Simulation failed":"Simulation stopped";
    $("ros-state").textContent=state==="running"?"ROS startup pending":
      state==="failed"?"ROS failed":"ROS not started";

    $("start-runtime").disabled=state==="running";
    $("stop-runtime").disabled=state!=="running";
    $("action-detail").textContent=state==="running"
      ?"Launch process is alive; ROS node, topic and TF readiness has not been verified."
      :state==="failed"?(runtime.error || "Inspect runtime diagnostics.")
      :"Case A · no active experiment";

    const details=state==="running"
      ? "Mission Lab owns ROS launch PID "+runtime.pid+
        ". ROS_DOMAIN_ID="+runtime.ros_domain_id+
        " · GZ_PARTITION="+runtime.gazebo_partition+
        ". Process liveness is not a readiness or localization pass."
      :state==="failed"
        ? (runtime.error || "ROS launch failed. Inspect runtime diagnostics.")
        : "Simulation is stopped. Start launches the production stack in Mission Lab's isolated ROS and Gazebo domains.";
    $("readiness").textContent=details;
    $("runtime-log").textContent=logText || "No runtime output yet.";

    if(state==="running") inform("Simulation started · Case A runner pending");
    else if(state==="failed") inform("Simulation failed · inspect Diagnostics");
    else inform("Mission Lab setup · simulation stopped");
  }

  async function refresh() {
    if(refreshInFlight) return;
    refreshInFlight=true;
    try {
      const data=await request("/api/status");
      setConnection(true);
      renderRuntime(data.runtime,data.log);
    } catch(error) {
      setConnection(false,error.message);
      $("readiness").textContent="Mission Lab backend unavailable: "+error.message;
      inform("Mission Lab backend unavailable");
    } finally {
      refreshInFlight=false;
    }
  }

  async function saveConfig() {
    try {
      const candidate=collect();
      const result=await request("/api/config/save",{settings:candidate});
      settings=candidate;
      $("config-message").textContent="Saved "+result.path;
      $("action-detail").textContent="Configuration saved · experiment has not run";
      inform("Case A configuration saved");
    } catch(error) {
      $("config-message").textContent=error.message;
      inform("Configuration validation failed");
    }
  }

  async function loadConfig() {
    try {
      const result=await request("/api/config");
      settings=result.settings;
      populate();
      $("config-message").textContent="Loaded saved Case A YAML";
      inform("Case A configuration loaded");
    } catch(error) {
      $("config-message").textContent=error.message;
      inform("Could not load configuration");
    }
  }

  function bindTabs() {
    document.querySelectorAll(".section-tabs [data-view]").forEach(button=>{
      button.addEventListener("click",()=>{
        document.querySelectorAll(".section-tabs [data-view]").forEach(tab=>{
          const active=tab===button;
          tab.classList.toggle("active",active);
          tab.setAttribute("aria-selected",String(active));
        });
        document.querySelectorAll(".planner-view[data-view]").forEach(panel=>{
          panel.hidden=panel.dataset.view!==button.dataset.view;
        });
      });
    });
  }

  function bindActions() {
    $("save-config").addEventListener("click",saveConfig);
    $("load-config").addEventListener("click",loadConfig);
    $("start-runtime").addEventListener("click",async()=>{
      try {
        inform("Starting the isolated production stack…");
        const result=await request("/api/runtime/start",{});
        renderRuntime(result.runtime,"");
        inform("ROS launch requested · waiting for runtime output");
      } catch(error) {
        inform(error.message);
        await refresh();
      }
    });
    $("stop-runtime").addEventListener("click",async()=>{
      try {
        inform("Stopping the Mission Lab-owned process group…");
        const result=await request("/api/runtime/stop",{});
        renderRuntime(result.runtime,"");
        inform("Mission Lab simulation stopped");
      } catch(error) {
        inform(error.message);
      }
    });
    $("refresh-runtime").addEventListener("click",refresh);
  }

  async function init() {
    bindTabs();
    bindActions();
    drawCourt();
    bindPositioner();
    try {
      const config=await request("/api/config");
      settings=config.settings;
      populate();
      setConnection(true);
    } catch(error) {
      setConnection(false,error.message);
      $("readiness").textContent="Mission Lab backend unavailable: "+error.message;
      inform(error.message);
    }
    await refresh();
    window.setInterval(()=>{
      if(document.visibilityState==="visible") refresh();
    },2000);
  }

  if(document.readyState==="loading") {
    document.addEventListener("DOMContentLoaded",init,{once:true});
  } else {
    init();
  }
})();
