(() => {
  const $ = id => document.getElementById(id), status = $("experiment-status");
  let settings;
  const fields = {"spawn-x":["spawn","x"],"spawn-y":["spawn","y"],"spawn-yaw":["spawn","yaw"],"search-speed":["localization","search_angular_speed"],"timeout-s":["localization","timeout_s"],"stable-duration":["localization","stable_duration_s"],"stable-samples":["localization","stable_samples"],"position-tolerance":["localization","position_tolerance_m"],"heading-tolerance":["localization","heading_tolerance_deg"],"batch-trials":["batch","trials"]};
  async function request(path, body) {
    const options = body === undefined ? {} : {method:"POST",headers:{"Content-Type":"application/json","X-SCROBOT-LAB":"mission"},body:JSON.stringify(body)};
    const response = await fetch(path, options), data = await response.json();
    if (!response.ok) throw new Error(data.error || ("HTTP " + response.status));
    return data;
  }
  const inform = text => { status.textContent = text; };
  function populate() { for (const [id,p] of Object.entries(fields)) $(id).value=settings[p[0]][p[1]]; }
  function collect() { const next=JSON.parse(JSON.stringify(settings));for(const [id,p] of Object.entries(fields))next[p[0]][p[1]]=Number($(id).value);return next; }
  function render(runtime) {
    $("metric-runtime").textContent=runtime.state.toUpperCase();$("metric-domain").textContent=runtime.ros_domain_id??"81";$("metric-partition").textContent=runtime.gazebo_partition??"—";$("metric-pid").textContent=runtime.pid??"—";
    const badge=$("infrastructure-badge");badge.dataset.state=runtime.state==="running"?"running":runtime.state==="failed"?"failed":"stopped";badge.textContent=runtime.state==="running"?"ROS launch running":runtime.state==="failed"?"Runtime failed":"Simulation stopped";
    $("start-runtime").disabled=runtime.state==="running";$("stop-runtime").disabled=runtime.state!=="running";
    const lines=runtime.state==="running"?["ROS launch process running (PID "+runtime.pid+").","ROS_DOMAIN_ID="+runtime.ros_domain_id+"; GZ_PARTITION="+runtime.gazebo_partition+".","Process liveness does not prove that every ROS node, topic, TF or sensor is ready."]:runtime.state==="failed"?[runtime.error||"ROS launch failed."]:["Simulation is stopped. Start it to launch the production stack in the isolated Mission Lab domain."];
    $("infrastructure-status").replaceChildren(...lines.map(line=>{const p=document.createElement("p");p.className="sc-infrastructure-message";p.textContent=line;return p;}));
  }
  async function refresh() { try {const data=await request("/api/status");render(data.runtime);const log=await request("/api/log");$("runtime-log").textContent=log.text||"No runtime output yet.";}catch(e){$("infrastructure-badge").dataset.state="failed";$("infrastructure-badge").textContent="Backend unavailable";$("infrastructure-status").textContent=e.message;} }
  $("save-config").addEventListener("click",async()=>{try{settings=collect();const result=await request("/api/config/save",{settings});$("config-message").textContent="Saved "+result.path;inform("Case A configuration saved.");}catch(e){$("config-message").textContent=e.message;inform("Configuration was not saved.");}});
  $("start-runtime").addEventListener("click",async()=>{try{inform("Starting isolated production simulation…");const r=await request("/api/runtime/start",{});render(r.runtime);inform("Simulation launch requested. Check Infrastructure Status and Diagnostics.");}catch(e){inform(e.message);await refresh();}});
  $("stop-runtime").addEventListener("click",async()=>{try{inform("Stopping Mission Lab-owned process group…");const r=await request("/api/runtime/stop",{});render(r.runtime);inform("Mission Lab simulation stopped.");}catch(e){inform(e.message);}});
  $("refresh-runtime").addEventListener("click",refresh);
  $("save-speed").addEventListener("click",async()=>{try{const r=await request("/api/speed/save",{value:Number($("speed-cap").value)});$("speed-value").textContent=r.max_rtf.toFixed(2)+"×";inform(r.restart_required?"Speed cap saved; restart the simulation to apply it.":"Speed cap saved.");}catch(e){inform(e.message);}});
  $("speed-cap").addEventListener("input",()=>{$("speed-value").textContent=Number($("speed-cap").value).toFixed(2)+"×";});
  document.querySelectorAll(".section-tabs [data-panel]").forEach(button=>button.addEventListener("click",()=>{document.querySelectorAll(".section-tabs [data-panel]").forEach(x=>{const active=x===button;x.classList.toggle("active",active);x.setAttribute("aria-selected",String(active));});document.querySelectorAll("[data-panel-content]").forEach(panel=>{panel.hidden=panel.dataset.panelContent!==button.dataset.panel;});}));
  $("description-toggle").addEventListener("change",e=>{document.documentElement.dataset.scDescriptions=e.target.checked?"shown":"hidden";});
  async function init(){try{const [config,speed]=await Promise.all([request("/api/config"),request("/api/speed")]);settings=config.settings;populate();$("speed-cap").value=speed.max_rtf;$("speed-value").textContent=speed.max_rtf.toFixed(2)+"×";}catch(e){inform(e.message);}await refresh();window.setInterval(refresh,1500);}
  init();
})();
