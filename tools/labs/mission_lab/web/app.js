(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const venue = {x:21,y:12};
  let settings = null;
  let refreshInFlight = false;
  let selectedPoseNames = new Set();
  let currentRuntime = null;
  let activeCase = "A";
  const fields = {
    "spawn-x":["spawn","x"],"spawn-y":["spawn","y"],
    "search-speed":["localization","search_angular_speed"],"timeout-s":["localization","timeout_s"],
    "stable-duration":["localization","stable_duration_s"],"stable-samples":["localization","stable_samples"],
    "position-tolerance":["localization","position_tolerance_m"],"heading-tolerance":["localization","heading_tolerance_deg"]
  };

  async function request(path,body) {
    const options = body === undefined ? {} : {
      method:"POST",
      headers:{"Content-Type":"application/json","X-SCROBOT-LAB":"mission"},
      body:JSON.stringify(body)
    };
    let response;
    try {
      response = await fetch(path,options);
    } catch(error) {
      setConnection(false,error.message,"transport-error");
      throw error;
    }
    if(path==="/api/status")
      setConnection(response.ok,"HTTP "+response.status,response.ok?"connected":"http-error");
    const data = await response.json();
    if (!response.ok) throw new Error(data.error || ("HTTP " + response.status));
    return data;
  }

  function setConnection(ok,message,kind) {
    const stateKind=kind || (ok?"connected":"transport-error");
    if(window.SCROBOT?.reportConnection) window.SCROBOT.reportConnection(stateKind,message||"");
    else {
      window.__scConnection={ok:ok,kind:stateKind,message:message||""};
      window.dispatchEvent(new Event("scrobot:connection"));
    }
  }

  function inform(message) {
    const error=/could not|cannot|not available|not active|not installed|unavailable|missing|invalid|unable to|failed|failure|error|http [45]\\d\\d|exception/i.test(message);
    window.SCROBOT?.notify(message,error?"error":"success");
  }

  function yawDegrees(radians) {
    return radians*180/Math.PI;
  }

  function poseNames() {
    return Object.keys(settings?.pose_presets || {}).sort((a,b)=>
      a.length-b.length || a.localeCompare(b));
  }

  function populate() {
    for (const [id,path] of Object.entries(fields)) {
      $(id).value = settings[path[0]][path[1]];
    }
    $("spawn-yaw").value = yawDegrees(settings.spawn.yaw);
    if (!settings.pose_presets) settings.pose_presets = {};
    drawSpawn();
    renderPoseManager();
  }

  function collect() {
    const next = JSON.parse(JSON.stringify(settings));
    for (const [id,path] of Object.entries(fields)) {
      next[path[0]][path[1]] = Number($(id).value);
    }
    next.spawn.yaw = Number($("spawn-yaw").value)*Math.PI/180;
    return next;
  }

  async function persist(candidate,message) {
    const result=await request("/api/config/save",{settings:candidate});
    settings=candidate;
    $("config-message").textContent=message || ("Saved "+result.path);
    renderPoseManager();
    return result;
  }

  function svgNode(name,attrs) {
    const node = document.createElementNS("http://www.w3.org/2000/svg",name);
    for (const [key,value] of Object.entries(attrs || {})) {
      node.setAttribute(key,String(value));
    }
    return node;
  }

  function plotCircle(group,x,y,radiusMeters,fill) {
    const point=window.SCCourtMap.toPixel(x,y,venue);
    group.append(svgNode("ellipse",{
      cx:point[0],cy:point[1],
      rx:radiusMeters*680/venue.x,
      ry:radiusMeters*340/venue.y,
      fill:fill,stroke:"none","stroke-width":0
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
    const yawDegreesValue=Number($("spawn-yaw").value);
    const yaw=yawDegreesValue*Math.PI/180;
    if (![x,y,yaw].every(Number.isFinite)) return;

    // Use the same pose-marker renderer as Nav2 Planner.
    window.SCCourtMap.drawPoseMarker(
      group,x,y,yawDegreesValue,venue,svgNode,{color:"#4ae0b0"});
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

  function updatePoseSelectionSummary() {
    const count=selectedPoseNames.size;
    $("run-batch").disabled=count===0||count>100||
      Boolean(currentRuntime?.batch?.state==="running"||currentRuntime?.batch?.state==="starting");
  }

  function renderPoseManager() {
    const select=$("pose-preset"),list=$("batch-pose-list");
    if(!select||!list||!settings)return;
    const names=poseNames();
    select.replaceChildren();
    for(const name of names) {
      const p=settings.pose_presets[name];
      const option=document.createElement("option");
      option.value=name;
      option.textContent=name+" · ("+Number(p.x).toFixed(2)+", "+
        Number(p.y).toFixed(2)+", "+Number(p.yaw_deg).toFixed(1)+"°)";
      select.append(option);
    }
    if(!names.length) {
      const option=document.createElement("option");
      option.value="";option.textContent="No saved poses";select.append(option);
    }
    $("load-pose").disabled=!select.value;
    $("delete-pose").disabled=!select.value;

    const allowed=new Set(["Current",...names]);
    selectedPoseNames=new Set([...selectedPoseNames].filter(name=>allowed.has(name)));
    if(!selectedPoseNames.size) {
      (names.length?names:["Current"]).forEach(name=>selectedPoseNames.add(name));
    }
    list.replaceChildren();
    // Keep the backend token "Current" for compatibility, but present this
    // built-in live spawn choice to users as the M pose.
    const items=[["Current","Current spawn · use fields above","M"]];
    for(const name of names) {
      const p=settings.pose_presets[name];
      items.push([name,"("+Number(p.x).toFixed(2)+", "+Number(p.y).toFixed(2)+
        ", "+Number(p.yaw_deg).toFixed(1)+"°)"]);
    }
    for(const [name,detail,displayName] of items) {
      const label=document.createElement("label");
      label.className="batch-pose-option";
      const check=document.createElement("input");
      check.type="checkbox";check.value=name;check.checked=selectedPoseNames.has(name);
      check.addEventListener("change",()=>{
        if(check.checked)selectedPoseNames.add(name);
        else selectedPoseNames.delete(name);
        updatePoseSelectionSummary();
      });
      const strong=document.createElement("strong");strong.textContent=displayName||name;
      const span=document.createElement("span");span.textContent=detail;
      label.append(check,strong,span);list.append(label);
    }
    updatePoseSelectionSummary();
  }

  async function savePose() {
    try {
      const candidate=collect();
      const presets=candidate.pose_presets || {};
      let name="";
      for(let i=0;i<26;i++) {
        const label=String.fromCharCode(65+i);
        if(!Object.hasOwn(presets,label)){name=label;break;}
      }
      if(!name)throw new Error("All 26 saved pose slots A–Z are in use.");
      presets[name]={
        x:candidate.spawn.x,y:candidate.spawn.y,
        yaw_deg:Number($("spawn-yaw").value)
      };
      candidate.pose_presets=presets;
      const currentWasTheOnlySelection=
        selectedPoseNames.size===1&&selectedPoseNames.has("Current");
      await persist(candidate,"Saved starting pose "+name+" to Mission Lab YAML.");
      if(currentWasTheOnlySelection)selectedPoseNames.delete("Current");
      selectedPoseNames.add(name);
      renderPoseManager();
      $("pose-preset").value=name;
      $("load-pose").disabled=false;
      $("delete-pose").disabled=false;
      inform("Starting pose "+name+" saved");
    } catch(error) {
      $("config-message").textContent=error.message;
      inform("Could not save starting pose");
    }
  }

  function loadPose() {
    const name=$("pose-preset").value,p=settings?.pose_presets?.[name];
    if(!p)return;
    $("spawn-x").value=p.x;
    $("spawn-y").value=p.y;
    $("spawn-yaw").value=p.yaw_deg;
    drawSpawn();
    inform("Loaded starting pose "+name);
  }

  async function deletePose() {
    const name=$("pose-preset").value;
    if(!name||!settings?.pose_presets?.[name])return;
    try {
      const candidate=collect();
      delete candidate.pose_presets[name];
      selectedPoseNames.delete(name);
      await persist(candidate,"Deleted starting pose "+name+" from Mission Lab YAML.");
      populate();
      inform("Starting pose "+name+" deleted");
    } catch(error) {
      $("config-message").textContent=error.message;
      inform("Could not delete starting pose");
    }
  }

  function display(value,digits=2) {
    if(value===null||value===undefined||value==="")return "—";
    if(typeof value==="boolean")return value?"Enabled":"Disabled";
    if(typeof value==="number")return Number.isFinite(value)?value.toFixed(digits):"—";
    return String(value);
  }

  function configCard(title,rows) {
    const card=document.createElement("section");card.className="production-config-card";
    const heading=document.createElement("h3");heading.textContent=title;card.append(heading);
    const dl=document.createElement("dl");
    for(const [label,value] of rows) {
      const row=document.createElement("div");row.className="production-config-row";
      const dt=document.createElement("dt");dt.textContent=label;
      const dd=document.createElement("dd");dd.textContent=value;
      row.append(dt,dd);dl.append(row);
    }
    card.append(dl);return card;
  }

  function flattenParameters(value,prefix,rows) {
    if(Array.isArray(value)) {
      rows.push([prefix,JSON.stringify(value)]);
      return;
    }
    if(value&&typeof value==="object") {
      const entries=Object.entries(value);
      if(!entries.length)rows.push([prefix,"{}"]);
      else for(const [key,item] of entries) {
        flattenParameters(item,prefix?prefix+"."+key:key,rows);
      }
      return;
    }
    rows.push([prefix,display(value,4)]);
  }

  function renderProductionConfig(cfg) {
    const grid=$("production-config-grid"),sources=$("production-config-sources");
    grid.replaceChildren();sources.replaceChildren();
    const color=cfg.camera?.color||{},depth=cfg.camera?.depth||{};
    const detector=cfg.apriltags?.detector||{},localizer=cfg.apriltags?.localizer||{};
    const approach=cfg.apriltags?.approach||{},odom=cfg.odometry||{},mobility=cfg.mobility||{};
    grid.append(
      configCard("Camera Lab · simulation camera",[
        ["Color frame",display(color.resolution,0)],
        ["Color rate",display(color.fps,0)+" Hz"],
        ["Depth frame",display(depth.resolution,0)],
        ["Depth rate",display(depth.fps,0)+" Hz"],
        ["Depth stream",display(depth.enabled)],
      ]),
      configCard("AprilTags Lab · detector",[
        ["Family",display(detector.family)],
        ["Tag edge",display(detector.tag_size_m,3)+" m"],
        ["Detector threads",display(detector.threads,0)],
        ["Image decimation",display(detector.decimate)],
        ["Blur / sharpening",display(detector.blur)+" / "+display(detector.sharpening)],
        ["Refine edges",display(detector.refine)],
        ["Max Hamming",display(detector.max_hamming,0)],
      ]),
      configCard("AprilTag localization · acceptance",[
        ["Tag edge / height",display(localizer.tag_edge_size_m,3)+" / "+display(localizer.tag_height_m,3)+" m"],
        ["Mount radius",display(localizer.tag_mount_radius_m,3)+" m"],
        ["Max detector distance",display(localizer.max_tag_distance_m)+" m"],
        ["Relocalization distance",display(localizer.relocalization_max_distance_m)+" m"],
        ["Minimum decision margin",display(localizer.min_decision_margin,0)],
        ["Maximum view angle",display(localizer.max_view_angle_deg)+"°"],
        ["Default samples / timeout",display(localizer.default_sample_count,0)+" / "+display(localizer.default_timeout_s)+" s"],
        ["Processing / publish",display(localizer.processing_rate_hz,0)+" / "+display(localizer.publish_rate_hz,0)+" Hz"],
        ["Outlier position / yaw",display(localizer.batch_outlier_position_m)+" m / "+display(localizer.batch_outlier_yaw_deg)+"°"],
        ["Max batch spread XY / yaw",display(localizer.max_batch_position_std_m)+" m / "+display(localizer.max_batch_yaw_std_deg)+"°"],
        ["Minimum samples kept",display(localizer.minimum_batch_keep_ratio)],
        ["Stationary settle",display(localizer.stationary_settle_time_s)+" s"],
      ]),
      configCard("AprilTag approach · production",[
        ["Target stand-off",display(approach.target_standoff_m)+" m"],
        ["Search angular speed",display(approach.search_angular_velocity_rad_s)+" rad/s"],
        ["Search rotation",display(approach.search_rotation_rad)+" rad"],
        ["Max detection distance",display(approach.max_detection_distance_m)+" m"],
        ["Max linear / angular",display(approach.max_linear_velocity_m_s)+" m/s · "+display(approach.max_angular_velocity_rad_s)+" rad/s"],
      ]),
      configCard("Odometry Lab · published rates",[
        ["Wheel odometry",display(odom.wheel_odom_hz,0)+" Hz"],
        ["IMU / magnetometer",display(odom.imu_hz,0)+" / "+display(odom.magnetometer_hz,0)+" Hz"],
        ["Ground truth",display(odom.ground_truth_hz,0)+" Hz"],
        ["EKF",display(odom.ekf_hz,0)+" Hz"],
      ]),
      configCard("Mobility Lab · published plant",[
        ["Motor model",display(mobility.motor?.model)],
        ["Motor time constants",display(mobility.motor?.tau_left,3)+" / "+display(mobility.motor?.tau_right,3)+" s"],
        ["Motor gains",display(mobility.motor?.gain_left,3)+" / "+display(mobility.motor?.gain_right,3)],
        ["Drive / caster friction",display(mobility.physics?.drive_contact_mu)+" / "+display(mobility.physics?.caster_contact_mu)],
        ["Wheel joint damping",display(mobility.physics?.wheel_joint_damping)],
        ["Wheel collision width",display(mobility.physics?.wheel_collision_width,3)+" m"],
        ["Drive slip 1 / 2",display(mobility.physics?.drive_slip1)+" / "+display(mobility.physics?.drive_slip2)],
      ])
    );
    $("production-config-status").textContent=
      cfg.configuration_basis+" Values reflect the installed package files when available.";
    for(const warning of (cfg.warnings||[])) {
      const note=document.createElement("p");note.className="production-config-warning";
      note.textContent=warning;sources.append(note);
    }
    const summary=document.createElement("details");summary.className="production-config-source-list";
    const title=document.createElement("summary");title.textContent="Configuration sources and build parity";
    summary.append(title);
    const list=document.createElement("ul");
    for(const [name,source] of Object.entries(cfg.sources||{})) {
      const item=document.createElement("li");
      item.textContent=name+" · "+source.mode+" · "+
        (source.build_matches_source===false?"installed differs from workspace":"workspace parity verified")+
        " · "+source.path;
      list.append(item);
    }
    summary.append(list);sources.append(summary);

    const advanced=document.createElement("details");
    advanced.className="production-config-advanced";
    const advancedTitle=document.createElement("summary");
    advancedTitle.textContent="Complete published YAML parameters";
    advanced.append(advancedTitle);
    const parameterGroups=cfg.published_parameters||{};
    for(const [group,configDoc] of Object.entries(parameterGroups)) {
      const section=document.createElement("section");
      section.className="production-config-raw-group";
      const heading=document.createElement("h3");
      heading.textContent=group;
      section.append(heading);
      const table=document.createElement("table");
      const body=document.createElement("tbody");
      const rows=[];
      flattenParameters(configDoc,"",rows);
      for(const [key,value] of rows) {
        const tr=document.createElement("tr");
        const name=document.createElement("th");name.scope="row";name.textContent=key;
        const cell=document.createElement("td");cell.textContent=value;
        tr.append(name,cell);body.append(tr);
      }
      table.append(body);section.append(table);advanced.append(section);
    }
    sources.append(advanced);
  }

  async function refreshProductionConfig() {
    try {
      const data=await request("/api/production-config");
      renderProductionConfig(data.configuration);
    } catch(error) {
      $("production-config-status").textContent="Could not read published configuration: "+error.message;
    }
  }

  const DIAGNOSTIC_TOPICS={
    "/clock":"Gazebo simulation clock",
    "/map":"Production court occupancy",
    "/apriltag/detections":"AprilTag detections",
    "/global_costmap/costmap":"Global costmap snapshot",
    "/local_costmap/costmap":"Local controller costmap",
    "/odometry/filtered":"Filtered odometry",
    "/evaluation/ground_truth_odom":"Independent Gazebo ground truth",
    "/plan":"Nav2 global plan",
    "/local_plan":"Nav2 controller plan",
    "/global_localization/tag_pose_raw":"Raw tag-derived pose",
  };

  function diagnosticCell(row,value,className) {
    const cell=document.createElement("td");
    cell.textContent=value;
    if(className)cell.className=className;
    row.append(cell);
    return cell;
  }

  function renderMapDiagnostics(health,running) {
    const map=health?.static_map||{};
    const global=health?.global_costmap||{};
    const local=health?.local_costmap||{};
    const tf=health?.tf||{};
    const set=(id,value)=>$(id).textContent=value?"Receiving":running?"Waiting":"Stopped";
    set("diag-map-state",Boolean(map.received));
    set("diag-global-costmap-state",Boolean(global.received));
    set("diag-local-costmap-state",Boolean(local.received));
    set("diag-tf-state",Boolean(tf.map_to_base_footprint));
    const meta=(record)=>record.received
      ?record.width+" × "+record.height+" cells · "+Number(record.occupied_cells||0).toLocaleString()+" occupied"
      :"No message received";
    $("diag-map-meta").textContent=meta(map);
    $("diag-global-costmap-meta").textContent=meta(global);
    $("diag-local-costmap-meta").textContent=meta(local);
    $("diag-map-hint").textContent=health?.hint||
      (running?"Waiting for the diagnostics observer.":"Start Mission Lab to inspect map, costmaps and TF.");
  }

  function renderDiagnosticRates(rateData) {
    const body=$("diag-topic-rate-rows");body.replaceChildren();
    for(const [topic,meaning] of Object.entries(DIAGNOSTIC_TOPICS)) {
      const record=rateData?.[topic];
      const tr=document.createElement("tr");
      const received=Boolean(record?.received);
      diagnosticCell(tr,topic+" · "+meaning);
      diagnosticCell(tr,record?.latched?(received?"Event":"—"):
        (typeof record?.wall_hz==="number"?display(record.wall_hz,1):"—"),
        received?"pass":"error");
      diagnosticCell(tr,record?.latched?(received?"Event":"—"):
        (typeof record?.sim_hz==="number"?display(record.sim_hz,1):"—"));
      diagnosticCell(tr,typeof record?.age_s==="number"?display(record.age_s,1):"—");
      body.append(tr);
    }
  }

  function renderDiagnosticProcesses(resources) {
    const body=$("diag-process-rows");body.replaceChildren();
    const processes=resources?.processes||[];
    if(!resources?.available||!processes.length) {
      const tr=document.createElement("tr"),td=document.createElement("td");
      td.colSpan=4;
      td.textContent=resources?.available===false
        ?(resources.hint||"Process sampling unavailable.")
        :"Start simulation to sample processes.";
      tr.append(td);body.append(tr);
    } else {
      for(const process of processes) {
        const tr=document.createElement("tr");
        diagnosticCell(tr,process.name);
        diagnosticCell(tr,typeof process.cpu_percent==="number"?display(process.cpu_percent,1):"—");
        diagnosticCell(tr,typeof process.rss_mb==="number"?display(process.rss_mb,1):"—");
        diagnosticCell(tr,(process.pids||[]).join(", ")||"—");
        body.append(tr);
      }
    }
    const system=resources?.system;
    $("diag-host-cpu").textContent=typeof system?.cpu_percent==="number"
      ?display(system.cpu_percent,1)+"%":"—";
    $("diag-host-ram").textContent=system
      ?"RAM "+display(system.ram_percent,1)+"% ("+
        display(system.ram_used_mb,0)+" / "+display(system.ram_total_mb,0)+" MB)"
      :"RAM —";
    $("diag-depth-diagnosis").textContent=system?.cpu_percent>=90
      ?"High host CPU utilization.":"";
    $("diag-resource-note").textContent=resources?.note||
      "Process CPU: one logical core (may exceed 100%). RSS sums process memory. GPU: whole device.";
  }

  function renderDiagnosticGpu(gpu) {
    const body=$("diag-gpu-rows");body.replaceChildren();
    if(!gpu?.devices?.length) {
      const tr=document.createElement("tr"),td=document.createElement("td");
      td.colSpan=4;td.textContent="GPU telemetry unavailable";
      tr.append(td);body.append(tr);
    } else {
      for(const device of gpu.devices) {
        const tr=document.createElement("tr");
        const used=typeof device.memory_used_mib==="number"?display(device.memory_used_mib,0):"—";
        const total=typeof device.memory_total_mib==="number"?display(device.memory_total_mib,0):"—";
        diagnosticCell(tr,device.name);
        diagnosticCell(tr,typeof device.utilization_percent==="number"
          ?display(device.utilization_percent,1)+"%":"—");
        diagnosticCell(tr,used+" / "+total);
        diagnosticCell(tr,device.source||"—");
        body.append(tr);
      }
    }
    $("diag-gpu-note").textContent=gpu?.note||"Waiting for GPU telemetry.";
  }

  function renderDiagnosticConfiguration(sources,warnings) {
    const root=$("diag-config-list");root.replaceChildren();
    const labels={
      camera:"Camera",mobility:"Mobility",odometry:"Odometry",
      landmarks:"AprilTag / localization",perception:"Perception",
      ekf:"EKF localization",
    };
    const entries=Object.entries(sources||{});
    if(!entries.length) {
      const p=document.createElement("p");p.className="muted";
      p.textContent="Published configuration source details are not available yet.";
      root.append(p);
    }
    for(const [key,source] of entries) {
      const row=document.createElement("div");row.className="calibration-row";
      const title=document.createElement("strong");
      title.textContent=labels[key]||key;
      const origin=document.createElement("small");
      const sync=source.build_matches_source;
      origin.className="calibration-origin"+(sync===false?" fallback":"");
      origin.textContent=(source.mode||"Unknown source")+
        (sync===true?" · build matches source":sync===false?" · rebuild pending":"");
      const location=document.createElement("small");
      location.textContent=source.path||"Source path unavailable";
      row.append(title,origin,location);root.append(row);
    }
    $("diag-config-warning").textContent=(warnings||[]).join(" · ");
  }

  function renderDiagnostics(runtime,logText) {
    const diagnostic=runtime.diagnostics||{};
    const running=runtime.state==="running";
    const health=diagnostic.map_status;
    renderMapDiagnostics(health,running);
    renderDiagnosticRates(health?.topic_hz);
    renderDiagnosticProcesses(diagnostic.process_resources);
    renderDiagnosticGpu(diagnostic.gpu_resources);
    renderDiagnosticConfiguration(
      diagnostic.configuration_sources,diagnostic.configuration_warnings
    );
    $("diag-domain").textContent=runtime.ros_domain_id??"—";
    $("diag-connection").textContent=health
      ?health.ready?"ROS telemetry connected · map, costmaps and TF ready":"ROS telemetry connected · readiness incomplete"
      :running?"Waiting for diagnostics observer":"Simulation stopped";
    const logs=diagnostic.logs||{};
    $("runtime-log").textContent=logs.stack||logText||"No runtime output yet.";
    $("diag-trial-log").textContent=logs.trial||"No trial runner output yet.";
    $("diag-gazebo-log").textContent=logs.gazebo||"Closed.";
    $("diag-rviz-log").textContent=logs.rviz||"Closed.";
  }

  function renderRuntime(runtime,logText) {
    const previousState=currentRuntime?.state;
    currentRuntime=runtime;
    const state=runtime.state || "stopped";
    const batchRunning=["starting","running"].includes(runtime.batch?.state);
    const performance=runtime.performance||{};
    $("rtf-value").textContent=typeof performance.real_time_factor==="number"
      ?performance.real_time_factor.toFixed(3)+"×":"—";
    $("rtf-value").title="Applied RTF cap: "+
      (typeof performance.applied_rtf_cap==="number"?performance.applied_rtf_cap.toFixed(2)+"×":"—");
    $("lab-cpu").textContent=typeof performance.cpu_percent_one_core==="number"
      ?performance.cpu_percent_one_core.toFixed(1)+"%":"—";
    $("lab-ram").textContent=typeof performance.rss_mb==="number"
      ?performance.rss_mb.toFixed(1)+" MB":"—";
    $("perf-clock").textContent=typeof performance.sim_time_s==="number"
      ?performance.sim_time_s.toFixed(1)+" s":"—";
    $("stack-state").textContent=state==="running"?"Simulation running":
      state==="failed"?"Simulation failed":"Simulation stopped";
    // Runtime lifecycle is infrastructure state, not experiment progress.
    $("ros-state").textContent=state==="running"?"ROS startup pending":
      state==="failed"?"ROS failed":"ROS not started";
    $("start-runtime").disabled=state==="running"||batchRunning;
    $("stop-runtime").disabled=state!=="running"&&!batchRunning;
    const viewersAvailable=state==="running";
    const gazeboOpen=Boolean(runtime.gazebo_gui?.running);
    const rvizOpen=Boolean(runtime.rviz_running);
    $("gz-toggle").disabled=!viewersAvailable;
    $("gz-toggle").setAttribute("aria-pressed",String(gazeboOpen));
    $("gz-toggle").title=gazeboOpen?"Close Gazebo":"Open Gazebo";
    $("rviz-toggle").disabled=!viewersAvailable;
    $("rviz-toggle").setAttribute("aria-pressed",String(rvizOpen));
    $("rviz-toggle").title=rvizOpen?"Close RViz":"Open RViz";
    const details=state==="running"
      ? "Mission Lab owns ROS launch PID "+runtime.pid+
        ". ROS_DOMAIN_ID="+runtime.ros_domain_id+
        " · GZ_PARTITION="+runtime.gazebo_partition+
        ". Process liveness alone is not a localization pass."
      :state==="failed"
        ? (runtime.error || "ROS launch failed. Inspect runtime diagnostics.")
        : "Simulation is stopped. Batch trials launch the production stack in Mission Lab's isolated ROS and Gazebo domains.";
    $("readiness").textContent=details;
    renderDiagnostics(runtime,logText);
    // Runtime transitions remain in Infrastructure and Diagnostics; they are not action notifications.
  }

  function renderTrialRows(rows) {
    const body=$("saved-run-rows");body.replaceChildren();
    if(!rows?.length) {
      const tr=document.createElement("tr"),td=document.createElement("td");
      td.colSpan=5;td.textContent="No Case A experiments recorded.";
      tr.append(td);body.append(tr);return;
    }
    for(const row of [...rows].reverse()) {
      const tr=document.createElement("tr");
      const cells=[
        row.trial_name||("Trial "+(row.trial??"—")),
        row.pose_name==="Current"?"M":row.pose_name||"—",
        display(row.metrics?.position_rmse_m,4),
        display(row.metrics?.heading_rmse_deg,3),
        row.status||"—",
      ];
      for(const value of cells) {
        const td=document.createElement("td");td.textContent=value;tr.append(td);
      }
      body.append(tr);
    }
  }

  function meanMetric(rows,key) {
    const values=rows.map(row=>row.metrics?.[key]).filter(value=>
      typeof value==="number"&&Number.isFinite(value));
    return values.length?values.reduce((sum,value)=>sum+value,0)/values.length:null;
  }

  function renderTagRangeChart(id,bins,valueForPoint,yLabel) {
    const svg=$(id);
    svg.replaceChildren();
    const ns="http://www.w3.org/2000/svg";
    const width=520,height=190,left=54,right=16,top=12,bottom=42;
    const create=(tag,attrs={},content=null)=>{
      const node=document.createElementNS(ns,tag);
      for(const [key,value] of Object.entries(attrs))node.setAttribute(key,String(value));
      if(content!==null)node.textContent=content;
      svg.append(node);return node;
    };
    if(!bins.length) {
      create("text",{x:width/2,y:height/2,"text-anchor":"middle","class":"chart-empty"},"Waiting for visible-tag samples");
      return;
    }
    const maxX=Math.max(0.5,...bins.map(bin=>bin.upper));
    const rawValues=bins.map(valueForPoint).filter(value=>Number.isFinite(value));
    const maxY=Math.max(0.01,...rawValues)*1.15;
    const plotWidth=width-left-right,plotHeight=height-top-bottom;
    const x=value=>left+(value/maxX)*plotWidth;
    const y=value=>top+plotHeight-(value/maxY)*plotHeight;
    for(let tick=0;tick<=2;tick++) {
      const value=maxY*tick/2,py=y(value);
      create("line",{x1:left,y1:py,x2:width-right,y2:py,"class":"chart-grid"});
      create("text",{x:left-8,y:py+4,"text-anchor":"end","class":"chart-tick"},value.toFixed(2));
    }
    create("line",{x1:left,y1:top,x2:left,y2:top+plotHeight,"class":"chart-axis"});
    create("line",{x1:left,y1:top+plotHeight,x2:width-right,y2:top+plotHeight,"class":"chart-axis"});
    const points=bins.map(bin=>{
      const value=valueForPoint(bin);
      return {x:x((bin.lower+bin.upper)/2),y:y(value),value};
    }).filter(point=>Number.isFinite(point.value));
    if(points.length) {
      create("polyline",{points:points.map(point=>point.x+","+point.y).join(" "),"class":"chart-series"});
      for(const point of points)create("circle",{cx:point.x,cy:point.y,r:3.5,"class":"chart-point"});
      create("text",{x:Math.max(left,points[0].x),y:height-24,"text-anchor":"middle","class":"chart-tick"},bins[0].lower.toFixed(1));
      create("text",{x:Math.min(width-right,points[points.length-1].x),y:height-24,"text-anchor":"middle","class":"chart-tick"},bins[bins.length-1].upper.toFixed(1)+" m");
    }
    create("text",{x:(left+width-right)/2,y:height-5,"text-anchor":"middle","class":"chart-label"},"Distance to tag");
    create("text",{x:14,y:(top+plotHeight/2),transform:"rotate(-90 14 "+(top+plotHeight/2)+")","text-anchor":"middle","class":"chart-label"},yLabel);
  }

  function renderExperimentTracks(rows) {
    const completed=Array.isArray(rows)?rows:[];
    const navRows=completed.filter(row=>
      typeof row.metrics?.navigation_position_rmse_m==="number");
    const tagRows=completed.filter(row=>
      typeof row.metrics?.tag_estimation_samples==="number"&&row.metrics.tag_estimation_samples>0);

    $("navigation-position-rmse").textContent=display(meanMetric(navRows,"navigation_position_rmse_m"),4)+" m";
    $("navigation-position-ise").textContent=display(meanMetric(navRows,"navigation_position_ise_m2_s"),4)+" m²·s";
    $("navigation-heading-rmse").textContent=display(meanMetric(navRows,"navigation_heading_rmse_deg"),3)+"°";
    $("navigation-finish-time").textContent=display(meanMetric(navRows,"navigation_finishing_time_sim_s"),2)+" s";
    $("navigation-cross-track-rmse").textContent=display(meanMetric(navRows,"navigation_path_cross_track_rmse_m"),4)+" m";
    $("navigation-track-state").textContent=navRows.length
      ?navRows.length+" trial"+(navRows.length===1?"":"s")+" with a planned path"
      :"Waiting for a completed Nav2 path-following trial";

    const navBody=$("navigation-results-rows");navBody.replaceChildren();
    if(!navRows.length) {
      const tr=document.createElement("tr"),td=document.createElement("td");
      td.colSpan=9;td.textContent="No Nav2 path-following measurements yet.";
      tr.append(td);navBody.append(tr);
    } else {
      for(const row of [...navRows].reverse()) {
        const metrics=row.metrics||{};
        const values=[
          row.trial_name||("Trial "+(row.trial??"—")),
          display(metrics.navigation_position_rmse_m,4),
          display(metrics.navigation_position_ise_m2_s,4),
          display(metrics.navigation_heading_rmse_deg,3),
          display(metrics.navigation_heading_ise_deg2_s,3),
          display(metrics.navigation_path_cross_track_rmse_m,4),
          display(metrics.navigation_finishing_time_sim_s,2),
          display(metrics.navigation_final_position_error_m,4),
          display(metrics.navigation_final_heading_error_deg,3),
        ];
        const tr=document.createElement("tr");
        for(const value of values) {
          const td=document.createElement("td");td.textContent=value;tr.append(td);
        }
        navBody.append(tr);
      }
    }

    let totalSamples=0,positionSquared=0,headingSquared=0,marginSum=0,marginCount=0;
    const bins=new Map();
    for(const row of tagRows) {
      const metrics=row.metrics||{};
      const count=Number(metrics.tag_estimation_samples)||0;
      totalSamples+=count;
      if(typeof metrics.tag_estimation_position_rmse_m==="number")
        positionSquared+=metrics.tag_estimation_position_rmse_m**2*count;
      if(typeof metrics.tag_estimation_heading_rmse_deg==="number")
        headingSquared+=metrics.tag_estimation_heading_rmse_deg**2*count;
      if(typeof metrics.tag_estimation_mean_decision_margin==="number") {
        marginSum+=metrics.tag_estimation_mean_decision_margin*count;
        marginCount+=count;
      }
      for(const bin of (metrics.tag_estimation_distance_bins||[])) {
        const key=Number(bin.lower_distance_m).toFixed(1);
        const target=bins.get(key)||{
          lower:Number(bin.lower_distance_m),upper:Number(bin.upper_distance_m),
          samples:0,positionSquared:0,headingSquared:0,marginSum:0,
        };
        const n=Number(bin.sample_count)||0;
        target.samples+=n;
        target.positionSquared+=Number(bin.position_rmse_m)**2*n;
        target.headingSquared+=Number(bin.heading_rmse_deg)**2*n;
        target.marginSum+=Number(bin.mean_decision_margin||0)*n;
        bins.set(key,target);
      }
    }
    $("tag-position-rmse").textContent=totalSamples
      ?display(Math.sqrt(positionSquared/totalSamples),4)+" m":"—";
    $("tag-heading-rmse").textContent=totalSamples
      ?display(Math.sqrt(headingSquared/totalSamples),3)+"°":"—";
    $("tag-estimation-samples").textContent=totalSamples?String(totalSamples):"—";
    $("tag-decision-margin").textContent=marginCount
      ?display(marginSum/marginCount,1):"—";
    $("tag-estimation-track-state").textContent=totalSamples
      ?totalSamples+" time-aligned visible-tag samples"
      :"Waiting for time-aligned visible-tag samples";

    const tagBody=$("tag-distance-rows");tagBody.replaceChildren();
    const orderedBins=[...bins.values()].sort((a,b)=>a.lower-b.lower);
    renderTagRangeChart("tag-position-chart",orderedBins,
      bin=>Math.sqrt(bin.positionSquared/bin.samples),"Position RMSE (m)");
    renderTagRangeChart("tag-heading-chart",orderedBins,
      bin=>Math.sqrt(bin.headingSquared/bin.samples),"Heading RMSE (°)");
    if(!bins.size) {
      const tr=document.createElement("tr"),td=document.createElement("td");
      td.colSpan=5;td.textContent="No time-aligned visible-tag samples yet.";
      tr.append(td);tagBody.append(tr);
    } else {
      for(const bin of orderedBins) {
        const tr=document.createElement("tr");
        const values=[
          bin.lower.toFixed(1)+"–"+bin.upper.toFixed(1),
          String(bin.samples),
          display(Math.sqrt(bin.positionSquared/bin.samples),4),
          display(Math.sqrt(bin.headingSquared/bin.samples),3),
          display(bin.marginSum/bin.samples,1),
        ];
        for(const value of values) {
          const td=document.createElement("td");td.textContent=value;tr.append(td);
        }
        tagBody.append(tr);
      }
    }
  }

  async function toggleViewer(buttonId,openPath,closePath,isOpen,message) {
    const button=$(buttonId);
    button.disabled=true;
    try {
      const closing=Boolean(isOpen());
      const result=await request(closing?closePath:openPath,{});
      renderRuntime(result.runtime,"");
      inform(closing?message+" closed.":"Opening "+message+"…");
      await refresh();
    } catch(error) {
      inform("Could not toggle "+message+": "+error.message);
      await refresh();
    } finally {
      if(currentRuntime?.state!=="running")button.disabled=true;
    }
  }

  function renderBatch(batch) {
    if(!batch)return;
    const state=batch.state||batch.status||"idle";
    const active=["starting","running"].includes(state);
    const summary=batch.summary||((batch.trials&&batch.total_planned!==undefined)?batch:null);
    const total=batch.total||batch.total_planned||summary?.total_planned||0;
    const completed=batch.completed??batch.total_recorded??summary?.total_recorded??0;
    const success=summary?.successes;
    $("case-a-state").textContent=state.toUpperCase();
    $("batch-progress-count").textContent=completed+" / "+total;
    $("batch-progress-detail").textContent=batch.current_trial
      ?"Pose "+(batch.current_pose==="Current"?"M":batch.current_pose||"—")+" · trial "+batch.current_trial
      :(success!==undefined?success+" accepted":"");
    $("batch-progress-fill").style.width=(total?Math.min(100,100*completed/total):0)+"%";
    $("batch-success-count").textContent=success===undefined?"—":success+" / "+total;
    $("localization-position-error").textContent=display(summary?.position_rmse_mean_m,4);
    $("localization-heading-error").textContent=display(summary?.heading_rmse_mean_deg,3)+"°";
    $("batch-message").textContent=batch.message||summary?.message||"No batch submitted.";
    $("run-batch").disabled=active||selectedPoseNames.size===0||
      selectedPoseNames.size>100;
    $("abort-batch").disabled=!active;
    $("start-runtime").disabled=active||currentRuntime?.state==="running";
    $("stop-runtime").disabled=!active&&currentRuntime?.state!=="running";
    if(active) {
      $("action-state").textContent="Case A · Batch "+state;
      $("publish-state").textContent=batch.message ||
        (completed+" / "+total+" poses · "+(batch.current_pose||"waiting for next trial")+
         " · tag lock → /relocalize → Nav2 /navigate_to_pose");
    } else if(["completed","failed","cancelled","aborted","error"].includes(state)) {
      $("action-state").textContent="Case A · Batch "+state;
      $("publish-state").textContent=batch.message || (completed+" / "+total+" poses recorded");
    } else {
      $("action-state").textContent="Case "+activeCase+" · Ready";
      $("publish-state").textContent="No active experiment";
    }
    const rows=summary?.trials||batch.trial_results||
      (batch.last_result?[batch.last_result]:[]);
    if(rows.length)renderTrialRows(rows);
    else if(!active&&state==="idle")renderTrialRows([]);
    renderExperimentTracks(rows);
  }

  async function refresh() {
    if(refreshInFlight) return;
    refreshInFlight=true;
    try {
      const data=await request("/api/status");
      setConnection(true);
      renderRuntime(data.runtime,data.log);
      const batch=data.runtime.batch||{};
      if(batch.state==="idle") {
        try {
          const saved=await request("/api/batch/results");
          if(saved.batch?.trials) {
            renderBatch({
              state:saved.batch.status,
              total:saved.batch.total_planned,
              completed:saved.batch.total_recorded,
              summary:saved.batch,
            });
          } else renderBatch(batch);
        } catch(_) {renderBatch(batch);}
      } else renderBatch(batch);
    } catch(error) {
      setConnection(false,error.message,"transport-error");
      // The shared Infrastructure card owns this persistent backend failure.
    } finally {
      refreshInFlight=false;
    }
  }

  async function saveConfig() {
    try {
      const candidate=collect();
      await persist(candidate,"Saved "+"/tools/labs/configs/labs/mission_lab.yaml");
      $("publish-state").textContent="Configuration saved · experiment has not run";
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
      selectedPoseNames=new Set();
      populate();
      $("config-message").textContent="Loaded saved Case A YAML";
      inform("Case A configuration loaded");
    } catch(error) {
      $("config-message").textContent=error.message;
      inform("Could not load configuration");
    }
  }

  function bindCaseTabs() {
    const tabs=document.querySelectorAll(".mission-case-nav [data-case]");
    tabs.forEach(tab=>{
      tab.addEventListener("click",event=>{
        event.preventDefault();
        activeCase=tab.dataset.case;
        tabs.forEach(item=>{
          const active=item===tab;
          item.classList.toggle("active",active);
          item.setAttribute("aria-selected",String(active));
        });
        document.querySelectorAll(".mission-case-view[data-case-panel]").forEach(panel=>{
          panel.hidden=panel.dataset.casePanel!==activeCase;
        });
        document.querySelectorAll("[data-case-a-action]").forEach(button=>{
          button.hidden=activeCase!=="A";
        });
        $("action-state").textContent=activeCase==="A"
          ?"Case A · Mission validation"
          :"Case "+activeCase+" · workspace not configured";
        $("publish-state").textContent=activeCase==="A"
          ?"Production global-localization case · configure and run an experiment."
          :"This case workspace is reserved; its acceptance workflow and runner are not configured yet.";
      });
    });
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

  function activate(view) {
    const button=document.querySelector('.section-tabs [data-view="'+view+'"]');
    if(button)button.click();
  }

  async function runBatch() {
    try {
      const names=[...selectedPoseNames];
      const candidate=collect();
      if(!names.length)throw new Error("Select at least one starting pose.");
      if(names.length>100)throw new Error("A batch is limited to 100 selected starting poses.");
      inform("Submitting Mission Lab pose collection…");
      const result=await request("/api/batch/start",{
        settings:candidate,pose_names:names
      });
      activate("experiments");
      renderBatch(result.batch);
      inform("Mission Lab batch accepted");
      await refresh();
    } catch(error) {
      inform("Could not start batch: "+error.message);
    }
  }

  async function abortBatch() {
    try {
      inform("Stopping the active trial and simulation…");
      const result=await request("/api/batch/abort",{});
      renderBatch(result.batch);
      await refresh();
    } catch(error) {
      inform("Could not abort batch: "+error.message);
    }
  }

  function bindActions() {
    $("save-config").addEventListener("click",saveConfig);
    $("load-config").addEventListener("click",loadConfig);
    $("save-pose").addEventListener("click",savePose);
    $("load-pose").addEventListener("click",loadPose);
    $("delete-pose").addEventListener("click",deletePose);
    $("pose-preset").addEventListener("change",()=>{
      $("load-pose").disabled=!$("pose-preset").value;
      $("delete-pose").disabled=!$("pose-preset").value;
    });
    $("refresh-production-config").addEventListener("click",refreshProductionConfig);
    $("run-batch").addEventListener("click",runBatch);
    $("abort-batch").addEventListener("click",abortBatch);
    $("start-runtime").addEventListener("click",async()=>{
      try {
        inform("Starting the isolated production stack…");
        const result=await request("/api/runtime/start",{});
        renderRuntime(result.runtime,"");
        inform("ROS launch requested · waiting for production action servers");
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
    $("gz-toggle").addEventListener("click",()=>toggleViewer(
      "gz-toggle","/api/gazebo-gui/open","/api/gazebo-gui/close",
      ()=>Boolean(currentRuntime?.gazebo_gui?.running),"Gazebo"
    ));
    $("rviz-toggle").addEventListener("click",()=>toggleViewer(
      "rviz-toggle","/api/rviz/open","/api/rviz/close",
      ()=>Boolean(currentRuntime?.rviz_running),"RViz"
    ));
    $("refresh-runtime").addEventListener("click",refresh);
  }

  async function init() {
    bindCaseTabs();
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
      if(window.__scConnection?.kind==="transport-error") {
        // The shared Infrastructure card owns initial backend connection failures.
      } else {
        $("readiness").textContent="Mission configuration unavailable: "+error.message;
        inform(error.message);
      }
    }
    await Promise.all([refreshProductionConfig(),refresh()]);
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
