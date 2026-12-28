/* Shared Nav2-style layout. Moves original nodes; never clones controls or calls ROS APIs. */
(() => {
  'use strict';
  const script = document.currentScript;
  const lab = script && script.dataset.lab;
  const names = {lighting:'Lighting',camera:'Camera & AprilTags',mobility:'Mobility',odometry:'Odometry',yolo:'YOLO',mesh:'Mesh',performance:'Performance'};
  if (!names[lab]) return;
  const q = (s, root=document) => root.querySelector(s);
  const qa = (s, root=document) => [...root.querySelectorAll(s)];
  const el = (tag, cls, text) => { const n=document.createElement(tag); if(cls)n.className=cls; if(text!==undefined)n.textContent=text; return n; };
  const move = (parent, ...nodes) => { for(const node of nodes.flat()) if(node)parent.append(node); return parent; };
  let sourceIds = null;
  const byId = id => document.getElementById(id) || (sourceIds && sourceIds.get(id));
  function rename(node, text) {
    if (!node || node.querySelector('[id]')) return;
    const old=node.textContent.trim(); if(old!==text && !node.title)node.title=old;
    node.textContent=text;
  }
  function card(title, ...nodes) {return move(el('div','sc-card'),el('h2','',title),nodes);}
  function grid(cls, ...nodes) {return move(el('div','sc-grid '+(cls||'')),nodes);}
  function stack(...nodes) {return move(el('div','sc-stack'),nodes);}
  function fromHeading(text, root=document) {
    const h=qa('h2,h3',root).find(n=>n.textContent.includes(text));
    return h && h.closest('.panel,.card');
  }
  function splitAt(parent, marker, title) {
    if (!parent || !marker) return null;
    const next=card(title); let node=marker.nextSibling;
    while(node){const follow=node.nextSibling; next.append(node); node=follow;}
    marker.remove(); return next;
  }
  // Shared shell factory: native controls are attached by each lab adapter.
  function createShell(name){
    const masthead=el('header','sc-masthead');
    const brand=move(el('div','sc-brand'),el('div','sc-monogram','S\u00b7'),move(el('div'),el('strong','','SCROBOT'),el('small','','ROBOTICS LABORATORY')));
    const family=el('div','sc-family',name.toUpperCase());
    const headStatus=el('div','sc-head-status');
    move(masthead,brand,family,headStatus);
    const footer=el('footer','sc-actionbar');footer.setAttribute('aria-label',name+' simulation actions');
    const status=el('div','sc-experiment-status sc-action-status');
    status.id='sc-experiment-status';
    status.dataset.scComponent='experiment-status';
    status.setAttribute('role','status');status.setAttribute('aria-live','polite');
    const actions=el('div','sc-action-groups');move(footer,status,actions);
    return {masthead,headStatus,footer,status,actions};
  }
  function normalizeShell(main){
    // One page shell owns the workspace. main.sc-content is the only content landmark.
    // Unwrap an immediate legacy content wrapper without retaining its class on main.
    let shell;
    if(main.classList.contains('shell') || main.classList.contains('wrap')){
      main.classList.remove('shell','wrap');
      shell=el('div','sc-shell');
      main.before(shell);
      shell.append(main);
    }else{
      const parent=main.parentElement;
      if(parent===document.body){
        shell=el('div','sc-shell');
        main.before(shell);
        shell.append(main);
      }else{
        shell=parent;
        shell.classList.remove('shell','wrap');
        shell.classList.add('sc-shell');
      }
    }
    main.classList.remove('content');
    main.classList.add('sc-content');
    const legacyContent=q(':scope > .content',main);
    if(legacyContent){
      while(legacyContent.firstChild)main.insertBefore(legacyContent.firstChild,legacyContent);
      legacyContent.remove();
    }
    return shell;
  }
  function init(){
    const main=q('main'); if(!main || document.body.dataset.scLayout)return;
    const originalIds=new Map(qa('[id]').map(n=>[n.id,n]));sourceIds=originalIds;
    normalizeShell(main);
    document.body.dataset.scLayout='nav2-v1';
    document.body.classList.add('sc-lab','sc-'+lab);
    const oldHeader=q('body > header') || q('.lab-head');
    const oldTitle=q('h1');
    const hero=el('div','sc-hero');
    const title=oldTitle || el('h1'); rename(title,names[lab]+' Lab'); hero.append(title);
    const {masthead,headStatus,footer,status,actions}=createShell(names[lab]);
    document.body.prepend(masthead);document.body.append(footer);
    main.prepend(hero);
    const afterHero=[]; const paneGroups=[]; const nativeTabs=[];
    function group(selector, specs){
      const g=el('div','sc-action-group');
      if(selector){g.dataset.scPane=selector;paneGroups.push(g);}
      for(const spec of specs){
        const [key,label]=Array.isArray(spec)?spec:[spec,null];
        const node=typeof key==='string'?(key.startsWith('#')?q(key):byId(key)):key;
        if(node){if(label){rename(node,label);node.classList.remove('primary','danger');if(/^(Run|Start)/.test(label))node.classList.add('primary');if(/^(Stop|Cancel)/.test(label))node.classList.add('danger');}g.append(node);}
      }
      if(g.children.length)actions.append(g);
      return g;
    }
    function putStatus(...ids){for(const id of ids){const n=byId(id);if(n)status.append(n);}}
    function customViews(defs){
      const nav=el('div','sc-section-tabs');nav.setAttribute('role','tablist');nav.setAttribute('aria-label',names[lab]+' sections');
      const panes=[];
      defs.forEach(([key,label,children],i)=>{
        const pane=move(el('div','sc-view'),children);pane.id='sc-'+lab+'-'+key;pane.hidden=i!==0;pane.setAttribute('role','tabpanel');
        const b=el('button',i===0?'active':'',label);b.type='button';b.id=pane.id+'-tab';b.setAttribute('role','tab');b.setAttribute('aria-controls',pane.id);pane.setAttribute('aria-labelledby',b.id);
        nav.append(b);panes.push(pane);
        b.addEventListener('click',()=>{panes.forEach(p=>p.hidden=p!==pane);qa('button',nav).forEach(x=>x.classList.toggle('active',x===b));refresh();});
      });
      afterHero.push(nav,...panes);nativeTabs.push(nav);
    }
    function existingTabs(nav, defs){
      if(!nav)return;
      nav.classList.add('sc-section-tabs');nav.setAttribute('role','tablist');nav.setAttribute('aria-label',names[lab]+' sections');
      defs.forEach(([button,selector,label])=>{
        const b=typeof button==='string'?q(button):button,p=q(selector);if(!b||!p)return;
        if(label)rename(b,label);if(!b.id)b.id='sc-'+lab+'-'+p.id+'-tab';
        b.setAttribute('role','tab');b.setAttribute('aria-controls',p.id);p.setAttribute('role','tabpanel');p.setAttribute('aria-labelledby',b.id);p.classList.add('sc-view');
      });
      afterHero.push(nav);nativeTabs.push(nav);
    }
    function diagnostics(nodes){
      const d=move(el('details','sc-diagnostics'),el('summary','','Runtime logs'));
      nodes.filter(Boolean).forEach(n=>{n.classList.add('sc-log-content');d.append(n);});
      main.append(d);return d;
    }
    // Reparent all common actions once, retaining the original IDs and listeners.
    if(lab==='lighting'){
      const metrics=q('main > .metrics');if(metrics){metrics.classList.add('sc-telemetry');afterHero.push(metrics);}
      const panels=qa('.panelgrid > .panel',main), views=q('.views',main);
      if(views)views.classList.add('sc-light-feeds');
      const [lights,materials,pose,shuttles,rendering]=panels;
      if(pose && shuttles){
        const viewport=byId('courtmap'), heading=q('.paneltitle h2',pose);
        rename(heading,'Robot positioner');
        const oldSub=qa('h3',pose).find(n=>n.textContent.trim()==='Robot camera position');if(oldSub)oldSub.remove();
        const right=el('div','sc-positioner-controls');
        const header=q('.paneltitle',pose);
        for(const child of Array.from(pose.children))if(child!==header && child!==viewport)right.append(child);
        const shuttleHeading=q('.paneltitle h2',shuttles);
        const shuttleTitle=el('h3',null,shuttleHeading?.textContent||'Shuttle distribution');
        right.append(el('div','divider'),shuttleTitle);
        for(const child of Array.from(shuttles.children))if(!child.matches('.paneltitle'))right.append(child);
        shuttles.remove();
        pose.classList.add('sc-robot-positioner');
        pose.append(move(el('div','sc-positioner-grid'),viewport,right));
      }
      customViews([
        ['scene','Scene',[views,pose]],
        ['lighting','Lighting',[grid('sc-two',lights,materials)]],
        ['rendering','Rendering',[grid('sc-light-render-grid',rendering,byId('render-budget-card'),byId('preview-performance-card'))]],
      ]);
      // Action feedback is rendered in the shared notice region, not the action bar.
      group(null,[['start-simulation','Start Sim'],['stop-simulation','Stop Sim']]);
      group(null,[['load-lab-config','Load YAML'],['update-lab-config','Save YAML'],['publish-simulation','Publish']]);
      group(null,[['toggleGazeboGui','Gazebo']]);
      const logs=fromHeading('Runtime logs',main);if(logs)diagnostics([logs]);
      // Remove only now-empty grid wrappers, not any lab controls.
      qa('.panelgrid',main).filter(n=>!n.children.length).forEach(n=>n.remove());
      const s=byId('worldlabel');if(s)headStatus.append(s);
      const conn=byId('conn');if(conn)headStatus.append(conn);
      if(rendering){rendering.classList.add('sc-rendering');}
    }else if(lab==='mobility'){
      const columns=qa(':scope > section:not(#lab-rtf-control)',main);const left=columns[0],right=columns[1];
      const controls=left?qa(':scope > .panel',left):[];
      const live=right&&q(':scope > .panel',right);
      const result=right&&qa(':scope > .panel',right)[1];
      const metrics=live&&q('.metrics',live);if(metrics){metrics.classList.add('sc-telemetry');afterHero.push(metrics);}
      const trajectory=live&&q('.trajectory-section',live);
      if(trajectory)trajectory.classList.add('sc-card','sc-trajectory-card');
      const reference=result&&splitAt(result,q('hr',result),'Reference dataset');
      if(reference){const repeated=q('h2',reference);if(repeated && repeated.nextElementSibling && repeated.nextElementSibling.tagName==='H2')repeated.nextElementSibling.remove();}
      if(live)live.classList.add('sc-wheel-card');
      customViews([
        ['experiment','Experiment',[grid('sc-workspace',stack(controls[0],trajectory),live)]],
        ['calibration','Calibration',[grid('sc-two',controls[1],controls[2])]],
        ['results','Results',[grid('sc-two',result,reference)]],
      ]);
      const actionError=byId('actionError');if(actionError)hero.append(actionError);
      putStatus('stage');
      group(null,[['start-simulation','Start Sim'],['stop-simulation','Stop Sim'],['restart','Restart Sim']]);
      group(null,[['run','Run'],['abort','Cancel']]);
      group(null,[['apply','Save YAML'],['publish','Publish']]);
      group(null,[['save','Save Result'],['import','Import CSV'],['builtin','Restore Data']]);
      group(null,[['toggleGazeboGui','Gazebo']]);
      const logs=fromHeading('Runtime logs');if(logs)diagnostics([logs]);
      [left,right].filter(Boolean).forEach(n=>{if(!qa('[id]',n).length)n.remove();});
      const ready=byId('readyDot');if(ready)headStatus.append(ready);
    }else if(lab==='odometry'){
      const sourceRoot=byId('odometry-legacy-layout');
      const oldAside=sourceRoot&&q(':scope > aside',sourceRoot);
      const oldSections=sourceRoot?qa(':scope > section',sourceRoot):[];
      const oldData=oldSections.find(n=>qa(':scope > .panel',n).length>=2);
      const oldLogs=oldSections.find(n=>/runtime logs/i.test(n.textContent));
      const controls=oldAside?qa(':scope > .panel',oldAside):[];
      const panels=oldData?qa(':scope > .panel',oldData):[];
      const legacyNotes=oldData?qa(':scope > p',oldData):[];
      const rates=controls[1];
      const telemetry=q(':scope > .odo-telemetry',main);
      if(telemetry){
        telemetry.classList.add('sc-telemetry');
        const clock=byId('clock'),slot=byId('sim-time-slot');
        if(clock&&slot){clock.classList.add('odo-sim-time-value');slot.replaceWith(clock);}
        afterHero.push(telemetry);
      }
      if(rates){rename(q('h2',rates),'Sensor and estimator rates');byId('odo-source-rate-host').append(rates);}
      if(panels[0])byId('odo-source-health-host').append(panels[0]);
      // Move only the profile selector out of the hidden legacy control card.
      // The card's action buttons remain addressable by the shared action bar.
      const profileField=byId('profile')?.closest('.field');
      if(profileField)byId('odo-profile-host').append(profileField);
      if(panels[1]){
        panels[1].classList.add('sc-trajectory-card');
        byId('odo-trajectory-host').append(panels[1]);
      }
      if(panels[2])panels[2].remove();
      const metricGrid=byId('odo-filtered-metric-grid');
      if(metricGrid)byId('odo-metrics-host').append(metricGrid);
      legacyNotes.forEach(note=>{
        note.classList.add('sc-description','odo-footnote');
        byId('odo-results-description-host').append(note);
      });
      const configure=byId('configure-workspace');
      const apply=byId('apply');
      if(apply)q('.odo-workspace-heading',configure).append(apply);
      // Keep retired publish controls inside the hidden legacy wrapper for the old app script.
      if(oldLogs)diagnostics([oldLogs]);
      // Keep the hidden legacy wrapper so every authored DOM ID retains its original node identity.
      const experiment=byId('experiment-workspace');
      const results=byId('results-workspace');
      if(experiment&&results)experiment.append(results);
      customViews([
        ['configure','Configure',[configure]],
        ['experiment','Experiment',[experiment]],
      ]);
      const bindLocalTabs=(scope,buttonSelector,panelSelector,buttonKey,panelKey)=>{
        if(!scope)return;
        const buttons=qa(buttonSelector,scope),panels=qa(panelSelector,scope);
        const activate=button=>{
          const target=button.dataset[buttonKey];
          buttons.forEach(item=>{
            const active=item===button;
            item.classList.toggle('active',active);
            item.setAttribute('aria-selected',String(active));
          });
          panels.forEach(panel=>{panel.hidden=panel.dataset[panelKey]!==target;});
          window.dispatchEvent(new Event('resize'));
        };
        buttons.forEach((button,index)=>{
          button.addEventListener('click',()=>activate(button));
          button.addEventListener('keydown',event=>{
            if(!['ArrowLeft','ArrowRight','Home','End'].includes(event.key))return;
            event.preventDefault();
            const next=event.key==='Home'?0:event.key==='End'?buttons.length-1:
              (index+(event.key==='ArrowRight'?1:-1)+buttons.length)%buttons.length;
            buttons[next].focus();activate(buttons[next]);
          });
        });
      };
      bindLocalTabs(configure,'[data-config-tab]','[data-config-panel]','configTab','configPanel');
      bindLocalTabs(results,'[data-result-tab]','[data-result-panel]','resultTab','resultPanel');
      putStatus('stage');
      group(null,[['start-simulation','Start Sim'],['stop-simulation','Stop Sim'],['restart','Restart Sim']]);
      group(null,[['run','Run'],['stop','Cancel']]);
      group(null,[['odo-load-yaml','Load YAML'],['apply','Save YAML'],['save','Save Result']]);
      group(null,[['toggleGazeboGui','Gazebo']]);
    }else if(lab==='camera'){
      const nav=q('main > .tabs');existingTabs(nav,[['#cameraTab','#cameraPane','Camera'],['#tagTab','#tagPane','AprilTags']]);
      const camera=byId('cameraPane');if(camera)camera.classList.add('sc-camera-grid');
      const settings=camera&&q(':scope > .card',camera);
      if(settings){
        const fields=el('div','sc-fields-two');const heading=q('h2',settings);heading.after(fields);
        for(const id of ['color','color_fps','depth','depth_fps']){
          const input=byId(id), label=q('label[for="'+id+'"]',settings);
          if(input)fields.append(move(el('div','sc-field'),label,input));
        }
      }
      const tags=byId('tagPane');if(tags){
        tags.classList.add('sc-unboxed');
        const tagLayout=q('.tag-layout',tags);if(tagLayout){
          tagLayout.classList.add('sc-camera-grid');
          const cols=qa(':scope > div',tagLayout);cols.forEach(n=>n.classList.add('sc-card'));
          // Geometry and robot placement are separate cards rather than one long column.
          const left=cols[0],marker=left&&qa('h3',left).find(n=>n.textContent.includes('Place the robot'));
          const pose=marker&&splitAt(left,marker,'Robot pose');
          if(pose){const holder=el('div','sc-stack');left.replaceWith(holder);move(holder,left,pose);pose.classList.add('sc-tag-pose');}
          if(cols[1])cols[1].classList.add('sc-tag-preview');
        }
      }
      group('#cameraPane',[['saveCameraYaml','Save YAML'],['publish','Publish']]);
      group('#cameraPane',[['save','Export JSON']]);
      group('#cameraPane',[['start','Start Sim']]);
      group('#tagPane',[['saveTagYaml','Save YAML'],['publishTags','Publish']]);
      group('#tagPane',[['startTag','Start Sim']]);
      group('#tagPane',[['distanceRun','Distance Sweep'],['headingRun','Heading Sweep'],['cancelSweep','Cancel']]);
      group(null,[['stop','Stop Sim']]);
      group(null,[['toggleGazeboGui','Gazebo']]);
      diagnostics([byId('labRuntimeLogs'),byId('gazeboGuiLogDetail')]);
    }else if(lab==='yolo'){
      const nav=q('main > .tabs');existingTabs(nav,[['#tabCamera','#cameraPane','Camera'],['#tabYolo','#yoloPane','Scene'],['#tabDataset','#datasetPane','Dataset'],['#tabTrain','#trainPane','Training'],['#tabCompare','#comparePane','Comparison']]);
      const controls=fromHeading('Lab controls',main);if(controls){
        const cfg=byId('configStatus');if(cfg)hero.append(cfg);
      }
      const throughput=fromHeading('Actual ROS camera throughput',main);
      if(throughput){
        const metrics=q('.metrics',throughput),bridge=byId('bridgeStatus');
        if(metrics){metrics.classList.add('sc-telemetry');afterHero.push(metrics);}
        if(bridge){bridge.hidden=true;hero.append(bridge);}
        throughput.remove();
        const cameraGrid=q('#cameraPane > .grid');if(cameraGrid)cameraGrid.classList.remove('grid');
      }
      const scene=byId('yoloPane'),spawn=byId('shuttleSpawnCard'),preview=byId('scenePosePreview');
      if(scene&&spawn&&preview){
        const [pose,rgb]=qa(':scope > .card',preview);
        const viewport=byId('robotPoseMap'),header=q('h2',pose),fields=q('.fields',pose);
        rename(header,'Robot positioner');pose.classList.add('sc-positioner','sc-robot-positioner');
        viewport.classList.add('sc-court-viewport');fields.classList.add('sc-pose-fields');
        const right=el('div','sc-positioner-controls');right.append(el('h3',null,'Current pose'));
        for(const child of Array.from(pose.children))if(child!==header&&child!==viewport)right.append(child);
        const spawnHeader=q('h2',spawn);
        rename(spawnHeader,'Shuttle distribution');
        spawn.classList.add('sc-shuttle-controls');
        // Keep the original control card connected: other lab code may retain
        // references to it, and the layout contract requires stable DOM identity.
        right.append(el('div','divider'),spawn);
        pose.append(move(el('div','sc-positioner-grid'),viewport,right));
        preview.classList.remove('grid');preview.classList.add('sc-stack');scene.prepend(preview);
      }
      ['datasetPane','trainPane'].forEach(id=>{const pane=byId(id);if(pane)qa(':scope > .grid',pane).forEach(n=>n.classList.add('sc-two'));});
      group('#cameraPane',[['saveCamera','Save YAML']]);
      group('#yoloPane',[['saveYolo','Save YAML']]);
      group('#datasetPane',[['saveDatasetSettings','Save Settings']]);
      group('#datasetPane',[['startDataset','Capture'],['cancelDataset','Cancel Capture'],['startInspect','Inspect'],['stopInspect','Cancel Inspect']]);
      group('#trainPane',[['saveTrainingSettings','Save Settings']]);
      group('#trainPane',[['startTraining','Train'],['stopTraining','Cancel']]);
      group('#comparePane',[['saveValidationSettings','Save Validation'],['saveLiveSettings','Save Live']]);
      group('#comparePane',[['compareValidate','Validate'],['compareStartLive','Start Compare'],['compareStop','Stop Compare']]);
      group(null,[['startScene','Start Sim'],['stopScene','Stop Sim']]);
      group(null,[['toggleGui','Gazebo']]);
      const logs=fromHeading('process diagnostics',main);if(logs)diagnostics([logs]);
      if(controls && !qa('[id]',controls).length)controls.remove();
    }else if(lab==='mesh'){
      const geometry=byId('geometry'),lighting=byId('lighting'),benchmark=byId('benchmark');
      const [inspection,frames]=qa(':scope > .grid > .panel',geometry);
      const [preset,workload]=qa(':scope > .grid > .panel',lighting);
      const [setup,telemetryCard]=qa(':scope > .grid > .panel',benchmark);
      const audit=q(':scope > .panel',geometry),result=q(':scope > .panel',benchmark);
      const metrics=byId('metrics');metrics.classList.add('sc-telemetry');afterHero.push(metrics);
      group(null,[['start-simulation','Start Sim'],['stop-simulation','Stop Sim'],['restart-simulation','Restart Sim']]);
      group(null,[[q('button[onclick*="/api/benchmark"]'),'Benchmark']]);
      group(null,[['save','Save YAML']]);
      group(null,[['toggleGazeboGui','Gazebo'],['rviz-toggle','RViz']]);
      const legacyStatusbar=q('body > footer.statusbar');
      const legacyNotice=byId('notice');
      if(legacyStatusbar){
        // Preserve the original notification node; the shared component moves
        // it into the canonical notice host after this layout adapter finishes.
        if(legacyNotice && legacyStatusbar.contains(legacyNotice)) legacyStatusbar.before(legacyNotice);
        legacyStatusbar.remove();
      }
      const connection=byId('connection');if(connection)headStatus.append(connection);
      qa('button[onclick="apply()"]',lighting).forEach(b=>b.remove());
      qa('button[onclick="apply()"]',benchmark).forEach(b=>b.remove());
      const notes=q('p.muted',telemetryCard);if(notes)setup.append(notes);
      const columns=grid('sc-mesh-columns',stack(inspection),stack(frames),stack(preset,workload),stack(setup,result));
      main.append(columns,audit);
      q('body > nav')?.remove();
      // Keep the original section nodes connected after moving their panels.
      // Shared layout contracts preserve the identity of every source ID;
      // these empty, hidden shells retain that contract without rendering the
      // old tab panes alongside the combined Mesh workspace.
      for(const section of [geometry,lighting,benchmark]){
        section.replaceChildren();
        section.classList.remove('active');
        section.hidden=true;
        section.setAttribute('aria-hidden','true');
        main.append(section);
      }
      const logs=fromHeading('Runtime logs');if(logs)diagnostics([logs]);
    }else if(lab==='performance'){
      const nav=q('.lab-head nav');existingTabs(nav,qa('button',nav).map(b=>[b,'#tab-'+b.dataset.tab,b.textContent]));
      const overview=byId('tab-overview');const metric=overview&&q(':scope > .metric-grid',overview);if(metric){metric.classList.add('sc-telemetry');afterHero.unshift(metric);}
      if(overview){
        const cards=qa(':scope > .panel',overview);const layout=grid('sc-two',cards[0],stack(cards[1],cards[2]));overview.prepend(layout);
      }
      const sync=byId('tab-synchronization');if(sync){const cards=qa(':scope > .panel',sync);if(cards[2]&&cards[3]){const row=grid('sc-two',cards[2],cards[3]);sync.append(row);}}
      group(null,[['start','Start Sim'],['stop','Stop Sim']]);
      group(null,[['bench-start','Benchmark'],['bench-cancel','Cancel']]);
      group(null,[['save','Save YAML']]);
      group(null,[['gazebo-toggle','Gazebo'],['rviz-toggle','RViz']]);
      // Keep simulation lifecycle out of the experiment slot. The shared
      // component reads this native source into the masthead Infrastructure badge.
      const simulationState=byId('top-status');if(simulationState)headStatus.append(simulationState);
      const connection=byId('connection');if(connection)headStatus.append(connection);
      const logs=q('.runtime-logs');if(logs)diagnostics([logs]);
    }
    // Place common telemetry and navigation before the work area, in a stable order.
    let anchor=hero;for(const n of afterHero){if(n){anchor.after(n);anchor=n;}}
    const speed=byId('lab-rtf-control');if(speed){speed.classList.add('sc-speed');speed.style.cssText='';hero.before(speed);}
    // Preserve any remaining live header fields, then discard decorative old branding.
    if(oldHeader){
      qa('[id]',oldHeader).filter(n=>!n.parentElement.closest('[id]')).forEach(n=>headStatus.append(n));
      if(!qa('[id]',oldHeader).length)oldHeader.remove();
    }
    const oldHero=q('.hero',main);if(oldHero&&!qa('[id]',oldHero).length)oldHero.remove();
    if(lab==='camera'){qa(':scope > p.hint',main).filter(n=>!n.id).forEach(n=>n.remove());}
    // Empty original button rows and layout wrappers should not create visual gaps.
    qa('.buttons,.buttonrow,.button-row,.actions,.statusbar,.statusline',main).filter(n=>!n.id && !n.children.length && !n.textContent.trim()).forEach(n=>n.remove());
    qa('body > .wrap,body > .shell,body > .sc-shell').filter(n=>n!==main && !n.children.length).forEach(n=>n.remove());
    qa('.panel,.card',main).forEach(n=>n.classList.add('sc-card'));
    qa('.sc-card h2,.sc-card h3',main).forEach(n=>{
      if(!n.querySelector('[id]'))rename(n,n.textContent.trim().replace(/^\d+\s*[\u00b7.]\s*/,''));
    });
    qa('table',main).forEach(table=>{
      if(!table.parentElement.matches('.scroll,.table-wrap,.sc-table-wrap,#geometryRows,#jointRows')){
        const wrap=el('div','sc-table-wrap');table.replaceWith(wrap);wrap.append(table);
      }
    });
    qa('.sc-actionbar button').forEach(b=>{b.type='button';});
    // Keep the original GUI toggle handler while displaying Nav2's compact label.
    ['toggleGazeboGui','toggleGui'].forEach(id=>{
      const b=byId(id);if(!b)return;
      const syncLabel=()=>{
        const text=b.textContent.trim();
        if(/^(Open|Close) Gazebo/i.test(text)){
          b.title=text;b.setAttribute('aria-label',text);
          b.setAttribute('aria-pressed',String(/^Close/.test(text)));b.textContent='Gazebo';
        }
      };
      new MutationObserver(syncLabel).observe(b,{childList:true,characterData:true,subtree:true});syncLabel();
    });
    const activePane = selector => {const p=q(selector);return !!p&&!p.hidden&&getComputedStyle(p).display!=='none';};
    let queued=false;
    function refresh(){
      if(queued)return;queued=true;
      requestAnimationFrame(()=>{
        queued=false;
        paneGroups.forEach(g=>{g.hidden=!activePane(g.dataset.scPane);});
        nativeTabs.forEach(nav=>qa('button[role="tab"]',nav).forEach(b=>{
          const active=activePane('#'+b.getAttribute('aria-controls'));
          b.setAttribute('aria-selected',String(active));b.tabIndex=active?0:-1;
        }));
        document.documentElement.style.setProperty('--sc-footer-height',Math.ceil(footer.getBoundingClientRect().height)+'px');
        window.dispatchEvent(new Event('resize'));
      });
    }
    nativeTabs.forEach(nav=>{
      nav.addEventListener('click',refresh);
      nav.addEventListener('keydown',e=>{
        if(!['ArrowLeft','ArrowRight','Home','End'].includes(e.key))return;
        const buttons=qa('button[role="tab"]',nav),i=buttons.indexOf(document.activeElement);if(i<0)return;
        e.preventDefault();const j=e.key==='Home'?0:e.key==='End'?buttons.length-1:(i+(e.key==='ArrowLeft'?-1:1)+buttons.length)%buttons.length;
        buttons[j].click();buttons[j].focus();
      });
      qa('button[aria-controls]',nav).forEach(b=>{const pane=byId(b.getAttribute('aria-controls'));if(pane)new MutationObserver(refresh).observe(pane,{attributes:true,attributeFilter:['hidden','class','style']});});
    });
    if(window.ResizeObserver)new ResizeObserver(()=>{
      document.documentElement.style.setProperty('--sc-footer-height',Math.ceil(footer.getBoundingClientRect().height)+'px');
    }).observe(footer);
    // Protect control identity across future markup changes.
    const missing=[...originalIds].filter(([id,node])=>!node.isConnected);
    if(missing.length)console.error('SCROBOT layout detached original controls:',missing.map(([id])=>id));
    document.dispatchEvent(new CustomEvent('scrobot:layout-ready',{detail:{lab,missingIds:missing.map(([id])=>id)}}));
    refresh();
  }
  if(document.readyState==='loading')document.addEventListener('DOMContentLoaded',init,{once:true});else init();
})();
