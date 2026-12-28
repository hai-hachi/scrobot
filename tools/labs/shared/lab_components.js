/* SCROBOT Laboratory shared interface controls.
 * Presentation only: existing run, ROS, viewer, publish and recorder handlers
 * remain with their owning lab. No HTTP writes are performed here.
 */
(() => {
  'use strict';
  if (window.__scrobotComponentsInstalled) return;
  window.__scrobotComponentsInstalled = true;
  // Shared message containers are opt-in per lab; domain status remains lab-owned.
  const messagePrototype = ['performance', 'shared'].includes(document.body?.dataset.scMessagePrototype);
  const gridInfrastructure = messagePrototype && document.body?.dataset.scInfrastructureCard === 'grid';
  if (messagePrototype) {
    const pendingNotificationQueue = Array.isArray(window.__scPendingNotifications)
      ? window.__scPendingNotifications : [];
    window.__scPendingNotifications = pendingNotificationQueue;
    const pendingInfrastructureQueue = Array.isArray(window.__scPendingInfrastructure)
      ? window.__scPendingInfrastructure : [];
    window.__scPendingInfrastructure = pendingInfrastructureQueue;
    window.SCROBOT = window.SCROBOT || {};
    // Deferred app scripts can report before DOMContentLoaded creates the hosts.
    window.SCROBOT.notify = (message, severity = 'info', options = {}) => {
      const text = String(message ?? '').trim();
      if (text) pendingNotificationQueue.push({message: text, severity, options});
    };
    window.SCROBOT.setInfrastructureMessage = (key, message, severity = 'warning') => {
      const id = String(key || '').trim();
      if (id) pendingInfrastructureQueue.push({
        key: id, message: String(message ?? '').trim(), severity
      });
    };
    window.SCROBOT.clearInfrastructureMessage = key => {
      const id = String(key || '').trim();
      if (id) pendingInfrastructureQueue.push({key: id, clear: true});
    };
  }
  const q = (s, root = document) => root.querySelector(s);
  const qa = (s, root = document) => Array.from(root.querySelectorAll(s));
  const create = (tag, className, label) => {
    const node = document.createElement(tag);
    if (className) node.className = className;
    if (label !== undefined) node.textContent = label;
    return node;
  };
  const key = 'scrobot.lab.descriptions.v1';
  let showDescriptions = false;
  try {showDescriptions = window.localStorage.getItem(key) === 'true';} catch (_) {}

  function descriptions() {
    const hero = q('.sc-hero, .sc-content > .hero, .hero');
    if (!hero) return;
    let check = q('.sc-description-toggle input', hero);
    if (!check) {
      const title = q('h1', hero);
      if (!title) return;
      const row = create('div', 'sc-lab-title-row');
      title.parentElement.insertBefore(row, title);
      row.append(title);
      const control = create('label', 'sc-description-toggle');
      check = create('input');
      check.type = 'checkbox'; check.checked = showDescriptions;
      check.id = 'sc-description-visible'; check.setAttribute('role','switch');
      control.append(check, document.createTextNode(' Description'));
      row.append(control);
    }

    const rpp = q('#rpp-description');
    if (rpp) {
      const original = rpp.closest('label');
      if (original) original.classList.add('sc-original-description-toggle');
    }

    // Descriptions are explicit explanatory paragraphs. Status, validation,
    // warnings, telemetry detail and field help are not inferred as descriptions.
    const selector = '.sc-description,.phase-description,.rpp-desc,.rpp-field-description';
    const paragraphizeDescription = node => {
      let paragraph = node;
      if (node.tagName.toLowerCase() !== 'p') {
        paragraph = document.createElement('p');
        Array.from(node.attributes).forEach(attribute =>
          paragraph.setAttribute(attribute.name, attribute.value));
        while (node.firstChild) paragraph.append(node.firstChild);
        node.replaceWith(paragraph);
      }
      paragraph.classList.add('sc-description');
      paragraph.dataset.scDescription = '1';
    };
    const mark = root => qa(selector, root).forEach(paragraphizeDescription);
    const work = q('main') || document.body;
    mark(work);
new MutationObserver(() => mark(work)).observe(work,{childList:true,subtree:true});

    const apply = () => {
      document.documentElement.dataset.scDescriptions = check.checked ? 'shown' : 'hidden';
      if (rpp && rpp.checked !== check.checked) {
        rpp.checked = check.checked;
        rpp.dispatchEvent(new Event('change', {bubbles:true}));
      }
      try {window.localStorage.setItem(key, String(check.checked));} catch (_) {}
    };
    if (check.dataset.scDescriptionBound !== '1') {
      check.addEventListener('change', apply);
      check.dataset.scDescriptionBound = '1';
    }
    apply();
    if (rpp) {
      const editor = q('#card-rpp');
      if (editor) new MutationObserver(() => mark(editor))
        .observe(editor, {childList:true,subtree:true});
    }
  }
  const actionGroup = button => {
    const id = (button.id || '').toLowerCase(), text = (button.textContent || '').trim().toLowerCase();
    const key = id + ' ' + text;
    if (['session','experiment','config','viewers','other'].includes(button.dataset.scActionGroup)) return button.dataset.scActionGroup;
    if (/^(?:open |close |toggle )?(?:gazebo|rviz)(?: gui)?$/.test(text) || /toggle(gui|gazebo)|(?:gazebo|gz|rviz)-toggle/.test(id)) return 'viewers';
    if (/^(?:save result|save report|save frame|save benchmark|export|download|delete|refresh|review|inspect|rename|import |restore .*data|clear(?: all)?$|add (?:cube|cylinder))/.test(text) ||
        /export|download|delete|refresh|history|audit|review|rename|observer|monitor/.test(id)) return 'other';
    if (/run|batch|bench|cancel|abort|capture|train|validat|sweep|comparison|inspection/.test(key)) return 'experiment';
    if (/publish|save|load|apply(?! robot pose)|reset .*parameters|reset-(?:shared|rpp|smc)|rtf-cap|preset|config/.test(key)) return 'config';
    if (/start|stop|restart|respawn/.test(key)) return 'session';
    return 'other';
  };
  function actionBar() {
    const container = q('.sc-actionbar .sc-action-groups, .sc-actionbar .actions');
    if (!container || container.dataset.scOrganized) return;
    container.dataset.scOrganized = 'true';
    const original = Array.from(container.children);
    const grouped = new Map(['session','experiment','config','viewers','other'].map(x=>[x,create('div','sc-action-cluster')]));
    grouped.forEach((node,name) => node.dataset.scGroup=name);
    for (const node of original) {
      if (node.matches('button')) grouped.get(actionGroup(node)).append(node);
      else if (node.matches('.sc-action-group')) {
        // Pane-bound groups must remain intact so the native layout can show
        // the right actions for the selected experiment tab.
        if (node.dataset.scPane) {
          const names=new Set(qa('button',node).map(actionGroup));
          grouped.get(names.size===1 ? names.values().next().value : 'other').append(node);
        } else {
          for (const button of Array.from(node.children)) {
            if (button.matches('button')) grouped.get(actionGroup(button)).append(button);
            else grouped.get('other').append(button);
          }
          node.remove();
        }
      } else if (node.querySelector('button[id*="publish"]')) grouped.get('config').append(node);
      else grouped.get('other').append(node);
    }
    const rank=button=>{const n=button.dataset.scActionOrder;if(n!==undefined && Number.isFinite(Number(n)))return Number(n);const t=button.textContent.trim().toLowerCase();return /^(start|run|load|gazebo|open gazebo)/.test(t)?10:/^(stop|cancel|abort|save|close gazebo)/.test(t)?20:/^(reset|publish|rviz|open rviz|close rviz)/.test(t)?30:40;};
    grouped.forEach(cluster=>{const nodes=Array.from(cluster.children);if(nodes.every(n=>n.matches('button')))nodes.sort((a,b)=>rank(a)-rank(b)).forEach(n=>cluster.append(n));});
    container.replaceChildren(...Array.from(grouped.values()).filter(x=>x.childNodes.length));
    const syncClusters=()=>{for(const cluster of container.children){if(cluster.classList.contains('sc-action-cluster')){const hidden=!Array.from(cluster.children).some(n=>!n.hidden && n.style.display!=='none' && (n.matches('button')||n.querySelector('button:not([hidden])')));if(cluster.hidden!==hidden)cluster.hidden=hidden;}}};
    new MutationObserver(syncClusters).observe(container,{subtree:true,attributes:true,attributeFilter:['hidden','style']});
    syncClusters();
    qa('button',container).forEach(button => {
      if (/^(gazebo|rviz)$/i.test(button.textContent.trim()) && button.hasAttribute('aria-pressed')) {
        button.classList.add('sc-viewer-toggle');
      }
    });
  }

  const logSelector = '.sc-diagnostics,.run-diagnostics .lab-logs,.lab-logs,.runtime-logs,#logs-view';
  function logs() {
    // Nested native log groups belong to their outer inspector.
    qa(logSelector).filter(panel => !panel.parentElement?.closest(logSelector)).forEach(installLogInspector);
  }
  function installLogInspector(panel) {
    if (!panel || q('.sc-log-controls',panel)) return;
    const logs = qa('pre',panel).filter(pre => !pre.closest('.sc-log-controls'));
    if (!logs.length) return;
    panel.classList.add('sc-standard-diagnostics');
    const summary=q(':scope > summary',panel);
    if (summary) summary.textContent = 'Diagnostics';
    const toolbar=create('div','sc-log-controls');
    const chooser=create('select'); chooser.setAttribute('aria-label','Log source');
    logs.forEach((pre,i) => {
      const source=pre.closest('details');
      const label=(source && q(':scope > summary',source)?.textContent.trim()) || pre.id || 'Log '+(i+1);
      const opt=create('option','',label); opt.value=String(i);chooser.append(opt);
    });
    const search=create('input');search.type='search';search.placeholder='Filter log lines';search.setAttribute('aria-label','Filter log lines');
    const paused=create('button','sc-log-pause','Pause');paused.type='button';paused.setAttribute('aria-pressed','false');
    const copy=create('button','','Copy');copy.type='button';
    const exportBtn=create('button','','Export');exportBtn.type='button';
    const count=create('small','sc-log-match','');
    toolbar.append(chooser,search,paused,copy,exportBtn,count);
    const preview=create('pre','sc-log-preview','');preview.tabIndex=0;
    const body=create('div','sc-log-inspector');body.append(toolbar,preview);
    if (summary) summary.after(body);else panel.prepend(body);
    const snapshot = () => logs[Number(chooser.value) || 0]?.textContent || '';
    let pausedText = '', isPaused = false, previous=null;
    const render = () => {
      if (panel.matches('details:not([open])')) return;
      const raw=isPaused?pausedText:snapshot();
      const term=search.value.trim().toLowerCase();
      if (raw===previous && preview.dataset.filter===term) return;
      previous=raw;preview.dataset.filter=term;
      if (term) {
        const matching=raw.split('\n').filter(line=>line.toLowerCase().includes(term));
        preview.textContent=matching.join('\n') || 'No matching log lines.';
        count.textContent=matching.length+' matching lines';
      } else {preview.textContent=raw || 'No log output yet.';count.textContent=raw ? raw.split('\n').length+' lines' : '';}
    };
    chooser.addEventListener('change',()=>{previous=null;if(isPaused)pausedText=snapshot();render();});
    search.addEventListener('input',render);
    paused.addEventListener('click',()=>{isPaused=!isPaused;if(isPaused)pausedText=snapshot();paused.textContent=isPaused?'Resume':'Pause';paused.setAttribute('aria-pressed',String(isPaused));previous=null;render();});
    copy.addEventListener('click',()=>{
      const value=isPaused?pausedText:snapshot();
      if(navigator.clipboard?.writeText) navigator.clipboard.writeText(value).catch(()=>{});
      else {const selection=document.createRange();selection.selectNodeContents(preview);window.getSelection().removeAllRanges();window.getSelection().addRange(selection);}
    });
    exportBtn.addEventListener('click',()=>{
      const source=chooser.selectedOptions[0]?.textContent || 'log';
      const value=isPaused?pausedText:snapshot();
      const url=URL.createObjectURL(new Blob([value],{type:'text/plain;charset=utf-8'}));
      const a=create('a');a.href=url;a.download='scrobot-'+source.toLowerCase().replace(/[^a-z0-9]+/g,'-')+'.log';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
    });
    panel.classList.add('sc-log-native-collapsed');
    // Mirror only: existing log elements remain alive for native subscribers.
    if(panel.tagName==='DETAILS')panel.addEventListener('toggle',render);
    render();
    const timer=window.setInterval(()=>{
      if(!body.isConnected){clearInterval(timer);return;}
      if(!isPaused && !document.hidden)render();
    },800);
  }

  function topics() {
    qa('table',document).filter(table => {
      const headers=qa('thead th',table).map(n=>n.textContent.trim().toLowerCase());
      return headers.length>=3 && headers.some(x=>/topic|stream/.test(x)) && headers.some(x=>/hz/.test(x));
    }).forEach((table,i)=>{
      if(table.dataset.scTopics) return;
      table.dataset.scTopics='true';table.classList.add('sc-topic-table');
      const headings=qa('thead th',table).map(n=>n.textContent.trim());
      const advanced=headings.map((s,i) => /jitter|header|unique|offset|gap|repeats|qos|frame/i.test(s)?i:-1).filter(i=>i>=0);
      const wrap=table.closest('.table-wrap,.sc-table-wrap,.scroll')||table.parentElement;
      const controls=create('div','sc-topic-controls');
      const caption=create('span','sc-topic-caption','Topic rates · simulated and wall time are distinct');
      controls.append(caption);
      const check=create('input');check.type='checkbox';check.id='sc-topic-advanced-'+i;
      const label=create('label','sc-topic-advanced-toggle');label.append(check,document.createTextNode(' Advanced'));
      if(advanced.length) controls.append(label);
      wrap.before(controls);
      const tbody=table.tBodies[0];
      let busy=false;
      const format=()=>{
        if(busy)return;busy=true;
        const rows=qa('tr',table);
        rows.forEach(row=>{
          if(row.cells.length===1 && row.cells[0].colSpan>1)return;
          Array.from(row.cells).forEach((cell,index)=>{
            if(advanced.includes(index)){
              const hidden=!check.checked;
              if(cell.hidden!==hidden)cell.hidden=hidden;
              cell.classList.toggle('sc-topic-advanced-cell',true);
            }
          });
        });
        busy=false;
      };
      check.addEventListener('change',format);
      format();
      if(tbody) new MutationObserver(format).observe(tbody,{childList:true,subtree:false});
    });
  }

  function plotTools() {
    qa('canvas.plot,canvas[aria-label*="trajectory" i],canvas[aria-label*="plot" i],canvas[aria-label*="error" i]',document).forEach((canvas,i)=>{
      if(canvas.dataset.scPlotControls)return;
      canvas.dataset.scPlotControls='true';
      const tools=create('div','sc-plot-tools');
      const expand=create('button','','Expand');expand.type='button';expand.title='Fullscreen plot';
      expand.addEventListener('click',()=>{if(document.fullscreenElement)document.exitFullscreen?.();else (canvas.closest('.sc-card,.panel')||canvas).requestFullscreen?.().catch(()=>{});});
      const exportBtn=create('button','','PNG');exportBtn.type='button';exportBtn.title='Export current plot as PNG';
      exportBtn.addEventListener('click',()=>{try{const a=create('a');a.download='scrobot-plot-'+(canvas.id||i)+'.png';a.href=canvas.toDataURL('image/png');a.click();}catch(_){}});
      tools.append(expand,exportBtn);
      canvas.before(tools);
    });
  }
  // Semantic hooks shared by native Nav2/Hub pages and standalone layouts.
  // Do not move or recreate native headers, cards, or action controls here.
  function shellRoles() {
    const roles = [
      ['brand', '.sc-brand, .sidebar > header'],
      ['actionbar', '.sc-actionbar'],
      ['toolbar', '.sc-hub-toolbar'],
      ['card', 'main .sc-card, main .panel, main .card'],
    ];
    for (const [role, selector] of roles) {
      qa(selector).forEach(node => {node.dataset.scComponent = role;});
    }
  }
  function cardContract() {
    qa('[data-sc-component="card"]').forEach(card=>{
      const header=Array.from(card.children).find(n=>n.matches('h2,.paneltitle,.panel-head,.between')&&(n.matches('h2')||n.querySelector('h2')));
      if(header)header.dataset.scCardHeader='';
      Array.from(card.children).filter(n=>n.matches('h3')&&n!==header?.nextElementSibling&&!n.previousElementSibling?.matches('.divider,hr')).forEach(n=>n.dataset.scSubheader='');
    });
    qa('main .grid-two,main .grid').filter(n=>n.children.length===2&&Array.from(n.children).every(child=>child.matches('.panel,.card,.sc-card'))).forEach(n=>n.dataset.scGrid='12');
    qa('.sc-robot-positioner').forEach(n=>n.classList.add('sc-positioner'));
  }
  function tabContract() {
    qa('.sc-section-tabs,.section-tabs,.tabs,[role="tablist"]', document).forEach(group => {
      if (group.matches('.sc-masthead-nav') || group.closest('.sc-masthead')) return;
      group.dataset.scComponent = 'section-tabs';
      qa(':scope > button,:scope > a,:scope > [role="tab"]', group).forEach(tab => {
        tab.dataset.scComponent = 'section-tab';
        if (!tab.hasAttribute('aria-selected')) {
          tab.setAttribute('aria-selected', String(tab.classList.contains('active')));
        }
      });
    });
  }

  function fieldContract() {
    qa('main .field,main .control,main .sc-field,main .triplet,main .quad', document)
      .forEach(field => { field.dataset.scComponent = 'field'; });
  }

  function tableContract() {
    qa('main table', document).forEach(table => {
      table.dataset.scComponent = 'table';
      const wrapper = table.closest('.table-wrap,.sc-table-wrap,.scroll');
      if (wrapper) wrapper.dataset.scComponent = 'table-wrap';
    });
  }

  function notificationContract() {
    const main = q('main.sc-content,main', document);
    if (!main) return;

    // One Nav2-style notice slot per page. Keep its original ID so existing
    // lab adapters remain compatible, but own its placement and presentation.
    let host = q(':scope > .sc-notice-host', main);
    if (!host) {
      host = create('div', 'sc-notice-host');
      host.id = 'sc-notice-host';
      const anchor = q(':scope > .topline', main) ||
        q(':scope > .sc-hero, :scope > .hero', main);
      if (anchor) anchor.after(host);
      else main.prepend(host);
    }

    host.setAttribute('role', 'region');
    host.setAttribute('aria-label', 'Notifications');

    let notice = q('#notice');
    if (!notice) {
      notice = create('div', 'notice sc-notice');
      notice.id = 'notice';
      host.append(notice);
    } else {
      if (notice.tagName.toLowerCase() !== 'div') notice = elementAs(notice, 'div');
      if (notice.parentElement !== host) host.replaceChildren(notice);
    }
    notice.classList.add('notice', 'sc-notice');
    notice.dataset.scComponent = 'notice';
    notice.setAttribute('aria-atomic', 'true');
    if (!notice.hasAttribute('role')) notice.setAttribute('role', 'status');
    if (!notice.hasAttribute('aria-live')) notice.setAttribute('aria-live', 'polite');
    if (!notice.textContent.trim()) notice.hidden = true;
    host.hidden = notice.hidden;

    let sequence = 0;
    let timer = null;
    const infrastructureState = new Map();
    const infrastructureServices = new Map();
    const stateLabels = {
      ready:'Ready', running:'Running', pending:'Waiting',
      warning:'Degraded', failed:'Failed', stopped:'Stopped', unknown:'Unknown'
    };
    const normalizeInfrastructureState = value => {
      const state=String(value||'unknown').toLowerCase();
      return Object.prototype.hasOwnProperty.call(stateLabels,state)?state:'unknown';
    };
    const connectionSnapshot = () => {
      const state=window.__scConnection;
      const kind=state?.kind || (state?.ok===true?'connected':state?.ok===false?'transport-error':'pending');
      if(kind==='connected')return {state:'ready',label:'Connected',detail:''};
      if(kind==='http-error')return {state:'warning',label:'API error',detail:String(state?.message||'The backend returned an unsuccessful status response.')};
      if(kind==='transport-error')return {state:'failed',label:'Disconnected',detail:String(state?.message||'No response from the lab server.')};
      return {state:'pending',label:'Connecting…',detail:''};
    };
    const infrastructureOverall = () => {
      const states=Array.from(infrastructureServices.values(),item=>item.state);
      states.push(connectionSnapshot().state);
      for(const entry of infrastructureState.values()){
        states.push(entry.severity==='error'?'failed':entry.severity==='warning'?'warning':entry.severity==='success'?'ready':'unknown');
      }
      if(states.includes('failed'))return 'failed';
      if(states.includes('warning'))return 'warning';
      if(states.includes('pending'))return 'pending';
      if(states.includes('stopped'))return 'stopped';
      if(states.some(state=>state==='running'))return 'running';
      if(states.length&&states.every(state=>state==='unknown'))return 'unknown';
      return 'ready';
    };
    const renderInfrastructureCard = () => {
      if(!gridInfrastructure)return;
      const panel=q('.sc-infrastructure-card',main);
      if(!panel)return;
      const grid=q('.sc-infrastructure-grid',panel);
      if(grid){
        grid.replaceChildren();
        const connection=connectionSnapshot();
        const items=[{
          key:'backend',label:'Backend',state:connection.state,
          value:connection.label,detail:connection.detail
        },...Array.from(infrastructureServices.values())];
        for(const item of items){
          const tile=create('div','sc-infrastructure-item');
          tile.dataset.state=item.state;
          tile.dataset.scInfrastructureService=item.key;
          const label=create('span','sc-status-label',item.label);
          const value=create('strong','sc-infrastructure-value',item.value||stateLabels[item.state]);
          tile.append(label,value);
          if(item.detail){
            const detail=create('span','sc-infrastructure-detail',item.detail);
            tile.append(detail);
          }
          grid.append(tile);
        }
      }
      const overall=infrastructureOverall();
      const chip=q('.sc-state-chip',panel);
      if(chip){
        chip.dataset.state=overall;
        chip.textContent=stateLabels[overall]||'Unknown';
      }
      const empty=q('.sc-infrastructure-empty',panel);
      if(empty)empty.hidden=infrastructureServices.size>0||infrastructureState.size>0;
      window.dispatchEvent(new CustomEvent('scrobot:infrastructure-change'));
    };
    window.SCROBOT = window.SCROBOT || {};
    window.SCROBOT.reportConnection = (kind, message = '') => {
      const connected = kind === 'connected';
      window.__scConnection = {
        ok: connected, kind, message: String(message || '')
      };
      window.dispatchEvent(new Event('scrobot:connection'));
    };
    const renderInfrastructureMessages = () => {
      const area = q('.sc-status-messages', main);
      if (!area) return;
      const existing = new Map(qa('[data-sc-infrastructure-key]', area).map(node =>
        [node.dataset.scInfrastructureKey, node]));
      for (const [key, entry] of infrastructureState) {
        let node = existing.get(key);
        if (!entry.message) { if (node) node.remove(); continue; }
        if (!node) {
          node = create('div', 'sc-status-message sc-infrastructure-message');
          node.dataset.scInfrastructureKey = key;
          if (messagePrototype) {
            node.append(create('strong', 'sc-infrastructure-label'),
              create('span', 'sc-infrastructure-detail'));
          }
          node.setAttribute('role', 'status');
          node.setAttribute('aria-live', 'polite');
          area.append(node);
        }
        if (messagePrototype) {
          const label = q(':scope > .sc-infrastructure-label', node);
          const detail = q(':scope > .sc-infrastructure-detail', node);
          const readableKey = key
            .replace(/([a-z0-9])([A-Z])/g, '$1 $2')
            .replace(/[-_]+/g, ' ')
            .replace(/\b\w/g, value => value.toUpperCase());
          label.textContent = readableKey;
          detail.textContent = entry.message;
        } else {
          node.textContent = entry.message;
        }
        node.dataset.scState = entry.severity === 'error' ? 'failure' : entry.severity;
        node.setAttribute('role', entry.severity === 'error' ? 'alert' : 'status');
        node.setAttribute('aria-live', entry.severity === 'error' ? 'assertive' : 'polite');
        node.classList.toggle('sc-infrastructure-warning', entry.severity === 'warning');
        node.classList.toggle('sc-infrastructure-error', entry.severity === 'error');
        existing.delete(key);
      }
      for (const node of existing.values()) node.remove();
      const empty = q('.sc-infrastructure-empty', main);
      if (empty) empty.hidden = gridInfrastructure
        ? infrastructureServices.size>0 || infrastructureState.size>0
        : Array.from(area.children).some(node => !node.hidden && Boolean(node.textContent.trim()));
      window.SCROBOT?.applyInfrastructureConnectionState?.(
        ['transport-error','http-error'].includes(window.__scConnection?.kind)
      );
      renderInfrastructureCard();
    };
    window.SCROBOT.setInfrastructureServices = items => {
      if(!Array.isArray(items))return;
      const next=new Map();
      for(const item of items){
        if(!item||!String(item.key||'').trim()||!String(item.label||'').trim())continue;
        const state=normalizeInfrastructureState(item.state);
        next.set(String(item.key),{
          key:String(item.key),label:String(item.label),state,
          value:String(item.value||stateLabels[state]),
          detail:String(item.detail||'').trim()
        });
      }
      infrastructureServices.clear();
      for(const [key,item] of next)infrastructureServices.set(key,item);
      renderInfrastructureCard();
    };
    window.SCROBOT.setInfrastructureService = (key,label,state,detail='') => {
      const id=String(key||'').trim();
      if(!id||!String(label||'').trim())return;
      const normalized=normalizeInfrastructureState(state);
      infrastructureServices.set(id,{
        key:id,label:String(label),state:normalized,
        value:stateLabels[normalized],detail:String(detail||'').trim()
      });
      renderInfrastructureCard();
    };
    window.SCROBOT.clearInfrastructureService = key => {
      infrastructureServices.delete(String(key||''));
      renderInfrastructureCard();
    };
    window.SCROBOT.getInfrastructureSummary = () => {
      const state=infrastructureOverall();
      return {state,label:stateLabels[state]||'Unknown'};
    };
    window.SCROBOT.setInfrastructureMessage = (key, message, severity = 'warning') => {
      const id = String(key || '').trim();
      if (!id) return;
      const text = String(message ?? '').trim();
      if (!text) infrastructureState.delete(id);
      else infrastructureState.set(id, {
        message: text,
        severity: ['warning', 'error', 'success'].includes(String(severity).toLowerCase())
          ? String(severity).toLowerCase() : 'warning'
      });
      renderInfrastructureMessages();
    };
    window.SCROBOT.clearInfrastructureMessage = key => {
      infrastructureState.delete(String(key || ''));
      renderInfrastructureMessages();
    };
    const offlineVisibility = new WeakMap();
    window.SCROBOT.applyInfrastructureConnectionState = offline => {
      if(gridInfrastructure){
        renderInfrastructureCard();
        return;
      }
      const area = q('.sc-status-messages', main);
      if (!area) return;
      Array.from(area.children).filter(node => node.id !== 'sc-connection-message').forEach(node => {
        if (offline) {
          if (!offlineVisibility.has(node)) offlineVisibility.set(node, node.hidden);
          node.hidden = true;
        } else if (offlineVisibility.has(node)) {
          node.hidden = offlineVisibility.get(node);
          offlineVisibility.delete(node);
        }
      });
    };
    window.SCROBOT.syncInfrastructureMessages = renderInfrastructureMessages;
    if(gridInfrastructure)window.addEventListener('scrobot:connection',renderInfrastructureCard);
    const queuedInfrastructure = messagePrototype && Array.isArray(window.__scPendingInfrastructure)
      ? window.__scPendingInfrastructure.splice(0) : [];
    queuedInfrastructure.forEach(item => {
      if (!item || !item.key) return;
      if (item.clear) window.SCROBOT.clearInfrastructureMessage(item.key);
      else window.SCROBOT.setInfrastructureMessage(item.key, item.message, item.severity);
    });
    window.SCROBOT.isTransportFailure = error => {
      const text = String(error?.message ?? error ?? '');
      return window.__scConnection?.kind === 'transport-error' &&
        /failed to fetch|networkerror|network request failed|load failed|err_connection_refused|err_network|local web service unavailable|lab service unavailable/i.test(text);
    };
    window.SCROBOT.notify = (message, severity = 'info', options = {}) => {
      const text = String(message ?? '').trim();
      if (!text) {
        notice.hidden = true;
        host.hidden = true;
        return;
      }
      // A rejected fetch belongs to Infrastructure, where the connection
      // monitor reports it. Do not echo the same transport failure here.
      if (window.SCROBOT.isTransportFailure(text)) return;
      const level = severity === true ? 'error' :
        ['success', 'warning', 'error'].includes(String(severity).toLowerCase())
          ? String(severity).toLowerCase() : 'info';
      if (!notice.hidden && notice.textContent === text &&
          notice.dataset.scState === (level === 'error' ? 'failure' : level)) return;
      notice.textContent = text;
      notice.classList.toggle('error', level === 'error');
      notice.classList.toggle('warning', level === 'warning');
      notice.classList.toggle('success', level === 'success');
      notice.dataset.scState = level === 'error' ? 'failure' : level;
      notice.setAttribute('role', level === 'error' || level === 'warning' ? 'alert' : 'status');
      notice.setAttribute('aria-live', level === 'error' ? 'assertive' : 'polite');
      notice.hidden = false;
      host.hidden = false;

      if (timer !== null) window.clearTimeout(timer);
      const current = ++sequence;
      const requested = Number(options.durationMs);
      const duration = Number.isFinite(requested) && requested >= 0
        ? requested : level === 'error' ? 0 : level === 'warning' ? 12000 : 6000;
      timer = duration > 0 ? window.setTimeout(() => {
        if (current === sequence) {
          notice.hidden = true;
          host.hidden = true;
        }
      }, duration) : null;
    };

    const pendingNotifications = Array.isArray(window.__scPendingNotifications)
      ? window.__scPendingNotifications.splice(0) : [];
    pendingNotifications.forEach(item => {
      if (item && item.message) window.SCROBOT.notify(item.message, item.severity || 'info', item.options || {});
    });
    // Other static notices keep their local position; only the canonical
    // #notice node is promoted into the shared notification region.
    qa('main .notice,main .alert,main [role="alert"]', document)
      .filter(node => node !== notice &&
        !node.closest('.sc-diagnostics,.sc-actionbar,.sc-notice-host'))
      .forEach(node => {
        node.dataset.scComponent = 'notice';
        if (node.classList.contains('error') || node.classList.contains('danger')) {
          node.dataset.scState = 'failure';
        } else if (node.classList.contains('warning')) {
          node.dataset.scState = 'warning';
        } else if (node.classList.contains('success')) {
          node.dataset.scState = 'success';
        }
      });
  }

  function elementAs(node, tagName) {
    if (node.tagName.toLowerCase() === tagName) return node;
    const replacement = document.createElement(tagName);
    Array.from(node.attributes).forEach(attribute =>
      replacement.setAttribute(attribute.name, attribute.value));
    while (node.firstChild) replacement.append(node.firstChild);
    node.replaceWith(replacement);
    return replacement;
  }

  function normalizeMeasurement(metric) {
    const children = Array.from(metric.children);
    const label = children.find(node =>
      node.matches('small,[data-sc-measurement-label],.metric-label,.stat-label'));
    const value = children.find(node =>
      node.matches('b,strong,[data-sc-measurement-value],.metric-value'));
    if (!label || !value || children.indexOf(label) > children.indexOf(value)) return;

    const remaining = children.filter(node => node !== label && node !== value);
    let detail;
    if (remaining.length === 1) {
      detail = elementAs(remaining[0], 'span');
    } else {
      detail = create('span');
      remaining.forEach(node => detail.append(node));
    }
    if (!detail) detail = create('span');

    const labelRow = elementAs(label, 'small');
    const valueRow = elementAs(value, 'strong');
    metric.replaceChildren(labelRow, valueRow, detail);
    metric.dataset.scMeasurementRows = 'label-value-detail';
  }

  function telemetry() {
    // Native lab polling remains authoritative; this only canonicalizes markup.
    qa('main .metrics, main .metric-grid, main .stats, main .sc-telemetry').forEach(group => {
      group.dataset.scComponent = 'telemetry';
      const normalize = () => {
        qa('.metric, .stat, .metric-card, .tile', group).forEach(metric => {
          metric.dataset.scComponent = 'measurement';
          const rows = Array.from(metric.children);
          if (rows.length === 3 &&
              rows[0].tagName === 'SMALL' &&
              rows[1].tagName === 'STRONG' &&
              rows[2].tagName === 'SPAN') {
            metric.dataset.scMeasurementRows = 'label-value-detail';
            return;
          }
          normalizeMeasurement(metric);
        });
      };
      normalize();
      new MutationObserver(normalize).observe(group,{childList:true,subtree:true});
    });
  }

  function courtViewports() {
    const viewBox = window.SCCourtMap?.VIEW_BOX || '40 45 680 340';
    qa('main svg#courtMap, main svg#courtmap, main svg#robotPoseMap').forEach(svg => {
      svg.setAttribute('viewBox', viewBox);
      svg.setAttribute('preserveAspectRatio', 'xMidYMid meet');
      svg.classList.add('sc-court-viewport');
    });
  }
  function masthead() {
    let head=q('.sc-masthead');
    if(!head){
      const original=q('.sidebar > header');
      if(!original)return;
      head=create('header','sc-masthead');
      const family=q('.sidebar > .label-upper');
      const name=family ? family.textContent.trim() : 'LAB HUB';
      original.className='sc-brand';
      const logo=q('.monogram',original);if(logo)logo.className='sc-monogram';
      // Move the brand contents, not the sidebar navigation.
      const brand=create('div','sc-brand');brand.append(...original.childNodes);
      original.remove();if(family)family.remove();
      head.append(brand,create('div','sc-family',name),create('div','sc-head-status'));
      document.body.prepend(head);
    }
    const family=q('.sc-family',head);
    const nav=q('.sidebar > nav');
    if(family && /^NAV2 LAB/i.test(family.textContent) && nav){
      family.textContent='NAV2 LAB';
      nav.classList.add('sc-masthead-nav');
      nav.setAttribute('aria-label','Nav2 labs');
      qa('a',nav).forEach(a=>{if(a.classList.contains('active'))a.setAttribute('aria-current','page');});
      family.after(nav);
      document.body.classList.add('sc-nav2-masthead');
    }
    const slot=q('.sc-head-status',head);
    if(!slot)return;
    // Existing runtime indicators remain available; connection has its own badge.
    const badge=create('span','sc-infrastructure-badge sc-status-badge sc-connection-badge','Connecting…');
    badge.setAttribute('role','status');badge.setAttribute('aria-live','polite');
    // Keep original status nodes alive for their native update handlers.
    const hero=q('.sc-hero, .sc-content > .hero, .hero');
    const messages=create('div',gridInfrastructure?'sc-infrastructure-messages sc-status-messages':'sc-infrastructure-status sc-status-messages');
    messages.setAttribute('aria-live','polite');
    let infrastructurePanel=null;
    let infrastructureEmpty=null;
    if(messagePrototype){
      infrastructurePanel=create('section',gridInfrastructure?'sc-infrastructure-card':'sc-infrastructure-panel');
      infrastructurePanel.dataset.scComponent='infrastructure';
      infrastructurePanel.setAttribute('aria-labelledby','sc-infrastructure-title');
      const infrastructureHeading=create('div',gridInfrastructure?'sc-infrastructure-header':'sc-infrastructure-heading');
      const infrastructureTitle=create('h2','sc-infrastructure-title','Infrastructure');
      infrastructureTitle.id='sc-infrastructure-title';
      if(gridInfrastructure){
        const infrastructureState=create('span','sc-state-chip','Waiting');
        infrastructureState.dataset.state='pending';
        infrastructureHeading.append(infrastructureTitle,infrastructureState);
        const infrastructureGrid=create('div','sc-infrastructure-grid');
        infrastructureEmpty=create('p','sc-infrastructure-empty','Waiting for lab runtime checks.');
        infrastructurePanel.append(infrastructureHeading,infrastructureGrid,messages,infrastructureEmpty);
      }else{
        const infrastructureCaption=create('span','sc-infrastructure-caption',
          'Backend · simulation · required services');
        infrastructureHeading.append(infrastructureTitle,infrastructureCaption);
        infrastructureEmpty=create('p','sc-infrastructure-empty',
          'No active infrastructure alerts reported.');
        infrastructurePanel.append(infrastructureHeading,messages,infrastructureEmpty);
      }
    }
    const updateInfrastructureEmpty=()=>{
      if(!infrastructureEmpty)return;
      if(gridInfrastructure){infrastructureEmpty.hidden=messages.children.length>0;return;}
      infrastructureEmpty.hidden=Array.from(messages.children).some(node =>
        !node.hidden && Boolean(node.textContent.trim()));
    };
    const runtimeBadges=[];
    const runtimeBadgeRefreshers=[];
    if(hero){
      if(infrastructurePanel)hero.append(infrastructurePanel);
      else hero.append(messages);
      const telemetry=hero.parentElement.querySelector(':scope > .sc-telemetry, :scope > .metrics, :scope > .metric-grid');
      if(telemetry)hero.after(telemetry);
      const rtf=document.getElementById('lab-rtf-control');
      if(rtf)hero.append(rtf);
      if(infrastructurePanel)hero.append(infrastructurePanel);
      else hero.append(messages);
      if(document.body.classList.contains('sc-mesh')){
        messages.classList.add('sc-infrastructure-status');
        const detail=create('div','sc-status-message sc-infrastructure-message');detail.id='mesh-infrastructure-detail';messages.append(detail);
        const sim=create('span','sc-status-badge sc-infrastructure-badge');sim.id='mesh-simulation-badge';slot.append(sim);runtimeBadges.push(sim);
        renderMeshInfrastructure();
      }
      const row=hero.querySelector('h1');if(row)hero.prepend(row);
    }
    window.SCROBOT?.syncInfrastructureMessages?.();
    const sources = {
      conn:'Simulation',readiness:'Controller',health:'Simulation',
      sceneStatus:'Scene','top-status':'Simulation','stack-state':'Simulation',
      'ros-state':'ROS','session-state':'Session'
    };
    function normalize(raw,label){
      const t=raw.toLowerCase();
      if(/not sourced/.test(t))return 'Not sourced';
      if(/fail|error|disconnect|exited|aborted/.test(t))return 'Failed';
      if(/not running|not started|no .*scene|start .*scene|start .*simulation|stopped|not generated/.test(t))return 'Stopped';
      if(/stopping/.test(t))return 'Stopping';
      if(/starting|loading|initializ/.test(t))return 'Starting';
      if(/waiting|connecting|unknown|checking/.test(t))return 'Waiting';
      if(/completed|finished|success/.test(t))return 'Ready';
      if(/idle|no session/.test(t))return 'Idle';
      if(/running|live|active/.test(t))return 'Running';
      if(/ready|online|sourced/.test(t))return label==='ROS'?'Sourced':'Ready';
      return 'Unknown';
    }
    const legacy = create('div','sc-status-sources');
    legacy.hidden=true;head.append(legacy);
    const makeBadge = (label, read) => {
      const item=create('span','sc-infrastructure-badge sc-status-badge sc-runtime-badge');
      slot.append(item);runtimeBadges.push(item);
      const refresh=()=>{
        const value=read();item.hidden=!value;
        if(!value)return;
        item.textContent=label ? label+': '+value : value;
        item.dataset.state=/fail|error|disconnect|exited/i.test(value)?'failed':
          /stopped|closed|not running|not opened|idle/i.test(value)?'stopped':
          /waiting|connecting|starting|stopping|unknown|not sourced/i.test(value)?'pending':
          /live|running|ready|open|sourced/i.test(value)?'ready':'stopped';
      };
      refresh();runtimeBadgeRefreshers.push(refresh);return refresh;
    };
    for(const [id,label] of Object.entries(sources)){
      const source=document.getElementById(id);if(!source)continue;
      if(gridInfrastructure){
        // Preserve legacy updater nodes without reclassifying arbitrary text as infrastructure.
        if(id!=='sceneStatus')legacy.append(source);
        continue;
      }
      if(hero && ['readiness','health','sceneStatus'].includes(id)){
        source.classList.add('sc-infrastructure-message','sc-status-message');messages.append(source);
      }else legacy.append(source);
      const refresh=makeBadge(label,()=>normalize(source.textContent.trim(),label));
      const refreshSource=()=>{refresh();updateInfrastructureEmpty();};
      new MutationObserver(refreshSource).observe(source,{childList:true,characterData:true,subtree:true});
    }
    updateInfrastructureEmpty();
    // Viewer-specific text stays beside its viewer control. It is not a
    // runtime failure unless the viewer process itself reports an error.
    const sidebarState=document.getElementById('sidebar-state');
    if(sidebarState)legacy.append(sidebarState);
    let connectionMessage=null,connectionLabel=null,connectionDetail=null;
    if(messagePrototype&&!gridInfrastructure){
      connectionMessage=create('div','sc-infrastructure-message sc-status-message');
      connectionMessage.id='sc-connection-message';
      connectionLabel=create('strong','sc-infrastructure-label','Backend');
      connectionDetail=create('span','sc-infrastructure-detail');
      connectionMessage.append(connectionLabel,connectionDetail);
      connectionMessage.hidden=true;if(hero)messages.append(connectionMessage);
    }
    for(const id of ['worldlabel','readyDot','stack-dot','sidebar-dot']){
      const source=document.getElementById(id);if(source)legacy.append(source);
    }
    for(const [label,ids] of (gridInfrastructure?[]:[['Gazebo GUI',['toggleGazeboGui','toggleGui','gazebo-toggle','gz-toggle']],['RViz',['rviz-toggle']]])){
      const button=ids.map(id=>document.getElementById(id)).find(Boolean);
      if(!button)continue;
      const refresh=makeBadge(label,()=>{
        const pressed=button.getAttribute('aria-pressed');
        if(pressed!==null)return pressed==='true'?'Open':'Closed';
        const text=button.textContent+' '+button.title;
        return /close/i.test(text)?'Open':/open/i.test(text)?'Closed':'Unknown';
      });
      new MutationObserver(refresh).observe(button,{attributes:true,childList:true,characterData:true,subtree:true});
    }
    slot.append(badge);
    const update=()=>{
      const state=window.__scConnection;
      const kind=state?.kind || (state?.ok===true?'connected':state?.ok===false?'transport-error':'pending');
      if(gridInfrastructure){
        const summary=window.SCROBOT?.getInfrastructureSummary?.()||{state:'pending',label:'Waiting'};
        badge.dataset.state=summary.state;
        badge.textContent='Infrastructure: '+summary.label;
        return;
      }
      badge.dataset.state=kind==='connected'?'ready':kind==='http-error'?'warning':kind==='pending'?'pending':'failed';
      badge.textContent=messagePrototype
        ?(kind==='connected'?'Backend: Connected':kind==='http-error'?'Backend: API error':kind==='pending'?'Backend: Connecting…':'Backend: Disconnected')
        :(kind==='connected'?'Connected':kind==='http-error'?'API error':kind==='pending'?'Connecting…':'Disconnected');
      const connectionText=kind==='transport-error'
        ?'Backend unreachable · '+(state.message||'No response from the lab server.')
        :kind==='http-error'?'Backend responded with '+(state.message||'an HTTP error')+'. Live status is unavailable.':'';
      if(messagePrototype && connectionDetail){
        connectionDetail.textContent=kind==='transport-error'
          ?(state.message||'No response from the lab server.')
          :kind==='http-error'?'HTTP '+(state.message||'error')+'. Live status is unavailable.':'';
      }else{
        connectionMessage.textContent=connectionText;
      }
      connectionMessage.dataset.scState=kind==='http-error'?'warning':'failure';
      connectionMessage.hidden=kind!=='transport-error'&&kind!=='http-error';
      connectionMessage.setAttribute('role',kind==='transport-error'?'alert':'status');
      connectionMessage.setAttribute('aria-live',kind==='transport-error'?'assertive':'polite');
      const offline=kind==='transport-error'||kind==='http-error';
      runtimeBadgeRefreshers.forEach(refresh=>refresh());
      runtimeBadges.forEach(item=>{if(offline)item.hidden=true;});
      window.SCROBOT?.applyInfrastructureConnectionState?.(offline);
      updateInfrastructureEmpty();
    };
    window.addEventListener('scrobot:connection',update);
    window.addEventListener('scrobot:infrastructure-change',update);
    update();
  }
  function mastheadClearance() {
    const head=q('body > .sc-masthead');
    if(!head)return;
    const update=()=>{
      const height=Math.ceil(head.getBoundingClientRect().height);
      if(height>0)document.documentElement.style.setProperty('--sc-masthead-height',height+'px');
    };
    update();
    if(window.ResizeObserver)new ResizeObserver(update).observe(head);
    else window.addEventListener('resize',update,{passive:true});
  }
  function actionBarClearance() {
    const footer=q('.sc-actionbar');
    if(!footer)return;
    const update=()=>{
      const height=Math.ceil(footer.getBoundingClientRect().height);
      if(height>0)document.documentElement.style.setProperty('--sc-footer-height',height+'px');
    };
    update();
    if(window.ResizeObserver)new ResizeObserver(update).observe(footer);
    else window.addEventListener('resize',update,{passive:true});
  }
  function init() {
    masthead();
    mastheadClearance();
    const rtf=document.getElementById('lab-rtf-control');if(rtf)rtf.classList.add('sc-rtf-card');
    shellRoles();cardContract();tabContract();fieldContract();tableContract();notificationContract();courtViewports();telemetry();descriptions();actionBar();logs();topics();plotTools();
    qa('.sc-actionbar .action-status,.sc-actionbar .sc-action-status').forEach(n=>n.classList.add('sc-experiment-status'));
    actionBarClearance();
    const stage=document.getElementById('stage'), experiment=q('.sc-experiment-status');
    if(stage&&experiment&&!experiment.contains(stage))experiment.append(stage);
    document.dispatchEvent(new CustomEvent('scrobot:components-ready'));
  }
  if(document.readyState==='loading')document.addEventListener('DOMContentLoaded',init,{once:true});
  else init();
})();
