/* SCROBOT Hub. No generic execution or production publishing endpoints. */
(() => {
  'use strict';
  const $ = id => document.getElementById(id);
  const ALL_VIEWS = ['overview', 'lab', 'profiles', 'runs', 'logs'];
  const state = {catalog: null, view: 'overview', lab: null, page: '/', status: null,
                 profile: null, profileDiff: null, frame: '', busy: false};
  const node = (tag, text = '', cls = '') => {
    const x = document.createElement(tag);
    x.textContent = String(text);
    if (cls) x.className = cls;
    return x;
  };
  const append = (parent, ...children) => {children.forEach(x => parent.append(x)); return parent;};
  const fmt = n => new Date(n * 1000).toLocaleString();
  const lab = () => state.catalog?.labs.find(x => x.key === state.lab);
  const active = () => state.status?.lab === state.lab && state.status?.state === 'ready';
  const busy = value => {state.busy = value; controls();};
  function notice(message = '', error = false) {
    if (window.SCROBOT?.notify) {
      window.SCROBOT.notify(message, error ? 'error' : 'success');
      return;
    }
    $('notice').textContent = message;
    $('notice').classList.toggle('error', error);
    $('notice').hidden = !message;
  }
  async function request(path, options) {
    const response = await scStatusRequest(path, {cache: 'no-store', ...options});
    let data;
    try {data = await response.json();} catch (_) {throw Error(`HTTP ${response.status} (${path})`);}
    if (!response.ok) throw Error(data.error || `HTTP ${response.status}`);
    return data;
  }
  const get = (route) => request(route);
  const post = (route, data) => request(route, {method: 'POST', headers: {'Content-Type': 'application/json', 'X-SCROBOT-HUB': '1'}, body: JSON.stringify(data)});
  async function run(action) {
    if (state.busy) return;
    busy(true);
    try {await action();} catch (e) {notice(e.message || String(e), true);}
    finally {busy(false);}
  }
  function setHero(title, eyebrow, description) {
    $('hero-title').textContent = title;
    $('hero-eyebrow').textContent = eyebrow;
    $('hero-description').textContent = description;
    $('breadcrumb').textContent = title;
  }
  function activate(view) {
    state.view = view;
    ALL_VIEWS.forEach(k => {$(k + '-view').hidden = k !== view;});
    document.querySelectorAll('.navitem').forEach(el => {
      el.classList.toggle('active', (view === 'lab' && el.dataset.lab === state.lab) ||
        (view !== 'lab' && el.id === 'nav-' + view));
    });
    if (view === 'overview') setHero('Overview', 'ENGINEERING LABORATORY', 'Open a lab workspace without starting its simulation. ROS 2, Gazebo and RViz start only when explicitly requested inside the lab.');
    if (view === 'profiles') {setHero('Profiles & configuration', 'CONFIGURATION', 'Compare, snapshot and explicitly restore saved lab YAMLs. Production publishing stays inside the owning lab.'); loadProfiles();}
    if (view === 'runs') {setHero('Saved runs', 'EXPERIMENTS', 'One read-only file index. Use the originating lab for specialized analysis.'); loadRuns();}
    if (view === 'logs') {setHero('Process diagnostics', 'RUNTIME', 'Logs of the Hub-managed server and its process group.'); loadLogs();}
    if (view === 'lab' && lab()) setHero(lab().label, lab().group.toUpperCase(), lab().summary);
    document.body.classList.toggle('hub-lab-view', view === 'lab');
    document.body.classList.toggle('hub-lab-active', view === 'lab' && active());
    controls();
  }
  function selectLab(key, page = '/') {
    const found = state.catalog.labs.find(x => x.key === key);
    if (!found) return;
    state.lab = key;
    state.page = found.pages.some(x => x.path === page) ? page : '/';
    try {localStorage.setItem('scrobot-hub-lab', key);} catch (_) { /* private-mode storage may be blocked */ }
    $('lab-label').textContent = found.label;
    $('lab-summary').textContent = found.summary;
    $('lab-dependencies').replaceChildren(...found.configs.map(name => node('span', name + '.yaml', 'chip')));
    $('lab-pages').replaceChildren(...found.pages.filter((p, i, all) => all.findIndex(x => x.path === p.path) === i).map(p => {
      const b = node('button', p.title);
      b.classList.toggle('active', p.path === state.page);
      b.addEventListener('click', () => selectLab(key, p.path));
      return b;
    }));
    activate('lab');
    drawLab();
  }
  function renderCatalog() {
    $('workspace-nav').replaceChildren();
    $('group-cards').replaceChildren();
    const overviewMetrics = [
      ['Workspaces', '4', 'World / Robot / Perception / Navigation'],
      ['Labs', String(state.catalog.labs.length), 'Standalone servers, started on demand'],
      ['Nav2 sections', '3', 'Planner, Tracker, Integration share one server'],
      ['Open workspace', '0 / 1', 'One Hub-managed lab web backend'],
    ];
    $('overview-metrics').replaceChildren(...overviewMetrics.map(([label, value, sub]) => metric(label, value, sub)));
    for (const group of state.catalog.groups) {
      $('workspace-nav').append(node('div', group.toUpperCase(), 'group-label'));
      const groupLabs = state.catalog.labs.filter(l => l.group === group);
      const card = node('section', '', 'group-card');
      const header = node('div', '', 'group-header');
      append(header, node('h2', group), node('small', `${groupLabs.length} labs`));
      card.append(header);
      for (const l of groupLabs) {
        const b = node('button', l.label, 'navitem sub');
        b.dataset.lab = l.key;
        b.addEventListener('click', () => selectLab(l.key));
        $('workspace-nav').append(b);
        const quick = node('button', '', 'lab-quick');
        append(quick, node('span', l.label), node('span', 'Open workspace'));
        quick.addEventListener('click', () => selectLab(l.key));
        card.append(quick);
      }
      $('group-cards').append(card);
    }
    $('recipe-grid').replaceChildren(...state.catalog.recipes.map(r => {
      const button = node('button', '', 'recipe');
      append(button, node('strong', r.name), node('span', r.group + ' · ' + r.description));
      button.addEventListener('click', () => selectLab(r.lab, r.path));
      return button;
    }));
    $('runs-filter').append(...state.catalog.labs.map(l => {
      const option = node('option', l.label); option.value = l.key; return option;
    }));
  }
  function metric(label, value, info = '') {
    const x = node('div', '', 'metric');
    append(x, node('small', label), node('strong', value), node('em', info));
    return x;
  }
  function controls() {
    const s = state.status || {state: 'stopped', lab: null};
    const chosen = lab();
    $('action-start').disabled = state.busy || !chosen || (s.lab && s.lab !== chosen.key && ['starting','ready'].includes(s.state)) || (s.lab === chosen?.key && ['starting','ready'].includes(s.state));
    $('btn-quick-start').disabled = $('action-start').disabled;
    $('action-stop').disabled = state.busy || !s.lab || !['starting','ready'].includes(s.state);
    $('action-restart').disabled = state.busy || !chosen || s.lab !== chosen.key || !['starting','ready'].includes(s.state);
    $('action-standalone').disabled = !active();
    $('rtf-cap').disabled = state.busy || !chosen;
    $('rtf-save').disabled = state.busy || !chosen;
    const text = s.lab ? `Workspace backend · ${s.lab}: ${s.state}` : 'No workspace open';
    $('footer-state').textContent = text;
    $('footer-state').className = 'footer-state ' + (s.state === 'ready' ? 'good' : s.state === 'exited' ? 'warn' : '');
    $('session-state').textContent = text;
    $('session-state').classList.toggle('good', s.state === 'ready');
    $('session-state').classList.toggle('warn', s.state === 'exited');
    $('sidebar-state').textContent = text;
    $('sidebar-dot').classList.toggle('running', s.state === 'ready');
    if (chosen && !document.activeElement.isSameNode($('rtf-cap'))) {
      $('rtf-cap').value = s.speed?.[chosen.key] ?? 0.25;
    }
  }
  function drawLab() {
    const chosen = lab(); if (!chosen) return;
    const s = state.status || {state: 'stopped'};
    const ours = s.lab === chosen.key;
    const runningOther = s.lab && !ours && ['ready','starting'].includes(s.state);
    const statusText = ours ? s.state : 'stopped';
    $('lab-metrics').replaceChildren(
      metric('Workspace backend', statusText, runningOther ? `Occupied by ${s.lab}` : 'Lab web server only'),
      metric('RTF cap', String(s.speed?.[chosen.key] ?? '0.25') + '×', 'Requested ceiling, not measured RTF'),
      metric('Port', String(chosen.port), '127.0.0.1 only'),
      metric('ROS domain', String(s.workspace?.ros_domain_id ?? '—'), 'Inherited from Hub environment'));
    document.body.classList.toggle('hub-lab-active', state.view === 'lab' && active());
    $('lab-offline').hidden = active();
    $('lab-frame-box').hidden = !active();
    if (!active()) {
      $('lab-frame').removeAttribute('src'); state.frame = '';
      $('lab-offline-title').textContent = runningOther ? 'Another workspace backend is running' : statusText === 'starting' ? 'Starting workspace backend…' : statusText === 'exited' ? 'Workspace backend exited' : 'Workspace is closed';
      $('lab-offline-description').textContent = runningOther ? `The ${s.lab} workspace backend is active. Close it before opening ${chosen.label}; switching pages never kills experiments.` :
        statusText === 'exited' ? (s.error || 'Inspect Hub process logs.') :
        'Open this workspace to start its local web backend only. This does not start ROS 2, Gazebo or RViz. Start the simulation explicitly inside the lab when you are ready.';
    } else {
      const target = `http://127.0.0.1:${chosen.port}${state.page}`;
      if (state.frame !== target) {$('lab-frame').src = target; state.frame = target;}
    }
    $('btn-quick-start').hidden = runningOther || statusText === 'starting';
    controls();
  }
  async function refreshStatus() {
    try {
      const old = state.status?.state;
      state.status = await get('/api/status');
      $('ros-state').textContent = state.status.workspace.ros_sourced ? 'ROS sourced' : 'ROS not sourced';
      $('ros-state').classList.toggle('warn', !state.status.workspace.ros_sourced);
      if (state.status.state === 'exited' && old !== 'exited') notice(state.status.error, true);
      controls();
      if (state.view === 'lab') drawLab();
    } catch (e) { /* Shared Infrastructure status owns background API failures. */ }
  }
  async function start() {
    if (!state.lab) return notice('Select a lab first.', true);
    await run(async () => {await post('/api/lab/start', {lab: state.lab}); notice('Opening ' + lab().label + ' workspace backend. No simulation is started.'); await refreshStatus();});
  }
  async function stop() {
    await run(async () => {await post('/api/lab/stop', {}); notice('Workspace backend closed. Any simulation processes owned by that lab were cleaned up with its server.'); await refreshStatus();});
  }
  async function restart() {
    if (!state.lab) return;
    if (!confirm('Restart the ' + lab().label + ' workspace backend? Its browser connection will be interrupted; simulation ownership remains with the lab.')) return;
    await run(async () => {await post('/api/lab/restart', {lab: state.lab}); notice('Restarting workspace backend.'); await refreshStatus();});
  }
  async function saveSpeed() {
    if (!state.lab) return;
    await run(async () => {
      const value = Number($('rtf-cap').value);
      const result = await post('/api/speed/save', {lab: state.lab, value});
      notice(result.note);
      await refreshStatus();
    });
  }
  async function loadProfiles() {
    try {
      const [configs, profiles] = await Promise.all([get('/api/configs'), get('/api/profiles')]);
      $('config-body').replaceChildren(...configs.files.map(c => {
        const tr = node('tr');
        const name = node('td', c.key);
        const status = node('td', c.saved ? c.valid ? 'Saved' : 'Invalid' : 'Missing');
        const file = node('td', '', 'code');
        append(file, node('div', c.path), node('small', c.sha256?.slice(0,10) || '—'));
        append(tr, name, status, file); return tr;
      }));
      $('production-status').replaceChildren(...configs.production.map(c => {
        const row=node('div','','profile-entry');
        const info=node('div');
        append(info,node('div',c.key),node('span',c.matches_installed === true ? 'Installed matches source' : c.installed_exists ? 'Installed differs; inspect/rebuild' : 'Installed file unavailable'));
        append(row,info,node('span',c.source_sha256?.slice(0,10) || '—'));
        return row;
      }));
      $('profile-list').replaceChildren(...profiles.profiles.map(p => {
        const row = node('div', '', 'profile-entry');
        const info = node('div'); append(info, node('div', p.name), node('span', `${p.count} YAMLs · ${p.created_at}`));
        const button = node('button', 'Review', 'small');button.addEventListener('click', () => showDiff(p.id));
        append(row, info, button);return row;
      }));
      if (!profiles.profiles.length) $('profile-list').append(node('p', 'No profiles captured yet.', 'hint'));
    } catch (e) {notice(e.message, true);}
  }
  async function captureProfile() {
    await run(async () => {
      const result = await post('/api/profile/create', {name: $('profile-name').value});
      notice(`Captured ${result.count} lab-owned YAMLs as ${result.name}. No production parameters changed.`);
      $('profile-name').value = ''; await loadProfiles();
    });
  }
  async function showDiff(id) {
    try {
      const diff = await get('/api/profile/diff?id=' + encodeURIComponent(id));
      state.profileDiff = diff; $('profile-preview').hidden = false;
      $('profile-preview-name').textContent = diff.name;
      $('profile-diff-list').replaceChildren(...diff.changes.map(c => {
        const label = node('label', '', 'diff-entry');
        const check = document.createElement('input'); check.type = 'checkbox'; check.dataset.key = c.key;
        check.disabled = !c.changed;
        const span = node('span'); append(span, node('strong', c.key), node('small', c.changed ? 'Different · select to restore' : 'Identical'));
        append(label, check, span); return label;
      }));
      $('profile-preview').scrollIntoView({behavior:'smooth', block:'start'});
    } catch (e) {notice(e.message, true);}
  }
  async function applyProfile() {
    const d = state.profileDiff;
    if (!d) return;
    const keys = [...$('profile-diff-list').querySelectorAll('input:checked')].map(x => x.dataset.key);
    if (!keys.length) return notice('Select at least one changed YAML.', true);
    if (!confirm(`Replace ${keys.length} saved lab YAML(s)? All selected originals will be backed up. This does NOT publish to production.`)) return;
    const expected = Object.fromEntries(d.changes.filter(c => keys.includes(c.key)).map(c => [c.key, c.current_sha256]));
    await run(async () => {
      const result = await post('/api/profile/apply', {id:d.id, keys, expected, confirm:true});
      notice(`Restored ${result.applied.join(', ')}. Backup: ${result.backup}. Restart required.`);
      await loadProfiles(); await showDiff(d.id);
    });
  }
  async function loadRuns() {
    try {
      const filter = $('runs-filter').value;
      const data = await get('/api/runs?limit=100' + (filter ? '&lab=' + encodeURIComponent(filter) : ''));
      $('runs-body').replaceChildren(...data.runs.map(r => {
        const tr = node('tr');
        const button = node('button', 'Inspect', 'small');
        button.addEventListener('click', () => runDetail(r.lab, r.id));
        append(tr,node('td', r.lab),node('td',r.relative,'code'),node('td',fmt(r.modified_at)),node('td',(r.size/1024).toFixed(1)+' KiB'),append(node('td'),button));
        return tr;
      }));
      if (!data.runs.length) {const row = node('tr'); const cell = node('td', 'No result files found yet.'); cell.colSpan = 5; row.append(cell); $('runs-body').append(row);}
    } catch (e) {notice(e.message, true);}
  }
  async function runDetail(key, id) {
    try {
      const data = await get('/api/run/detail?lab=' + encodeURIComponent(key) + '&id=' + encodeURIComponent(id));
      $('run-detail').hidden = false; $('run-detail-title').textContent = `${data.lab} · ${data.name}`;
      $('run-detail-content').textContent = JSON.stringify(data, null, 2);
      $('run-detail').scrollIntoView({behavior:'smooth', block:'start'});
    } catch (e) {notice(e.message, true);}
  }
  async function loadLogs() {
    try {const data = await get('/api/logs'); $('logs-content').textContent = data.text || 'No managed process logs.';}
    catch (e) {notice(e.message, true);}
  }
  function events() {
    $('nav-overview').addEventListener('click', () => activate('overview'));
    $('nav-profiles').addEventListener('click', () => activate('profiles'));
    $('nav-runs').addEventListener('click', () => activate('runs'));
    $('nav-logs').addEventListener('click', () => activate('logs'));
    $('action-settings').addEventListener('click', () => activate('profiles'));
    $('action-logs').addEventListener('click', () => activate('logs'));
    $('action-start').addEventListener('click', start); $('btn-quick-start').addEventListener('click', start);
    $('action-stop').addEventListener('click', stop); $('action-restart').addEventListener('click', restart);
    $('open-all-visual').addEventListener('click', () => run(async () => {
      const result = await post('/api/visual/open-all', {});
      const links = $('visual-links'); links.replaceChildren();
      result.urls.forEach(url => {
        const a = node('a', url.split('/').pop()); a.href=url; a.target='_blank'; a.rel='noopener';
        links.append(a, document.createTextNode(' · '));
      });
      notice('Requested '+result.opened+' of '+result.urls.length+' preview tabs. Individual links are available below.');
    }));
    $('action-standalone').addEventListener('click', () => {if (active()) window.open($('lab-frame').src, '_blank', 'noopener');});
    $('rtf-save').addEventListener('click', saveSpeed);
    $('capture-profile').addEventListener('click', captureProfile);
    $('refresh-profiles').addEventListener('click', loadProfiles);
    $('apply-profile').addEventListener('click', applyProfile);
    $('runs-refresh').addEventListener('click', loadRuns);
    $('runs-filter').addEventListener('change', loadRuns);
    $('run-detail-close').addEventListener('click', () => $('run-detail').hidden = true);
    $('logs-refresh').addEventListener('click', loadLogs);
  }
  async function init() {
    events();
    try {
      state.catalog = await get('/api/catalog');
      renderCatalog();
      await refreshStatus();
      let restored = null; try {restored = localStorage.getItem('scrobot-hub-lab');} catch (_) {}
      if (state.catalog.labs.some(x => x.key === restored)) selectLab(restored);
      else activate('overview');
      setInterval(() => {if (!document.hidden) refreshStatus();}, 1500);
    } catch (e) {notice('Cannot initialize Hub: ' + e.message, true);}
  }
  init();
})();


// Report the existing status request; no additional network polling.
async function scStatusRequest(url, options) {
  const status = /\/api\/(?:tracker\/|integration\/)?status(?:\?|$)/.test(String(url));
  const report = (kind,message='') => {
    window.__scConnection={ok:kind==='connected',kind,message:String(message||'')};
    window.dispatchEvent(new Event('scrobot:connection'));
  };
  try {
    const response=await fetch(url,options);
    if(status)report(response.ok?'connected':'http-error',response.ok?'':'HTTP '+response.status);
    return response;
  } catch(error) {
    report('transport-error',error.message||'Disconnected');
    throw error;
  }
}
