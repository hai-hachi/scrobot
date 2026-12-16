'use strict';
/* Single Nav2 RTF control shared by Planner, Tracker and Integration, independent of
   which tab currently owns a Gazebo process. Never scales ROS simulated Hz. */
(function() {
  const api = '/api/sim-speed';
  let saved = null;
  let dirty = false;
  let saving = false;
  let current = null;
  let lastMessage = '';

  const label = (number) =>
    typeof number === 'number' && Number.isFinite(number) ?
      number.toFixed(2) + '×' : '—';

  function init() {
    const container = document.querySelector('main .content');
    if (!container || document.getElementById('lab-rtf-control')) return;
    const section = document.createElement('section');
    section.id = 'lab-rtf-control';
    section.className = 'sc-rtf-card';
    section.style.cssText="grid-column:1/-1;max-width:100%;background:var(--panel,#142331);border:1px solid var(--line,var(--border,#344457));border-radius:11px;padding:13px 17px;margin:10px 0 16px;color:inherit";
    section.innerHTML='<div style="display:flex;gap:16px;align-items:center;flex-wrap:wrap">'+
      '<strong style="min-width:150px">Gazebo speed cap</strong>'+
      '<input type="range" id="lab-rtf-slider" min="0.10" max="1.00" step="0.05" value="1.00" aria-label="Maximum Gazebo real-time factor" style="flex:1;min-width:135px;accent-color:var(--mint,var(--teal,var(--accent,#34c8b2)))">'+
      '<strong id="lab-rtf-value" style="min-width:54px;font-variant-numeric:tabular-nums">1.00×</strong>'+
      '<button type="button" id="lab-rtf-save">Save RTF cap</button></div>'+
      '<p id="lab-rtf-note" style="font-size:12px;opacity:.80;margin:8px 0 0">100 simulated Hz is ~100 wall Hz at 1.00×. Changing the cap requires restarting this lab simulation; no sensor/controller Hz is modified.</p>'+ '<p id="lab-rtf-applied" class="fineprint" aria-live="polite"></p>';
    container.insertBefore(section, container.firstChild);

    const slider = section.querySelector('#lab-rtf-slider');
    const value = section.querySelector('#lab-rtf-value');
    const button = section.querySelector('#lab-rtf-save');
    const note = section.querySelector('#lab-rtf-note');
    const appliedText = section.querySelector('#lab-rtf-applied');

    function show() {
      const requested = Number(slider.value);
      value.textContent = label(requested);
      const pending = dirty && saved !== null && Math.abs(saved - requested) > 1e-6;
      button.disabled = saving || !pending || saved === null;
      const equivalent = 'At cap: 30 sim-Hz → ' + (30 * requested).toFixed(2) +
        ' wall-Hz; 100 sim-Hz → ' + (100 * requested).toFixed(2) + ' wall-Hz.';
      note.textContent = lastMessage +
        (pending ? 'Unsaved slider setting. ' : '') +
        equivalent;

      if (current) {
        const states = ['planner', 'tracker', 'integration'].map((tab) => {
          const applied = current.applied?.[tab];
          const title = tab === 'planner' ? 'Planner' : (tab === 'tracker' ? 'Tracker' : 'Integration');
          if (typeof applied !== 'number') return title + ': stopped';
          const needsRestart =
            Math.abs(applied - current.max_rtf) > 1e-6;
          return title + ': running with ' + label(applied) +
            ' cap' + (needsRestart ? ' (restart required)' : '');
        });
        appliedText.textContent = states.join(' · ') +
          '.';
        appliedText.classList.toggle('lab-rtf-warning',
          states.some(text => text.includes('restart required')));
      }
    }

    async function refresh() {
      if (saving) return;
      try {
        const response = await fetch(api, {cache: 'no-store'});
        const result = await response.json();
        if (!response.ok) throw new Error(result.error || 'HTTP ' + response.status);
        current = result;
        saved = Number(result.max_rtf);
        if (!dirty) slider.value = String(saved);
        else if (Math.abs(Number(slider.value) - saved) <= 1e-6)
          dirty = false;
        show();
      } catch (error) {
        note.textContent = 'Unable to read shared Gazebo speed cap: ' + error.message;
      }
    }

    slider.addEventListener('input', () => {
      dirty = true;
      lastMessage = '';
      show();
    });
    button.addEventListener('click', async () => {
      if (saving) return;
      saving = true;
      show();
      try {
        const response = await fetch(api, {
          method: 'POST',
          headers: {'Content-Type': 'application/json'},
          body: JSON.stringify({max_rtf: Number(slider.value)})
        });
        const result = await response.json();
        if (!response.ok) throw new Error(result.error || 'HTTP ' + response.status);
        current = result;
        saved = Number(result.max_rtf);
        dirty = false;
        slider.value = String(saved);
        lastMessage = 'Saved ' + label(saved) +
          ' for all three Nav2 labs. A running simulation with a different ' +
          'applied cap needs its own restart. ';
        show();
      } catch (error) {
        lastMessage = 'Unable to save shared Gazebo speed cap: ' + error.message + '. ';
        show();
      } finally {
        saving = false;
        show();
      }
    });

    // Multiple Nav2 browser tabs can be open at once. Refresh without overriding
    // an unsaved local slider edit.
    window.addEventListener('focus', refresh);
    setInterval(() => {
      if (document.visibilityState === 'visible') refresh();
    }, 8000);
    show();
    refresh();
  }
  if (document.readyState === 'loading')
    document.addEventListener('DOMContentLoaded', init);
  else init();
})();
