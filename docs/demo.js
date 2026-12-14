/* The online demo's glue (docs/index.html): answers the dashboard's three requests (/state, /ai,
 * /cmd) in the browser, so the page that runs on QNX runs unchanged without a target.
 *
 * Two sources, and the page always says which one is on screen:
 *   in your browser    web/sim.js, the robot's physics, network and safety monitor ported from C
 *   recorded on QNX    replays/*.json, the plant's own /state and /ai from QNX 8.0, for what only
 *                      QNX's scheduler can show: AI load, priorities, inheritance, restarts, the LLM
 * On a QNX target sim.js and this file are not served, and nothing here runs. */
(function () {
  'use strict';
  if (!window.BotSim) return;
  const realFetch = window.fetch.bind(window);
  const json = v => new Response(JSON.stringify(v), { headers: { 'Content-Type': 'application/json' } });
  const ready = realFetch('policy_weights.h').then(r => r.text()).then(h => window.BotSim.Robot(window.BotSim.parseWeights(h)));
  let robot = null, replay = null, scenes = [];
  ready.then(r => { robot = r; });

  // The browser robot runs in real time, 1 ms steps, catching up at most 100 steps per timer.
  let last = performance.now();
  setInterval(() => {
    const now = performance.now(), n = Math.min(100, Math.floor(now - last));
    last += n;
    if (now - last > 100) last = now;
    if (robot && !replay) for (let i = 0; i < n; i++) robot.tick();
  }, 10);

  // What needs QNX itself opens the recording of it.
  const RECORDED = { load_on: 'ai-load', prio_low: 'wrong-priority', inherit_off: 'inheritance-off', kill: 'kill-controller', say: 'talk' };
  const BACK = new Set(['load_off', 'prio_high', 'inherit_on']);

  function replayTime() { return Math.min((performance.now() - replay.start) / 1000, replay.end); }
  function at(list, t) {  // the last entry at or before t
    let lo = 0, hi = list.length - 1;
    while (lo < hi) { const mid = (lo + hi + 1) >> 1; (list[mid].t ?? list[mid][0]) <= t ? lo = mid : hi = mid - 1; }
    return list[lo];
  }
  async function play(name) {
    const r = await (await realFetch(`replays/${name}.json`)).json();
    replay = { ...r, name, start: performance.now(), end: r.frames.at(-1).t };
    bar();
  }
  function stop() { replay = null; bar(); }

  window.fetch = async (url, opts) => {
    if (typeof url !== 'string' || !/^\/(state|ai|cmd\?)/.test(url)) return realFetch(url, opts);
    if (url.startsWith('/cmd?')) {
      const q = url.slice(7), key = q.split('&')[0];
      if (RECORDED[key]) await play(RECORDED[key]);
      else if (BACK.has(key)) { if (replay) stop(); }
      else if (!replay) (await ready).command(q);
      // other buttons do nothing while a recording plays: it shows what happened on QNX
    }
    if (url === '/ai') {
      if (!replay || !replay.ai.length) return new Response('');
      return new Response(at(replay.ai, replayTime())[1]);
    }
    if (replay) return json({ ...at(replay.frames, replayTime()), replay: 1 });
    return json((await ready).state());
  };

  // The strip under the header: which source is on screen, and the recordings.
  const el = document.createElement('div');
  el.id = 'source';
  el.innerHTML = `<style>
    #source { margin: 0 24px 8px; padding: 10px 14px; border-radius: 10px; border: 1px solid var(--line);
              background: var(--panel); font-size: 13px; }
    #source.rec { border-color: #5a4a1f; background: #1d1a12; }
    #source p { margin: 0 0 8px; color: var(--dim); } #source b { color: var(--text); }
    #source .row { display: flex; flex-wrap: wrap; gap: 6px; align-items: center; }
    #source button { font-size: 12px; padding: 6px 10px; }
    #source .prog { flex: 1; min-width: 120px; height: 4px; background: #262c35; border-radius: 2px; overflow: hidden; }
    #source .prog i { display: block; height: 100%; background: var(--warn); width: 0; }
    @media (max-width: 900px) { #source { margin: 0 16px 8px; } }
  </style><p id="src-text"></p><div class="row" id="src-row"></div>`;
  document.querySelector('header').after(el);
  const esc = t => t.replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);

  function bar() {
    el.className = replay ? 'rec' : '';
    if (replay) {
      document.getElementById('src-text').innerHTML = `<b>▶ Recorded on QNX 8.0</b> (QEMU, 8 CPUs, the plant's own data): ` +
        `<b>${esc(replay.title)}.</b> ${esc(replay.note)} The buttons do nothing during a recording.`;
      document.getElementById('src-row').innerHTML = '<div class="prog"><i id="src-prog"></i></div>' +
        '<button type="button" data-replay="' + replay.name + '">Play again</button>' +
        '<button type="button" id="src-back">Back to the robot in your browser</button>';
    } else {
      document.getElementById('src-text').innerHTML = '<b>● Running in your browser.</b> The same physics, neural network and ' +
        'safety monitor as the QNX build, ported to JavaScript and checked against the C code. Shove it, click the floor, ' +
        'load the faulty network. What needs QNX\'s scheduler was recorded on QNX 8.0; the matching buttons play it:';
      document.getElementById('src-row').innerHTML = scenes.map(s =>
        `<button type="button" data-replay="${s.name}">▶ ${esc(s.title)} <span class="legend">${Math.round(s.seconds)} s</span></button>`).join('');
    }
    el.querySelectorAll('[data-replay]').forEach(b => b.onclick = () => play(b.dataset.replay));
    const back = document.getElementById('src-back');
    if (back) back.onclick = stop;
  }
  setInterval(() => {
    const p = document.getElementById('src-prog');
    if (replay && p) p.style.width = (100 * replayTime() / replay.end).toFixed(1) + '%';
  }, 100);
  realFetch('replays/index.json').then(r => r.json()).then(s => { scenes = s; bar(); });
  bar();
})();
