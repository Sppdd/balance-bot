/* The robot in a web browser, for the online demo (docs/index.html), where no QNX target answers.
 *
 * A JavaScript port of what runs every millisecond on QNX: the body and the hand-designed law
 * (src/physics.h), the neural network and its safety monitor (src/policy.h, with the weights read
 * from src/policy_weights.h itself), one physics step of the plant (src/plant.c step_locked) and
 * one pass of the controller (src/controller.c). tests/port_test.mjs runs it beside the C code and
 * checks that they agree. What only QNX can show (scheduling, priority inheritance, restarts, the
 * language model) is played back from recordings made on QNX 8.0 (replays/, tools/rec.sh). */
(function (root) {
'use strict';
const DT = 0.001, FMAX = 25, FALL = 0.7, TRACK = 2.4, M = 1, m = 0.3, l = 0.35, G = 9.81;
const TARGET_MAX = 1.8, REF_SPEED = 0.4;
const NOISE = 0.005, SENSOR_NOISE = 0.001, SHOVE = 1.5, WATCHDOG = 3, RESET = 2000, WINDOW = 100;
const SAFE = { AHEAD: 0.1, LEAN: 0.40, OPPOSE_MS: 20, OPPOSE_N: 4.0, CALM_LEAN: 0.05, CALM_RATE: 0.5,
               CALM_MS: 500, TRIPS: 3, WINDOW_MS: 10000 };
const LAW_SF = 0, LAW_NN = 1, LAW_BAD = 2, HID = 16;

const clamp = f => f > FMAX ? FMAX : f < -FMAX ? -FMAX : f;
function step(s, force) {  // bot_step
  const tot = M + m, st = Math.sin(s.th), ct = Math.cos(s.th);
  const tmp = (clamp(force) + m * l * s.thd * s.thd * st) / tot;
  const thacc = (G * st - ct * tmp) / (l * (4 / 3 - m * ct * ct / tot));
  const xacc = tmp - m * l * thacc * ct / tot;
  s.xd += xacc * DT; s.x += s.xd * DT; s.thd += thacc * DT; s.th += s.thd * DT;
}
const fallen1 = s => Math.abs(s.th) > FALL || Math.abs(s.x) > TRACK;
const fallen2 = b => fallen1(b[0]) || fallen1(b[1]) || Math.hypot(b[0].th, b[1].th) > FALL;
const control = s => clamp(44.299 * s.x + 39.325 * s.xd + 147.68 * s.th + 31.395 * s.thd);
function refStep(r, a, target) {  // bot_ref_step on r[a]; returns the reference speed
  const t = target > TARGET_MAX ? TARGET_MAX : target < -TARGET_MAX ? -TARGET_MAX : target;
  const d = t - r[a], max = REF_SPEED * DT;
  const v = d > max ? REF_SPEED : d < -max ? -REF_SPEED : d / DT;
  r[a] += v * DT;
  return v;
}

/* The weights, parsed from the C header the QNX controller is built with. */
function parseWeights(header) {
  const body = header.slice(header.indexOf('{') + 1, header.lastIndexOf('}'));
  return Float64Array.from(body.split(',').map(Number).filter(v => !Number.isNaN(v)));
}
function policy(w, s) {  // policy_eval
  const inp = [s.x / 1.0, s.xd / 2.0, s.th / 0.3, s.thd / 2.0], h1 = new Array(HID), h2 = new Array(HID);
  const b1 = 4 * HID, W2 = b1 + HID, b2 = W2 + HID * HID, W3 = b2 + HID, b3 = W3 + HID;
  for (let j = 0; j < HID; j++) { let a = w[b1 + j]; for (let i = 0; i < 4; i++) a += w[j * 4 + i] * inp[i]; h1[j] = Math.tanh(a); }
  for (let j = 0; j < HID; j++) { let a = w[b2 + j]; for (let i = 0; i < HID; i++) a += w[W2 + j * HID + i] * h1[i]; h2[j] = Math.tanh(a); }
  let out = w[b3];
  for (let i = 0; i < HID; i++) out += w[W3 + i] * h2[i];
  return FMAX * Math.tanh(out);
}
const monitorInit = () => ({ active: 0, disabled: 0, strikes: 0, calm: 0, since: SAFE.WINDOW_MS, trips: 0, blamed: 0 });
function opposing(run, a, net, backup) {  // safety_opposing
  run[a] = net * backup < 0 && Math.abs(net - backup) > SAFE.OPPOSE_N ? run[a] + 1 : 0;
  return run[a] >= SAFE.OPPOSE_MS;
}
function safetyStep(mo, ahead, lean, rate, ok, blame) {  // safety_step
  mo.since++;
  if (mo.disabled) return 1;
  if (!mo.active && (ahead > SAFE.LEAN || !ok)) {
    mo.active = 1; mo.calm = 0; mo.trips++;
    if (blame || !ok) {
      mo.blamed++;
      mo.strikes = mo.since < SAFE.WINDOW_MS ? mo.strikes + 1 : 1;
      mo.since = 0;
      if (mo.strikes >= SAFE.TRIPS || !ok) mo.disabled = 1;
    }
  }
  if (mo.active && !mo.disabled) {
    mo.calm = lean < SAFE.CALM_LEAN && rate < SAFE.CALM_RATE ? mo.calm + 1 : 0;
    if (mo.calm >= SAFE.CALM_MS) mo.active = 0;
  }
  return mo.active || mo.disabled;
}

/* The plant and one controller, stepped together one millisecond at a time. */
function Robot(weights, seed) {
  const P = { body: [{}, {}], seed: (seed || 12345) >>> 0, force: [0, 0], shove: [0, 0], seq: 0, lastCmd: 0,
              fallenSince: 0, uprightSince: 0, fallen: 0, law: LAW_NN, safe: 0, nnOff: 0, trips: 0,
              target: [0, 0], onTime: 0, missed: 0, falls: 0 };
  const C = { law: LAW_NN, mon: monitorInit(), oppose: [0, 0], ref: [0, 0], target: [0, 0], haveRef: 0 };
  const noise = () => {  // bot_noise: xorshift32 in [-1, 1]
    let v = P.seed; v = (v ^ (v << 13)) >>> 0; v = (v ^ (v >>> 17)) >>> 0; v = (v ^ (v << 5)) >>> 0;
    P.seed = v; return v / 2147483647.5 - 1;
  };
  const standUp = () => {
    P.body[0] = { x: 0, xd: 0, th: 0.02 * noise(), thd: 0 };
    P.body[1] = { x: 0, xd: 0, th: 0.02 * noise(), thd: 0 };
    P.fallen = 0; P.uprightSince = P.seq;
  };
  standUp();

  function plantStep() {  // step_locked, without the language model's shared memory
    if (P.seq) { if (P.lastCmd === P.seq) P.onTime++; else P.missed++; }
    if (P.seq - P.lastCmd > WATCHDOG) P.force = [0, 0];
    if (P.fallen) { if (P.seq - P.fallenSince >= RESET) standUp(); }
    else {
      for (let a = 0; a < 2; a++) {
        P.body[a].thd += NOISE * noise() + P.shove[a]; P.shove[a] = 0;
        step(P.body[a], P.force[a]);
      }
      if (fallen2(P.body)) { P.fallen = 1; P.fallenSince = P.seq; P.falls++; }
    }
    P.seq++;
    return { seq: P.seq, axis: P.body.map(b => ({ x: b.x, xd: b.xd, th: b.th + SENSOR_NOISE * noise(), thd: b.thd })) };
  }

  function controllerStep(s) {  // one pass of controller.c's loop; returns the motor command
    const force = [0, 0], nn = [0, 0], est = [];
    for (let a = 0; a < 2; a++) {
      const ax = s.axis[a];
      if (!C.haveRef || Math.abs(ax.x - C.ref[a]) > 0.5) { C.ref[a] = ax.x; if (!C.haveRef) C.target[a] = ax.x; }
      const v = refStep(C.ref, a, C.target[a]);
      est[a] = { x: ax.x - C.ref[a], xd: ax.xd - v, th: ax.th, thd: ax.thd };
      force[a] = control(est[a]);
      nn[a] = C.law === LAW_SF ? 0 : C.law === LAW_BAD ? -policy(weights, est[a]) : policy(weights, est[a]);
    }
    let flags = 0;
    if (C.law !== LAW_SF) {
      const ok = Number.isFinite(nn[0]) && Number.isFinite(nn[1]);
      const o0 = opposing(C.oppose, 0, nn[0], force[0]), o1 = opposing(C.oppose, 1, nn[1], force[1]);
      const ax = s.axis, ahead = Math.hypot(ax[0].th + SAFE.AHEAD * ax[0].thd, ax[1].th + SAFE.AHEAD * ax[1].thd);
      // every sample arrives in the browser, so the "missed a sample" exemption never applies
      if (!safetyStep(C.mon, ahead, Math.hypot(ax[0].th, ax[1].th), Math.hypot(ax[0].thd, ax[1].thd), ok, o0 || o1)) {
        force[0] = nn[0]; force[1] = nn[1];
      }
      flags = (C.mon.active ? 1 : 0) | (C.mon.disabled ? 2 : 0);
    }
    C.haveRef = 1;
    return { seq: s.seq, flags, force };
  }

  function motorCmd(cmd) {  // handle_motor_cmd, then the controller reads the reply
    if (cmd.seq === P.seq && P.lastCmd !== P.seq) { P.force = cmd.force.map(clamp); P.lastCmd = P.seq; }
    const active = cmd.flags & 1;
    if (active && !P.safe) P.trips++;
    P.safe = active;
    if ((cmd.flags & 2) && P.law !== LAW_SF) { P.law = LAW_SF; P.nnOff = 1; }
    if (P.law !== C.law && P.law !== LAW_SF) C.mon = monitorInit();
    C.law = P.law; C.target = P.target.slice();
  }

  const setTarget = (x, y) => {
    if (!Number.isFinite(x) || !Number.isFinite(y)) return;
    const c = v => v > TARGET_MAX ? TARGET_MAX : v < -TARGET_MAX ? -TARGET_MAX : v;
    P.target = [c(x), c(y)];
  };
  return {
    P,
    tick() { motorCmd(controllerStep(plantStep())); },
    command(q) {  // the plant's command(), for what the browser can do honestly
      const s = { shove_left: [0, -1], shove_right: [0, 1], shove_fwd: [1, 1], shove_back: [1, -1] }[q];
      if (s) P.shove[s[0]] += s[1] * SHOVE;
      else if (q === 'reset') standUp();
      else if (q === 'law_nn') { P.law = LAW_NN; P.nnOff = 0; }
      else if (q === 'law_bad') { P.law = LAW_BAD; P.nnOff = 0; }
      else if (q === 'law_sf') P.law = LAW_SF;
      else if (q.startsWith('goto&')) { const u = new URLSearchParams(q); setTarget(+u.get('x'), +(u.get('y') ?? P.target[1])); }
    },
    state() {
      const b = P.body;
      return { t: P.seq * DT, x: b[0].x, y: b[1].x, th: b[0].th, thy: b[1].th, force: P.force[0], fy: P.force[1],
               fallen: P.fallen, prio: 40, ctrl: 0, load: 0, ncpu: 0, w: Math.floor(P.seq / WINDOW), wlat: -1, wavg: -1,
               wmiss: 0, on_time: P.onTime, missed: P.missed, restarts: 0, restart_ms: -1, falls: P.falls,
               upright: P.fallen ? 0 : (P.seq - P.uprightSince) * DT, inherit: 1, llm: 0, law: P.law,
               inf_max: -1, inf_avg: -1, target: P.target[0], ty: P.target[1], safe: P.safe, trips: P.trips,
               nn_off: P.nnOff, sim: 1 };
    },
  };
}

root.BotSim = { Robot, parseWeights };
if (typeof module !== 'undefined') module.exports = root.BotSim;
})(typeof window !== 'undefined' ? window : globalThis);
