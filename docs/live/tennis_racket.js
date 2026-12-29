// SPDX-License-Identifier: LGPL-3.0-or-later
// Copyright (C) 2025-2026 Juan Jose Quiroz Omana
//
// The tennis racket example (examples/tennis_racket.cpp) in the browser. tennis_racket.xml is its scene, saved with save_model().

import { MujocoView } from './mujoco_view.js';

const INERTIA = [0.0014, 0.0155, 0.0169];  // as in the example
const NAMES = ['smallest', 'intermediate', 'largest'];  // the racket k starts turning about its axis k
const SECONDS = 12;  // in the plots
const TAP = 0.012;  // N*s

const get = (id) => document.getElementById(id);
const settings = () => ({ spin: 2 * Math.PI * get('spin').value, tilt: get('tilt').value * Math.PI / 180 });

/** The time between two turns over: see time_between_flips() in the example. Infinity if it never does */
function timeBetweenFlips(w) {
  let [smallest, middle, largest] = INERTIA;
  const energy = INERTIA.reduce((sum, inertia, k) => sum + inertia * w[k] ** 2, 0);
  const momentum = INERTIA.reduce((sum, inertia, k) => sum + (inertia * w[k]) ** 2, 0);
  if (momentum < energy * middle) [smallest, largest] = [largest, smallest];
  const rate = Math.sqrt((largest - middle) * (momentum - energy * smallest) / (smallest * middle * largest));
  const modulus = (middle - smallest) * (energy * largest - momentum) / ((largest - middle) * (momentum - energy * smallest));
  if (!(modulus < 1)) return Infinity;
  let a = 1, b = Math.sqrt(1 - modulus);
  for (let k = 0; k < 20; k++) [a, b] = [(a + b) / 2, Math.sqrt(a * b)];
  return Math.PI / a / rate;
}

const view = await MujocoView.create(get('view'), 'tennis_racket.xml').catch((error) => {
  get('state').textContent = `It could not start: ${error.message ?? error}`;
  throw error;
});
get('state').textContent = '';

const body = NAMES.map((name) => view.model.body(name).id);
let playing = !matchMedia('(prefers-reduced-motion: reduce)').matches;
let samples, flips, previous, theory;

/** The angular velocity of a racket, in its frame. The velocity of a free joint has first the linear one */
const angular = (k) => Array.from(view.data.qvel.subarray(6 * k + 3, 6 * k + 6));
const say = (text) => { get('speech').textContent = text; };

function start() {
  const { spin, tilt } = settings();
  view.reset();
  const qvel = view.data.qvel;
  for (let k = 0; k < 3; k++)
    for (let i = 0; i < 3; i++) qvel[6 * k + 3 + i] = spin * (i === k ? Math.cos(tilt) : Math.sin(tilt) / Math.SQRT2);
  view.mujoco.mj_forward(view.model, view.data);
  samples = [];
  changed();
  say('Watch the racket in the middle!');
}

/** The motion is another one from now: the turns are counted again */
function changed() {
  flips = [];
  previous = [0, 1, 2].map((k) => angular(k)[k]);
  theory = timeBetweenFlips(angular(1));
  showFlips();
}

function showFlips() {
  const seconds = (t) => `${t.toFixed(3)} s`;
  const line = get('flips');
  line.textContent = '';
  if (flips.length > 1) {
    const measured = document.createElement('b');
    measured.textContent = seconds((flips.at(-1) - flips[0]) / (flips.length - 1));
    line.append('The middle one turns over every ', measured, `. Euler's equations: ${seconds(theory)}`);
  } else
    line.textContent = Number.isFinite(theory) ? `Euler's equations: the middle one turns over every ${seconds(theory)}`
                                               : "Euler's equations: it never turns over";
}

function step() {
  view.step();
  const t = view.data.time;
  const speeds = [0, 1, 2].map((k) => angular(k)[k]);
  if (speeds[1] * previous[1] < 0) {
    flips.push(t - view.timestep * speeds[1] / (speeds[1] - previous[1]));  // between the last two steps
    showFlips();
    if (flips.length === 1) say('It turned over! Nothing touched it');
    if (flips.length === 3) say('Again and again, always after the same time');
  }
  previous = speeds;
  if (!samples.length || t - samples.at(-1).t > 0.019) samples.push({ t, turns: speeds.map((w) => w / (2 * Math.PI)) });
  while (samples[0].t < t - SECONDS) samples.shift();
}

/** A tap on a racket: only its torque, so that it does not fly away */
function tap({ body: id, point, direction }) {
  const k = body.indexOf(id);
  if (k < 0) return;
  const x = view.data.xpos.subarray(3 * id, 3 * id + 3), r = view.data.xmat.subarray(9 * id, 9 * id + 9);
  const arm = point.map((p, i) => p - x[i]), [a, b, c] = arm, [d, e, f] = direction;
  const torque = [b * f - c * e, c * d - a * f, a * e - b * d];
  for (let i = 0; i < 3; i++)
    view.data.qvel[6 * k + 3 + i] += TAP / INERTIA[i] * (r[i] * torque[0] + r[3 + i] * torque[1] + r[6 + i] * torque[2]);
  view.mujoco.mj_forward(view.model, view.data);
  changed();
  say(k === 1 ? 'Now it turns over at another pace' : 'It only wobbles: this axis is stable');
}

// The names, under the rackets
const labels = ['Smallest', 'Intermediate', 'Largest'].map((name) => {
  const label = document.createElement('span');
  label.textContent = name;
  get('names').append(label);
  return label;
});

// The plots: one for each racket, with the same scale
const plots = [...document.querySelectorAll('.plot')].map((plot) => ({ output: plot.querySelector('output'), canvas: plot.querySelector('canvas') }));
let pointed = null;  // where the pointer is in the plots, from 0 to 1
for (const { canvas } of plots) {
  canvas.addEventListener('pointermove', (event) => { pointed = event.offsetX / canvas.clientWidth; });
  canvas.addEventListener('pointerleave', () => { pointed = null; });
}

function drawPlots() {
  const now = Math.max(view.data.time, SECONDS), limit = 1.25 * Math.max(0.5, get('spin').value);
  const time = pointed === null ? null : now - SECONDS + pointed * SECONDS;
  const at = time === null ? samples.at(-1)
    : samples.reduce((best, s) => (best && Math.abs(best.t - time) <= Math.abs(s.t - time) ? best : s), null);
  plots.forEach(({ output, canvas }, k) => {
    const scale = Math.min(window.devicePixelRatio, 2), w = canvas.clientWidth, h = canvas.clientHeight;
    if (canvas.width !== Math.round(w * scale) || canvas.height !== Math.round(h * scale)) {
      canvas.width = Math.round(w * scale);
      canvas.height = Math.round(h * scale);
    }
    const c = canvas.getContext('2d');
    c.setTransform(scale, 0, 0, scale, 0, 0);
    c.clearRect(0, 0, w, h);
    const x = (t) => (t - now + SECONDS) / SECONDS * w, y = (v) => h / 2 - v / limit * (h / 2 - 3);
    c.strokeStyle = '#333a4a';
    c.lineWidth = 1;
    c.beginPath();
    c.moveTo(0, h / 2);
    c.lineTo(w, h / 2);
    if (time !== null && at) { c.moveTo(x(at.t), 0); c.lineTo(x(at.t), h); }
    c.stroke();
    c.strokeStyle = '#338ced';
    c.lineWidth = 2;
    c.lineJoin = 'round';
    c.beginPath();
    for (const s of samples) c.lineTo(x(s.t), y(s.turns[k]));
    c.stroke();
    output.textContent = at ? `${at.turns[k] < -0.005 ? '\u2212' : ''}${Math.abs(at.turns[k]).toFixed(2)} turns/s${time === null ? '' : ` at ${at.t.toFixed(1)} s`}` : '';
  });
}

// The controls
const showSettings = () => {
  get('spin_text').textContent = `${Number(get('spin').value).toFixed(1)} turns/s`;
  get('tilt_text').textContent = `${Number(get('tilt').value).toFixed(1)}\u00b0`;
};
const showPlaying = () => { get('play').textContent = playing ? 'Pause' : 'Play'; };
get('play').addEventListener('click', () => { playing = !playing; showPlaying(); });
get('reset').addEventListener('click', start);
for (const id of ['spin', 'tilt']) get(id).addEventListener('input', () => { showSettings(); start(); });
let down = null;
get('view').addEventListener('pointerdown', (event) => { down = [event.clientX, event.clientY]; });
get('view').addEventListener('pointerup', (event) => {
  if (down && Math.hypot(event.clientX - down[0], event.clientY - down[1]) < 5) {  // not a drag, which turns the camera
    const hit = view.pick(event);
    if (hit) tap(hit);
  }
  down = null;
});
get('view').addEventListener('pointermove', (event) => {
  if (!event.buttons && event.pointerType === 'mouse') get('view').classList.toggle('over', view.pick(event) !== null);
});

// The three rackets are seen whole, also in a narrow screen, or if its size changes
const wholeDistance = () => Math.max(1.75, 3.1 * get('view').clientHeight / get('view').clientWidth);
let distance = wholeDistance();
view.setCameraView({ target: [0, 0, 0.13], distance, azimuth: 90, elevation: -12 });
new ResizeObserver(() => {
  if (!get('view').clientWidth || !get('view').clientHeight) return;
  view.zoom(wholeDistance() / distance);  // it keeps what the user did with the camera
  distance = wholeDistance();
}).observe(get('view'));

let last = null, late = 0;
function frame(now) {
  if (playing && last !== null) late += Math.min(now - last, 100) / 1000 * (get('slow').checked ? 0.25 : 1);
  last = now;
  for (; late >= view.timestep; late -= view.timestep) step();
  view.draw();
  labels.forEach((label, k) => {
    const [x, y] = view.project([0.85 * (k - 1), 0, -0.4]);
    label.style.transform = `translate(${x}px, ${y}px) translate(-50%, 0)`;
  });
  drawPlots();
  requestAnimationFrame(frame);
}
showSettings();
showPlaying();
start();
get('play').disabled = get('reset').disabled = false;
requestAnimationFrame(frame);
