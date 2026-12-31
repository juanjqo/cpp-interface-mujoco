// SPDX-License-Identifier: LGPL-3.0-or-later
// Copyright (C) 2025-2026 Juan Jose Quiroz Omana
//
// Replays the dodge ball example (examples/dodge_ball.cpp) in the browser. dodge_ball.xml and dodge_ball.bin are its recording,
// converted with tools/web_replay.

import { MujocoView } from './mujoco_view.js';
import { Replay } from './replay.js';

// When each ball passes, as in the example, and how close to the humanoid, in cm, as the example prints. 0: it hits it
const SHOTS = [[1.32, 10.7], [1.38, 11.3], [1.44, 9.9], [1.49, 7.0], [1.54, 7.0], [1.59, 5.5], [1.64, 4.6], [1.66, 0], [1.70, 7.5]];
const FIRST = SHOTS[0][0] - 0.12, LAST = SHOTS.at(-1)[0] + 0.06;
const SLOW_MOTION = 20, SLOW_MOTION_BACKWARDS = 5;  // as in the example
const WAIT = 0.7;  // s, at the end

const get = (id) => document.getElementById(id);
const clamp = (x, low, high) => Math.min(high, Math.max(low, x));
const smooth = (t, start, duration) => 0.5 * (1 - Math.cos(Math.PI * clamp((t - start) / duration, 0, 1)));
const slow = (t) => smooth(t, FIRST - 0.15, 0.15) * (1 - smooth(t, LAST, 0.15));

const fail = (error) => {
  get('state').textContent = `It could not start: ${error.message ?? error}`;
  throw error;
};
const view = await MujocoView.create(get('view'), 'dodge_ball.xml').catch(fail);
const replay = await Replay.load(view, 'dodge_ball.bin').catch(fail);
view.enableShadows([3.4, 0, 0], 5);
view.controls.maxPolarAngle = Math.PI / 2;  // the camera stays above the floor
const wakes = SHOTS.map((_, n) => replay.addWake(`ball_${n + 1}`, { radius: 0.033, duration: 0.35, opacity: 0.9 }));  // as in the example
get('state').textContent = '';

let restart = false;  // at the end, it starts again
let t = 0, playing = !matchMedia('(prefers-reduced-motion: reduce)').matches, backwards = false, waiting = 0;

/** The speed of direct() in the example, or the one that the user chose */
function speed() {
  const chosen = get('speed').value;
  if (chosen !== 'auto') return Number(chosen);
  return backwards ? -(SLOW_MOTION_BACKWARDS ** -slow(t)) : SLOW_MOTION ** -slow(t);
}

/** The camera of direct() in the example: it goes around once while the balls pass, and gets closer */
function direct() {
  const turn = clamp((t - FIRST) / (LAST - FIRST), 0, 1);
  const narrow = Math.max(1, 1.15 * get('view').clientHeight / get('view').clientWidth);
  view.setCameraView({
    target: [-0.2, 0, 0.8 - 0.25 * smooth(t, FIRST, LAST - FIRST)],
    distance: (3.6 - slow(t)) * narrow, azimuth: 125 + 360 * turn, elevation: -8,
  });
}

function comment() {
  const passed = SHOTS.reduce((last, [time], n) => (t >= time ? n : last), -1);
  if (t > LAST + 0.1) return t > 2.2 ? 'It lands on its back, with eight of nine dodged' : 'And now, the floor...';
  if (passed < 0) return t < 1 ? 'A machine throws nine tennis balls, at 126 km/h' : 'Here they come!';
  const centimeters = SHOTS[passed][1];
  return centimeters > 0 ? `Ball ${passed + 1} passes ${centimeters.toFixed(1)} cm away` : `Ball ${passed + 1} hits its leg!`;
}

const setText = (id, text) => { if (get(id).textContent !== text) get(id).textContent = text; };

function speedName(value) {
  const size = Math.abs(value), way = value < 0 ? ', backwards' : '';
  return size > 0.95 ? `${size.toFixed(0)}x${way}` : `1/${(1 / size).toFixed(size > 0.4 ? 1 : 0).replace('.0', '')}x${way}`;
}

function show() {
  replay.setTime(t);
  for (const update of wakes) update(t);
  if (get('director').checked) direct();
  view.draw();
  get('time').value = t;
  setText('clock', `${t.toFixed(3)} s`);
  setText('speech', comment());
  setText('now', playing ? `Now at ${speedName(speed())}` : 'Paused');
}

function advance(seconds) {
  if (waiting > 0) {
    waiting -= seconds;
    return;
  }
  t += seconds * speed();
  if (t >= replay.duration) {
    t = replay.duration;
    waiting = WAIT;
    backwards = get('speed').value === 'auto';  // as in the example
    restart = !backwards;
  } else if (t <= 0) {
    t = 0;
    backwards = false;
    waiting = WAIT;
  }
}

// The controls
const showPlaying = () => { get('play').textContent = playing ? 'Pause' : 'Play'; };
const play = (flag) => { playing = flag; showPlaying(); };
function goTo(time) {
  t = clamp(time, 0, replay.duration);
  backwards = restart = false;
  waiting = 0;
}
const step = (samples) => { play(false); goTo((Math.round(t * replay.rate) + samples) / replay.rate); };
get('play').addEventListener('click', () => play(!playing));
get('back').addEventListener('click', () => step(-1));
get('forward').addEventListener('click', () => step(1));
get('time').max = replay.duration;
let resume = false;  // it stops while the bar is dragged
get('time').addEventListener('pointerdown', () => { resume = playing; play(false); });
for (const event of ['pointerup', 'pointercancel']) get('time').addEventListener(event, () => { if (resume) play(true); resume = false; });
get('time').addEventListener('input', (event) => goTo(Number(event.target.value)));
get('speed').addEventListener('change', () => { backwards = false; });
view.controls.addEventListener('start', () => { get('director').checked = false; });  // the user moves the camera
document.addEventListener('keydown', (event) => {
  if (event.ctrlKey || event.altKey || event.metaKey || event.target.closest('select, button, a, input[type="checkbox"]')) return;
  const action = { ' ': () => play(!playing), ArrowLeft: () => step(-1), ArrowRight: () => step(1) }[event.key];
  if (!action) return;
  event.preventDefault();
  action();
});
for (const [time, centimeters] of SHOTS) {
  const mark = document.createElement('span');
  mark.style.setProperty('--at', time / replay.duration);
  mark.classList.toggle('hit', centimeters === 0);
  get('marks').append(mark);
}

let last = null;
function frame(now) {
  if (playing && last !== null) {
    if (restart && waiting <= 0) goTo(0);
    advance(Math.min(now - last, 100) / 1000);
  }
  last = now;
  show();
  requestAnimationFrame(frame);
}
showPlaying();
for (const id of ['play', 'back', 'forward', 'time', 'speed', 'director']) get(id).disabled = false;
requestAnimationFrame(frame);
