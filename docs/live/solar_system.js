// SPDX-License-Identifier: LGPL-3.0-or-later
// Copyright (C) 2025-2026 Juan Jose Quiroz Omana
//
// The solar system example (examples/solar_system.cpp) in the browser. MuJoCo moves the bodies, and this program gives it the
// attraction between them at each step. The names and the values are those of the example, which explains them.

import * as THREE from 'three';
import { MujocoView } from './mujoco_view.js';

const DAYS_PER_SECOND = 20;  // of the simulation. The page can go faster or slower
const LENGTH = 1e10, MASS = 1e24, TIME = DAYS_PER_SECOND * 86400;
const G = 6.6743e-11 * MASS * TIME ** 2 / LENGTH ** 3;
const SUN_TURN = 25.4, TURNS_SLOWER = 50;

// radius: km; distance: 1e6 km, and speed: km/s, both where it is closest to the Sun; direction and tilt: degrees; turn and year: days
const PLANETS = [
  { name: 'Mercury', radius: 2440, distance: 46.000, speed: 58.97, direction: 77.5, tilt: 0, turn: 58.646, year: 87.969, color: 0x998f85 },
  { name: 'Venus', radius: 6052, distance: 107.480, speed: 35.26, direction: 131.6, tilt: 177.4, turn: 243.02, year: 224.701, color: 0xedcc80 },
  { name: 'Earth', radius: 6371, distance: 147.095, speed: 30.29, direction: 102.9, tilt: 23.4, turn: 0.99727, year: 365.256, color: 0x408cff },
  { name: 'Mars', radius: 3390, distance: 206.650, speed: 26.50, direction: 336.1, tilt: 25.2, turn: 1.02596, year: 686.980, color: 0xe66b38 },
  { name: 'Jupiter', radius: 69911, distance: 740.595, speed: 13.72, direction: 14.7, tilt: 3.1, turn: 0.41354, year: 4332.589, color: 0xd9ad80 },
  { name: 'Saturn', radius: 58232, distance: 1357.554, speed: 10.14, direction: 92.6, tilt: 26.7, turn: 0.44401, year: 10759.22, color: 0xebd194 },
  { name: 'Uranus', radius: 25362, distance: 2732.696, speed: 7.13, direction: 170.9, tilt: 97.8, turn: 0.71833, year: 30685.4, color: 0x99e0eb },
  { name: 'Neptune', radius: 24622, distance: 4471.050, speed: 5.47, direction: 44.9, tilt: 28.3, turn: 0.67125, year: 60189.0, color: 0x4d7aff },
];
const BODIES = 1 + PLANETS.length;  // the body 0 is the Sun, and k the planet k - 1

/** How far from the Sun a planet is drawn, and its size */
const drawnDistance = (distance) => 3 * Math.sqrt(distance * LENGTH / 1.496e11);
const drawnRadius = (planet) => 0.2 * Math.sqrt(planet.radius / 6371);

const get = (id) => document.getElementById(id);
const radians = THREE.MathUtils.degToRad;
const still = matchMedia('(prefers-reduced-motion: reduce)').matches;

const view = await MujocoView.create(get('view'), 'solar_system.xml', { lights: false }).catch((error) => {
  get('state').textContent = `It could not start: ${error.message ?? error}`;
  throw error;
});
get('state').textContent = '';
const { model, data, mujoco } = view;
const masses = Array.from({ length: BODIES }, (_, k) => model.body_mass[k + 1]);

/*********************************************
 * THE PHYSICS
 * *******************************************/

let sunMass = 1;  // times the real one
let changed;  // since the start, the user changed the mass of the Sun
let turned, previous, yearStart, measured;  // to measure the years, until each planet completes a turn

/** The position and the velocity of a planet from the Sun, in their plane */
function fromSun(k) {
  const { qpos, qvel } = data, p = 7 * k, v = 6 * k;
  return [qpos[p] - qpos[0], qpos[p + 1] - qpos[1], qvel[v] - qvel[0], qvel[v + 1] - qvel[1]];
}

/** Puts the bodies in their places, with their velocities */
function start() {
  view.reset();
  const { qpos, qvel } = data;
  const set = (k, tilt, p, v, turn) => {
    qpos.set([...p, 0, Math.cos(tilt / 2), 0, Math.sin(tilt / 2), 0], 7 * k);
    qvel.set([...v, 0, 0, 0, 2 * Math.PI * DAYS_PER_SECOND / turn / TURNS_SLOWER], 6 * k);
  };
  const momentum = [0, 0];
  PLANETS.forEach((planet, i) => {
    const angle = radians(planet.direction), c = Math.cos(angle), s = Math.sin(angle);
    const d = planet.distance * 1e9 / LENGTH, speed = planet.speed * 1000 * TIME / LENGTH;
    set(i + 1, radians(planet.tilt), [d * c, d * s], [-speed * s, speed * c], planet.turn);
    momentum[0] -= masses[i + 1] * speed * s;
    momentum[1] += masses[i + 1] * speed * c;
  });
  // The Sun moves too, so that all together stay in the same place
  set(0, 0, [0, 0], momentum.map((x) => -x / masses[0]), SUN_TURN);
  mujoco.mj_forward(model, data);
  changed = false;
  measureYears();
}

/** The attraction between each pair of bodies, and a step. The views of the data are taken once for many steps, since it is slow */
const x = new Float64Array(3 * BODIES), force = new Float64Array(3 * BODIES);
function advance(steps) {
  const { qpos, xfrc_applied: applied } = data;
  for (let n = 0; n < steps; n++) {
    force.fill(0);
    for (let a = 0; a < BODIES; a++) {
      for (let i = 0; i < 3; i++) x[3 * a + i] = qpos[7 * a + i];
      for (let b = 0; b < a; b++) {
        const dx = x[3 * b] - x[3 * a], dy = x[3 * b + 1] - x[3 * a + 1], dz = x[3 * b + 2] - x[3 * a + 2];
        const d = Math.sqrt(dx * dx + dy * dy + dz * dz), f = G * masses[a] * masses[b] / (d * d * d);
        // Another mass of the Sun changes how much it attracts, but not how much it is accelerated: its inertia changes too
        const onA = b === 0 ? sunMass * f : f;
        force[3 * a] += onA * dx; force[3 * a + 1] += onA * dy; force[3 * a + 2] += onA * dz;
        force[3 * b] -= f * dx; force[3 * b + 1] -= f * dy; force[3 * b + 2] -= f * dz;
      }
    }
    for (let a = 0; a < BODIES; a++)  // the body 0 of MuJoCo is the world
      for (let i = 0; i < 3; i++) applied[6 * (a + 1) + i] = force[3 * a + i];
    mujoco.mj_step(model, data);
    countTurns(qpos);
  }
}

/** The years are measured from now */
function measureYears() {
  turned = PLANETS.map(() => 0);
  previous = PLANETS.map((_, i) => { const [px, py] = fromSun(i + 1); return Math.atan2(py, px); });
  yearStart = data.time;
  measured = PLANETS.map(() => null);
}

function countTurns(qpos) {
  for (let i = 0; i < PLANETS.length; i++) {
    if (measured[i] !== null) continue;
    const angle = Math.atan2(qpos[7 * i + 8] - qpos[1], qpos[7 * i + 7] - qpos[0]);
    let turn = angle - previous[i];
    if (turn > Math.PI) turn -= 2 * Math.PI;
    if (turn < -Math.PI) turn += 2 * Math.PI;
    turned[i] += turn;
    previous[i] = angle;
    if (turned[i] < 2 * Math.PI) continue;
    measured[i] = DAYS_PER_SECOND * (data.time - yearStart);
    say(changed ? `A year of ${PLANETS[i].name} is now ${days(measured[i])}`
      : `A year of ${PLANETS[i].name}: ${days(measured[i])} (real: ${days(PLANETS[i].year)})`);
  }
}

/** The conic of Kepler for the position and the velocity that a planet has now: where it goes if only the Sun attracts it */
function kepler(i) {
  const [px, py, vx, vy] = fromSun(i + 1), d = Math.hypot(px, py), h = px * vy - py * vx;
  const mu = G * (sunMass * masses[0] + masses[i + 1]), p = h * h / mu;
  const ex = vy * h / mu - px / d, ey = -vx * h / mu - py / d;
  return { p, eccentricity: Math.hypot(ex, ey), direction: Math.atan2(ey, ex) };
}

/*********************************************
 * HOW IT IS DRAWN
 * *******************************************/

const { scene, camera, controls } = view;
scene.background = new THREE.Color(0x030409);
camera.far = 400;
controls.maxDistance = 90;
const loader = new THREE.TextureLoader();
const image = (name) => {
  const texture = loader.load(`solar_system/${name.toLowerCase()}.webp`);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 8;
  return texture;
};
const ball = new THREE.SphereGeometry(1, 64, 40).rotateX(Math.PI / 2);  // its poles are along z

scene.add(new THREE.PointLight(0xfff7eb, 3.2, 0, 0), new THREE.AmbientLight(0xffffff, 0.12));  // it reaches any distance
const sun = new THREE.Mesh(ball, new THREE.MeshBasicMaterial({ map: image('sun') }));
sun.add(new THREE.Sprite(new THREE.SpriteMaterial({ map: glow(), blending: THREE.AdditiveBlending, depthWrite: false })));
sun.children[0].scale.setScalar(5);
const planets = PLANETS.map((planet) => {
  const mesh = new THREE.Mesh(ball, new THREE.MeshStandardMaterial({ map: image(planet.name), roughness: 0.9 }));
  mesh.scale.setScalar(drawnRadius(planet));
  return mesh;
});
planets[5].add(rings());
const balls = [sun, ...planets];
const orbits = PLANETS.map(({ color }) => {
  const line = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.8 }));
  line.frustumCulled = false;
  return line;
});
const sky = stars();
scene.add(...balls, ...orbits, sky);

function glow() {
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = 256;
  const c = canvas.getContext('2d'), gradient = c.createRadialGradient(128, 128, 45, 128, 128, 128);
  gradient.addColorStop(0, 'rgba(255, 150, 50, 0.75)');
  gradient.addColorStop(0.35, 'rgba(255, 110, 25, 0.2)');
  gradient.addColorStop(1, 'rgba(255, 90, 10, 0)');
  c.fillStyle = gradient;
  c.fillRect(0, 0, 256, 256);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}

/** The rings of Saturn, for a radius of 1. Their image goes from the inside to the outside */
function rings() {
  const inside = 1.24, outside = 2.27, shape = new THREE.RingGeometry(inside, outside, 160);
  const { uv, position } = shape.attributes;
  for (let i = 0; i < uv.count; i++)
    uv.setXY(i, (Math.hypot(position.getX(i), position.getY(i)) - inside) / (outside - inside), 0.5);
  const map = image('rings');
  return new THREE.Mesh(shape, new THREE.MeshBasicMaterial({ map, alphaMap: map, transparent: true, side: THREE.DoubleSide, depthWrite: false }));
}

function stars() {
  let seed = 7;  // always the same sky
  const random = () => { seed = (seed * 48271) % 2147483647; return seed / 2147483647; };
  const points = [], colors = [];
  for (let k = 0; k < 2200; k++) {
    const z = 2 * random() - 1, angle = 2 * Math.PI * random(), flat = 350 * Math.sqrt(1 - z * z);
    points.push(flat * Math.cos(angle), flat * Math.sin(angle), 350 * z);
    const light = 0.08 + 0.92 * random() ** 6, warm = random();
    colors.push(light * (0.8 + 0.2 * warm), light * 0.9, light * (1 - 0.2 * warm));
  }
  const shape = new THREE.BufferGeometry();
  shape.setAttribute('position', new THREE.Float32BufferAttribute(points, 3));
  shape.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
  return new THREE.Points(shape, new THREE.PointsMaterial({ size: 1.3 * view.renderer.getPixelRatio(), sizeAttenuation: false, vertexColors: true, depthWrite: false }));
}

function drawOrbits() {
  const farthest = 2e4;
  orbits.forEach((line, i) => {
    const { p, eccentricity: e, direction } = kepler(i);
    // If it is not an ellipse, only the part up to that distance
    const last = e > 0 ? Math.acos(THREE.MathUtils.clamp((p / farthest - 1) / e, -1, 1)) : Math.PI;
    const points = [];
    for (let k = -240; k <= 240; k++) {
      const angle = last * k / 240, d = drawnDistance(Math.min(farthest, p / (1 + e * Math.cos(angle))));
      points.push(new THREE.Vector3(d * Math.cos(angle + direction), d * Math.sin(angle + direction), 0));
    }
    line.geometry.setFromPoints(points);
  });
}

/** Puts what is seen in the directions of the real bodies. The Sun is always in the center */
function place() {
  const { qpos } = data;
  balls.forEach((mesh, k) => {
    const q = 7 * k + 3;
    mesh.quaternion.set(qpos[q + 1], qpos[q + 2], qpos[q + 3], qpos[q]);
    if (k === 0) return;
    const [px, py] = fromSun(k), d = Math.hypot(px, py), scale = drawnDistance(d) / d;
    mesh.position.set(px * scale, py * scale, 0);
  });
  sun.visible = sunMass > 0;
  sun.scale.setScalar(Math.max(1e-3, Math.cbrt(sunMass)));  // with the same density
  sky.position.copy(camera.position);
}

/*********************************************
 * THE CAMERA
 * *******************************************/

let followed = -1;  // the body, or -1: all of them
let flight = null;
const whole = () => Math.max(27, 26 * get('view').clientHeight / get('view').clientWidth + 13);
const center = () => (followed < 0 ? new THREE.Vector3(0, -5, 0) : balls[followed].position.clone());

/** From where a body is seen: from the side of its day */
function offset() {
  const [azimuth, elevation, distance] = followed < 0 ? [90, -35, whole()]
    : followed === 0 ? [90, -20, 6]
      : [Math.atan2(balls[followed].position.y, balls[followed].position.x) * 180 / Math.PI + 50, -14, 7 * balls[followed].scale.x];
  const a = radians(azimuth), e = radians(elevation);
  return new THREE.Vector3(Math.cos(e) * Math.cos(a), Math.cos(e) * Math.sin(a), Math.sin(e)).multiplyScalar(-distance);
}

function follow(k) {
  followed = k;
  get('followed').value = k;
  controls.minDistance = k < 0 ? 1.5 : 1.3 * balls[k].scale.x;
  flight = { target: controls.target.clone(), offset: camera.position.clone().sub(controls.target), to: offset(), passed: still ? 1 : 0 };
}

function moveCamera(seconds) {
  const target = center();
  if (flight) {
    flight.passed = Math.min(1, flight.passed + seconds / 1.2);
    const s = flight.passed ** 2 * (3 - 2 * flight.passed);
    // The distance changes by the same factor in the same time: it is seen as a steady motion
    const from = flight.offset.length(), to = flight.to.length(), direction = flight.offset.clone().divideScalar(from).lerp(flight.to.clone().divideScalar(to), s);
    controls.target.lerpVectors(flight.target, target, s);
    camera.position.copy(controls.target).addScaledVector(direction.normalize(), from * (to / from) ** s);
    if (flight.passed === 1) flight = null;
  } else {
    camera.position.add(target).sub(controls.target);
    controls.target.copy(target);
  }
}
controls.addEventListener('start', () => {
  if (flight) flight.passed = 1;
});

/*********************************************
 * THE PAGE
 * *******************************************/

const say = (text) => { get('speech').textContent = text; };
const number = (value, digits) => value.toLocaleString('en', { minimumFractionDigits: digits, maximumFractionDigits: digits });
const days = (value) => (value < 3000 ? `${number(value, 1)} days` : `${number(value / 365.25, 1)} years`);
const setText = (id, text) => { if (get(id).textContent !== text) get(id).textContent = text; };

function describe() {
  setText('now', `Day ${number(DAYS_PER_SECOND * data.time, 0)}`);
  if (followed < 1) return setText('details', '');
  const [px, py, vx, vy] = fromSun(followed), i = followed - 1;
  const year = measured[i] === null ? '' : `, year: ${days(measured[i])}`;
  return setText('details', `${PLANETS[i].name}: ${number(Math.hypot(px, py) * LENGTH / 1e9, 1)} million km from the Sun, `
    + `${number(Math.hypot(vx, vy) * LENGTH / TIME / 1000, 1)} km/s${year}`);
}

const labels = ['Sun', ...PLANETS.map(({ name }) => name)].map((name, k) => {
  const label = document.createElement('span');
  label.textContent = name;
  get('names').append(label);
  if (k > 0) get('followed').append(new Option(name, k));
  return label;
});
function drawLabels() {
  labels.forEach((label, k) => {
    const { x: px, y: py, z: pz } = balls[k].position;
    const [u, v, depth] = view.project([px, py, pz + 1.25 * balls[k].scale.x]);
    label.hidden = depth > 1 || k === followed || k === 0;
    label.style.transform = `translate(${u}px, ${v}px) translate(-50%, -100%)`;
  });
}

/** The body that is seen closest to the pointer */
function pick(event) {
  const box = get('view').getBoundingClientRect();
  let best = null, closest = event.pointerType === 'touch' ? 34 : 22;
  balls.forEach((mesh, k) => {
    const [u, v, depth] = view.project(mesh.position.toArray());
    if (depth > 1) return;
    const edge = mesh.scale.x / camera.position.distanceTo(mesh.position) / Math.tan(radians(camera.fov / 2)) * box.height / 2;
    const away = Math.hypot(event.clientX - box.left - u, event.clientY - box.top - v) - edge;
    if (away < closest) [closest, best] = [away, k];
  });
  return best;
}

function startAgain() {
  sunMass = 1;
  get('mass').value = 1;
  start();
  showMass();
  drawOrbits();
  say('Nothing makes the planets follow the lines, the ellipses of Kepler. But they do!');
}

const showMass = () => { get('mass_text').textContent = `${Number(get('mass').value).toFixed(2)}x`; };
const showPlaying = () => { get('play').textContent = playing ? 'Pause' : 'Play'; };

function changeMass() {
  sunMass = Number(get('mass').value);
  changed = true;
  showMass();
  measureYears();
  drawOrbits();
  const away = PLANETS.filter((_, i) => kepler(i).eccentricity >= 1).map(({ name }) => name);
  if (sunMass === 0) say('Without the Sun, nothing holds the planets: they all fly away');
  else if (away.length === PLANETS.length) say('This Sun is too weak: all the planets escape');
  else if (away.length > 3) say(`This Sun is too weak: ${away.length} of the 8 planets escape`);
  else if (away.length) say(`This Sun is too weak for ${new Intl.ListFormat('en').format(away)}: ${away.length > 1 ? 'they escape' : 'it escapes'}`);
  else if (sunMass < 1) say('A lighter Sun attracts less: the orbits are larger, and the years longer');
  else if (sunMass > 1) say('A heavier Sun attracts more: the orbits are smaller, and the years shorter');
  else say('The Sun is the real one again, but the planets are not where they were');
}

let playing = !still;
get('play').addEventListener('click', () => { playing = !playing; showPlaying(); });
get('reset').addEventListener('click', startAgain);
get('mass').addEventListener('input', changeMass);
get('followed').addEventListener('change', (event) => follow(Number(event.target.value)));
let down = null;
get('view').addEventListener('pointerdown', (event) => { down = [event.clientX, event.clientY]; });
get('view').addEventListener('pointerup', (event) => {
  if (down && Math.hypot(event.clientX - down[0], event.clientY - down[1]) < 5) {  // not a drag, which turns the camera
    const k = pick(event);
    if (k !== null && k !== followed) follow(k);
  }
  down = null;
});
get('view').addEventListener('pointermove', (event) => {
  if (!event.buttons && event.pointerType === 'mouse') get('view').classList.toggle('over', pick(event) !== null);
});

startAgain();
view.setCameraView({ target: [0, -5, 0], distance: whole(), azimuth: 90, elevation: -35 });
let distance = whole();
new ResizeObserver(() => {
  if (!get('view').clientWidth || !get('view').clientHeight) return;
  if (followed < 0) view.zoom(whole() / distance);  // it keeps what the user did with the camera
  distance = whole();
}).observe(get('view'));

let last = null, late = 0;
function frame(now) {
  const seconds = last === null ? 0 : Math.min(now - last, 100) / 1000;
  last = now;
  if (playing) late += seconds * Number(get('speed').value) / DAYS_PER_SECOND;
  const end = performance.now() + 14;  // a slow computer simulates fewer days, but it does not stop
  while (late >= view.timestep && performance.now() < end) {
    const steps = Math.min(20, Math.floor(late / view.timestep));
    advance(steps);
    late -= steps * view.timestep;
  }
  if (late >= view.timestep) late = 0;
  place();
  moveCamera(seconds);
  view.draw();
  drawLabels();
  describe();
  requestAnimationFrame(frame);
}
showPlaying();
for (const id of ['play', 'reset', 'speed', 'followed', 'mass']) get(id).disabled = false;
requestAnimationFrame(frame);
