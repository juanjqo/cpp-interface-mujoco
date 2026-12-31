// SPDX-License-Identifier: LGPL-3.0-or-later
// Copyright (C) 2025-2026 Juan Jose Quiroz Omana
//
// Replays a movement in a MujocoView. It is the file that tools/web_replay makes from a recording of the simulator.

import * as THREE from 'three';

const JUMP = 1;  // m: a free body that moves more than this between two samples was placed there, it did not go

// The air behind something fast, as add_wake() in src/Particles.cpp: a tube with rings, which bends what is behind it and shines a bit
const WAKE_SIDES = 22, WAKE_RING_PARTS = 7;
const WAKE_RING = 2.6;  // the distance between two rings, for each meter of radius

const WAKE_VERTEX = `
attribute vec3 along;
attribute vec2 passed;  // the distance along the path, and when the body passed
uniform float radius, duration, opacity, time, end, total;
varying vec3 vPosition, vNormal;
varying float vRadius, vSeen, vApart;

const float RING = ${WAKE_RING.toFixed(2)}, PI = 3.14159265;

// The air opens behind, with a sharp ring at each step
float radiusAt(float s) {
  float open = 0.95 + 1.0 - exp(-(end - s) / (16.0 * radius));
  float wave = 0.5 + 0.5 * cos(2.0 * PI * fract(s / (RING * radius)));
  return radius * open * (0.88 + 0.26 * wave * wave * wave * wave);
}

void main() {
  float s = passed.x, behind = max(end - s, 0.0), age = clamp((time - passed.y) / duration, 0.0, 1.0);
  float h = 0.5 * RING * radius / ${WAKE_RING_PARTS.toFixed(1)};
  float slope = (radiusAt(s + h) - radiusAt(s - h)) / (2.0 * h);
  vRadius = radiusAt(s);
  vec4 p = modelViewMatrix * vec4(position + vRadius * normal, 1.0);
  vPosition = p.xyz;
  vNormal = normalMatrix * normalize(normal - slope * along);
  vSeen = opacity * min(1.0, behind / (1.5 * radius)) * clamp((total - behind) / (0.2 * total), 0.0, 1.0) * pow(1.0 - age, 1.3);
  vApart = min(1.0, RING * radius / (0.03 * length(p.xyz)));  // far away the rings are together: they would be a white line
  gl_Position = projectionMatrix * p;
}`;

const WAKE_FRAGMENT = `
uniform sampler2D image;
uniform mat4 projectionMatrix;
varying vec3 vPosition, vNormal;
varying float vRadius, vSeen, vApart;

void main() {
  vec3 normal = normalize(vNormal), view = normalize(-vPosition);
  vec3 light = normalize((viewMatrix * vec4(0.3, -0.4, 0.85, 0.0)).xyz);
  float facing = clamp(dot(normal, view), 0.0, 1.0), rim = pow(1.0 - facing, 3.0), lit = dot(normal, light);
  float shine = pow(max(0.0, dot(normal, normalize(view + light))), 24.0);
  // As a lens: what is seen comes from another point of the image, farther where the surface is more inclined
  vec4 from = projectionMatrix * vec4(vPosition - 0.4 * vRadius * vec3(normal.xy, 0.0), 1.0);
  vec3 behind = texture2D(image, clamp(0.5 + 0.5 * from.xy / from.w, 0.0, 1.0)).rgb * (1.0 - 0.22 * max(0.0, -lit) - 0.12 * rim);
  float a = min(1.0, 1.6 * vSeen), b = clamp(vApart * vSeen * (0.55 * shine + 0.30 * rim + 0.06 * max(0.0, lit)), 0.0, 1.0);
  gl_FragColor = vec4(behind * a * (1.0 - b) + vec3(b), 1.0 - (1.0 - a) * (1.0 - b));
}`;

/** What is drawn before the first wake of each image, which is what is seen through them */
class ImageSoFar {
  size = new THREE.Vector2();
  frame = -1;

  get(renderer) {
    if (this.frame === renderer.info.render.frame) return this.texture;
    this.frame = renderer.info.render.frame;
    const size = renderer.getDrawingBufferSize(new THREE.Vector2());
    if (!this.texture || !size.equals(this.size)) {
      this.texture?.dispose();
      this.texture = new THREE.FramebufferTexture(size.x, size.y);
      this.texture.minFilter = this.texture.magFilter = THREE.LinearFilter;
      this.size.copy(size);
    }
    renderer.copyFramebufferToTexture(this.texture);
    return this.texture;
  }
}

export class Replay {
  static async load(view, file) {
    const answer = await fetch(file);
    if (!answer.ok) throw new Error(`${file}: ${answer.status}`);
    return new Replay(view, await answer.arrayBuffer());
  }

  constructor(view, buffer) {
    const bytes = new DataView(buffer), size = bytes.getUint32(0, true);
    const { rate, samples, joints, bodies, minimum, step } = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 4, size)));
    this.view = view;
    this.rate = rate;
    this.samples = samples;
    this.duration = (samples - 1) / rate;
    this.bodies = bodies;
    this.joints = joints.length;
    // The coordinates: each one has its samples in a row
    this.values = minimum.map((low, c) => {
      const values = new Float32Array(samples);
      let sum = 0;
      for (let k = 0; k < samples; k++) {
        sum = (sum + bytes.getUint16(4 + size + 2 * (c * samples + k), true)) & 0xffff;
        values[k] = low + step[c] * sum;
      }
      return values;
    });
    const m = view.model;
    this.address = [...joints.map((name) => m.jnt_qposadr[m.jnt(name).id]),
                    ...bodies.map((name) => m.jnt_qposadr[m.body_jntadr[m.body(name).id]])];
  }

  /** The position of a free body in a sample */
  position(body, sample) {
    const c = this.joints + 7 * body;
    return [0, 1, 2].map((i) => this.values[c + i][sample]);
  }

  /** The state of the scene at an instant, between two samples */
  setTime(t) {
    const at = Math.max(0, Math.min(t * this.rate, this.samples - 1));
    const k = Math.min(Math.floor(at), this.samples - 2), f = at - k;
    const qpos = this.view.data.qpos, { values, joints, address } = this;
    const between = (c, fraction) => values[c][k] + fraction * (values[c][k + 1] - values[c][k]);
    for (let j = 0; j < joints; j++) qpos[address[j]] = between(j, f);
    this.bodies.forEach((_, b) => {
      const c = joints + 7 * b, a = address[joints + b];
      const fraction = f < 1 && this._jumps(b, k) ? 0 : f;
      for (let i = 0; i < 7; i++) qpos[a + i] = between(c + i, fraction);  // MuJoCo normalizes the quaternion
    });
    this.view.mujoco.mj_kinematics(this.view.model, this.view.data);
  }

  _jumps(body, sample) {
    const c = this.joints + 7 * body;
    return Math.hypot(...[0, 1, 2].map((i) => this.values[c + i][sample + 1] - this.values[c + i][sample])) > JUMP;
  }

  /**
   * Adds the air that a free body leaves behind, from the last time that it was placed somewhere: as Simulator::TRAIL_STYLE::AIR.
   * The radius is that of the body, and the air is still after the duration, in seconds. Call its function after setTime()
   */
  addWake(name, { radius, duration, opacity }) {
    const body = this.bodies.indexOf(name);
    let first = 0;
    for (let k = 0; k < this.samples - 1; k++) if (this._jumps(body, k)) first = k + 1;
    const points = [], travelled = [0];
    for (let k = first; k < this.samples; k++) {
      points.push(new THREE.Vector3(...this.position(body, k)));
      if (k > first) travelled.push(travelled.at(-1) + points.at(-1).distanceTo(points.at(-2)));
    }
    const travelledAt = (t) => {
      const at = Math.max(0, Math.min(t * this.rate - first, points.length - 1)), k = Math.min(Math.floor(at), points.length - 2);
      return travelled[k] + (at - k) * (travelled[k + 1] - travelled[k]);
    };

    // The sections of the tube are always at the same places of the path, so the rings do not move. The shader gives them their radius
    const part = WAKE_RING * radius / WAKE_RING_PARTS, sections = Math.floor(travelled.at(-1) / part) + 1;
    const centers = [], ages = [];
    for (let i = 0, k = 0; i < sections; i++) {
      while (k < points.length - 2 && travelled[k + 1] < i * part) k++;
      const size = travelled[k + 1] - travelled[k], f = size > 0 ? (i * part - travelled[k]) / size : 0;
      centers.push(points[k].clone().lerp(points[k + 1], f));
      ages.push((first + k + f) / this.rate);
    }
    const vertices = sections * WAKE_SIDES;
    const position = new Float32Array(3 * vertices), normal = new Float32Array(3 * vertices), along = new Float32Array(3 * vertices);
    const passed = new Float32Array(2 * vertices), index = [];
    const x = new THREE.Vector3(0, 0, 1), y = new THREE.Vector3(), z = new THREE.Vector3(1, 0, 0), radial = new THREE.Vector3();
    for (let i = 0, v = 0; i < sections; i++) {
      const move = centers[Math.min(i + 1, sections - 1)].clone().sub(centers[Math.max(i - 1, 0)]);
      if (move.length() > 1e-9) z.copy(move.normalize());
      x.addScaledVector(z, -x.dot(z));  // the frames turn as little as possible from one to the next one
      if (x.length() < 1e-4) x.set(z.y, z.z, z.x).cross(z);
      y.crossVectors(z, x.normalize());
      for (let k = 0; k < WAKE_SIDES; k++, v++) {
        const angle = 2 * Math.PI * k / WAKE_SIDES, next = i * WAKE_SIDES + (k + 1) % WAKE_SIDES;
        radial.copy(x).multiplyScalar(Math.cos(angle)).addScaledVector(y, Math.sin(angle));
        centers[i].toArray(position, 3 * v);
        radial.toArray(normal, 3 * v);
        z.toArray(along, 3 * v);
        passed.set([i * part, ages[i]], 2 * v);
        if (i + 1 < sections) index.push(v, next, next + WAKE_SIDES, v, next + WAKE_SIDES, v + WAKE_SIDES);
      }
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(position, 3));
    geometry.setAttribute('normal', new THREE.BufferAttribute(normal, 3));
    geometry.setAttribute('along', new THREE.BufferAttribute(along, 3));
    geometry.setAttribute('passed', new THREE.BufferAttribute(passed, 2));
    geometry.setIndex(index);

    this.image ??= new ImageSoFar();
    const uniforms = {
      image: { value: null }, radius: { value: radius }, duration: { value: duration },
      opacity: { value: opacity }, time: { value: 0 }, end: { value: 0 }, total: { value: 1 },
    };
    const material = new THREE.ShaderMaterial({
      uniforms, vertexShader: WAKE_VERTEX, fragmentShader: WAKE_FRAGMENT, transparent: true, depthWrite: false, premultipliedAlpha: true,
    });
    const tube = new THREE.Mesh(geometry, material);
    tube.frustumCulled = false;
    tube.onBeforeRender = (renderer) => {
      uniforms.image.value = this.image.get(renderer);
      material.uniformsNeedUpdate = true;
    };
    this.view.scene.add(tube);
    return (t) => {
      const end = travelledAt(t), start = travelledAt(Math.max(t - duration, first / this.rate));
      const from = Math.ceil(start / part), to = Math.min(Math.floor(end / part), sections - 1);
      tube.visible = t * this.rate > first && to - from > 2;
      uniforms.time.value = t;
      uniforms.end.value = end;
      uniforms.total.value = Math.max(end - start, 1e-6);
      geometry.setDrawRange(6 * WAKE_SIDES * from, 6 * WAKE_SIDES * (to - from));
    };
  }
}
