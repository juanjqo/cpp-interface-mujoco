// SPDX-License-Identifier: LGPL-3.0-or-later
// Copyright (C) 2025-2026 Juan Jose Quiroz Omana
//
// Replays a movement in a MujocoView. It is the file that tools/web_replay makes from a recording of the simulator.

import * as THREE from 'three';

const JUMP = 1;  // m: a free body that moves more than this between two samples was placed there, it did not go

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

  /** Adds the trail of a free body, from the last time that it was placed somewhere. Call its function after setTime() */
  addTrail(name, { radius, length, color, opacity }) {
    const body = this.bodies.indexOf(name);
    let first = 0;
    for (let k = 0; k < this.samples - 1; k++) if (this._jumps(body, k)) first = k + 1;
    const points = [], travelled = [0];
    for (let k = first; k < this.samples; k++) {
      points.push(new THREE.Vector3(...this.position(body, k)));
      if (k > first) travelled.push(travelled.at(-1) + points.at(-1).distanceTo(points.at(-2)));
    }
    const segments = points.length - 1, sides = 6;
    const curve = new THREE.Curve();
    let tangent = new THREE.Vector3(1, 0, 0);
    curve.getPointAt = (u) => points[Math.round(u * segments)].clone();
    curve.getTangentAt = (u) => {
      const k = Math.min(Math.round(u * segments), segments - 1), move = points[k + 1].clone().sub(points[k]);
      if (move.length() > 1e-4) tangent = move.normalize();
      return tangent.clone();
    };
    const material = new THREE.MeshBasicMaterial({ color, transparent: true, opacity, depthWrite: false });
    const tube = new THREE.Mesh(new THREE.TubeGeometry(curve, segments, radius, sides), material);
    // From the last sample to the body
    const tip = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, 1, sides).rotateX(Math.PI / 2), material);
    tube.frustumCulled = false;
    this.view.scene.add(tube, tip);
    return (t) => {
      const last = Math.min(Math.floor(t * this.rate) - first, segments);
      tube.visible = last > 0;
      tip.visible = last >= 0 && last < segments;
      if (last < 0) return;
      let start = 0;
      while (travelled[last] - travelled[start] > length) start++;
      tube.geometry.setDrawRange(6 * sides * start, 6 * sides * (last - start));
      if (!tip.visible) return;
      const end = points[last].clone().lerp(points[last + 1], t * this.rate - first - last), size = end.distanceTo(points[last]);
      tip.visible = size > 1e-4;
      tip.position.copy(points[last]).lerp(end, 0.5);
      tip.lookAt(end);
      tip.scale.set(1, 1, size);
    };
  }
}
