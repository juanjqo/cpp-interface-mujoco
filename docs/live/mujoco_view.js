// SPDX-License-Identifier: LGPL-3.0-or-later
// Copyright (C) 2025-2026 Juan Jose Quiroz Omana
//
// Runs a MuJoCo model in the browser, with the official WebAssembly package of MuJoCo, and draws it with three.js.
// The model is the MJCF file that Simulator::save_model() writes. Only the geometries without files are drawn, for now.

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import loadMujoco from 'mujoco';

const GEOM = { SPHERE: 2, CAPSULE: 3, ELLIPSOID: 4, CYLINDER: 5, BOX: 6 };  // mjtGeom

function geometry(type, size) {
  const [a, b, c] = size;
  switch (type) {
    case GEOM.SPHERE: return new THREE.SphereGeometry(a, 32, 20);
    case GEOM.ELLIPSOID: return new THREE.SphereGeometry(1, 32, 20).scale(a, b, c);
    case GEOM.BOX: return new THREE.BoxGeometry(2 * a, 2 * b, 2 * c);
    // Those of three.js are along y, and those of MuJoCo along z
    case GEOM.CAPSULE: return new THREE.CapsuleGeometry(a, 2 * b, 6, 14).rotateX(Math.PI / 2);
    case GEOM.CYLINDER: return new THREE.CylinderGeometry(a, a, 2 * b, 32).rotateX(Math.PI / 2);
    default: return null;
  }
}

export class MujocoView {
  /** Loads MuJoCo and the model in the file, and draws it in the canvas */
  static async create(canvas, file) {
    const [mujoco, xml] = await Promise.all([
      loadMujoco(),
      fetch(file).then((answer) => {
        if (!answer.ok) throw new Error(`${file}: ${answer.status}`);
        return answer.text();
      }),
    ]);
    return new MujocoView(canvas, mujoco, xml);
  }

  constructor(canvas, mujoco, xml) {
    this.mujoco = mujoco;
    this.model = mujoco.MjModel.from_xml_string(xml);
    this.data = new mujoco.MjData(this.model);
    this.timestep = this.model.opt.timestep;
    mujoco.mj_forward(this.model, this.data);

    this.canvas = canvas;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(45, 1, 0.01, 100);  // the field of view of MuJoCo's free camera
    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enablePan = false;
    this._makeLights();
    this._makeGeoms();
  }

  _makeLights() {
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x8890a8, 1.5));
    const head = new THREE.DirectionalLight(0xffffff, 1.4);  // it moves with the camera
    head.position.set(0.3, 0.4, 1);
    this.camera.add(head);
    this.scene.add(this.camera);
    const light = new THREE.DirectionalLight(0xffffff, 1.8);
    light.position.set(-1, -2, 3);
    this.scene.add(light);
  }

  _makeGeoms() {
    const m = this.model;
    const materials = new Map();
    const material = (geom) => {
      const id = m.geom_matid[geom];
      const rgba = id >= 0 ? m.mat_rgba.slice(4 * id, 4 * id + 4) : m.geom_rgba.slice(4 * geom, 4 * geom + 4);
      const key = `${id}:${rgba.join()}`;
      if (!materials.has(key))
        materials.set(key, new THREE.MeshStandardMaterial({
          color: new THREE.Color().setRGB(rgba[0], rgba[1], rgba[2], THREE.SRGBColorSpace),
          roughness: id >= 0 && m.mat_roughness[id] >= 0 ? m.mat_roughness[id] : 0.5,
          transparent: rgba[3] < 1, opacity: rgba[3],
        }));
      return materials.get(key);
    };
    this.meshes = [];
    for (let g = 0; g < m.ngeom; g++) {
      const shape = geometry(m.geom_type[g], m.geom_size.slice(3 * g, 3 * g + 3));
      if (!shape) {
        console.warn(`The geometry ${g} is not drawn: its type is ${m.geom_type[g]}`);
        continue;
      }
      const mesh = new THREE.Mesh(shape, material(g));
      mesh.matrixAutoUpdate = false;
      mesh.userData = { geom: g, body: m.geom_bodyid[g] };
      this.scene.add(mesh);
      this.meshes.push(mesh);
    }
  }

  /** Puts the camera as Simulator::set_camera_view(): around the target, with the angles in degrees */
  setCameraView({ target, distance, azimuth, elevation }) {
    const a = THREE.MathUtils.degToRad(azimuth), e = THREE.MathUtils.degToRad(elevation);
    const forward = new THREE.Vector3(Math.cos(e) * Math.cos(a), Math.cos(e) * Math.sin(a), Math.sin(e));
    this.controls.target.set(...target);
    this.camera.position.set(...target).addScaledVector(forward, -distance);
    this.controls.update();
  }

  /** Multiplies the distance of the camera to what it looks at */
  zoom(factor) {
    this.camera.position.sub(this.controls.target).multiplyScalar(factor).add(this.controls.target);
  }

  step() {
    this.mujoco.mj_step(this.model, this.data);
  }

  reset() {
    this.mujoco.mj_resetData(this.model, this.data);
    this.mujoco.mj_forward(this.model, this.data);
  }

  draw() {
    const { clientWidth: width, clientHeight: height } = this.canvas;
    const size = this.renderer.getSize(new THREE.Vector2());
    if (size.x !== width || size.y !== height) {
      this.renderer.setSize(width, height, false);
      this.camera.aspect = width / height;
      this.camera.updateProjectionMatrix();
    }
    const p = this.data.geom_xpos, r = this.data.geom_xmat;
    for (const mesh of this.meshes) {
      const i = 3 * mesh.userData.geom, j = 9 * mesh.userData.geom;
      mesh.matrix.set(r[j], r[j + 1], r[j + 2], p[i], r[j + 3], r[j + 4], r[j + 5], p[i + 1],
                      r[j + 6], r[j + 7], r[j + 8], p[i + 2], 0, 0, 0, 1);
      mesh.matrixWorldNeedsUpdate = true;
    }
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  _ray(event) {
    const box = this.canvas.getBoundingClientRect();
    const ray = new THREE.Raycaster();
    ray.setFromCamera(new THREE.Vector2(2 * (event.clientX - box.left) / box.width - 1,
                                        1 - 2 * (event.clientY - box.top) / box.height), this.camera);
    return ray;
  }

  /** The body under the pointer, with the point and the direction of the view in the frame of the world, or null */
  pick(event) {
    const ray = this._ray(event);
    const [hit] = ray.intersectObjects(this.meshes, false);
    return hit ? { body: hit.object.userData.body, point: hit.point.toArray(), direction: ray.ray.direction.toArray() } : null;
  }

  /** Where a point of the world is seen, in pixels of the canvas */
  project(point) {
    const v = new THREE.Vector3(...point).project(this.camera);
    return [(v.x + 1) / 2 * this.canvas.clientWidth, (1 - v.y) / 2 * this.canvas.clientHeight];
  }
}
