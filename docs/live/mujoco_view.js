// SPDX-License-Identifier: LGPL-3.0-or-later
// Copyright (C) 2025-2026 Juan Jose Quiroz Omana
//
// Runs a MuJoCo model in the browser, with the official WebAssembly package of MuJoCo, and draws it with three.js.
// The model is the MJCF file that Simulator::save_model() writes, without other files: the meshes and textures that are in PNG, OBJ or
// STL files are not loaded yet. It is drawn as the normal view of the simulator, without the reflections.

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import loadMujoco from 'mujoco';

const GEOM = { PLANE: 0, SPHERE: 2, CAPSULE: 3, ELLIPSOID: 4, CYLINDER: 5, BOX: 6, MESH: 7 };  // mjtGeom
const TEXTURE = { SKYBOX: 2 };  // mjtTexture
const TEXTURE_ROLES = 10, TEXTURE_RGB = 1;  // mjNTEXROLE, mjTEXROLE_RGB
const LIGHT_DIRECTIONAL = 1;  // mjtLightType
const INFINITE = 60;  // half of the size of an infinite plane, in meters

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
  /** Loads MuJoCo and the model in the file, and draws it in the canvas. Without lights, the page adds its own ones to the scene */
  static async create(canvas, file, { lights = true } = {}) {
    const [mujoco, xml] = await Promise.all([
      loadMujoco(),
      fetch(file).then((answer) => {
        if (!answer.ok) throw new Error(`${file}: ${answer.status}`);
        return answer.text();
      }),
    ]);
    return new MujocoView(canvas, mujoco, xml, lights);
  }

  constructor(canvas, mujoco, xml, lights) {
    this.mujoco = mujoco;
    this.model = mujoco.MjModel.from_xml_string(xml);
    this.data = new mujoco.MjData(this.model);
    this.timestep = this.model.opt.timestep;
    mujoco.mj_forward(this.model, this.data);

    this.canvas = canvas;
    this.textures = new Map();
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(45, 1, 0.01, 100);  // the field of view of MuJoCo's free camera
    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enablePan = false;
    this._makeSky();
    if (lights) this._makeLights();
    this._makeGeoms();
  }

  /** The skybox of the model, if it has one: only its gradient, from the ground to the zenith. The horizon has the haze */
  _makeSky() {
    const m = this.model;
    const id = m.tex_type.indexOf(TEXTURE.SKYBOX);
    if (id < 0) return;
    // The faces are one below another: right, left, up, down, front, back
    const width = m.tex_width[id], channels = m.tex_nchannel[id], start = Number(m.tex_adr[id]);
    const pixel = (face, row) => {
      const i = start + channels * (width * (face * width + row) + width / 2);
      return Array.from(m.tex_data.subarray(i, i + 3), (value) => value / 255);
    };
    const at = (height) => {  // from -1 to 1: the color at that height of a sphere
      const flat = Math.sqrt(1 - height * height), row = (v) => Math.min(width - 1, Math.max(0, Math.round((1 - v) / 2 * width)));
      if (Math.abs(height) <= flat) return pixel(0, row(height / flat));
      return pixel(height > 0 ? 2 : 3, row(flat / Math.abs(height)));
    };
    const shape = new THREE.SphereGeometry(90, 32, 48).rotateX(Math.PI / 2);
    const position = shape.attributes.position, colors = [];
    for (let i = 0; i < position.count; i++)
      colors.push(...new THREE.Color().setRGB(...at(Math.max(-1, Math.min(1, position.getZ(i) / 90))), THREE.SRGBColorSpace));
    shape.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
    this.sky = new THREE.Mesh(shape, new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.BackSide, fog: false, depthWrite: false }));
    this.scene.add(this.sky);
    this.scene.fog = new THREE.Fog(new THREE.Color().setRGB(...at(0), THREE.SRGBColorSpace), 8, 38);
  }

  /** The sun of the model makes shadows in the square with that center and half size, in meters */
  enableShadows(center, size) {
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    const { sun } = this;
    if (!sun) return;
    sun.castShadow = true;
    sun.target.position.set(...center);
    sun.position.set(...center).addScaledVector(sun.userData.direction, -10);
    Object.assign(sun.shadow.camera, { left: -size, right: size, top: size, bottom: -size, near: 1, far: 20 });
    sun.shadow.mapSize.set(2048, 2048);
    sun.shadow.normalBias = 0.01;
    this.scene.add(sun.target);
    for (const mesh of this.meshes) {
      mesh.castShadow = this.model.geom_type[mesh.userData.geom] !== GEOM.PLANE;
      mesh.receiveShadow = true;
    }
  }

  _makeLights() {
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x8890a8, 1.5));
    const head = new THREE.DirectionalLight(0xffffff, 1.4);  // it moves with the camera
    head.position.set(0.3, 0.4, 1);
    this.camera.add(head);
    this.scene.add(this.camera);
    const m = this.model;
    const id = m.light_type.indexOf(LIGHT_DIRECTIONAL);
    if (id < 0) return;
    this.sun = new THREE.DirectionalLight(0xffffff, 3 * m.light_diffuse[3 * id]);
    this.sun.userData.direction = new THREE.Vector3(...m.light_dir.subarray(3 * id, 3 * id + 3));
    this.sun.position.copy(this.sun.userData.direction).multiplyScalar(-10);
    this.scene.add(this.sun);
  }

  _texture(id) {
    if (!this.textures.has(id)) {
      const m = this.model;
      const width = m.tex_width[id], height = m.tex_height[id], channels = m.tex_nchannel[id], start = Number(m.tex_adr[id]);
      const pixels = new Uint8Array(4 * width * height);
      for (let i = 0; i < width * height; i++)
        for (let c = 0; c < 4; c++)
          pixels[4 * i + c] = c < 3 ? m.tex_data[start + channels * i + (channels > 2 ? c : 0)] : 255;
      const texture = new THREE.DataTexture(pixels, width, height);
      texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
      texture.colorSpace = THREE.SRGBColorSpace;
      texture.magFilter = THREE.LinearFilter;
      texture.minFilter = THREE.LinearMipmapLinearFilter;
      texture.generateMipmaps = true;
      texture.anisotropy = this.renderer.capabilities.getMaxAnisotropy();
      texture.needsUpdate = true;
      this.textures.set(id, texture);
    }
    return this.textures.get(id);
  }

  _plane(geom) {
    const m = this.model, id = m.geom_matid[geom];
    const size = [0, 1].map((k) => m.geom_size[3 * geom + k] || INFINITE);
    const shape = new THREE.PlaneGeometry(2 * size[0], 2 * size[1]);
    if (id >= 0) {
      const uv = shape.attributes.uv, position = shape.attributes.position;
      const scale = [0, 1].map((k) => 0.5 * m.mat_texrepeat[2 * id + k] / (m.mat_texuniform[id] ? 1 : size[k]));
      for (let i = 0; i < uv.count; i++) uv.setXY(i, scale[0] * position.getX(i) - 0.5, scale[1] * position.getY(i) - 0.5);
    }
    return shape;
  }

  _mesh(id) {
    const m = this.model, position = [], normal = [], uv = [];
    const vertices = m.mesh_vertadr[id], normals = m.mesh_normaladr[id], coordinates = m.mesh_texcoordadr[id];
    const [verts, vertexNormals, faces, faceNormals] = [m.mesh_vert, m.mesh_normal, m.mesh_face, m.mesh_facenormal];
    const texture = coordinates >= 0 ? [m.mesh_texcoord, m.mesh_facetexcoord] : null;
    const side = [new THREE.Vector3(), new THREE.Vector3()], n = new THREE.Vector3(), flat = new THREE.Vector3();
    for (let face = m.mesh_faceadr[id]; face < m.mesh_faceadr[id] + m.mesh_facenum[id]; face++) {
      const corners = [0, 1, 2].map((k) => new THREE.Vector3().fromArray(verts, 3 * (vertices + faces[3 * face + k])));
      flat.crossVectors(side[0].subVectors(corners[1], corners[0]), side[1].subVectors(corners[2], corners[0])).normalize();
      corners.forEach((corner, k) => {
        const i = 3 * face + k;
        position.push(...corner);
        // As MuJoCo: at a sharp edge, the normal is that of the face
        n.fromArray(vertexNormals, 3 * (normals + faceNormals[i]));
        normal.push(...(!texture && n.dot(flat) < 0.8 ? flat : n));
        if (texture) {
          const t = 2 * (coordinates + texture[1][i]);
          uv.push(texture[0][t], texture[0][t + 1]);
        }
      });
    }
    const shape = new THREE.BufferGeometry();
    shape.setAttribute('position', new THREE.Float32BufferAttribute(position, 3));
    shape.setAttribute('normal', new THREE.Float32BufferAttribute(normal, 3));
    if (texture) shape.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
    return shape;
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
          roughness: id >= 0 && m.mat_roughness[id] >= 0 ? m.mat_roughness[id] : 0.8,
          metalness: id >= 0 && m.mat_metallic[id] > 0 ? 0.5 * m.mat_metallic[id] : 0,  // there is nothing to reflect
          transparent: rgba[3] < 1, opacity: rgba[3],
          map: id >= 0 && m.mat_texid[TEXTURE_ROLES * id + TEXTURE_RGB] >= 0
            ? this._texture(m.mat_texid[TEXTURE_ROLES * id + TEXTURE_RGB]) : null,
        }));
      return materials.get(key);
    };
    this.meshes = [];
    const shapes = new Map();  // of the meshes
    for (let g = 0; g < m.ngeom; g++) {
      if (m.geom_group[g] > 2) continue;  // hidden in MuJoCo too, e.g., those that only collide
      const type = m.geom_type[g], data = m.geom_dataid[g];
      if (type === GEOM.MESH && !shapes.has(data)) shapes.set(data, this._mesh(data));
      const shape = type === GEOM.MESH ? shapes.get(data) : type === GEOM.PLANE ? this._plane(g)
        : geometry(type, m.geom_size.slice(3 * g, 3 * g + 3));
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
    this.sky?.position.copy(this.camera.position);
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

  /** Where a point of the world is seen, in pixels of the canvas. The third value is more than 1 if it is behind the camera */
  project(point) {
    const v = new THREE.Vector3(...point).project(this.camera);
    return [(v.x + 1) / 2 * this.canvas.clientWidth, (1 - v.y) / 2 * this.canvas.clientHeight, v.z];
  }
}
