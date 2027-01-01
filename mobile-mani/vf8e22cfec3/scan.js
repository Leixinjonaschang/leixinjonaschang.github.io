// The lidars' rays as they are shown: many more than the policy's images have, cast on the graphics card
// against the floor, the furniture, the quadruped as it is drawn and the robot's own limbs. A colour for
// every lidar, fading with the distance, and a soft wave that runs outward as if the light were on its way.
import * as THREE from './vendor/three.module.js'

const RINGS = 44, ROUND = 360 // rays of one lidar: over its field of view, and around
const [TEAL, CRIMSON, INDIGO] = [[0.03, 0.60, 0.63], [0.85, 0.11, 0.30], [0.28, 0.22, 0.86]].map(c => new THREE.Vector3(...c))

const vertex = (lidars, boxes, bones, balls) => `
uniform vec3 eye[${lidars}]; uniform mat3 aim[${lidars}]; uniform vec3 tint[${lidars}];
uniform vec4 at[${boxes}], size[${boxes}], ball[${balls}]; // centre and cosine, half size and sine; a ball's radius in w
uniform vec4 from[${bones}]; uniform vec3 to[${bones}]; // rods with round ends, the radius in w
uniform float range, time, width;
attribute float lidar;
varying vec4 color;

/** Of the stretch of a ray inside something its beginning, or the end for a ray from inside. */
float first(float near, float far) { return far < 0.0 || near > far ? 1e9 : near >= 0.0 ? near : far; }

float slab(vec3 o, vec3 d, vec3 h) {
  vec3 m = -o / d, w = h / abs(d), a = m - w, b = m + w;
  return first(max(max(a.x, a.y), a.z), min(min(b.x, b.y), b.z));
}

/** x: from the centre of a ball to the ray's origin. */
float knob(vec3 x, vec3 d, float r) {
  float b = dot(x, d), q = b * b - dot(x, x) + r * r;
  return q > 0.0 && b < 0.0 ? -b - sqrt(q) : 1e9;
}

/** x, y: from the two ends of a rod. */
float rod(vec3 x, vec3 y, vec3 d, float r) {
  vec3 u = x - y; // along it
  float uu = dot(u, u), ud = dot(u, d), ux = dot(u, x), a = uu - ud * ud, b = uu * dot(x, d) - ux * ud;
  float q = b * b - a * (uu * (dot(x, x) - r * r) - ux * ux), t = (-b - sqrt(max(q, 0.0))) / a, s = ux + t * ud;
  return q > 0.0 && t > 0.0 && s > 0.0 && s < uu ? t : min(knob(x, d, r), knob(y, d, r));
}

void main() {
  int l = int(lidar);
  vec3 o = eye[l], d = normalize(aim[l] * position) + 1e-6;
  float r = d.z < 0.0 ? -o.z / d.z : 1e9;
  for (int i = 0; i < ${boxes}; i++) {
    vec4 c = at[i], h = size[i];
    vec3 x = o - c.xyz;
    if (x.z > 50.0) continue; // none
    x.xy = vec2(c.w * x.x + h.w * x.y, c.w * x.y - h.w * x.x);
    vec3 v = vec3(c.w * d.x + h.w * d.y, c.w * d.y - h.w * d.x, d.z);
    r = min(r, slab(x, v, h.xyz));
  }
  for (int i = 0; i < ${bones}; i++) r = min(r, rod(o - from[i].xyz, o - to[i], d, from[i].w));
  for (int i = 0; i < ${balls}; i++) if (knob(o - ball[i].xyz, d, ball[i].w) < r) r = 1e9; // a limb in the way
  float front = 3.2 * mod(time, 2.6), wave = exp(-4.0 * abs(r - front)) * step(r, front + 0.4);
  float near = 1.0 - smoothstep(0.35 * range, range, r);
  color = vec4(tint[l], near * (0.78 + 0.22 * wave));
  gl_Position = projectionMatrix * viewMatrix * vec4(o + r * d, 1.0);
  gl_Position.z -= 0.0015 * gl_Position.w; // a little before what it lies on
  gl_PointSize = width * (0.75 + 0.25 * near + 0.45 * wave);
  if (r > range || r > 4.5 * time) gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
}`

const fragment = `
varying vec4 color;
void main() { gl_FragColor = vec4(color.rgb, color.a * (1.0 - smoothstep(0.62, 1.0, 2.0 * length(gl_PointCoord - 0.5)))); }`

export class Scan {
  /** ``robot``: robot.bin unpacked; ``machine``, ``dog``: the robot and the quadruped as they are drawn. */
  constructor({ meta: { nl, n_static: boxes, lidar: { range } }, arrays: a }, machine, dog) {
    const dirs = a.ray_dirs, rays = dirs.length / 3, up = Array.from({ length: rays }, (_, i) => Math.asin(dirs[3 * i + 2]))
    const levels = new Set(up.map(x => x.toFixed(3))).size, lo = Math.min(...up), hi = Math.max(...up), half = (hi - lo) / (levels - 1) / 2
    const way = [], lidar = []
    for (let i = 0; i < RINGS; i++) for (let j = 0; j < ROUND; j++) {
      const e = lo - half + ((i + 0.5) * (hi - lo + 2 * half)) / RINGS, turn = (2 * Math.PI * (j + 0.5 * (i % 2))) / ROUND
      const d = [Math.cos(e) * Math.cos(turn), Math.cos(e) * Math.sin(turn), Math.sin(e)]
      let best = -1, k = 0 // the nearest of the policy's rays knows whether the vehicle is in the way
      for (let r = 0; r < rays; r++) {
        const c = d[0] * dirs[3 * r] + d[1] * dirs[3 * r + 1] + d[2] * dirs[3 * r + 2]
        if (c > best) best = c, k = r
      }
      for (let l = 0; l < nl; l++) if (!a.ray_blocked[l * rays + k]) way.push(...d), lidar.push(l)
    }
    /** What a body of the kinematics is drawn with, and a point of the body in the axes of that. */
    const on = (body, ...at) => {
      const i = machine.bodies.findIndex(b => b.on === body), { offset, turn } = machine.bodies[i]
      return [machine.robot.children[i], new THREE.Vector3(...at).sub(offset).applyQuaternion(turn.clone().invert())]
    }
    const three = (x, i) => x.subarray(3 * i, 3 * i + 3), vectors = (n, V) => ({ value: Array.from({ length: n }, () => new V()) })
    this.eyes = Array.from({ length: nl }, (_, l) => on(0, ...three(a.lidar_pos, l)))
    this.turns = Array.from({ length: nl }, (_, l) => new THREE.Matrix3().set(...a.lidar_rot.subarray(9 * l, 9 * l + 9)))
    this.limbs = Array.from(a.ray_spheres, i => [...on(a.sph_body[i], ...three(a.sph_pos, i)), a.sph_r[i]])
    this.dog = dog
    const g = new THREE.BufferGeometry()
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(way), 3))
    g.setAttribute('lidar', new THREE.BufferAttribute(new Float32Array(lidar), 1))
    this.uniforms = {
      eye: vectors(nl, THREE.Vector3), aim: vectors(nl, THREE.Matrix3), tint: { value: nl > 1 ? [CRIMSON, TEAL, INDIGO] : [TEAL] },
      at: vectors(boxes + 1, THREE.Vector4), size: vectors(boxes + 1, THREE.Vector4), from: { value: dog.from }, to: { value: dog.to },
      ball: vectors(this.limbs.length, THREE.Vector4), range: { value: range }, time: { value: 0 }, width: { value: 3.1 * Math.min(devicePixelRatio, 2) },
    }
    this.group = new THREE.Points(g, new THREE.ShaderMaterial({
      uniforms: this.uniforms, transparent: true, depthWrite: false, fragmentShader: fragment,
      vertexShader: vertex(nl, boxes + 1, dog.to.length, this.limbs.length),
    }))
    this.group.frustumCulled = this.group.visible = false
  }

  /** After the robot, the quadruped and the ``furniture`` have been posed; ``time`` (s) since the rays
   * were switched on. */
  pose(furniture, time) {
    const { eye, aim, at, size, ball } = this.uniforms, { dog, turns, limbs } = this, p = new THREE.Vector3()
    this.eyes.forEach(([body, local], l) => {
      body.updateMatrix()
      eye.value[l].copy(local).applyMatrix4(body.matrix), aim.value[l].setFromMatrix4(body.matrix).multiply(turns[l])
    })
    limbs.forEach(([body, local, r], i) => { body.updateMatrix(), ball.value[i].set(...p.copy(local).applyMatrix4(body.matrix), r) })
    const put = (i, { position: c, rotation: { z: yaw } }, z, [x, y, h]) => {
      at.value[i].set(c.x, c.y, z, Math.cos(yaw)), size.value[i].set(x, y, h, Math.sin(yaw))
    }
    for (const v of at.value) v.z = -99 // none
    furniture.items.forEach(({ g, z, h }, i) => put(i, g, z, h))
    if (dog.group.visible) put(at.value.length - 1, dog.group, 0.55, [0.435, 0.115, 0.08]) // its body
    this.uniforms.time.value = time, this.group.visible = true
  }
}
