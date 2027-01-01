// What the world model expects: the robot a little later and later again, paler with the time. A
// pose shows only beside the robot and the poses before it, so they stay apart like cards in a fan.
import * as THREE from './vendor/three.module.js'

const AHEAD = [160, 320, 480, 640] // ms from the robot on the screen
const LATEST = 500 // ms; an older prediction says nothing any more
const FIRST = { colour: new THREE.Color(0x9327e8), alpha: 0.85 }
const LAST = { colour: new THREE.Color(0xf3a3ee), alpha: 0.5 }

const vertexShader = `
  attribute float body;
  uniform vec3 place[BODIES];
  uniform vec4 turn[BODIES];
  varying vec3 facing;
  vec3 spin(vec4 q, vec3 v) { return v + 2.0 * cross(q.xyz, cross(q.xyz, v) + q.w * v); }
  void main() {
    int i = int(body + 0.5);
    facing = spin(turn[i], normal);
    vec3 at = place[i] + spin(turn[i], position);
    gl_Position = projectionMatrix * viewMatrix * vec4(at, 1.0);
  }`
const fragmentShader = `
  uniform vec3 colour;
  uniform float alpha;
  varying vec3 facing;
  void main() {
    float light = 0.5 + 0.5 * dot(normalize(facing), normalize(vec3(-1.8, -2.6, 5.4)));
    gl_FragColor = vec4(mix(colour * 0.72, mix(colour, vec3(1.0), 0.25), light), alpha);
    #include <colorspace_fragment>
  }`

/** The whole robot as one shape; its vertices know the body of the kinematics that carries them. */
function merge({ bodies, robot }) {
  const pieces = bodies.flatMap(({ on, offset, turn }, i) =>
    robot.children[i].children.map(({ geometry: { attributes, index } }) =>
      ({ on, offset, turn, index, position: attributes.position, normal: attributes.normal })))
  const n = pieces.reduce((sum, p) => sum + p.position.count, 0)
  const index = new Uint32Array(pieces.reduce((sum, p) => sum + p.index.count, 0))
  const position = new Float32Array(3 * n), normal = new Int8Array(3 * n), body = new Uint8Array(n)
  const v = new THREE.Vector3()
  let at = 0, corner = 0
  for (const p of pieces) {
    for (let k = 0; k < p.index.count; k++) index[corner++] = at + p.index.getX(k)
    for (let k = 0; k < p.position.count; k++, at++) {
      v.fromBufferAttribute(p.position, k).applyQuaternion(p.turn).add(p.offset)
      v.toArray(position, 3 * at)
      v.fromBufferAttribute(p.normal, k).applyQuaternion(p.turn).multiplyScalar(127)
      v.toArray(normal, 3 * at)
      body[at] = p.on
    }
  }
  const g = new THREE.BufferGeometry()
  g.setAttribute('position', new THREE.BufferAttribute(position, 3))
  g.setAttribute('normal', new THREE.BufferAttribute(normal, 3, true))
  g.setAttribute('body', new THREE.BufferAttribute(body, 1))
  return g.setIndex(new THREE.BufferAttribute(index, 1))
}

export class Future {
  constructor(machine) {
    const shape = merge(machine), n = 1 + Math.max(...machine.bodies.map(b => b.on))
    Object.assign(this, { machine, n, rollout: null, group: new THREE.Group() })
    const beside = { stencilWrite: true, stencilRef: 1, stencilFunc: THREE.NotEqualStencilFunc,
      vertexShader, defines: { BODIES: n } }
    // Opaque to three.js, so that it comes right after the robot and before its nominal twin.
    const mixed = { blending: THREE.CustomBlending, blendSrc: THREE.SrcAlphaFactor,
      blendDst: THREE.OneMinusSrcAlphaFactor, blendSrcAlpha: THREE.OneFactor,
      blendDstAlpha: THREE.OneMinusSrcAlphaFactor }
    this.poses = AHEAD.map((ms, i) => {
      const u = i / (AHEAD.length - 1), bodies = Array.from({ length: n })
      const place = bodies.map(() => new THREE.Vector3())
      const turn = bodies.map(() => new THREE.Quaternion())
      const uniforms = { place: { value: place }, turn: { value: turn }, alpha: { value: 0 },
        colour: { value: FIRST.colour.clone().lerp(LAST.colour, u) } }
      // It hides its own inside: depth first, then colour.
      const depth = { fragmentShader: 'void main() {}', colorWrite: false }
      const paint = { fragmentShader, ...mixed, depthWrite: false,
        stencilZPass: THREE.ReplaceStencilOp }
      ;[depth, paint].forEach((look, j) => {
        const material = new THREE.ShaderMaterial({ ...beside, ...look, uniforms })
        const mesh = new THREE.Mesh(shape, material)
        mesh.frustumCulled = false, mesh.renderOrder = 0.6 + 0.02 * i + 0.01 * j
        this.group.add(mesh)
      })
      const full = THREE.MathUtils.lerp(FIRST.alpha, LAST.alpha, u)
      return { ms, place, turn, full, alpha: uniforms.alpha }
    })
    this.clear()
  }

  /** ``t``: when it was made (ms), ``poses``: a row for every ``dt`` ms and body. */
  set({ t, dt, poses }) { this.rollout = { t, dt, poses } }

  clear() { this.rollout = null, this.group.visible = false }

  /** The poses at their times after ``clock``, which is what the robot shows. Those that hardly
   * differ from it fade, like its nominal twin. */
  pose(clock) {
    const { rollout: r, n, machine: { bodies, robot } } = this
    this.group.visible = !!r && clock - r.t < LATEST
    if (!this.group.visible) return
    const row = 7 * n, last = r.poses.length / row - 1, p = new THREE.Vector3()
    const q = new THREE.Quaternion()
    for (const { ms, place, turn, alpha, full } of this.poses) {
      const x = THREE.MathUtils.clamp((clock + ms - r.t) / r.dt, 0, last)
      const i = Math.min(Math.floor(x), last - 1), u = x - i
      for (let b = 0; b < n; b++) {
        const a = row * i + 7 * b
        place[b].fromArray(r.poses, a).lerp(p.fromArray(r.poses, a + row), u)
        read(r.poses, a, turn[b]).slerp(read(r.poses, a + row, q), u)
      }
      let apart = 0
      bodies.forEach(({ on, offset }, k) => {
        p.copy(offset).applyQuaternion(turn[on]).add(place[on])
        apart = Math.max(apart, p.distanceTo(robot.children[k].position))
      })
      alpha.value = full * THREE.MathUtils.smoothstep(apart, 0.01, 0.06)
    }
  }
}

const read = (x, i, q) => q.set(x[i + 4], x[i + 5], x[i + 6], x[i + 3])
