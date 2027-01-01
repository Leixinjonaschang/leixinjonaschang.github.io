// What stands in the studio: the robot with its translucent nominal twin, furniture, a quadruped.
import * as THREE from './vendor/three.module.js'
import { RoundedBoxGeometry } from './vendor/RoundedBoxGeometry.js'

const RED = new THREE.Color(0xff4b3e)
const paint = (color, roughness = 0.6) => new THREE.MeshStandardMaterial({ color, roughness })

function solid(mesh, receive = true) { return mesh.castShadow = true, mesh.receiveShadow = receive, mesh }

/** Materials that blush by ``k``: the obstacle has been touched. */
class Blush {
  constructor(materials) { this.list = materials.map(m => [m, m.color.clone()]) }
  set(k) { for (const [m, c] of this.list) m.color.lerpColors(c, RED, 0.85 * k) }
}

// ----------------------------------------------------------------------------------- the robot

/** The robot of looks.bin. */
export class Machine {
  constructor({ meta: { bodies, parts }, arrays: { pos, normal, index } }) {
    this.bodies = bodies.map(b => ({ ...b, offset: new THREE.Vector3(...b.pos), turn: quat(b.quat, 0) }))
    this.robot = new THREE.Group(), this.ghost = new THREE.Group()
    for (const set of [this.robot, this.ghost]) for (const _ of bodies) set.add(new THREE.Group())
    // The twin shows only beside the robot (stencil) and hides its own inside: depth first, then colour.
    const mark = { stencilWrite: true, stencilRef: 1, stencilZPass: THREE.ReplaceStencilOp }
    const beside = { stencilWrite: true, stencilRef: 1, stencilFunc: THREE.NotEqualStencilFunc }
    const depth = new THREE.MeshBasicMaterial({ colorWrite: false, ...beside })
    const blue = this.blue = new THREE.MeshStandardMaterial({ color: 0x4c86ff, roughness: 0.5, transparent: true, depthWrite: false, ...beside })
    this.twin = true
    for (const { body, rgb, gloss, lo, size, verts: [v0, nv], faces: [f0, nf] } of parts) {
      const g = new THREE.BufferGeometry(), p = new Float32Array(3 * nv)
      for (let i = 0; i < 3 * nv; i++) p[i] = lo[i % 3] + (pos[3 * v0 + i] / 65535) * size[i % 3]
      g.setAttribute('position', new THREE.BufferAttribute(p, 3))
      g.setAttribute('normal', new THREE.BufferAttribute(normal.slice(3 * v0, 3 * (v0 + nv)), 3, true))
      g.setIndex(new THREE.BufferAttribute(index.slice(3 * f0, 3 * (f0 + nf)), 1))
      const dark = Math.max(...rgb) < 0.1, color = new THREE.Color(...rgb.map(c => (dark ? 0.03 : 0.9 * c)))
      const mesh = solid(new THREE.Mesh(g, Object.assign(paint(color, dark ? 0.45 : 0.62 - 0.35 * gloss), mark)))
      mesh.renderOrder = 0.5 // after furniture, so that only its visible part is marked
      this.robot.children[body].add(mesh)
      const under = new THREE.Mesh(g, depth), over = new THREE.Mesh(g, blue)
      under.renderOrder = 1, over.renderOrder = 2
      this.ghost.children[body].add(under, over)
    }
  }

  /** Between two frames: ``robot`` has a row (position, quaternion) for every body of the model,
   * ``ghost`` for every body of the kinematics. */
  pose(a, b, u) {
    const p = new THREE.Vector3(), q = new THREE.Quaternion()
    let apart = 0
    this.bodies.forEach(({ body, on, offset, turn }, i) => {
      const solid = this.robot.children[i], twin = this.ghost.children[i]
      blend(a.robot, b.robot, 7 * body, u, solid.position, solid.quaternion)
      blend(a.ghost, b.ghost, 7 * on, u, p, q)
      twin.position.copy(offset).applyQuaternion(q).add(p)
      twin.quaternion.copy(q).multiply(turn)
      apart = Math.max(apart, twin.position.distanceTo(solid.position))
    })
    this.blue.opacity = 0.34 * THREE.MathUtils.smoothstep(apart, 0.01, 0.06)
    this.ghost.visible = this.twin && this.blue.opacity > 0
  }
}

const quat = (x, i) => new THREE.Quaternion(x[i + 1], x[i + 2], x[i + 3], x[i])

function blend(a, b, i, u, p, q) {
  p.set(a[i], a[i + 1], a[i + 2]).lerp(new THREE.Vector3(b[i], b[i + 1], b[i + 2]), u)
  q.copy(quat(a, i + 3)).slerp(quat(b, i + 3), u)
}

// ----------------------------------------------------------------------------------- furniture

const WHITE = 0xf1f1ee, OAK = 0xdcc6a4, SEAM = 0xcfcfca

export class Furniture {
  constructor(list) {
    this.group = new THREE.Group(), this.count = list.length
    this.items = list.map((item, i) => {
      const g = new THREE.Group(), materials = this.build(g, item)
      g.position.set(...item.at), g.rotation.z = item.yaw, g.userData.item = i
      this.group.add(g)
      return { g, z: item.at[2], h: item.h, blush: new Blush(materials) }
    })
    this.targets = this.items.filter((_, i) => !list[i].fixed).map(x => x.g)
  }

  build(g, { kind, h: [x, y, z], at }) {
    if (kind === 'wall') { // only the side that faces the room
      const thin = x < y ? 0 : 1, m = paint(0xf8f8f7, 1), up = new THREE.Vector3(0, 0, 1)
      const face = new THREE.Mesh(new THREE.PlaneGeometry(2 * (thin ? x : y), 2 * z), m)
      const out = new THREE.Vector3().setComponent(thin, -Math.sign(at[thin]))
      face.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(up.clone().cross(out), up, out))
      face.position.copy(out).multiplyScalar([x, y][thin])
      m.emissive.set(0xffffff), m.emissiveIntensity = 0.25
      face.receiveShadow = true
      return g.add(face), [m]
    }
    const body = paint(kind === 'crate' ? OAK : WHITE), seam = paint(SEAM, 0.9), top = paint(OAK, 0.55)
    const box = (hx, hy, hz, m, px = 0, py = 0, pz = 0, r = 0.012) => {
      const mesh = solid(new THREE.Mesh(new RoundedBoxGeometry(2 * hx, 2 * hy, 2 * hz, 3, Math.min(r, hx, hy, hz)), m))
      return mesh.position.set(px, py, pz), g.add(mesh)
    }
    box(x, y, z, body)
    if (kind === 'counter') box(x + 0.004, y + 0.004, 0.02, top, 0, 0, z - 0.016, 0.006)
    if (kind === 'counter' || kind === 'cabinet' || kind === 'cupboard') {
      const low = kind === 'counter' ? -0.03 : 0, tall = z - (kind === 'counter' ? 0.06 : 0.03)
      for (const [w, d, turn] of [[x, y, 0], [y, x, 1]]) for (const side of [1, -1]) {
        const doors = Math.max(Math.round((2 * w) / 0.6), 1)
        for (let i = 1; i < doors; i++) {
          const p = -w + (2 * w * i) / doors, thin = [0.0025, 0.0015]
          turn ? box(thin[1], thin[0], tall, seam, side * d, p, low, 0.001) : box(thin[0], thin[1], tall, seam, p, side * d, low, 0.001)
        }
      }
    }
    return [body, seam, top]
  }

  pose(at, touched) {
    this.items.forEach(({ g, z, blush }, i) => { g.position.set(...at[i], z), blush.set(touched[i]) })
  }

  /** What stands between the camera and one of the points turns to glass. */
  clear(camera, points) {
    for (const { g, blush } of this.items) {
      const hides = points.some(p => {
        const way = p.clone().sub(camera.position), far = way.length()
        return new THREE.Raycaster(camera.position, way.normalize(), 0, far).intersectObject(g).length > 0
      })
      for (const [m] of blush.list) {
        m.opacity += (hides ? 0.3 : 1.01) > m.opacity ? Math.min(0.06, 1 - m.opacity) : -Math.min(0.06, m.opacity - 0.3)
        const glass = m.opacity < 0.99
        if (glass !== m.transparent) m.transparent = glass, m.depthWrite = !glass, m.needsUpdate = true
      }
    }
  }
}

// ----------------------------------------------------------------------------------- the quadruped

const HIP = 0.52, THIGH = 0.3, SHIN = 0.31, STRIDE = 0.75, SWING = 0.09 // m, of the simulator's legs
const LEGS = [[0.3, 0.16, 0], [0.3, -0.16, Math.PI], [-0.3, 0.16, Math.PI], [-0.3, -0.16, 0]]

export class Dog {
  constructor() {
    this.group = new THREE.Group(), this.group.userData.item = 'dog'
    const yellow = paint(0xf6b73c, 0.5), black = paint(0x2a2b2e, 0.5)
    const part = (parent, geometry, m, x = 0, y = 0, z = 0) => {
      const mesh = solid(new THREE.Mesh(geometry, m))
      return mesh.position.set(x, y, z), parent.add(mesh), mesh
    }
    const lying = (r, l) => new THREE.CapsuleGeometry(r, l, 8, 20).rotateZ(Math.PI / 2)
    this.body = new THREE.Group(), this.group.add(this.body)
    part(this.body, new RoundedBoxGeometry(0.88, 0.24, 0.17, 4, 0.06), yellow, 0, 0, 0.55)
    part(this.body, new RoundedBoxGeometry(0.9, 0.17, 0.12, 4, 0.05), black, 0, 0, 0.55)
    part(this.body, new THREE.SphereGeometry(0.05, 20, 14), black, 0.3, 0, 0.66)
    part(this.body, lying(0.04, 0.38), yellow, 0.11, 0, 0.7)
    part(this.body, lying(0.034, 0.34), black, 0.15, 0, 0.755)
    part(this.body, new RoundedBoxGeometry(0.11, 0.08, 0.07, 3, 0.02), yellow, 0.35, 0, 0.755)
    this.legs = LEGS.map(() => [part(this.group, new THREE.CapsuleGeometry(0.04, THIGH, 6, 16).rotateX(Math.PI / 2), yellow),
      part(this.group, new THREE.CapsuleGeometry(0.022, SHIN, 6, 16).rotateX(Math.PI / 2), black)])
    this.targets = [this.group]
    this.blush = new Blush([yellow, black])
    // Its limbs for scan.js: the ends of rods in the world, the radius in the first one's w.
    this.rods = [...this.legs.flatMap(() => [[0.04, THIGH], [0.022, SHIN]]), [0.04, 0.38, 0.11, 0.7], [0.034, 0.34, 0.15, 0.755], [0.037, 0.05, 0.35, 0.755]]
    this.from = this.rods.map(() => new THREE.Vector4()), this.to = this.rods.map(() => new THREE.Vector3())
  }

  pose([x, y, yaw, dist], touched) {
    this.group.position.set(x, y, 0), this.group.rotation.z = yaw
    this.blush.set(touched)
    const phase = (2 * Math.PI * dist) / STRIDE, bob = 0.006 * Math.sin(2 * phase), z = new THREE.Vector3(0, 0, 1)
    this.body.position.z = bob
    LEGS.forEach(([lx, ly, ph], i) => {
      const hip = new THREE.Vector3(lx, ly, HIP + bob), a = phase + ph
      const foot = new THREE.Vector3(lx + SWING * Math.sin(a), ly, 0.022 + 0.05 * Math.max(Math.cos(a), 0) * Math.min(dist, 1))
      const v = foot.clone().sub(hip), l = Math.min(v.length(), THIGH + SHIN - 1e-3), along = (THIGH ** 2 - SHIN ** 2 + l * l) / (2 * l)
      v.normalize()
      const knee = hip.clone().addScaledVector(v, along).addScaledVector(new THREE.Vector3(v.z, 0, -v.x), Math.sqrt(Math.max(THIGH ** 2 - along ** 2, 0)))
      ;[[hip, knee], [knee, foot]].forEach(([p, q], j) => {
        this.legs[i][j].position.lerpVectors(p, q, 0.5)
        this.legs[i][j].quaternion.setFromUnitVectors(z, p.clone().sub(q).normalize())
      })
    })
    this.group.updateMatrixWorld()
    const end = new THREE.Vector3(), limbs = this.legs.flat()
    this.rods.forEach(([r, l, x, up], i) => {
      const put = way => (i < limbs.length ? limbs[i].localToWorld(end.set(0, 0, way * l / 2)) : this.body.localToWorld(end.set(x + way * l / 2, 0, up)))
      this.from[i].set(...put(1), r), this.to[i].copy(put(-1))
    })
  }
}
