// The obstacles of the page: furniture that a person can push around and a quadruped that walks.
import { clamp, f64, wrap } from './math.js'

const SPEED = 1.2 // m/s, the fastest obstacle of the training
const PASS_SPEED = 0.95, PASS_GAP = 0.35 // m/s, m from the centre of the robot's base

/** Moves a point towards ``to`` with capped speed and acceleration, without overshoot. */
export function approach(pos, vel, to, dt, { gain, top, acc }) {
  const e = to.map((v, i) => v - pos[i]), dist = Math.hypot(...e)
  const speed = Math.min(gain * dist, Math.sqrt(1.4 * acc * dist), top), dv = vel.map((v, i) => (dist > 1e-9 ? (e[i] / dist) * speed : 0) - v)
  const k = Math.min((acc * dt) / Math.max(Math.hypot(...dv), 1e-9), 1)
  for (let i = 0; i < pos.length; i++) vel[i] += k * dv[i], pos[i] += dt * vel[i]
}

// What the boxes of a scene are, and where the quadruped waits (x, y, heading).
const SCENES = {
  open: { kinds: [], dog: [0.7, 1.9, -2.3] },
  island: { kinds: ['counter'], dog: [0.35, 2.3, -1.6] },
  cupboard: { kinds: ['cupboard'], dog: [-1.5, 1.0, -0.4] },
  kitchen: { kinds: ['counter', 'splash', 'cabinet', 'counter', 'crate', 'wall', 'wall'], fixed: [0, 1, 5, 6], dog: [-1.45, 0.2, 0] },
}

export class World {
  constructor(robot, name) {
    const { kinds, fixed = [], dog } = SCENES[name], boxes = robot.scenes[name] ?? []
    this.robot = robot
    this.items = boxes.map((b, i) => ({ kind: kinds[i], fixed: fixed.includes(i), at: b.slice(0, 2), z: b[2], h: b.slice(3, 6), yaw: b[6] ?? 0, vel: [0, 0], to: null }))
    this.dog = { at: dog.slice(0, 2), yaw: dog[2], vel: [0, 0], rate: 0, dist: 0, to: null, route: [] }
  }

  /** The thing with an index, the quadruped last. */
  thing(i) { return i === this.items.length ? this.dog : this.items[i] }

  drag(i, to) {
    const thing = this.thing(i)
    if (thing.fixed) return
    thing.to = to
    if (thing.route) thing.route = []
  }

  step() {
    const { dt } = this.robot, dog = this.dog
    for (const item of this.items) approach(item.at, item.vel, item.to ?? item.at.slice(), dt, { gain: 8, top: SPEED, acc: 8 })
    if (dog.route.length > 1 && Math.hypot(dog.route[0][0] - dog.at[0], dog.route[0][1] - dog.at[1]) < 0.3) dog.route.shift()
    const to = dog.to ?? dog.route[0] ?? dog.at.slice()
    approach(dog.at, dog.vel, to, dt, { gain: dog.to ? 5 : 2, top: dog.to ? SPEED : PASS_SPEED, acc: 4 })
    this.walk()
  }

  /** The quadruped's legs move and it turns to where it goes. */
  walk() {
    const { dt } = this.robot, dog = this.dog, speed = Math.hypot(...dog.vel)
    dog.dist += speed * dt
    dog.rate = speed > 0.05 ? clamp(wrap(Math.atan2(dog.vel[1], dog.vel[0]) - dog.yaw) * 6, -3, 3) : 0
    dog.yaw += dog.rate * dt
  }

  /** A step in which everything goes on as it moves now. */
  coast() {
    for (const { at, vel } of [...this.items, this.dog]) for (const i of [0, 1]) at[i] += vel[i] * this.robot.dt
    this.walk()
  }

  /** Where everything is and how it moves, to be sent to another thread, and a world that goes on
   * from there. */
  save() { return { items: this.items, dog: this.dog } }

  static resume(robot, saved) { return Object.assign(Object.create(World.prototype), { robot, ...saved }) }

  /** Sends the quadruped close past the robot's base and out on the other side, clear of furniture. */
  pass([x, y]) {
    const from = this.dog.at
    let best = Infinity
    for (let i = 0; i < 48; i++) {
      const a = (Math.PI * i) / 24, out = [x + 2.6 * Math.cos(a), y + 2.6 * Math.sin(a)]
      const way = Math.atan2(out[1] - from[1], out[0] - from[0])
      for (const side of [1, -1]) {
        const via = [x - side * PASS_GAP * Math.sin(way), y + side * PASS_GAP * Math.cos(way)]
        const bend = wrap(Math.atan2(out[1] - via[1], out[0] - via[0]) - Math.atan2(via[1] - from[1], via[0] - from[0]))
        const cost = Math.abs(bend) + 20 * (this.blocked(from, via) + this.blocked(via, out))
        if (cost < best) best = cost, this.dog.route = [via, out]
      }
    }
    this.dog.to = null
  }

  /** Share of a straight way that leads through or close by furniture on the floor. */
  blocked(a, b) {
    let n = 0
    for (let i = 1; i <= 20; i++) {
      const p = [0, 1].map(j => a[j] + ((b[j] - a[j]) * i) / 20)
      n += this.items.some(({ at, z, h }) => z - h[2] < 0.8 && Math.abs(p[0] - at[0]) < h[0] + 0.35 && Math.abs(p[1] - at[1]) < h[1] + 0.35)
    }
    return n / 20
  }

  /** The boxes of the simulator: {c (26, 3), h (26, 3), yaw (26)}; for the world model also their
   * velocities {v (26, 3), wz (26)}. */
  boxes() {
    const r = this.robot, c = f64(3 * r.n_boxes), h = f64(3 * r.n_boxes).fill(0.01), yaw = f64(r.n_boxes)
    const v = f64(3 * r.n_boxes), wz = f64(r.n_boxes)
    for (let i = 0; i < r.n_boxes; i++) c[3 * i + 2] = r.parked_z
    this.items.forEach((b, i) => {
      c.set([...b.at, b.z], 3 * i), h.set(b.h, 3 * i), v.set(b.vel, 3 * i)
      yaw[i] = b.yaw
    })
    // The quadruped, src/pwbc/geometry/scenes.py: shape_boxes.
    const { at, yaw: a, dist, vel, rate } = this.dog
    const cos = Math.cos(a), sin = Math.sin(a), speed = Math.hypot(...vel)
    for (let i = 0; i < r.spot.length / 10; i++) {
      const [px, py, pz, hx, hy, hz, turn, swing, phase, stride] = r.spot.subarray(10 * i, 10 * i + 10), k = r.n_static + i
      if (pz <= r.parked_z) continue
      const w = (2 * Math.PI) / stride, x = px + swing * Math.sin(w * dist + phase)
      const leg = swing * w * Math.cos(w * dist + phase) * speed
      const dx = cos * x - sin * py, dy = sin * x + cos * py
      c.set([at[0] + dx, at[1] + dy, pz], 3 * k)
      h.set([hx, hy, hz], 3 * k), yaw[k] = a + turn
      v.set([vel[0] + leg * cos - rate * dy, vel[1] + leg * sin + rate * dx], 3 * k), wz[k] = rate
    }
    return { c, h, yaw, v, wz }
  }
}
