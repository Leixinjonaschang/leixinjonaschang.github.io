// Three lidars as closeness images, one ray after another (src/pwbc/geometry/lidar.py).
import { clamp, expSO3, f64, mulMat, random } from './math.js'

const CELLS = 8 * 32, SUB = 4, FAR = 1e9

/** First crossing of the surface of a box at the origin; from inside, the exit. */
function boxRange(o, d, h) {
  let near = -FAR, far = FAR
  for (let a = 0; a < 3; a++) {
    if (Math.abs(d[a]) < 1e-9) {
      if (Math.abs(o[a]) > h[a]) return FAR
      continue
    }
    const m = -o[a] / d[a], w = h[a] / Math.abs(d[a])
    near = Math.max(near, m - w), far = Math.min(far, m + w)
  }
  return far < 0 || near > far ? FAR : near >= 0 ? near : far
}

/** The same for an upright cylinder. */
function cylinderRange(o, d, r, half) {
  let near = -FAR, far = FAR
  const a = d[0] * d[0] + d[1] * d[1], c = o[0] * o[0] + o[1] * o[1] - r * r
  if (a < 1e-12) {
    if (c > 0) return FAR
  } else {
    const b = o[0] * d[0] + o[1] * d[1], disc = b * b - a * c
    if (disc <= 0) return FAR
    near = (-b - Math.sqrt(disc)) / a, far = (-b + Math.sqrt(disc)) / a
  }
  if (Math.abs(d[2]) < 1e-9) {
    if (Math.abs(o[2]) > half) return FAR
  } else {
    const m = -o[2] / d[2], w = half / Math.abs(d[2])
    near = Math.max(near, m - w), far = Math.min(far, m + w)
  }
  return far < 0 || near > far ? FAR : near >= 0 ? near : far
}

export class Lidar {
  /** ``back``: scans before the newest that an image holds, oldest first; a scan every ``every`` steps.
   * Without a ``seed`` the scans are exact and undelayed. */
  constructor(robot, { lidar_back: back, lidar_every: every }, seed = null) {
    Object.assign(this, { robot, back, every, noise: seed === null ? null : random(seed) })
    this.blind = new Uint8Array(3 * CELLS)
    for (let i = 0; i < 3 * CELLS; i++) this.blind[i] = robot.ray_blocked.subarray(SUB * i, SUB * i + SUB).every(b => b)
    this.hits = new Float32Array(3 * 3 * CELLS) // end of every returned ray of the newest scan, world
    this.count = 0
  }

  /** (3, 8, 32) closeness from the base pose, the collision spheres and the boxes. */
  cast(p, R, spheres, boxes) {
    const { robot, noise } = this, { range, sigma, dropout } = robot.lidar, img = new Float32Array(3 * CELLS)
    const dirs = robot.ray_dirs, o = f64(3), M = f64(9), d = f64(3), lo = f64(3), ld = f64(3)
    this.count = 0
    for (let l = 0; l < 3; l++) {
      const err = this.err[l], local = robot.lidar_rot.subarray(9 * l, 9 * l + 9), turned = f64(9)
      mulMat(turned, 0, local, 0, expSO3(...err.slice(3)), 0)
      mulMat(M, 0, R, 0, turned, 0)
      for (let i = 0; i < 3; i++) {
        o[i] = p[i]
        for (let j = 0; j < 3; j++) o[i] += R[3 * i + j] * (robot.lidar_pos[3 * l + j] + err[j])
      }
      // What is out of reach of all rays is dropped here.
      const balls = [], blocks = []
      for (const i of robot.ray_spheres) {
        const x = o[0] - spheres[3 * i], y = o[1] - spheres[3 * i + 1], z = o[2] - spheres[3 * i + 2], r = robot.sph_r[i]
        balls.push(x, y, z, x * x + y * y + z * z - r * r)
      }
      for (let i = 0; i < robot.n_boxes; i++) {
        const x = [0, 1, 2].map(a => o[a] - boxes.c[3 * i + a]), h = boxes.h.subarray(3 * i, 3 * i + 3)
        if (x[2] > 50 || Math.hypot(...x) > range + Math.hypot(...h)) continue
        blocks.push({ x, h, xx: x[0] ** 2 + x[1] ** 2 + x[2] ** 2, hh: h[0] ** 2 + h[1] ** 2 + h[2] ** 2,
          c: Math.cos(boxes.yaw[i]), s: Math.sin(boxes.yaw[i]), round: robot.round[i] })
      }
      for (let cell = 0; cell < CELLS; cell++) {
        const at = l * CELLS + cell
        let best = range, bx = 0, by = 0, bz = 0
        for (let s = 0; s < SUB; s++) {
          if (robot.ray_blocked[SUB * at + s]) continue
          const k = 3 * (SUB * cell + s), u = dirs[k], v = dirs[k + 1], w = dirs[k + 2], before = best
          for (let i = 0; i < 3; i++) d[i] = M[3 * i] * u + M[3 * i + 1] * v + M[3 * i + 2] * w
          if (d[2] < 0 && o[2] > 0) best = Math.min(best, -o[2] / d[2])
          for (let i = 0; i < balls.length; i += 4) {
            const b = balls[i] * d[0] + balls[i + 1] * d[1] + balls[i + 2] * d[2], c = balls[i + 3], disc = b * b - c
            if (disc > 0 && (b < 0 || c < 0)) best = Math.min(best, c > 0 ? -b - Math.sqrt(disc) : -b + Math.sqrt(disc))
          }
          for (const { x, h, xx, hh, c, s, round } of blocks) {
            const b = x[0] * d[0] + x[1] * d[1] + x[2] * d[2]
            if (xx - b * b > hh) continue
            if (round) { best = Math.min(best, cylinderRange(x, d, h[0], h[2])); continue }
            lo[0] = c * x[0] + s * x[1], lo[1] = c * x[1] - s * x[0], lo[2] = x[2]
            ld[0] = c * d[0] + s * d[1], ld[1] = c * d[1] - s * d[0], ld[2] = d[2]
            best = Math.min(best, boxRange(lo, ld, h))
          }
          if (best < before) bx = d[0], by = d[1], bz = d[2]
        }
        let r = best < range ? best : FAR
        if (noise) r = noise.u() < dropout ? FAR : r + sigma * noise.n()
        if (this.blind[at]) continue
        img[at] = clamp(1 - r / range, 0, 1)
        if (r < range) this.hits.set([o[0] + r * bx, o[1] + r * by, o[2] + r * bz], 3 * this.count++)
      }
    }
    return img
  }

  /** An episode starts with a scan, repeated over the history. */
  reset(p, R, spheres, boxes) {
    const [shift, turn] = this.robot.lidar.mount, n = this.noise
    this.err = [0, 1, 2].map(() => [0, 1, 2, 3, 4, 5].map(i => (n ? (i < 3 ? shift : turn) * n.n() : 0)))
    this.delay = n && n.u() < 0.5 ? 1 : 0
    this.phase = 0
    this.ring = Array(this.back[0] + 2).fill(this.cast(p, R, spheres, boxes))
    this.now = null
  }

  /** Call once per policy step; true when it took a scan. */
  push(p, R, spheres, boxes) {
    this.phase = (this.phase + 1) % this.every
    if (this.phase) return false
    this.ring.shift()
    this.ring.push(this.cast(p, R, spheres, boxes))
    this.now = null
    return true
  }

  /** (3, frames, 8, 32), the newest scan last; the same array until the next scan. */
  image() {
    if (this.now) return this.now
    const F = this.back.length, out = new Float32Array(3 * F * CELLS)
    this.back.forEach((b, f) => {
      const scan = this.ring[this.ring.length - 1 - b - this.delay]
      for (let l = 0; l < 3; l++) out.set(scan.subarray(l * CELLS, (l + 1) * CELLS), (l * F + f) * CELLS)
    })
    return this.now = out
  }

  /** What the next images depend on. ``resume`` leaves out the noise unless the lidar has its own. */
  save() { return { ring: this.ring, err: this.err, delay: this.delay, phase: this.phase } }

  resume(saved) { Object.assign(this, saved, { now: null }) }
}
