// The lidars as closeness images, one ray after another (src/pwbc/geometry/lidar.py).
import { clamp, expSO3, f64, mulMat, random, wrap, yawOf } from './math.js'

const FAR = 1e9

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

/** What a scan saw and where the base was. */
const note = ({ c, h, yaw }, p, R) => ({ c: c.slice(), h: h.slice(), yaw: yaw.slice(), base: [p[0], p[1], yawOf(R)] })

export class Lidar {
  /** ``back``: scans before the newest that an image holds, oldest first; a scan every ``every`` steps.
   * ``still``: the older ones as seen from where the newest was taken (StillLidar), ``rates``: standard
   * deviations of the odometry's drift in x and y (m per m of way) and heading (rad per m), of a way that
   * counts ``turn`` m for a rad and ``creep`` m for every scan.
   * Without a ``seed`` the scans are exact and undelayed. */
  constructor(robot, { lidar_back: back, lidar_every: every, lidar_still: still, lidar_drift: rates, lidar_turn: turn, lidar_creep: creep }, seed = null) {
    Object.assign(this, { robot, back, every, still, rates, turn, creep, noise: seed === null ? null : random(seed) })
    const n = this.n = robot.nl, { grid: [rows, cols], rays: SUB } = { grid: [8, 32], rays: 4, ...robot.lidar }, CELLS = rows * cols
    Object.assign(this, { cells: CELLS, rays: SUB }) // of one lidar, of one cell
    this.blind = new Uint8Array(n * CELLS)
    for (let i = 0; i < n * CELLS; i++) this.blind[i] = robot.ray_blocked.subarray(SUB * i, SUB * i + SUB).every(b => b)
  }

  /** (lidars, rows, columns) closeness from the base pose, the collision spheres and the boxes. */
  cast(p, R, spheres, boxes) { return this.closeness(this.trace(p, R, spheres, boxes)) }

  /** Range of the nearest return of every cell. Without ``spheres`` or ``boxes`` these are not seen; ``own``: ranges that are known already. */
  trace(p, R, spheres, boxes, own = null) {
    const { robot, cells: CELLS, rays: SUB } = this, { range } = robot.lidar, near = own ? own.slice() : f64(this.n * CELLS).fill(range)
    const dirs = robot.ray_dirs, o = f64(3), M = f64(9), d = f64(3), lo = f64(3), ld = f64(3)
    for (let l = 0; l < this.n; l++) {
      const err = this.err[l], local = robot.lidar_rot.subarray(9 * l, 9 * l + 9), turned = f64(9)
      mulMat(turned, 0, local, 0, expSO3(...err.slice(3)), 0)
      mulMat(M, 0, R, 0, turned, 0)
      for (let i = 0; i < 3; i++) {
        o[i] = p[i]
        for (let j = 0; j < 3; j++) o[i] += R[3 * i + j] * (robot.lidar_pos[3 * l + j] + err[j])
      }
      // What is out of reach of all rays is dropped here.
      const balls = [], blocks = []
      for (const i of spheres ? robot.ray_spheres : []) {
        const x = o[0] - spheres[3 * i], y = o[1] - spheres[3 * i + 1], z = o[2] - spheres[3 * i + 2], r = robot.sph_r[i]
        balls.push(x, y, z, x * x + y * y + z * z - r * r)
      }
      for (let i = 0; i < (boxes ? robot.n_boxes : 0); i++) {
        const x = [0, 1, 2].map(a => o[a] - boxes.c[3 * i + a]), h = boxes.h.subarray(3 * i, 3 * i + 3)
        if (x[2] > 50 || Math.hypot(...x) > range + Math.hypot(...h)) continue
        blocks.push({ x, h, xx: x[0] ** 2 + x[1] ** 2 + x[2] ** 2, hh: h[0] ** 2 + h[1] ** 2 + h[2] ** 2,
          c: Math.cos(boxes.yaw[i]), s: Math.sin(boxes.yaw[i]), round: robot.round[i] })
      }
      for (let cell = 0; cell < CELLS; cell++) {
        const at = l * CELLS + cell
        let best = near[at]
        for (let s = 0; s < SUB; s++) {
          if (robot.ray_blocked[SUB * at + s]) continue
          const k = 3 * (SUB * cell + s), u = dirs[k], v = dirs[k + 1], w = dirs[k + 2]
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
        }
        near[at] = best
      }
    }
    return near
  }

  /** The image of what ``trace`` found, with the noise. */
  closeness(near) {
    const { noise } = this, { range, sigma, dropout } = this.robot.lidar, img = new Float32Array(near.length)
    for (let at = 0; at < near.length; at++) {
      let r = near[at] < range ? near[at] : FAR
      if (noise) r = noise.u() < dropout ? FAR : r + sigma * noise.n()
      if (this.blind[at]) continue
      img[at] = clamp(1 - r / range, 0, 1)
    }
    return img
  }

  /** The way since the scan ``b`` scans before the newest, which the odometry's drift grows with. */
  since(b) {
    let way = 0
    for (let i = this.past.length - b; i < this.past.length; i++) {
      const [x, y, yaw] = this.past[i].base, [x0, y0, yaw0] = this.past[i - 1].base
      way += Math.hypot(x - x0, y - y0) + this.turn * Math.abs(wrap(yaw - yaw0)) + this.creep
    }
    return way
  }

  /** (lidars, frames, rows, columns) of a still lidar, which remembers the ``boxes`` of the last scans. */
  frames(p, R, spheres, boxes) {
    this.past.shift()
    this.past.push(note(boxes, p, R))
    const F = this.back.length, { cells: CELLS } = this, out = new Float32Array(this.n * F * CELLS), own = this.trace(p, R, spheres, null)
    this.back.forEach((b, f) => {
      const way = this.since(b), [x, y, turn] = this.drift.map(v => v * way), Rb = f64(9)
      mulMat(Rb, 0, expSO3(0, 0, turn), 0, R, 0)
      const at = [0, 1, 2].map(i => p[i] + R[3 * i] * x + R[3 * i + 1] * y)
      const scan = this.closeness(this.trace(at, Rb, null, this.past[this.past.length - 1 - b], own)) // the robot's own links stay where they are
      for (let l = 0; l < this.n; l++) out.set(scan.subarray(l * CELLS, (l + 1) * CELLS), (l * F + f) * CELLS)
    })
    return out
  }

  /** An episode starts with a scan, repeated over the history. */
  reset(p, R, spheres, boxes) {
    const [shift, turn] = this.robot.lidar.mount, n = this.noise
    this.err = Array.from({ length: this.n }, () => [0, 1, 2, 3, 4, 5].map(i => (n ? (i < 3 ? shift : turn) * n.n() : 0)))
    this.delay = n && n.u() < 0.5 ? 1 : 0
    this.phase = 0
    this.now = null
    if (this.still) {
      this.drift = this.rates.map(v => (n ? v * n.n() : 0))
      this.past = Array(this.back[0] + 1).fill(note(boxes, p, R))
      this.ring = Array(2).fill(this.frames(p, R, spheres, boxes))
    } else this.ring = Array(this.back[0] + 2).fill(this.cast(p, R, spheres, boxes))
  }

  /** Call once per policy step; true when it took a scan. */
  push(p, R, spheres, boxes) {
    this.phase = (this.phase + 1) % this.every
    if (this.phase) return false
    this.ring.shift()
    this.ring.push(this.still ? this.frames(p, R, spheres, boxes) : this.cast(p, R, spheres, boxes))
    this.now = null
    return true
  }

  /** (lidars, frames, rows, columns), the newest scan last; the same array until the next scan. */
  image() {
    if (this.still) return this.ring[1 - this.delay]
    if (this.now) return this.now
    const F = this.back.length, { cells: CELLS } = this, out = new Float32Array(this.n * F * CELLS)
    this.back.forEach((b, f) => {
      const scan = this.ring[this.ring.length - 1 - b - this.delay]
      for (let l = 0; l < this.n; l++) out.set(scan.subarray(l * CELLS, (l + 1) * CELLS), (l * F + f) * CELLS)
    })
    return this.now = out
  }

  /** What the next images depend on. ``resume`` leaves out the noise unless the lidar has its own. */
  save() {
    const { ring, past, err, drift, delay, phase } = this
    return { ring, past, err, drift, delay, phase }
  }

  resume(saved) { Object.assign(this, saved, { ring: [...saved.ring], past: saved.past && [...saved.past], now: null }) }
}
