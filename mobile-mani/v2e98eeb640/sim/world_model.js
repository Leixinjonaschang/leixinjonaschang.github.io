// The learned dynamics (src/pwbc/learning/world_model.py) and how it sees the obstacles
// (src/pwbc/geometry/features.py, sdf.py).
import { clamp, expSO3, f64, mulMat, yawOf } from './math.js'

const FAR = 1e9, ENDLESS = 1e3 // m

/** out = R^T x, and R x */
const into = (R, x) => [0, 1, 2].map(i => R[i] * x[0] + R[3 + i] * x[1] + R[6 + i] * x[2])
const outOf = (R, x) => [0, 3, 6].map(i => R[i] * x[0] + R[i + 1] * x[1] + R[i + 2] * x[2])

export class WorldModel {
  constructor({ meta, arrays }) { Object.assign(this, meta), this.a = arrays }

  /** What ``Dense`` has to hold. */
  weights() {
    const layer = (_, i) => [`wm${i}`, [this.a[`net${i}.w`], this.a[`net${i}.b`]]]
    return Object.fromEntries(Array.from({ length: this.layers }, layer))
  }

  /** Per sphere, for its nearest obstacle: proximity, normal in the yaw frame, approach speed. */
  geometry(robot, s, k, boxes) {
    const { reach, touch, deepest } = this, S = robot.spheres(k), V = robot.sphereSpeeds(s, k)
    const n = robot.sph_r.length, out = f64(5 * n)
    const flat = Math.sqrt(s.R[0] ** 2 + s.R[3] ** 2 + 1e-9), cs = s.R[0] / flat, sn = s.R[3] / flat
    // Obstacles that no sphere can be within reach of are dropped here.
    const mid = [0, 1, 2].map(a => S.reduce((sum, v, i) => sum + (i % 3 === a ? v : 0), 0) / n)
    const off = (x, i) => Math.hypot(x[3 * i] - mid[0], x[3 * i + 1] - mid[1], x[3 * i + 2] - mid[2])
    let size = 0
    for (let i = 0; i < n; i++) size = Math.max(size, off(S, i) + robot.sph_r[i])
    const near = Array.from({ length: robot.n_boxes }, (_, j) => j).filter(j => {
      const h = Math.hypot(boxes.h[3 * j], boxes.h[3 * j + 1], boxes.h[3 * j + 2])
      return off(boxes.c, j) < h + size + reach
    })
    for (let i = 0; i < n; i++) {
      const x = S.subarray(3 * i, 3 * i + 3), r = robot.sph_r[i]
      // Standing obstacles and the floor first; a moving one counts if it is nearer than those.
      let d = this.a.floor[i] ? x[2] : FAR, box = -1
      for (const j of near) {
        const e = this.distance(robot, x, boxes, j)
        if (e < d) d = e, box = j
      }
      if (d - r >= reach) continue
      const ground = { normal: [0, 0, 1], v: [0, 0, 0] }
      const { normal: m, v } = box < 0 ? ground : this.nearest(robot, x, boxes, box)
      const u = clamp(1 - (d - r) / reach, 0, 1), fade = u * u * (3 - 2 * u)
      const gap = Math.max(d - r, deepest)
      out[5 * i] = 0.5 * (Math.max(1 - gap / reach, 0) ** 2 + Math.max(1 - gap / touch, 0) ** 2)
      out[5 * i + 1] = fade * (cs * m[0] + sn * m[1])
      out[5 * i + 2] = fade * (cs * m[1] - sn * m[0])
      out[5 * i + 3] = fade * m[2]
      out[5 * i + 4] = fade * [0, 1, 2].reduce((sum, a) => sum + (v[a] - V[3 * i + a]) * m[a], 0)
    }
    return out
  }

  /** Signed distance of a point to a box or an upright cylinder. */
  distance(robot, x, { c, h, yaw }, j) {
    const rx = x[0] - c[3 * j], ry = x[1] - c[3 * j + 1]
    const z = Math.abs(x[2] - c[3 * j + 2]) - h[3 * j + 2]
    let a, b
    if (robot.round[j]) a = Math.sqrt(rx * rx + ry * ry) - h[3 * j], b = -ENDLESS
    else {
      const cos = Math.cos(yaw[j]), sin = Math.sin(yaw[j])
      a = Math.abs(cos * rx + sin * ry) - h[3 * j], b = Math.abs(cos * ry - sin * rx) - h[3 * j + 1]
    }
    const out = Math.sqrt(Math.max(a, 0) ** 2 + Math.max(b, 0) ** 2 + Math.max(z, 0) ** 2)
    return out + Math.min(Math.max(a, b, z), 0)
  }

  /** Unit normal of obstacle ``j`` at its point nearest to ``x``, and that point's velocity. */
  nearest(robot, x, { c, h, yaw, v, wz }, j) {
    const r = [0, 1, 2].map(a => x[a] - c[3 * j + a]), half = h.slice(3 * j, 3 * j + 3)
    let cos = Math.cos(yaw[j]), sin = Math.sin(yaw[j])
    if (robot.round[j]) { // a box of endless width whose x axis points at x
      const rho = Math.hypot(r[0], r[1])
      cos = rho < 1e-6 ? 1 : r[0] / rho, sin = rho < 1e-6 ? 0 : r[1] / rho, half[1] = ENDLESS
    }
    const at = [cos * r[0] + sin * r[1], cos * r[1] - sin * r[0], r[2]]
    const q = at.map((p, a) => Math.abs(p) - half[a]), deep = Math.max(...q), face = q.indexOf(deep)
    const out = q.map(p => Math.max(p, 0)), far = Math.hypot(...out), outside = far > 1e-6
    const m = at.map((p, a) => (p < 0 ? -1 : 1) * (outside ? out[a] / far : +(a === face)))
    const normal = [cos * m[0] - sin * m[1], sin * m[0] + cos * m[1], m[2]]
    const arm = r.map((p, a) => p - (outside ? far : deep) * normal[a])
    return { normal, v: [v[3 * j] - wz[j] * arm[1], v[3 * j + 1] + wz[j] * arm[0], v[3 * j + 2]] }
  }

  inputs(s, geom, cmd) {
    const minus = (x, y) => x.map((v, i) => v - y[i]), turn = minus(cmd.steer, s.st)
    return [s.R.subarray(6, 9), [s.p[2]], into(s.R, s.v), s.w,
      s.q, s.qd, minus(cmd.qc, s.q), minus(cmd.qc, s.qc),
      s.st.map(Math.sin), s.st.map(Math.cos), s.sd, s.wh,
      cmd.twist, turn.map(Math.sin), turn.map(Math.cos), cmd.wheel, geom, this.a.xi]
  }

  /** {s: the next state, contact: the logits there (base, body)}. ``dense`` holds ``weights()``. */
  step(dense, s, geom, cmd) {
    const { a, dt, clip, layers } = this, first = dense.at.wm0.x
    let n = 0
    for (const part of this.inputs(s, geom, cmd)) for (let i = 0; i < part.length; i++, n++)
      first[n] = clamp((part[i] - a.in_mean[n]) / a.in_std[n], -clip, clip)
    for (let l = 0; l < layers; l++) {
      const { y, run } = dense.at[`wm${l}`]
      run()
      if (l < layers - 1) normSilu(y, a[`norm${l}.w`], a[`norm${l}.b`], dense.at[`wm${l + 1}`].x)
    }
    const y = Float64Array.from(dense.at[`wm${layers - 1}`].y), m = a.out_mean.length
    for (let i = 0; i < m; i++) y[i] = y[i] * a.out_std[i] + a.out_mean[i]
    let o = 0
    const take = k => y.subarray(o, o += k), plus = (x, d) => x.map((v, i) => v + d[i])
    const { length: nj } = s.q, { length: ns } = s.st
    const [rp, dr, dv, dw, rq, dqd, rst, dsd, dwh] = [3, 3, 3, 3, nj, nj, ns, ns, s.wh.length].map(take)
    // The network corrects positions that move at the mean of the old and the new velocity.
    const glide = (x, v0, v1, rest) => x.map((p, i) => p + 0.5 * dt * (v0[i] + v1[i]) + rest[i])
    const yaw = yawOf(s.R), cos = Math.cos(yaw), sin = Math.sin(yaw), R = f64(9)
    const v = plus(s.v, outOf(s.R, dv)), qd = plus(s.qd, dqd), sd = plus(s.sd, dsd)
    const p = glide(s.p, s.v, v, [cos * rp[0] - sin * rp[1], sin * rp[0] + cos * rp[1], rp[2]])
    mulMat(R, 0, s.R, 0, expSO3(...dr), 0)
    return { contact: y.slice(m), s: { p, R, v, w: plus(s.w, dw),
      q: glide(s.q, s.qd, qd, rq), qd, qc: cmd.qc,
      st: glide(s.st, s.sd, sd, rst), sd, wh: plus(s.wh, dwh) } }
  }
}

/** Layer normalization and SiLU of ``x``, into ``out``. */
function normSilu(x, gain, bias, out) {
  const n = x.length
  let mean = 0, square = 0
  for (let i = 0; i < n; i++) mean += x[i]
  mean /= n
  for (let i = 0; i < n; i++) square += (x[i] - mean) ** 2
  const k = 1 / Math.sqrt(square / n + 1e-5)
  for (let i = 0; i < n; i++) {
    const v = (x[i] - mean) * k * gain[i] + bias[i]
    out[i] = v / (1 + Math.exp(-v))
  }
}
