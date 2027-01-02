// The nominal motion ("ghost") that follows dragged hands (src/pwbc/reference/ik.py), for two active
// hands with an orientation and one robot.
//
// A pose is x (24): base x, y, yaw, then the joints. A goal is {p (2, 3), R (2, 9)}, left hand first.
import { clamp, f64, interp, logSO3, mulMat, wrap, yawMat, yawOf } from './math.js'

const NJ = 21, N = 3 + NJ // Taku's

const cross = (a, i, b, j) => [a[i + 1] * b[j + 2] - a[i + 2] * b[j + 1], a[i + 2] * b[j] - a[i] * b[j + 2],
  a[i] * b[j + 1] - a[i + 1] * b[j]]

/** Indices of the ``n`` smallest values. */
function smallest(x, n) {
  const best = []
  for (let i = 0; i < x.length; i++) {
    if (best.length === n && x[i] >= x[best[n - 1]]) continue
    let j = best.length < n ? best.push(i) - 1 : n - 1
    for (; j > 0 && x[best[j - 1]] > x[i]; j--) best[j] = best[j - 1]
    best[j] = i
  }
  return best
}

/** The least-squares problem at one pose: normal equations of the residuals, and the inequalities. */
class Rows {
  constructor() { this.H = f64(N * N), this.g = f64(N), this.cost = 0, this.soft = [], this.jac = [] }

  /** Residual r with Jacobian row J (24), both times w. */
  add(r, J, w) {
    const { H, g } = this, ww = w * w
    this.cost += ww * r * r
    for (let i = 0; i < N; i++) {
      const a = ww * J[i]
      if (a === 0) continue
      g[i] += a * r
      for (let j = 0; j < N; j++) H[i * N + j] += a * J[j]
    }
  }

  /** Costs its square where v is negative. */
  keep(v, J, w) {
    this.soft.push(v * w), this.jac.push(J.map(x => x * w))
    if (v < 0) this.cost += v * w * v * w
  }
}

export class WholeBodyIK {
  constructor(robot) { this.robot = robot, this.cfg = robot.ik }

  /** {q (21), place (3)}: the comfortable posture for the height of the hands, and the base pose that
   * puts them at a comfortable distance straight ahead. */
  working(goal, base) {
    const r = this.robot, { ik_table: T, ik_grid: grid, ik_level: L } = r, W = NJ + 1
    const mid = [0, 1, 2].map(i => 0.5 * (goal.p[i] + goal.p[3 + i]))
    const row = interp(T, W, grid, mid[2]), q = f64(NJ)
    q.set(row.subarray(0, 7))
    for (let h = 0; h < 2; h++)
      interp(T, W, grid, goal.p[3 * h + 2], 7, 14).forEach((x, i) => { q[7 + 7 * h + i] = x * r.ik_arm_sign[7 * h + i] })
    for (let i = 0; i < NJ; i++) q[i] = clamp(q[i], r.ik_lo[i], r.ik_hi[i])
    // Heading of the hands: the turn about z that best maps level hands to them.
    let sin = 0, cos = 1e-6
    for (let h = 0; h < 2; h++) for (let k = 0; k < 3; k++) {
      const a = goal.R[9 * h + k], b = goal.R[9 * h + 3 + k]
      sin += 0.5 * (b * L[k] - a * L[3 + k]), cos += 0.5 * (a * L[k] + b * L[3 + k])
    }
    const yaw = base[2] + wrap(Math.atan2(sin, cos) - base[2]), ahead = row[NJ]
    return { q, place: [mid[0] - Math.cos(yaw) * ahead, mid[1] - Math.sin(yaw) * ahead, yaw] }
  }

  rows(x, goal, qRef, bRef) {
    const c = this.cfg, r = this.robot, out = new Rows(), anc = r.ik_anc, J = f64(N)
    const k = r.fk([x[0], x[1], r.height], yawMat(x[2]), x.subarray(3)), ee = r.ee(k), P = k.p
    const ax = f64(3 * NJ) // joint axes, world
    for (let j = 0; j < NJ; j++) for (let i = 0; i < 3; i++)
      for (let a = 0; a < 3; a++) ax[3 * j + i] += k.R[9 * (j + 1) + 3 * i + a] * r.axis[3 * j + a]

    /** Jacobian (3, 24) of the point p[o..] fixed to a body. */
    const jac = (p, o, body) => {
      const M = [f64(N), f64(N), f64(N)]
      M[0][0] = M[1][1] = 1
      M[0][2] = P[1] - p[o + 1], M[1][2] = p[o] - P[0]
      for (let j = 0; j < NJ; j++) {
        if (!anc[body * NJ + j]) continue
        const b = 3 * j, d = [0, 1, 2].map(i => p[o + i] - P[3 + b + i]), v = cross(ax, b, d, 0)
        M[0][3 + j] = v[0], M[1][3 + j] = v[1], M[2][3 + j] = v[2]
      }
      return M
    }

    // Hands. An error beyond the clip counts linearly.
    for (let h = 0; h < 2; h++) {
      const body = r.ee_body[h], w = c.pos, M = jac(ee.p, 3 * h, body)
      let e = [0, 1, 2].map(i => ee.p[3 * h + i] - goal.p[3 * h + i]), n = Math.hypot(...e)
      e.forEach((v, i) => out.add(v * Math.min(c.pos_clip / Math.max(n, 1e-6), 1), M[i], w))
      out.cost += 2 * c.pos_clip * Math.max(n - c.pos_clip, 0) * w * w
      const D = f64(9)
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++)
        for (let a = 0; a < 3; a++) D[3 * i + j] += goal.R[9 * h + 3 * i + a] * ee.R[9 * h + 3 * j + a]
      e = logSO3(D).map(v => -v), n = Math.hypot(...e)
      for (let i = 0; i < 3; i++) {
        J.fill(0), J[2] = i === 2 ? 1 : 0
        for (let j = 0; j < NJ; j++) if (anc[body * NJ + j]) J[3 + j] = ax[3 * j + i]
        out.add(e[i] * Math.min(c.rot_clip / Math.max(n, 1e-6), 1), J, c.rot)
      }
      out.cost += 2 * c.rot_clip * Math.max(n - c.rot_clip, 0) * c.rot * c.rot
    }

    // Gaze: the head's x axis towards the point between the hands.
    {
      const head = r.ee_body[2], d = [0, 1, 2].map(i => 0.5 * (goal.p[i] + goal.p[3 + i]) - ee.p[6 + i])
      const n = Math.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2 + 1e-4), u = d.map(v => v / n)
      const f = [ee.R[18], ee.R[21], ee.R[24]], M = jac(ee.p, 6, head), D = [f64(N), f64(N), f64(N)]
      for (let j = 0; j < N; j++) {
        const turn = j === 2 ? [-f[1], f[0], 0] : j > 2 && anc[head * NJ + j - 3] ? cross(ax, 3 * (j - 3), f, 0) : [0, 0, 0]
        const along = M[0][j] * u[0] + M[1][j] * u[1] + M[2][j] * u[2]
        for (let i = 0; i < 3; i++) D[i][j] = turn[i] + (M[i][j] - along * u[i]) / n
      }
      for (let i = 0; i < 3; i++) out.add(f[i] - u[i], D[i], c.gaze)
    }

    // Posture, torso lean, base place.
    const unit = (at, r, w) => { J.fill(0), J[at] = 1, out.add(r, J, w) }
    for (let j = 0; j < NJ; j++) unit(3 + j, x[3 + j] - qRef[j], r.ik_wq[j])
    J.fill(0), J.fill(1, 3, 6)
    out.add(x[3] + x[4] + x[5] - qRef[0] - qRef[1] - qRef[2], J, c.lean)
    for (let i = 0; i < 3; i++) unit(i, x[i] - bRef[i], i < 2 ? c.base_xy : c.base_yaw)

    // Self collision: the worst pairs of spheres.
    const S = r.spheres(k), pairs = r.ik_pairs, gap = f64(pairs.length / 2)
    for (let i = 0; i < gap.length; i++) {
      const a = 3 * pairs[2 * i], b = 3 * pairs[2 * i + 1]
      const dx = S[a] - S[b], dy = S[a + 1] - S[b + 1], dz = S[a + 2] - S[b + 2]
      gap[i] = Math.sqrt(dx * dx + dy * dy + dz * dz) - r.sph_r[a / 3] - r.sph_r[b / 3]
    }
    for (const i of smallest(gap, c.worst_gaps)) {
      const a = pairs[2 * i], b = pairs[2 * i + 1], d = [0, 1, 2].map(j => S[3 * a + j] - S[3 * b + j])
      const n = Math.max(Math.hypot(...d), 1e-6), A = jac(S, 3 * a, r.sph_body[a]), B = jac(S, 3 * b, r.sph_body[b])
      J.fill(0)
      for (let m = 0; m < 3; m++) for (let j = 0; j < N; j++) J[j] += ((A[m][j] - B[m][j]) * d[m]) / n
      out.keep(gap[i] - c.gap_margin, J, c.self_gap)
    }
    const low = Float64Array.from(r.ik_off_floor, i => S[3 * i + 2] - r.sph_r[i])
    for (const j of smallest(low, c.worst_floor)) {
      const i = r.ik_off_floor[j]
      out.keep(low[j] - c.floor_margin, jac(S, 3 * i, r.sph_body[i])[2], c.floor)
    }

    // First moments of what each joint carries, about its axis.
    const mom = f64(3 * NJ), com = [0, 0, 0], arm = r.points(k, Int32Array.from({ length: r.nb }, (_, i) => i), r.com_pos)
    for (let b = 0; b < r.nb; b++) for (let i = 0; i < 3; i++) {
      com[i] += r.com_w[b] * arm[3 * b + i]
      for (let j = 0; j < NJ; j++) if (anc[b * NJ + j]) mom[3 * j + i] += r.com_w[b] * (arm[3 * b + i] - P[3 + 3 * j + i])
    }
    const V = f64(3 * NJ)
    for (let j = 0; j < NJ; j++) V.set(cross(ax, 3 * j, mom, 3 * j), 3 * j)
    // Static balance, in the base frame.
    for (let a = 0; a < 2; a++) {
      const R = k.R, dir = [R[a], R[3 + a], R[6 + a]], dot = (v, i) => v[i] * dir[0] + v[i + 1] * dir[1] + v[i + 2] * dir[2]
      const off = dot(com, 0) - dot(P, 0), lim = c.half[a] - c.com_margin
      J.fill(0)
      for (let j = 0; j < NJ; j++) J[3 + j] = -dot(V, 3 * j)
      out.keep(lim - off, J, c.com)
      out.keep(lim + off, J.map(v => -v), c.com)
    }
    // Holding torques over their limits.
    const turn = (j, i) => ax[3 * i] * V[3 * j + 1] - ax[3 * i + 1] * V[3 * j]
    for (let j = 0; j < NJ; j++) {
      const scale = (r.mass * r.gravity) / r.ik_tau[j], load = V[3 * j + 2] * scale
      J.fill(0)
      for (let i = 0; i < NJ; i++)
        J[3 + i] = scale * (turn(j, i) * anc[(j + 1) * NJ + i] + turn(i, j) * (anc[(i + 1) * NJ + j] - (i === j)))
      if (j < 3) out.add(load, J, c.load)
      const sign = load < 0 ? -1 : 1
      out.keep(c.load_max - load * sign, J.map(v => -v * sign), c.overload)
    }
    return out
  }

  /** One projected Levenberg-Marquardt step inside the box. An inequality counts if it would fail
   * AFTER the step, which takes a few passes to find out. */
  iterate(x, { H: H0, g: g0, soft, jac }, lo, hi, lam, maxStep) {
    let dx = f64(N)
    for (let pass = 0; pass < this.cfg.passes; pass++) {
      const H = H0.slice(), g = g0.slice()
      soft.forEach((v, m) => {
        const J = jac[m]
        let after = v
        for (let i = 0; i < N; i++) after += J[i] * dx[i]
        if (after >= 0) return
        for (let i = 0; i < N; i++) {
          if (J[i] === 0) continue
          g[i] += J[i] * v
          for (let j = 0; j < N; j++) H[i * N + j] += J[i] * J[j]
        }
      })
      const free = Array.from(x, (v, i) => !((v <= lo[i] && g[i] > 0) || (v >= hi[i] && g[i] < 0)))
      for (let i = 0; i < N; i++) {
        for (let j = 0; j < N; j++) if (!free[i] || !free[j]) H[i * N + j] = 0
        H[i * N + i] += free[i] ? lam * lam : 1
        if (!free[i]) g[i] = 0
      }
      solve(H, g)
      dx = g.map((v, i) => clamp(x[i] - clamp(v, -maxStep, maxStep), lo[i], hi[i]) - x[i])
    }
    return x.map((v, i) => v + dx[i])
  }

  /** Steps that do not lower the cost are taken back and the damping grows. */
  descend(x, goal, q, place, lo, hi, lam, iters, maxStep) {
    let now = this.rows(x, goal, q, place)
    for (let i = 0; i < iters; i++) {
      const y = this.iterate(x, now, lo, hi, lam, maxStep), next = this.rows(y, goal, q, place)
      const better = next.cost < now.cost * (1 - 1e-5)
      if (better) x = y, now = next
      lam = clamp(lam * (better ? 0.3 : 3), this.cfg.damping, 100)
    }
    return { x, lam }
  }

  /** A pose for a goal, from the working posture; ``base`` (3) is where the robot stands. */
  start(goal, base, iters = 60) {
    const r = this.robot, { q, place } = this.working(goal, base)
    const lo = Float64Array.of(-1e6, -1e6, -1e6, ...r.ik_lo), hi = Float64Array.of(1e6, 1e6, 1e6, ...r.ik_hi)
    const { x } = this.descend(Float64Array.of(...place, ...q), goal, q, place, lo, hi, 1, iters, 0.4)
    return { x, base: x.slice(0, 3), dbase: f64(3), lam: this.cfg.damping }
  }

  /** Follow the goal for one control step, inside the joint and base rates. */
  step(goal, s, iters = 2) {
    const c = this.cfg, r = this.robot, dt = r.dt, { q, place } = this.working(goal, s.base)
    // The base place moves like a cart: capped speed, capped acceleration, no overshoot.
    const acc = [c.base_acc, c.base_acc, c.yaw_acc], top = [c.base_speed, c.base_speed, c.yaw_rate]
    const rest = [c.base_rest, c.base_rest, c.yaw_rest]
    const size = e => { const n = Math.sqrt(e[0] * e[0] + e[1] * e[1] + 1e-9); return [n, n, Math.abs(e[2]) + 1e-6] }
    const err = place.map((v, i) => v - s.base[i]), raw = size(err)
    const dv = err.map((e, i) => {
      const d = Math.max(raw[i] - rest[i], 0)
      return (e / raw[i]) * Math.min(c.base_gain * d, Math.sqrt(1.4 * acc[i] * d + 1e-12), top[i]) - s.dbase[i]
    })
    const n = size(dv), dbase = s.dbase.map((v, i) => v + dv[i] * Math.min((acc[i] * dt) / n[i], 1))
    const base = s.base.map((v, i) => v + dt * dbase[i])
    // Box of this step: the base may leave its cart a little to help the hands reach.
    const lo = f64(N), hi = f64(N)
    for (let i = 0; i < N; i++) {
      if (i < 3) {
        const d = (Math.abs(dbase[i]) + c.base_slack) * dt
        lo[i] = s.x[i] - d, hi[i] = s.x[i] + d
        continue
      }
      const j = i - 3, at = clamp(s.x[i], r.ik_lo[j], r.ik_hi[j]), d = r.ik_rate[j] * dt
      lo[i] = Math.max(at - d, r.ik_lo[j]), hi[i] = Math.min(at + d, r.ik_hi[j])
    }
    const { x, lam } = this.descend(s.x, goal, q, base, lo, hi, s.lam, iters, 0.5)
    return { x, base, dbase, lam }
  }
}

/** Solves H y = g in place of g; H is positive definite. */
function solve(H, g) {
  for (let j = 0; j < N; j++) {
    let d = H[j * N + j]
    for (let k = 0; k < j; k++) d -= H[j * N + k] ** 2
    H[j * N + j] = d = Math.sqrt(d)
    for (let i = j + 1; i < N; i++) {
      let s = H[i * N + j]
      for (let k = 0; k < j; k++) s -= H[i * N + k] * H[j * N + k]
      H[i * N + j] = s / d
    }
  }
  for (let i = 0; i < N; i++) {
    for (let k = 0; k < i; k++) g[i] -= H[i * N + k] * g[k]
    g[i] /= H[i * N + i]
  }
  for (let i = N - 1; i >= 0; i--) {
    for (let k = i + 1; k < N; k++) g[i] -= H[k * N + i] * g[k]
    g[i] /= H[i * N + i]
  }
}

/** The online nominal motion: feed it hand goals, get the references {x, v, ee, k} that the policy
 * tracks. A critically damped filter smooths the solution. */
export class Ghost {
  constructor(robot, goal, base, tau = 0.05) {
    this.robot = robot, this.ik = new WholeBodyIK(robot), this.tau = tau
    this.s = this.ik.start(goal, base)
    this.x = this.s.x, this.v = f64(N)
  }

  /** One that sets out from the state ``s`` the robot is in. */
  static from(robot, s) {
    const base = Float64Array.of(s.p[0], s.p[1], yawOf(s.R)), dbase = Float64Array.of(s.v[0], s.v[1], s.w[2])
    const x = Float64Array.of(...base, ...s.q), v = Float64Array.of(...dbase, ...s.qd)
    const ghost = Ghost.resume(robot, { x, v })
    // What the filter follows is as far ahead as at a steady speed, but never beyond the joints' limits.
    const ahead = x.map((a, i) => a + 2 * ghost.tau * v[i])
    for (let j = 0; j < NJ; j++) ahead[3 + j] = clamp(ahead[3 + j], robot.ik_lo[j], robot.ik_hi[j])
    return ghost.s = { x: ahead, base, dbase, lam: robot.ik.damping }, ghost
  }

  /** One that goes on from the ``s``, ``x`` and ``v`` of another. */
  static resume(robot, state, tau = 0.05) {
    const own = { robot, ik: new WholeBodyIK(robot), tau, ...state }
    return Object.assign(Object.create(Ghost.prototype), own)
  }

  step(goal) {
    this.s = this.ik.step(goal, this.s)
    const { dt } = this.robot, k = 1 / this.tau, a = Math.exp(-dt / this.tau), to = this.s.x, x = f64(N), v = f64(N)
    for (let i = 0; i < N; i++) {
      const e = this.x[i] - to[i], j = (this.v[i] + k * e) * dt
      x[i] = to[i] + (e + j) * a, v[i] = (this.v[i] - k * j) * a
    }
    this.x = x, this.v = v
    return this.ref()
  }

  ref() { return this.robot.reference(this.x, this.v) }

  static goal(robot, p, yaw, elev) { return handGoal(robot, p, yaw, elev) }

  /** Of the hands of a goal. */
  static pose(goal) { return goal }
}

/** Both hands ``half`` left and right of ``p``, level fingers pointing along ``yaw``, raised by
 * ``elev`` (src/pwbc/scenarios.py: hand_goals). */
export function handGoal(robot, p, yaw, elev, half = robot.handle.half) {
  const c = Math.cos(elev), s = Math.sin(elev), R = f64(9), both = f64(18), Y = yawMat(yaw)
  mulMat(R, 0, Float64Array.of(c, 0, -s, 0, 1, 0, s, 0, c), 0, robot.ik_level, 0)
  mulMat(both, 0, Y, 0, R, 0), both.copyWithin(9, 0, 9)
  const dx = -Math.sin(yaw) * half, dy = Math.cos(yaw) * half
  return { p: Float64Array.of(p[0] + dx, p[1] + dy, p[2], p[0] - dx, p[1] - dy, p[2]), R: both }
}
