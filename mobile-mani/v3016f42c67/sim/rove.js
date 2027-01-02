// The nominal motion ("ghost") of one arm on a base that cannot drive sideways
// (src/pwbc/reference/roving.py: Ghost).
//
// A goal is {p (3), yaw, elev, roll}: where the hand should be, where its fingers point.
import { clamp, expSO3, f64, logSO3, mulMat, wrap, yawMat, yawOf } from './math.js'

const ramp = u => (u = clamp(u, 0, 1), u * u * (3 - 2 * u))

/** Rotation with x along the fingers. */
function handMatrix(yaw, elev, roll) {
  const c = Math.cos(elev), s = Math.sin(elev), a = f64(9), b = f64(9)
  mulMat(a, 0, yawMat(yaw), 0, Float64Array.of(c, 0, -s, 0, 1, 0, s, 0, c), 0)
  mulMat(b, 0, a, 0, expSO3(roll, 0, 0), 0)
  return b
}

export class Rover {
  constructor(robot, goal, base) {
    this.robot = robot
    const { p, R } = this.within(base, goal), q = this.start(p, R), n = q.length
    this.s = { line: Array(robot.follow.lead + 1).fill(goal), base: [...base], want: [0, 0], vw: f64(2),
      dvw: f64(2), aim: q, q, qd: f64(n) }
    this.note()
  }

  /** One that goes on from the ``s``, ``x`` and ``v`` of another. */
  static resume(robot, state) { return Object.assign(Object.create(Rover.prototype), { robot, ...state }) }

  /** One that sets out from the state ``s`` the robot is in. */
  static from(robot, s, goal) {
    const { lo, hi, lead } = robot.follow, base = [s.p[0], s.p[1], yawOf(s.R)], q = s.q.map((v, j) => clamp(v, lo[j], hi[j]))
    const vw = Float64Array.of(s.v[0] * Math.cos(base[2]) + s.v[1] * Math.sin(base[2]), s.w[2])
    const ghost = Rover.resume(robot, { s: { line: Array(lead + 1).fill(goal), base, want: [...vw], vw, dvw: f64(2), aim: q, q, qd: s.qd.slice() } })
    return ghost.note(), ghost
  }

  static goal(robot, p, yaw, elev) { return { p, yaw, elev, roll: 0 } }

  /** Of the hand of a goal. */
  static pose({ p, yaw, elev, roll }) { return { p, R: handMatrix(yaw, elev, roll) } }

  /** The next speed and turning rate of the base for the goal it looks at. */
  drive([x, y, yaw], [v, w], { p }) {
    const { follow: c, dt } = this.robot, dx = p[0] - x, dy = p[1] - y, dist = Math.hypot(dx, dy)
    const side = wrap(Math.atan2(dy, dx) - yaw), stand = c.stand + c.stand_low * ramp((0.40 - p[2]) / 0.25)
    const over = dist - stand - c.slack, under = stand - 2 * c.slack - dist
    const need = ramp(Math.max(over / 0.25, under / 0.10))
    const free = c.bearing + (0.05 - c.bearing) * need * ramp((dist - 0.05) / 0.10)
    const turn = clamp(c.turn_gain * Math.sign(side) * Math.max(Math.abs(side) - free, 0), -c.turn, c.turn)
    const facing = Math.max(Math.cos(side), 0)
    const ahead = Math.min(Math.max(c.gain * over, 0), c.speed) * facing ** 3
    const back = clamp(2 * c.gain * under, 0, c.back_speed) * facing, dv = c.acc * dt, dw = c.turn_acc * dt
    return [v + clamp(ahead - back - v, -dv, dv), w + clamp(turn - w, -dw, dw)]
  }

  /** The hand pose in the frame of the base that comes closest to the goal. */
  within([x, y, yaw], g) {
    const { follow: c, height } = this.robot, dx = g.p[0] - x, dy = g.p[1] - y, dist = Math.hypot(dx, dy)
    const way = Math.atan2(dy, dx), [near, low, over] = c.tucked, far = ramp((dist - c.reach) / over)
    const r = Math.max(Math.min(dist, c.reach + (near - c.reach) * far), c.least)
    const close = ramp((c.least + 0.05 - dist) / 0.10)
    const z = g.p[2] + Math.max(low - g.p[2], 0) * Math.max(far, close)
    const side = wrap(way - yaw), lim = c.twist[0] + (c.twist[1] - c.twist[0]) * far
    const turn = side + clamp(wrap(g.yaw - way), -lim, lim)
    return { p: [r * Math.cos(side), r * Math.sin(side), z - height],
      R: handMatrix(turn, g.elev * (1 - 0.6 * far), g.roll * (1 - far)) }
  }

  /** One damped least-squares step of the joints towards a hand pose in the frame of the base. */
  improve(q, p, R) {
    const { robot } = this, { lever, damping, keep, lo, hi } = robot.follow, n = q.length
    const k = robot.fk([0, 0, 0], yawMat(0), q), hand = robot.ee(k), D = f64(9), J = f64(6 * n)
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++)
      for (let a = 0; a < 3; a++) D[3 * i + j] += hand.R[3 * a + i] * R[3 * a + j]
    const turn = logSO3(D), e = f64(6)
    for (let i = 0; i < 3; i++) {
      e[i] = p[i] - hand.p[i]
      for (let a = 0; a < 3; a++) e[3 + i] += lever * hand.R[3 * i + a] * turn[a]
    }
    const far = Math.max(Math.hypot(...e), 0.15)
    for (let i = 0; i < 6; i++) e[i] *= 0.15 / far
    for (let j = 0; j < n; j++) {
      const b = j + 1, ax = [0, 0, 0]
      for (let i = 0; i < 3; i++) for (let a = 0; a < 3; a++) ax[i] += k.R[9 * b + 3 * i + a] * robot.axis[3 * j + a]
      const d = [0, 1, 2].map(i => hand.p[i] - k.p[3 * b + i])
      J[j] = ax[1] * d[2] - ax[2] * d[1], J[n + j] = ax[2] * d[0] - ax[0] * d[2], J[2 * n + j] = ax[0] * d[1] - ax[1] * d[0]
      for (let i = 0; i < 3; i++) J[(3 + i) * n + j] = lever * ax[i]
    }
    const home = q.map((v, j) => keep.length ? keep[j] * (robot.home[j] - v) : 0)
    for (let i = 0; i < 6; i++) for (let a = 0; a < n; a++) e[i] -= J[i * n + a] * home[a]
    const A = f64(36)
    for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) {
      for (let a = 0; a < n; a++) A[6 * i + j] += J[i * n + a] * J[j * n + a]
      if (i === j) A[6 * i + j] += damping * damping
    }
    solve(A, e, 6)
    return q.map((v, j) => {
      let d = home[j]
      for (let i = 0; i < 6; i++) d += J[i * n + j] * e[i]
      return clamp(v + clamp(d, -0.3, 0.3), lo[j], hi[j])
    })
  }

  /** The best of several descents, which all begin with the elbow up. */
  start(p, R) {
    const { robot } = this, { lever, lo, hi, left, elbow, starts } = robot.follow
    let best = null, least = Infinity
    for (const [lift, bend] of starts) {
      let q = Float64Array.from(robot.home)
      q[0] = clamp(left * Math.atan2(p[1], p[0]), lo[0], hi[0]), q[elbow - 1] += lift, q[elbow] += bend
      for (let i = 0; i < 40; i++) q = this.improve(q, p, R)
      const hand = robot.ee(robot.fk([0, 0, 0], yawMat(0), q)), D = f64(9)
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++)
        for (let a = 0; a < 3; a++) D[3 * i + j] += hand.R[3 * a + i] * R[3 * a + j]
      const err = Math.hypot(...p.map((v, i) => v - hand.p[i])) + lever * Math.hypot(...logSO3(D))
      if (err < least - 1e-3) best = q
      least = Math.min(err, least)
    }
    return best
  }

  step(goal) {
    const { robot, s } = this, { dt, follow: c } = robot, line = [...s.line.slice(1), goal]
    const want = this.drive(s.base, s.want, goal), [vw, dvw] = this.filter(s.vw, s.dvw, want)
    const mid = s.base[2] + 0.5 * dt * vw[1]
    const base = [s.base[0] + dt * vw[0] * Math.cos(mid), s.base[1] + dt * vw[0] * Math.sin(mid), s.base[2] + dt * vw[1]]
    const { p, R } = this.within(base, line[0]), to = this.improve(this.improve(s.aim, p, R), p, R)
    const aim = s.aim.map((v, j) => v + clamp(to[j] - v, -c.step[j], c.step[j])), [q, qd] = this.filter(s.q, s.qd, aim)
    this.s = { line, base, want, vw, dvw, aim, q, qd }
    this.note()
    return this.ref()
  }

  /** A critically damped filter: the next {x, v} on the way to a held target. */
  filter(x, v, to) {
    const { dt, follow: { tau } } = this.robot, k = 1 / tau, a = Math.exp(-dt / tau)
    const X = f64(x.length), V = f64(x.length)
    for (let i = 0; i < x.length; i++) {
      const e = x[i] - to[i], j = (v[i] + k * e) * dt
      X[i] = to[i] + (e + j) * a, V[i] = (v[i] - k * j) * a
    }
    return [X, V]
  }

  /** The pose x = (base x, y, yaw, joints) and its velocity. */
  note() {
    const { base, vw: [v, w], q, qd } = this.s
    this.x = Float64Array.of(...base, ...q)
    this.v = Float64Array.of(v * Math.cos(base[2]), v * Math.sin(base[2]), w, ...qd)
  }

  ref() { return this.robot.reference(this.x, this.v) }
}

/** Solves A y = b in place of b; A (n, n) is positive definite. */
function solve(A, b, n) {
  for (let j = 0; j < n; j++) for (let i = j; i < n; i++) {
    let s = A[i * n + j]
    for (let k = 0; k < j; k++) s -= A[i * n + k] * A[j * n + k]
    A[i * n + j] = i === j ? Math.sqrt(s) : s / A[j * n + j]
  }
  for (let i = 0; i < n; i++) {
    for (let k = 0; k < i; k++) b[i] -= A[i * n + k] * b[k]
    b[i] /= A[i * n + i]
  }
  for (let i = n - 1; i >= 0; i--) {
    for (let k = i + 1; k < n; k++) b[i] -= A[k * n + i] * b[k]
    b[i] /= A[i * n + i]
  }
}
