// The robot of robot.bin: forward kinematics (src/pwbc/robot/kinematics.py) and the way from actions to motor commands
// (src/pwbc/robot/actuation.py).
//
// A state is {p (3), R (9), v (3), w (3), q, qd, qc (nj), st, sd (ns), wh (nw)}, see src/pwbc/state.py.
// Body 0 is the base, body 1 + i carries joint i. There are ``nj`` joints, ``ns`` steered and ``nw``
// driven wheels, ``ne`` tracked bodies of which the first ``nh`` are hands, ``nl`` lidars; an action has
// ``na`` entries: those ``axes`` (vx, vy, wz) in which the base can move, then the joints.
import { clamp, f64, matToQuat, mulMat, yawMat } from './math.js'

export class Robot {
  constructor({ meta, arrays }) {
    Object.assign(this, meta, arrays)
    this.nb = this.nj + 1
  }

  /** {p (nb, 3), R (nb, 9)} of the bodies in the world. */
  fk(p, R, q) {
    const P = f64(3 * this.nb), M = f64(9 * this.nb), rot = f64(9)
    P.set(p), M.set(R)
    const { parent, order, joint_pos: jp, rot_a: A, rot_b: B, rot_c: C } = this
    for (const j of order) {
      const b = j + 1, a = parent[b], s = Math.sin(q[j]), c = 1 - Math.cos(q[j])
      for (let i = 0; i < 9; i++) rot[i] = A[9 * j + i] + s * B[9 * j + i] + c * C[9 * j + i]
      put(P, 3 * b, P, 3 * a, M, 9 * a, jp, 3 * j)
      mulMat(M, 9 * b, M, 9 * a, rot, 0)
    }
    return { p: P, R: M }
  }

  /** Position and quaternion (wxyz) of every body, in rows of 7. */
  rows(k) {
    const out = new Float32Array(7 * this.nb)
    for (let i = 0; i < this.nb; i++) {
      out.set(k.p.subarray(3 * i, 3 * i + 3), 7 * i)
      out.set(matToQuat(k.R, 9 * i), 7 * i + 3)
    }
    return out
  }

  /** World positions of points fixed to bodies. */
  points(k, body, local) {
    const out = f64(3 * body.length)
    for (let i = 0; i < body.length; i++) put(out, 3 * i, k.p, 3 * body[i], k.R, 9 * body[i], local, 3 * i)
    return out
  }

  spheres(k) { return this.points(k, this.sph_body, this.sph_pos) }

  /** World velocities of the collision spheres in state ``s`` with the bodies ``k``. */
  sphereSpeeds(s, k) {
    const { parent, order, axis, sph_body: on, sph_pos: at } = this
    const V = f64(3 * this.nb), W = f64(3 * this.nb), out = f64(3 * on.length)
    V.set(s.v), put(W, 0, W, 0, s.R, 0, s.w, 0)
    /** out[o..] = V + W x r of body a */
    const swing = (out, o, a, x, y, z) => {
      out[o] = V[a] + W[a + 1] * z - W[a + 2] * y
      out[o + 1] = V[a + 1] + W[a + 2] * x - W[a] * z
      out[o + 2] = V[a + 2] + W[a] * y - W[a + 1] * x
    }
    for (const j of order) {
      const b = 3 * j + 3, a = 3 * parent[j + 1], R = 9 * j + 9
      swing(V, b, a, k.p[b] - k.p[a], k.p[b + 1] - k.p[a + 1], k.p[b + 2] - k.p[a + 2])
      const turn = [0, 1, 2].map(n => s.qd[j] * axis[3 * j + n])
      for (let i = 0, r = R; i < 3; i++, r += 3)
        W[b + i] = W[a + i] + k.R[r] * turn[0] + k.R[r + 1] * turn[1] + k.R[r + 2] * turn[2]
    }
    const r = f64(3), zero = f64(3)
    for (let i = 0; i < on.length; i++) {
      put(r, 0, zero, 0, k.R, 9 * on[i], at, 3 * i)
      swing(out, 3 * i, 3 * on[i], ...r)
    }
    return out
  }

  /** {p (ne, 3), R (ne, 9)} of the hands (left, right) and the head. */
  ee(k) {
    const R = f64(9 * this.ne)
    for (let i = 0; i < this.ne; i++) mulMat(R, 9 * i, k.R, 9 * this.ee_body[i], this.ee_rot, 9 * i)
    return { p: this.points(k, this.ee_body, this.ee_pos), R }
  }

  /** How far the hands of ``a`` are from those of ``b``, on average. */
  handGap(a, b) {
    let sum = 0
    for (let i = 0; i < 3 * this.nh; i += 3) sum += Math.hypot(a.p[i] - b.p[i], a.p[i + 1] - b.p[i + 1], a.p[i + 2] - b.p[i + 2])
    return sum / this.nh
  }

  /** What the policy is told about a nominal pose x and its velocity. */
  reference(x, v) {
    const k = this.fk([x[0], x[1], this.height], yawMat(x[2]), x.subarray(3))
    return { x, v, k, ee: this.ee(k) }
  }

  /** The robot at rest exactly on a nominal pose x = (base x, y, yaw, joints). */
  nominal(x) {
    const q = Float64Array.from(x.subarray(3))
    return { p: Float64Array.of(x[0], x[1], this.height), R: yawMat(x[2]), v: f64(3), w: f64(3),
      q, qd: f64(this.nj), qc: q.slice(), st: f64(this.ns), sd: f64(this.ns), wh: f64(this.nw) }
  }

  /** Servo targets {qc, twist, steer, wheel} for an action in [-1, 1]^na. */
  command(s, a) {
    const { nj, axes } = this, qc = f64(nj), twist = [0, 0, 0]
    for (let i = 0; i < nj; i++) {
      const x = clamp(s.qc[i] + this.dq_max[i] * a[axes.length + i], s.q[i] - this.lead[i], s.q[i] + this.lead[i])
      qc[i] = clamp(x, this.lo[i], this.hi[i])
    }
    axes.forEach((axis, i) => { twist[axis] = this.twist_max[axis] * a[i] })
    return { qc, twist, ...(this.ns ? this.swerve(twist, s) : this.differential(twist)) }
  }

  /** Wheels that only roll. */
  differential([vx, , wz]) {
    const wheel = Float64Array.from(this.wheel_y, y => (vx - wz * y) / this.wheel_radius)
    const scale = Math.min(this.wheel_speed_max / Math.max(...wheel.map(Math.abs), 1e-3), 1)
    return { steer: f64(0), wheel: wheel.map(x => x * scale) }
  }

  /** Wheels that turn to where they go. */
  swerve([vx, vy, wz], s) {
    const steer = f64(4), wheel = f64(4), limit = this.wheel_speed_max * this.wheel_radius
    let top = 0
    for (let i = 0; i < 4; i++) {
      const x = vx - wz * this.wheel_y[i], y = vy + wz * this.wheel_x[i], v = Math.hypot(x, y), st = s.st[i]
      const hold = v < this.hold_speed
      top = Math.max(top, hold ? this.hold_speed : v)
      wheel[i] = (x * Math.cos(st) + y * Math.sin(st)) / this.wheel_radius
      steer[i] = st
      if (hold) continue
      const angle = Math.atan2(y, x)
      let turns = 2 * Math.round((st - angle) / (2 * Math.PI))
      const ahead = st - angle - Math.PI * turns
      if (Math.abs(ahead) > Math.PI - this.reverse_max) turns += Math.sign(ahead)
      steer[i] = angle + Math.PI * turns
    }
    const scale = Math.min(limit / top, 1)
    return { steer, wheel: wheel.map(x => x * scale) }
  }
}

/** out[o..] = P[p..] + R[r..] x[i..] */
function put(out, o, P, p, R, r, x, i) {
  const a = x[i], b = x[i + 1], c = x[i + 2]
  for (let k = 0; k < 3; k++) out[o + k] = P[p + k] + R[r + 3 * k] * a + R[r + 3 * k + 1] * b + R[r + 3 * k + 2] * c
}
