// Taku: forward kinematics (src/pwbc/robot/kinematics.py) and the way from actions to motor commands
// (src/pwbc/robot/actuation.py).
//
// A state is {p (3), R (9), v (3), w (3), q (21), qd (21), qc (21), st (4), sd (4), wh (4)}, see
// src/pwbc/state.py. Body 0 is the base, body 1 + i carries joint i.
import { clamp, f64, matToQuat, mulMat, yawMat } from './math.js'

export const NJ = 21, NA = 24

export class Robot {
  constructor({ meta, arrays }) {
    Object.assign(this, meta, arrays)
    this.nb = NJ + 1
  }

  /** {p (22, 3), R (22, 9)} of the bodies in the world. */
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

  /** {p (3, 3), R (3, 9)} of left hand, right hand and head. */
  ee(k) {
    const R = f64(27)
    for (let i = 0; i < 3; i++) mulMat(R, 9 * i, k.R, 9 * this.ee_body[i], this.ee_rot, 9 * i)
    return { p: this.points(k, this.ee_body, this.ee_pos), R }
  }

  /** The robot at rest exactly on a nominal pose x = (base x, y, yaw, joints). */
  nominal(x) {
    const q = Float64Array.from(x.subarray(3))
    return { p: Float64Array.of(x[0], x[1], this.height), R: yawMat(x[2]), v: f64(3), w: f64(3),
      q, qd: f64(NJ), qc: q.slice(), st: f64(4), sd: f64(4), wh: f64(4) }
  }

  /** Servo targets {qc, twist, steer, wheel} for an action in [-1, 1]^24. */
  command(s, a) {
    const qc = f64(NJ)
    for (let i = 0; i < NJ; i++) {
      const x = clamp(s.qc[i] + this.dq_max[i] * a[3 + i], s.q[i] - this.lead[i], s.q[i] + this.lead[i])
      qc[i] = clamp(x, this.lo[i], this.hi[i])
    }
    const twist = [0, 1, 2].map(i => this.twist_max[i] * a[i]), [vx, vy, wz] = twist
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
    return { qc, twist, steer, wheel: wheel.map(x => x * scale) }
  }
}

/** out[o..] = P[p..] + R[r..] x[i..] */
function put(out, o, P, p, R, r, x, i) {
  const a = x[i], b = x[i + 1], c = x[i + 2]
  for (let k = 0; k < 3; k++) out[o + k] = P[p + k] + R[r + 3 * k] * a + R[r + 3 * k + 1] * b + R[r + 3 * k + 2] * c
}
