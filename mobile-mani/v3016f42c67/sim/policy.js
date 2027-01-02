// The actor (src/pwbc/learning/networks.py) and what it sees (src/pwbc/mdp/observations.py).
import { clamp, f64, wrap, yawOf } from './math.js'

const POS = 0.2, ROT = 0.5, BASE = 0.5, SERVO = 0.1, TILT = 0.1, WHEEL = 20
export const elu = x => (x > 0 ? x : Math.expm1(x))

/** y = W x + b */
function linear(W, b, x) {
  const n = b.length, m = x.length, y = new Float32Array(n)
  for (let i = 0, o = 0; i < n; i++, o += m) {
    let s0 = 0, s1 = 0, s2 = 0, s3 = 0, j = 0
    for (; j + 3 < m; j += 4) {
      s0 += W[o + j] * x[j], s1 += W[o + j + 1] * x[j + 1]
      s2 += W[o + j + 2] * x[j + 2], s3 += W[o + j + 3] * x[j + 3]
    }
    for (; j < m; j++) s0 += W[o + j] * x[j]
    y[i] = b[i] + s0 + s1 + s2 + s3
  }
  return y
}

/** 3 x 3 convolution of (channels, rows, cols): zeros above and below, a circle in azimuth. */
function conv(W, b, x, rows, cols, [sr, sc]) {
  const nIn = x.length / (rows * cols), nOut = b.length, R = Math.floor((rows - 1) / sr) + 1
  const C = Math.floor((cols - 1) / sc) + 1, y = new Float32Array(nOut * R * C)
  for (let o = 0, k = 0; o < nOut; o++) for (let r = 0; r < R; r++) for (let c = 0; c < C; c++, k++) {
    let s = b[o]
    for (let i = 0; i < nIn; i++) for (let a = 0; a < 3; a++) {
      const row = r * sr + a - 1
      if (row < 0 || row >= rows) continue
      const w = 9 * (o * nIn + i) + 3 * a, at = (i * rows + row) * cols, col = c * sc
      s += W[w] * x[at + ((col + cols - 1) % cols)] + W[w + 1] * x[at + col] + W[w + 2] * x[at + ((col + 1) % cols)]
    }
    y[k] = elu(s)
  }
  return [y, R, C]
}

export class Policy {
  constructor({ meta, arrays }) { Object.assign(this, { grid: [8, 32] }, meta), this.a = arrays }

  /** {name: [weights, biases]} of the layers */
  weights() {
    const net = Array.from({ length: this.layers }, (_, i) => `net${i}`)
    const names = [...this.strides.map((_, i) => `conv${i}`), 'head', ...net]
    return Object.fromEntries(names.map(key => [key, [this.a[`${key}.w`], this.a[`${key}.b`]]]))
  }

  linear(key, x) { return linear(this.a[`${key}.w`], this.a[`${key}.b`], x) }

  conv(key, x, rows, cols, strides) { return conv(this.a[`${key}.w`], this.a[`${key}.b`], x, rows, cols, strides) }

  /** The action from target, proprio and image (lidars, frames, rows, columns). */
  act(target, proprio, image) {
    const a = this.a, lidars = image.length / (this.lidar_back.length * this.grid[0] * this.grid[1])
    const x = f64(a.mean.length + lidars * a['head.b'].length)
    const see = i => (i < target.length ? target[i] : proprio[i - target.length])
    for (let i = 0; i < a.mean.length; i++) x[i] = clamp((see(i) - a.mean[i]) / a.std[i], -this.clip, this.clip)
    if (image !== this.image) { // the lidars scan less often than the policy acts
      const n = image.length / lidars
      this.image = image, this.seen = Array.from({ length: lidars }, (_, l) => this.look(image.subarray(l * n, (l + 1) * n)))
    }
    this.seen.forEach((v, l) => x.set(v, a.mean.length + l * v.length))
    let y = x
    for (let i = 0; i < this.layers; i++) {
      y = this.linear(`net${i}`, y)
      for (let j = 0; j < y.length; j++) y[j] = i < this.layers - 1 ? elu(y[j]) : Math.tanh(y[j])
    }
    return y
  }

  /** Features of one lidar. */
  look(image) {
    let x = image, [rows, cols] = this.grid
    this.strides.forEach((s, i) => { [x, rows, cols] = this.conv(`conv${i}`, x, rows, cols, s) })
    const y = this.linear('head', x), n = y.length
    const mean = y.reduce((s, v) => s + v, 0) / n, std = Math.sqrt(y.reduce((s, v) => s + (v - mean) ** 2, 0) / n + 1e-5)
    return y.map((v, i) => elu(((v - mean) / std) * this.a['head_norm.w'][i] + this.a['head_norm.b'][i]))
  }
}

/** ``ahead``: the references {x, v, ee} at the times of the policy's ``lookahead``, ``far``: how far off
 * (m, horizontally) hand targets are shown at most, if there is a limit. */
export function targetObs(robot, s, ee, ahead, far) {
  const { nj, ne } = robot, out = f64(9 * ne * ahead.length + nj + 6), R = s.R
  let o = 0
  for (const ref of ahead) for (let e = 0; e < ne; e++) {
    const d = [0, 1, 2].map(i => ref.ee.p[3 * e + i] - ee.p[3 * e + i]), near = far ? Math.min(far / Math.hypot(d[0], d[1]), 1) : 1
    d[0] *= near, d[1] *= near
    for (let i = 0; i < 3; i++) out[o++] = (R[i] * d[0] + R[3 + i] * d[1] + R[6 + i] * d[2]) / POS
    for (let c = 0; c < 2; c++) for (let r = 0; r < 3; r++) {
      let m = 0
      for (let k = 0; k < 3; k++) m += ee.R[9 * e + 3 * k + r] * ref.ee.R[9 * e + 3 * k + c]
      out[o++] = (m - (r === c ? 1 : 0)) / ROT
    }
  }
  const { x, v } = ahead[0], yaw = yawOf(R), c = Math.cos(yaw), sn = Math.sin(yaw)
  for (let i = 0; i < nj; i++) out[o++] = x[3 + i] - robot.home[i]
  const dx = x[0] - s.p[0], dy = x[1] - s.p[1]
  out.set([(c * dx + sn * dy) / BASE, (c * dy - sn * dx) / BASE, wrap(x[2] - yaw),
    c * v[0] + sn * v[1], c * v[1] - sn * v[0], v[2]], o)
  return out
}

/** ``h``: joint positions q1 and velocities qd1 one step ago, and the last action a1. */
export function proprioObs(robot, s, h) {
  const { nj, na, ns, nw, home, vel_max: vm } = robot, out = f64(5 * nj + na + 9 + 2 * ns + nw), R = s.R
  for (let i = 0; i < nj; i++) {
    out[i] = s.q[i] - home[i], out[nj + i] = h.q1[i] - home[i]
    out[2 * nj + i] = s.qd[i] / vm[i], out[3 * nj + i] = h.qd1[i] / vm[i]
    out[4 * nj + i] = (s.qc[i] - s.q[i]) / SERVO
  }
  out.set(h.a1, 5 * nj)
  let o = 5 * nj + na
  out.set([-R[6] / TILT, -R[7] / TILT, -R[8], ...s.w], o), o += 6
  for (let i = 0; i < 3; i++) out[o++] = R[i] * s.v[0] + R[3 + i] * s.v[1] + R[6 + i] * s.v[2]
  for (let i = 0; i < ns; i++) out[o + i] = Math.sin(s.st[i]), out[o + ns + i] = Math.cos(s.st[i])
  for (let i = 0; i < nw; i++) out[o + 2 * ns + i] = s.wh[i] / WHEEL
  return out
}
