// 3 x 3 matrices are flat and row-major and map body to world; quaternions are wxyz.
export const clamp = (x, lo, hi) => (x < lo ? lo : x > hi ? hi : x)
export const wrap = a => Math.atan2(Math.sin(a), Math.cos(a))
export const yawOf = R => Math.atan2(R[3], R[0])
export const f64 = n => new Float64Array(n)

/** out[o..] = A[a..] B[b..] */
export function mulMat(out, o, A, a, B, b) {
  for (let i = 0; i < 9; i += 3) for (let j = 0; j < 3; j++)
    out[o + i + j] = A[a + i] * B[b + j] + A[a + i + 1] * B[b + j + 3] + A[a + i + 2] * B[b + j + 6]
}

export function yawMat(yaw) {
  const c = Math.cos(yaw), s = Math.sin(yaw)
  return Float64Array.of(c, -s, 0, s, c, 0, 0, 0, 1)
}

export function quatToMat(q, i = 0) {
  const n = 1 / Math.hypot(q[i], q[i + 1], q[i + 2], q[i + 3])
  const w = q[i] * n, x = q[i + 1] * n, y = q[i + 2] * n, z = q[i + 3] * n
  return Float64Array.of(1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y))
}

export function matToQuat(R, i = 0) {
  const a = R[i], b = R[i + 4], c = R[i + 8]
  const sq = [1 + a + b + c, 1 + a - b - c, 1 - a + b - c, 1 - a - b + c]
  const k = sq.indexOf(Math.max(...sq))
  const wx = R[i + 7] - R[i + 5], wy = R[i + 2] - R[i + 6], wz = R[i + 3] - R[i + 1]
  const xy = R[i + 1] + R[i + 3], xz = R[i + 2] + R[i + 6], yz = R[i + 5] + R[i + 7]
  const q = [[sq[0], wx, wy, wz], [wx, sq[1], xy, xz], [wy, xy, sq[2], yz], [wz, xz, yz, sq[3]]][k]
  const n = (q[0] < 0 ? -1 : 1) / Math.hypot(...q)
  return q.map(x => x * n)
}

/** Rotation vector to matrix. */
export function expSO3(x, y, z) {
  const t2 = x * x + y * y + z * z, t = Math.sqrt(t2)
  const a = t2 < 1e-6 ? 1 - t2 / 6 : Math.sin(t) / t, b = t2 < 1e-6 ? 0.5 - t2 / 24 : (1 - Math.cos(t)) / t2
  return Float64Array.of(1 - b * (y * y + z * z), b * x * y - a * z, b * x * z + a * y,
    b * x * y + a * z, 1 - b * (x * x + z * z), b * y * z - a * x,
    b * x * z - a * y, b * y * z + a * x, 1 - b * (x * x + y * y))
}

/** Rotation vector of a matrix. */
export function logSO3(R) {
  const v = [R[7] - R[5], R[2] - R[6], R[3] - R[1]].map(x => 0.5 * x), s = Math.hypot(...v)
  const k = s * s < 1e-8 ? 1 + (s * s) / 6 : Math.atan2(s, 0.5 * (R[0] + R[4] + R[8] - 1)) / s
  return v.map(x => k * x)
}

/** Columns ``from`` to ``to`` of a table (rows of ``width``) at ``x``: piecewise linear over
 * ``grid``, held at the ends. */
export function interp(table, width, grid, x, from = 0, to = width) {
  let i = 1
  while (i < grid.length - 1 && grid[i] < x) i++
  const u = clamp((x - grid[i - 1]) / (grid[i] - grid[i - 1]), 0, 1), out = f64(to - from)
  for (let j = from; j < to; j++) out[j - from] = table[(i - 1) * width + j] * (1 - u) + table[i * width + j] * u
  return out
}

/** Uniform and normal random numbers from a seed. */
export function random(seed) {
  let a = seed >>> 0
  const u = () => {
    a = (a + 0x6d2b79f5) | 0
    let t = Math.imul(a ^ (a >>> 15), 1 | a)
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296
  }
  return { u, n: () => Math.sqrt(-2 * Math.log(1 - u())) * Math.cos(2 * Math.PI * u()) }
}
