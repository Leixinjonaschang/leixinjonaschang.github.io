// The products of the neural networks in WebAssembly SIMD, about ten times as fast as in JavaScript.
// The kernel is written here as WebAssembly instructions, so nothing has to be built.
import { elu } from './policy.js'

const I32 = 0x7f, V128 = 0x7b
const LOOP = [0x03, 0x40], END = 0x0b, BR_IF = 0x0d, LT = 0x48, ADD = 0x6a, SUB = 0x6b
const FLOAT = [0x2a, 2, 0], KEEP = [0x38, 2, 0], FADD = 0x92
const simd = op => [0xfd, ...leb(op)], VLOAD = [...simd(0x00), 2], LANE = simd(0x1f)
const ZERO = [...simd(0x0c), ...Array(16).fill(0)], VADD = simd(0xe4), VMUL = simd(0xe6)

/** An unsigned number of variable length, and the instruction for a signed one. */
function leb(n) { return n < 128 ? [n] : [(n & 127) | 128, ...leb(n >> 7)] }
function int(n) { return n < 64 ? [0x41, n] : [0x41, (n & 127) | 128, ...int(n >> 7).slice(1)] }

/** The bytes of a module with dense(W, b, x, y, rows, bytes per row): y = W x + b, where a row is a
 * multiple of 16 numbers long. */
function assemble() {
  // Parameters, then locals: a counter, an address, four sums.
  const [W, B, X, Y, ROWS, WIDTH, J, AT, SUM] = [0, 1, 2, 3, 4, 5, 6, 7, 8]
  const get = i => [0x20, i], set = i => [0x21, i], four = f => [0, 1, 2, 3].map(f)
  const move = (i, n) => [get(i), int(n), ADD, set(i)]
  const code = [
    LOOP,
    four(i => [ZERO, set(SUM + i)]), int(0), set(J),
    LOOP,
    get(X), get(J), ADD, set(AT),
    four(i => [
      get(SUM + i), get(W), VLOAD, 16 * i, get(AT), VLOAD, 16 * i, VMUL, VADD, set(SUM + i)]),
    move(W, 64), move(J, 64), get(J), get(WIDTH), LT, BR_IF, 0,
    END,
    get(SUM), get(SUM + 1), VADD, get(SUM + 2), get(SUM + 3), VADD, VADD, set(SUM),
    get(Y), get(B), FLOAT, four(i => [get(SUM), LANE, i, FADD]), KEEP,
    move(Y, 4), move(B, 4), get(ROWS), int(1), SUB, set(ROWS), get(ROWS), BR_IF, 0,
    END, END].flat(3)
  const body = [2, 2, I32, 4, V128, ...code]
  const name = t => [t.length, ...new TextEncoder().encode(t)]
  const section = (id, bytes) => [id, ...leb(bytes.length), ...bytes]
  return Uint8Array.from([
    0, 0x61, 0x73, 0x6d, 1, 0, 0, 0, // "\0asm", version 1
    ...section(1, [1, 0x60, 6, ...Array(6).fill(I32), 0]), // the type of the function
    ...section(2, [1, ...name('js'), ...name('memory'), 2, 0, 1]),
    ...section(3, [1, 0]), ...section(7, [1, ...name('dense'), 0, 0]),
    ...section(10, [1, ...leb(body.length), ...body])])
}

const pad = n => Math.ceil(n / 16) * 16

/** The layers ``{key: [W, b]}``; ``at[key]`` holds the input ``x`` (padded) and the output ``y``. */
export class Dense {
  constructor(layers) {
    const list = Object.entries(layers).map(([key, [W, b]]) =>
      ({ key, W, b, n: b.length, m: W.length / b.length }))
    const floats = list.reduce((sum, { n, m }) => sum + n * pad(m) + pad(m) + 2 * pad(n), 0)
    const memory = new WebAssembly.Memory({ initial: Math.ceil((4 * floats) / 65536) })
    const module = new WebAssembly.Module(assemble())
    const { dense } = new WebAssembly.Instance(module, { js: { memory } }).exports
    this.at = {}
    let end = 0
    const room = n => {
      const view = new Float32Array(memory.buffer, end, n)
      return end += 4 * pad(n), view
    }
    for (const { key, W, b, n, m } of list) {
      const width = pad(m), rows = room(n * width), bias = room(n), x = room(width), y = room(n)
      for (let i = 0; i < n; i++) rows.set(W.subarray(i * m, (i + 1) * m), i * width)
      bias.set(b)
      const where = [rows, bias, x, y].map(v => v.byteOffset)
      this.at[key] = { x, y, run: () => dense(...where, n, 4 * width) }
    }
  }

  linear(key, input) {
    const { x, y, run } = this.at[key]
    return x.set(input), run(), y.slice()
  }

  /** See policy.js. */
  conv(key, image, rows, cols, [sr, sc]) {
    const { x, y, run } = this.at[key], n = image.length / (rows * cols), out = y.length
    const R = Math.floor((rows - 1) / sr) + 1, C = Math.floor((cols - 1) / sc) + 1
    const all = new Float32Array(out * R * C)
    for (let r = 0; r < R; r++) for (let c = 0; c < C; c++) {
      const mid = c * sc, columns = [(mid + cols - 1) % cols, mid, (mid + 1) % cols]
      for (let i = 0, k = 0; i < n; i++) for (let row = r * sr - 1; row < r * sr + 2; row++) {
        const at = (i * rows + row) * cols, inside = row >= 0 && row < rows
        for (let j = 0; j < 3; j++) x[k++] = inside ? image[at + columns[j]] : 0
      }
      run()
      for (let o = 0; o < out; o++) all[(o * R + r) * C + c] = elu(y[o])
    }
    return [all, R, C]
  }
}
