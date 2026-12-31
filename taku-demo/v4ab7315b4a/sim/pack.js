// Reader of the files that scripts/export_web.py writes.
const TYPES = { f2: Uint16Array, f4: Float32Array, f8: Float64Array, i4: Int32Array, u2: Uint16Array, u1: Uint8Array, i1: Int8Array }

export const gunzip = async bytes =>
  new Uint8Array(await new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer())

/** Numbers of 16 bits as numbers of 32; no infinities. */
function widen(half) {
  const out = new Float32Array(half.length), small = 2 ** -24
  for (let i = 0; i < half.length; i++) {
    const e = (half[i] >> 10) & 31, m = half[i] & 1023, x = e ? (1024 + m) * small * 2 ** (e - 1) : m * small
    out[i] = half[i] >> 15 ? -x : x
  }
  return out
}

/** {meta, arrays: {name: typed array}} of the unzipped bytes of a pack. */
export function unpack(bytes) {
  const buf = bytes.buffer, start = bytes.byteOffset
  const n = new DataView(buf, start).getUint32(0, true)
  const { meta, arrays } = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, start + 4, n)))
  const out = {}
  for (const [name, { type, shape, offset }] of Object.entries(arrays)) {
    const x = new TYPES[type](buf, start + 4 + n + offset, shape.reduce((a, b) => a * b, 1))
    out[name] = type === 'f2' ? widen(x) : x
  }
  return { meta, arrays: out }
}
