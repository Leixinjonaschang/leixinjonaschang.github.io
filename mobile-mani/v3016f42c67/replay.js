// Replays a drive of the dummy robot: what it did, and where it believed to be. Files: tools/replay.py.
import * as THREE from './vendor/three.module.js'
import { RoundedBoxGeometry } from './vendor/RoundedBoxGeometry.js'
import { createStage } from './stage.js'
import { Furniture, Machine } from './bodies.js'
import { gunzip, unpack } from './sim/pack.js'

const DRIVES = [['island__lab__0', '岛台'], ['table__lab__0', '桌子'], ['mover_between__lab__0', '行人'], ['video__lab__0', '连续任务'], ['long__lab__0', '长距离']]
const INK = 0x222222, OWN = 0x257de0, ALONE = 0xf47230
const $ = id => document.getElementById(id)
const read = async path => {
  const r = await fetch(new URL(path, import.meta.url))
  if (!r.ok) throw new Error(`${path}: ${r.status}`)
  return unpack(await gunzip(new Uint8Array(await r.arrayBuffer())))
}
const wrap = a => a - 2 * Math.PI * Math.round(a / (2 * Math.PI))

const stage = createStage(document.body), { scene, camera, controls } = stage
controls.maxDistance = 16
const machine = new Machine(await read(`./${document.body.dataset.looks}`))
machine.twin = false
scene.add(machine.robot)

// ----------------------------------------------------------------------------------- one drive

const line = color => {
  const l = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color, transparent: true }))
  l.frustumCulled = false, l.renderOrder = 3
  return l
}
/** The outline of the vehicle on the floor with a stroke to the front: a pose that is believed. */
function outline(color) {
  const [x, y] = [0.34, 0.285], g = new THREE.BufferGeometry()
  const ring = [[x, y], [-x, y], [-x, -y], [x, -y]], w = 0.012, at = []
  const bar = ([ax, ay], [bx, by]) => {
    const l = Math.hypot(bx - ax, by - ay), nx = (-(by - ay) / l) * w, ny = ((bx - ax) / l) * w
    const [a, b, c, d] = [[ax + nx, ay + ny], [bx + nx, by + ny], [bx - nx, by - ny], [ax - nx, ay - ny]]
    for (const p of [a, c, b, a, d, c]) at.push(...p, 0)
  }
  ring.forEach((p, i) => bar(p, ring[(i + 1) % 4]))
  bar([x, 0], [x + 0.22, 0])
  g.setAttribute('position', new THREE.Float32BufferAttribute(at, 3))
  const m = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide, transparent: true, depthWrite: false }))
  return m.renderOrder = 3, m
}
function points(size, opacity) {
  const m = new THREE.ShaderMaterial({
    transparent: true, depthWrite: false, uniforms: { size: { value: size * Math.min(devicePixelRatio, 2) }, opacity: { value: opacity } },
    vertexShader: `uniform float size; varying float z;
      void main() { z = position.z; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); gl_PointSize = size; }`,
    fragmentShader: `uniform float opacity; varying float z;
      void main() {
        if (length(gl_PointCoord - 0.5) > 0.5) discard;
        vec3 c = mix(vec3(0.03, 0.60, 0.63), vec3(0.28, 0.22, 0.86), smoothstep(0.0, 1.8, z));
        gl_FragColor = vec4(c, opacity * smoothstep(-0.02, 0.12, z) + 0.25 * opacity);
      }`,
  })
  const p = new THREE.Points(new THREE.BufferGeometry(), m)
  return p.frustumCulled = false, p
}

const set = new THREE.Group(), ways = { real: line(INK), own: line(OWN), alone: line(ALONE) }
const frames = { own: outline(OWN), alone: outline(ALONE) }, cloud = points(2.2, 0.34), scan = points(3, 0.95)
const goal = new THREE.Mesh(new THREE.SphereGeometry(0.03, 24, 16), new THREE.MeshStandardMaterial({ color: OWN, roughness: 0.4 }))
scene.add(set, ...Object.values(ways), ...Object.values(frames), cloud, scan, goal)
let drive = null, t = 0, playing = true, speed = 1, above = false

function unquantize(x, span) {
  const out = new Float32Array(x.length)
  for (let i = 0; i < x.length; i++) out[i] = (x[i] / 65535) * 2 * span - span
  return out
}

const kept = new Map()
let asked = null
async function open(name) {
  asked = name
  if (!kept.has(name)) kept.set(name, read(`./drives/${name}.bin`))
  const got = await kept.get(name).catch(e => {
    kept.delete(name) // the next click tries again
    if (asked === name) throw e
  })
  if (asked !== name) return // another one has been chosen while this was on its way
  const { meta, arrays: a } = got
  set.traverse(x => { x.geometry?.dispose(), x.material?.dispose() }), set.clear()
  for (const x of [...Object.values(ways), cloud, scan]) x.geometry.dispose()
  const still = new Furniture(meta.still.map(b => ({ ...b, kind: 'box', fixed: true })))
  set.add(still.group)
  const amber = new THREE.MeshStandardMaterial({ color: 0xf6b73c, roughness: 0.5 })
  const movers = meta.movers.map(h => {
    const m = new THREE.Mesh(new RoundedBoxGeometry(2 * h[0], 2 * h[1], 2 * h[2], 3, Math.min(0.03, ...h)), amber)
    return m.castShadow = m.receiveShadow = true, set.add(m), m
  })
  const n = a.real.length / 3
  for (const [k, l] of Object.entries(ways)) {
    const p = new Float32Array(3 * n)
    for (let i = 0; i < n; i++) p.set([a[k][3 * i], a[k][3 * i + 1], { real: 0.006, alone: 0.008, own: 0.01 }[k]], 3 * i)
    l.geometry.setAttribute('position', new THREE.BufferAttribute(p, 3))
  }
  for (const [p, x] of [[cloud, a.cloud], [scan, a.scan]]) p.geometry.setAttribute('position', new THREE.BufferAttribute(unquantize(x, meta.span), 3))
  const off = k => Float32Array.from({ length: n }, (_, i) => 100 * Math.hypot(a[k][3 * i] - a.real[3 * i], a[k][3 * i + 1] - a.real[3 * i + 1]))
  const turn = k => Float32Array.from({ length: n }, (_, i) => Math.abs(wrap(a[k][3 * i + 2] - a.real[3 * i + 2])) * 180 / Math.PI)
  const hand = Float32Array.from({ length: n }, (_, i) => 100 * Math.hypot(...[0, 1, 2].map(j => a.hand[3 * i + j] - a.target[3 * i + j])))
  const touches = [] // from, to (s)
  for (let i = 0; i < n; i++) if (a.hit[i]) {
    const end = touches.at(-1)
    end && i / meta.rate - end[1] < 0.2 ? end[1] = i / meta.rate : touches.push([i / meta.rate, i / meta.rate])
  }
  drive = { name, meta, a, n, movers, still, hand, touches, place: { own: off('own'), alone: off('alone') }, heading: { own: turn('own'), alone: turn('alone') } }
  t = 0
  $('about').textContent = `${Math.round(meta.seconds)} 秒，走了 ${Math.round(meta.way)} 米，${touches.length ? `碰到障碍物 ${touches.length} 次` : '没有碰撞'}`
  const sum = (x, d) => `中位 ${median(x.own).toFixed(d)}，最大 ${Math.max(...x.own).toFixed(d)}；不用雷达最大 ${Math.max(...x.alone).toFixed(d)}`
  $('sum').textContent = sum(drive.place, 1), $('sum2').textContent = sum(drive.heading, 2)
  for (const b of $('drives').children) b.setAttribute('aria-pressed', b.dataset.drive === name)
  for (const id of ['now', 'dock']) $(id).hidden = false
  $('hits').hidden = !touches.length
  $('note').hidden = true
  frame(), charts.forEach(c => c.draw())
  const [x, y] = a.real
  controls.target.set(x, y, 0.5), view()
}
const median = x => Float32Array.from(x).sort()[x.length >> 1]

// ----------------------------------------------------------------------------------- charts

const SVG = 'http://www.w3.org/2000/svg'
const el = (tag, attrs, text) => {
  const e = document.createElementNS(SVG, tag)
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v)
  if (text !== undefined) e.textContent = text
  return e
}
const nice = top => { // the step of about four lines
  const p = 10 ** Math.floor(Math.log10(top / 4))
  return p * [1, 2, 2.5, 5, 10].find(k => (k * p * 4) >= top * 0.999)
}

class Chart {
  constructor(id, unit, least) {
    Object.assign(this, { svg: $(id), id, unit, least })
    const at = e => {
      const b = this.svg.getBoundingClientRect()
      return THREE.MathUtils.clamp((e.clientX - b.left - this.left) / (b.width - this.left - 8), 0, 1) * drive.meta.seconds
    }
    this.svg.addEventListener('pointerdown', e => { this.svg.setPointerCapture(e.pointerId), this.held ??= playing, playing = false, t = at(e), label() })
    this.svg.addEventListener('pointermove', e => { if (this.held !== undefined) t = at(e); this.tip(at(e), e) })
    for (const end of ['pointerup', 'pointercancel']) this.svg.addEventListener(end, () => {
      if (this.held !== undefined) playing = this.held, this.held = undefined, label()
    })
    this.svg.addEventListener('pointerleave', () => { $('tip').hidden = true, this.hover?.setAttribute('opacity', 0) })
  }

  draw() {
    const { svg } = this, { width: w, height: h } = svg.getBoundingClientRect(), data = drive[this.id]
    this.x = null
    if (!w) return // a narrow page has only one
    const top = Math.max(this.least, ...data.own, ...data.alone) * 1.04, step = nice(top), T = drive.meta.seconds
    this.left = 34
    const y = v => h - 20 - (v / top) * (h - 28), x = s => this.left + (s / T) * (w - this.left - 8)
    this.x = x, this.y = y
    svg.replaceChildren()
    for (let v = 0; v <= top; v += step) {
      svg.append(el('line', { x1: this.left, x2: w - 8, y1: y(v), y2: y(v), stroke: '#e9e9e9' }))
      svg.append(el('text', { x: this.left - 7, y: y(v) + 4, 'text-anchor': 'end' }, +v.toFixed(2)))
    }
    for (const [from, to] of drive.touches) svg.append(el('rect', { x: x(from) - 1, y: 6, width: x(to) - x(from) + 2, height: h - 26, fill: '#ec4647', 'fill-opacity': 0.16 }))
    const every = [2, 5, 10, 20, 30].find(k => T / k <= 8) ?? 60
    for (let s = 0; s <= T; s += every) svg.append(el('text', { x: x(s), y: h - 4, 'text-anchor': s ? 'middle' : 'start' }, `${s} s`))
    for (const [k, color] of [['alone', 'var(--alone)'], ['own', 'var(--own)']]) {
      const skip = Math.max(1, Math.floor(drive.n / (2 * w)))
      let d = ''
      for (let i = 0; i < drive.n; i += skip) d += `${d ? 'L' : 'M'}${x(i / 50).toFixed(1)} ${y(data[k][i]).toFixed(1)}`
      svg.append(el('path', { d, fill: 'none', stroke: color, 'stroke-width': 2, 'stroke-linejoin': 'round', 'stroke-linecap': 'round' }))
    }
    this.hover = el('line', { y1: 6, y2: h - 20, stroke: '#222', 'stroke-opacity': 0.25, opacity: 0 })
    this.cursor = el('line', { y1: 6, y2: h - 20, stroke: '#222', 'stroke-width': 1.5 })
    this.dots = ['alone', 'own'].map(k => el('circle', { r: 4.5, fill: `var(--${k})`, stroke: '#fff', 'stroke-width': 2 }))
    svg.append(this.hover, this.cursor, ...this.dots)
  }

  mark(i) {
    if (!this.x) return
    const x = this.x(i / 50)
    this.cursor.setAttribute('x1', x), this.cursor.setAttribute('x2', x)
    ;['alone', 'own'].forEach((k, j) => { this.dots[j].setAttribute('cx', x), this.dots[j].setAttribute('cy', this.y(drive[this.id][k][i])) })
  }

  tip(s, e) {
    const i = Math.min(Math.round(s * 50), drive.n - 1), box = $('tip'), x = this.x(s)
    this.hover.setAttribute('x1', x), this.hover.setAttribute('x2', x), this.hover.setAttribute('opacity', 1)
    box.replaceChildren(document.createTextNode(`${s.toFixed(1)} s`))
    for (const [k, name] of [['own', '机器人的定位'], ['alone', '不用雷达']]) {
      const row = document.createElement('div'), key = document.createElement('i'), v = document.createElement('b')
      key.style.background = `var(--${k})`, v.textContent = drive[this.id][k][i].toFixed(this.unit === '°' ? 2 : 1) + this.unit
      row.append(key, v, name), box.append(row)
    }
    box.hidden = false
    const { width, height } = box.getBoundingClientRect()
    box.style.left = `${Math.min(e.clientX + 14, innerWidth - width - 8)}px`, box.style.top = `${this.svg.getBoundingClientRect().top - height + 4}px`
  }
}
const charts = [new Chart('place', ' cm', 2), new Chart('heading', '°', 0.2)]

// ----------------------------------------------------------------------------------- controls

const PLAY = '<svg width="14" height="16" viewBox="0 0 14 16"><path d="M1 1.5v13a.6.6 0 0 0 .9.5l11-6.5a.6.6 0 0 0 0-1L1.900 1a.6.6 0 0 0-.9.5z" fill="currentColor"/></svg>'
const PAUSE = '<svg width="14" height="16" viewBox="0 0 14 16"><path d="M2 1h3v14H2zM9 1h3v14H9z" fill="currentColor"/></svg>'
const label = () => { $('play').innerHTML = playing ? PAUSE : PLAY }
const toggle = () => { if (!playing && t >= drive.meta.seconds - 0.02) t = 0; playing = !playing, label() }
$('play').onclick = toggle
$('speed').onclick = () => { speed = { 1: 2, 2: 4, 4: 0.5, 0.5: 1 }[speed], $('speed').textContent = `${speed}×` }
$('map').onclick = () => { const on = (cloud.visible = scan.visible = !cloud.visible); $('map').setAttribute('aria-pressed', on) }
$('top').onclick = () => { above = !above, $('top').setAttribute('aria-pressed', above), view() }
addEventListener('keydown', e => {
  if (!drive) return
  if (e.code === 'Space' && e.target.tagName !== 'BUTTON') e.preventDefault(), toggle()
  const by = { ArrowLeft: -1, ArrowRight: 1 }[e.code]
  if (by) t = THREE.MathUtils.clamp(t + by, 0, drive.meta.seconds)
})
for (const [name, text] of DRIVES) {
  const b = document.createElement('button')
  b.textContent = text, b.dataset.drive = name, b.onclick = () => { playing = true, label(), open(name).catch(fail) }
  $('drives').append(b)
}
const fail = e => { $('note').hidden = false, $('note').textContent = `载入失败：${e.message}` }

function view() {
  const c = controls.target.clone()
  c.z = above ? 0 : 0.5
  controls.target.copy(c), controls.minPolarAngle = 0
  camera.position.copy(c).add(above ? new THREE.Vector3(0, -0.02, 8.5) : new THREE.Vector3(1.9, -3.9, 2.5).setLength(5.6 * Math.max(1.45 / camera.aspect, 1) ** 0.4))
  controls.update()
}
/** The dock covers the lower end: what the camera looks at is in the middle of the rest. */
function frame() {
  const dock = $('dock').offsetHeight + 20
  camera.setViewOffset(innerWidth, innerHeight, 0, 0.42 * dock, innerWidth, innerHeight)
}
addEventListener('resize', () => { frame(), drive && charts.forEach(c => c.draw()) })

// ----------------------------------------------------------------------------------- the clock

const pose = (g, x, i, z) => { g.position.set(x[3 * i], x[3 * i + 1], z), g.rotation.z = x[3 * i + 2] }
let last = performance.now()
function show() {
  const { meta, a, n, movers, hand, place, heading } = drive, i = Math.min(Math.round(t * meta.rate), n - 1)
  const width = 7 * meta.bodies, count = a.robot.length / width, f = Math.min(t * meta.fps, count - 1), j = Math.floor(f), k = Math.min(j + 1, count - 1)
  const row = m => ({ robot: a.robot.subarray(m * width, (m + 1) * width), ghost: NONE })
  machine.pose(row(j), row(k), f - j)
  movers.forEach((m, b) => {
    const at = 4 * (Math.round(f) * movers.length + b)
    m.position.set(a.mover[at], a.mover[at + 1], a.mover[at + 2]), m.rotation.z = a.mover[at + 3], m.visible = a.mover[at + 2] > -50
  })
  drive.still.clear(camera, [machine.robot.children[0].position, goal.position])
  for (const l of Object.values(ways)) l.geometry.setDrawRange(0, i + 1)
  pose(frames.own, a.own, i, 0.012), pose(frames.alone, a.alone, i, 0.009)
  goal.position.set(...a.target.subarray(3 * i, 3 * i + 3))
  const since = i - Math.round(meta.scan * meta.rate), from = since < 0 ? 0 : a.scan_n[since]
  cloud.geometry.setDrawRange(0, a.cloud_n[i]), scan.geometry.setDrawRange(from, a.scan_n[i] - from)
  charts.forEach(c => c.mark(i))
  $('off').textContent = `${place.own[i].toFixed(1)} cm`, $('turn').textContent = `${heading.own[i].toFixed(2)}°`
  $('hand').textContent = `${hand[i].toFixed(1)} cm`, $('touch').hidden = !drive.touches.some(([from, to]) => t > from - 0.02 && t < to + 0.5)
  $('clock').textContent = `${t.toFixed(1)} / ${meta.seconds.toFixed(0)} s`
  stage.follow(a.real[3 * i], a.real[3 * i + 1], true)
}
const NONE = new Float32Array(7 * 64)

function loop() {
  const now = performance.now(), dt = Math.min((now - last) / 1000, 0.1)
  last = now
  if (drive) {
    if (playing && (t += dt * speed) >= drive.meta.seconds) t = drive.meta.seconds, playing = false, label()
    show()
  }
  stage.render(), requestAnimationFrame(loop)
}
label(), requestAnimationFrame(loop)
await open(new URLSearchParams(location.search).get('drive') ?? DRIVES[0][0]).catch(fail)
