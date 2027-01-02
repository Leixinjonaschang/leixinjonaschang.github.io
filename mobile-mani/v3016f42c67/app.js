// The page: draws what the worker simulates and turns pointers into drags.
//
// To the worker: start {files}, scene {name}, reset, hold {p, yaw, first} (the handle), drag {item, to} (an
// obstacle, which goes there), pass, predict {on, port}, pause {on}. From it: ready
// {policy, nominal (is there a ghost?)}, scene {run, name, furniture, hold}, frame {t (ms), robot, ghost, error, touched, items, dog}, cost {ms}.
import * as THREE from './vendor/three.module.js'
import { gunzip, unpack } from './sim/pack.js'
import { REACH } from './sim/world.js'
import { createStage } from './stage.js'
import { Future } from './future.js'
import { Handle } from './handle.js'
import { Dog, Furniture, Machine } from './bodies.js'
import { Scan } from './scan.js'

const $ = id => document.getElementById(id)
const { scene, camera, controls, render, follow, look } = createStage(document.body)
const worker = new Worker('./worker.js', { type: 'module' })
const send = (type, data = {}, transfer = []) => worker.postMessage({ type, ...data }, transfer)

// ------------------------------------------------------------------------------------- loading

// The files of a robot: beside this one, which are those of the site's first, or those of ?robot=<name> in
// robots/<name>.
const asked = new URLSearchParams(location.search).get('robot')?.match(/^\w+$/)?.[0]
const NAME = asked === $('robots').dataset.first ? undefined : asked, HOME = NAME ? `robots/${NAME}/` : ''
const FILES = { wasm: 'vendor/mujoco.bin', model: `${HOME}model.bin`, robot: `${HOME}robot.bin`, policy: `${HOME}policy.bin`, looks: `${HOME}looks.bin` }

// The robots of this site, if it has more than one: written into the page by tools/site.py.
const robots = [...$('robots').children]
for (const b of robots) b.setAttribute('aria-pressed', b.dataset.robot === (NAME ?? ''))
$('robots').onclick = e => { if (e.target.ariaPressed === 'false') location.search = e.target.dataset.robot && `robot=${e.target.dataset.robot}` }

/** The unzipped bytes of some files; ``show`` gets the share that has arrived. */
async function load(urls, show) {
  const answers = await Promise.all(urls.map(url => fetch(url)))
  if (!answers.every(r => r.ok)) throw Error('a file is missing')
  const total = answers.reduce((n, r) => n + +(r.headers.get('content-length') ?? 2e6), 0)
  let got = 0
  const read = async r => {
    const parts = []
    for (const reader = r.body.getReader(); ;) {
      const { done, value } = await reader.read()
      if (done) return gunzip(await new Blob(parts).arrayBuffer())
      parts.push(value), got += value.length
      show(Math.min(got / total, 1))
    }
  }
  return Promise.all(answers.map(read))
}

const all = await load(Object.values(FILES), share => { $('load').firstChild.style.width = `${100 * share}%` })
const { looks, ...files } = Object.fromEntries(Object.keys(FILES).map((k, i) => [k, all[i]]))
const robot = unpack(files.robot), { page, handle: grip, scenes } = robot.meta
const machine = new Machine(unpack(looks)), handle = new Handle(grip), dog = new Dog(), scan = new Scan(robot, machine, dog)
document.title = page.title
if (!robots.length) document.querySelector('h1').textContent = page.title
$('hint').textContent = page.hint
$('scenes').replaceChildren(...Object.entries(scenes).map(([key, { label }], i) => {
  const button = document.createElement('button')
  return button.textContent = label, button.dataset.scene = key, button.setAttribute('aria-pressed', !i), button
}))
look(page.view)
scene.add(machine.robot, machine.ghost, handle.group, handle.edge, dog.group, scan.group)
let furniture = new Furniture([]), frames = [], touched = [], run = 0
let future = null // what the world model expects, once it was asked for
send('start', { files }, Object.values(files).map(f => f.buffer))

// ---------------------------------------------------------------------------- from the simulation

const outputs = {
  ready({ policy, nominal }) { $('policy').textContent = policy, $('ghost').hidden = !nominal, machine.twin &&= nominal },
  scene({ run: now, name, furniture: list, hold }) {
    run = now, future?.clear()
    scene.remove(furniture.group)
    furniture = new Furniture(list)
    scene.add(furniture.group)
    handle.set(hold)
    frames = []
    for (const b of document.querySelectorAll('[data-scene]')) b.setAttribute('aria-pressed', b.dataset.scene === name)
    drop()
  },
  frame(f) {
    frames = [...frames.slice(-5), f]
    touched = f.touched.map((hit, i) => (hit ? 1 : (touched[i] ?? 0) * 0.93))
    if ($('load').className !== 'off') {
      for (const id of ['load', 'error', 'hint']) $(id).classList.toggle('off', id === 'load')
      if ($('predict').ariaPressed === 'true') predict(true)
    }
  },
  cost({ ms }) { window.simulationCost = ms },
}
worker.onmessage = ({ data }) => outputs[data.type](data)
setInterval(() => { if (frames[0]) $('error').children[0].textContent = (100 * frames.at(-1).error).toFixed(1) }, 200)

const mix = (a, b, u) => a.map((x, i) => x + u * (b[i] - x))

let shone = $('lidar').ariaPressed === 'true' ? 0 : null // when the lidar view was switched on, 0 until it is drawn
let clock = 0, last = 0 // simulated time on the screen, a little behind the newest frame

function draw(now) {
  requestAnimationFrame(draw)
  const newest = frames.at(-1)
  if (newest) {
    const late = newest.t - 25 - clock - (now - last)
    clock = Math.abs(late) > 80 ? newest.t - 25 : clock + (now - last) + 0.08 * late
    const i = Math.max(frames.findIndex(f => f.t >= clock), 0), b = clock > newest.t ? newest : frames[i], a = frames[i - 1] ?? b
    const u = a === b ? 1 : (clock - a.t) / (b.t - a.t), pose = mix(a.dog, b.dog, u)
    pose[2] = a.dog[2] + u * Math.atan2(Math.sin(b.dog[2] - a.dog[2]), Math.cos(b.dog[2] - a.dog[2]))
    machine.pose(a, b, u)
    future?.pose(clock)
    furniture.pose(b.items.map((at, k) => mix(a.items[k], at, u)), touched)
    dog.pose(pose, touched.at(-1))
    if (shone !== null) scan.pose(furniture, (now - (shone ||= now)) / 1000)
    const base = machine.robot.children[0].position, chest = base.clone().setZ(page.view.chest)
    furniture.clear(camera, [chest, handle.group.position])
    // Between the robot and the handle, but never far from the robot.
    const way = handle.group.position.clone().sub(base).setZ(0).multiplyScalar(0.5).clampLength(0, 1).add(base)
    follow(way.x, way.y, !grab)
  }
  last = now
  handle.fit(camera)
  render()
}
requestAnimationFrame(draw)

// ------------------------------------------------------------------------------------- dragging

const canvas = document.querySelector('canvas'), ray = new THREE.Raycaster(), plane = new THREE.Plane(), hit = new THREE.Vector3()
let dragged = false // whether anybody has yet
let grab = null // {id, move(point), end()} while a pointer drags something

function aim(e) {
  const r = canvas.getBoundingClientRect()
  ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, 1 - ((e.clientY - r.top) / r.height) * 2), camera)
}

/** What lies under the pointer: a part of the handle first, then an obstacle. */
function pick(touch) {
  const part = handle.pick(ray, touch)
  if (part) return { part }
  const all = [...furniture.targets, ...dog.targets], h = ray.intersectObjects(all, true)[0]
  if (!h) return null
  let o = h.object
  while (o.userData.item === undefined) o = o.parent
  return { item: o.userData.item === 'dog' ? furniture.count : o.userData.item, at: h.point, group: o }
}

function drop() { grab?.end(), grab = null, controls.enabled = true }

canvas.addEventListener('pointerdown', e => {
  if (grab || e.button) return
  aim(e)
  const found = pick(e.pointerType === 'touch')
  if (!found) return
  e.stopImmediatePropagation(), controls.enabled = false, canvas.setPointerCapture(e.pointerId)
  const { part, item, group } = found
  if (part) {
    const move = handle.drag(part, ray, camera)
    let first = true
    grab = { id: e.pointerId, end: () => handle.release(),
      move() {
        move(), send('hold', { ...handle.pose(), first }), first = false
        if (part === 'move' && handle.out) say(`到边缘了，场地半径 ${REACH} 米`)
      } }
  } else {
    plane.set(new THREE.Vector3(0, 0, 1), -found.at.z)
    const off = group.position.clone().sub(found.at)
    grab = { id: e.pointerId, end() {},
      move() { if (ray.ray.intersectPlane(plane, hit) && hit.distanceTo(camera.position) < 14) send('drag', { item, to: [hit.x + off.x, hit.y + off.y] }) } }
  }
  if (!dragged) dragged = true, $('hint').classList.add('off')
  canvas.style.cursor = 'grabbing'
}, true)

canvas.addEventListener('pointermove', e => {
  aim(e)
  if (grab?.id === e.pointerId) return grab.move()
  if (e.pointerType === 'touch' || e.buttons) return
  const found = pick(false)
  handle.hover(found?.part)
  canvas.style.cursor = found ? 'grab' : ''
})
for (const type of ['pointerup', 'pointercancel']) canvas.addEventListener(type, e => { if (grab?.id === e.pointerId) drop(), canvas.style.cursor = '' })

// ------------------------------------------------------------------------------------- controls

const toggle = (id, act) => { $(id).onclick = () => { const on = $(id).getAttribute('aria-pressed') !== 'true'; $(id).setAttribute('aria-pressed', on), act(on) } }
$('scenes').onclick = e => { if (e.target.dataset.scene) send('scene', { name: e.target.dataset.scene }) }
$('pass').onclick = () => send('pass')
$('reset').onclick = () => send('reset')
toggle('ghost', on => { machine.twin = on })
toggle('lidar', on => { shone = on ? 0 : null, scan.group.visible = false })
toggle('predict', on => { predict(on) })
document.addEventListener('visibilitychange', () => send('pause', { on: document.hidden }))

/** One line above the controls for a while; the first hint comes back if nobody has dragged yet. */
function say(text) {
  const hint = $('hint'), first = hint.dataset.first ??= hint.textContent
  hint.textContent = text, hint.classList.remove('off'), clearTimeout(say.timer)
  say.timer = setTimeout(() => dragged ? hint.classList.add('off') : hint.textContent = first, 5000)
}

// ------------------------------------------------------------------------------------- predictions

let dreams = null // resolves once predict.js runs, which is loaded after the simulation

async function predict(on) {
  const button = $('predict')
  send('predict', { on })
  if (!on) return future?.clear()
  try {
    button.ariaBusy = !future
    await (dreams ??= startDreams(share => button.style.setProperty('--got', `${100 * share}%`)))
    if (!future) scene.add((future = new Future(machine)).group), say('拖动手柄，紫色是世界模型预测的接下来 0.6 秒')
  } catch (e) {
    dreams = null, send('predict', { on: false }), button.setAttribute('aria-pressed', false)
    say(e.message === 'stranger' ? '预测模型与当前策略的版本不同，不能显示预测' : '预测没有加载成功，其他功能照常')
  }
  button.ariaBusy = null
}

async function startDreams(show) {
  const [model] = await load([`${HOME}world_model.bin`], show), { port1, port2 } = new MessageChannel()
  const dreamer = new Worker('./predict.js', { type: 'module' })
  return new Promise((ready, fail) => {
    dreamer.onerror = () => fail(Error('failed'))
    dreamer.onmessage = ({ data }) => {
      if (data.type === 'ready') ready()
      if (data.type === 'stranger') dreamer.terminate(), fail(Error('stranger'))
      if (data.type === 'future' && data.run === run && $('predict').ariaPressed === 'true') future?.set(data)
    }
    dreamer.postMessage({ model, port: port1 }, [model.buffer, port1])
    send('predict', { on: true, port: port2 }, [port2])
  })
}
