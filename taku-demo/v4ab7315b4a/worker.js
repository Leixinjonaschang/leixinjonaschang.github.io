// Runs the simulation in real time beside the page. Messages in and out are listed in app.js.
import { Engine } from './sim/engine.js'

const REST = 3 // steps at least between two moments that predict.js starts from

let engine, files, lidar = false, paused = false, next = 0, spent = 0, count = 0
let dream = null, predict = false, asked = false // the port to predict.js; is it wanted, does it wait

const show = () => {
  const f = engine.frame(lidar)
  postMessage({ type: 'frame', t: 1000 * engine.robot.dt * engine.count, ...f }, [f.robot.buffer, f.ghost.buffer])
}
const scene = () => {
  const { run, sceneName: name, target } = engine
  postMessage({ type: 'scene', run, name, furniture: engine.furniture(), hold: target.want }), show()
}

const inputs = {
  async start({ files: all }) {
    engine = await Engine.create(all)
    files = { robot: all.robot, policy: all.policy }
    postMessage({ type: 'ready', policy: engine.name })
    scene()
    next = performance.now()
    tick()
  },
  scene({ name }) { engine.scene(name), scene() },
  reset() { engine.reset(), scene() },
  hold({ p, yaw }) { engine.hold({ p, yaw }) },
  drag({ item, to }) { engine.world.drag(item, to) },
  pass() { engine.pass() },
  lidar({ on }) { lidar = on },
  predict({ on, port }) {
    predict = on
    if (!port) return
    dream = port, asked = false
    dream.onmessage = () => { asked = true }
    dream.postMessage(files)
  },
  pause({ on }) { paused = on, next = performance.now() },
}
onmessage = ({ data }) => inputs[data.type](data)

function tick() {
  const dt = 1000 * engine.robot.dt, now = performance.now()
  if (!paused && now >= next) {
    engine.step()
    engine.count ? show() : scene() // it restarts when the physics fails
    if (predict && asked && engine.count % REST === 0) asked = false, dream.postMessage(engine.save())
    spent += performance.now() - now
    if (++count === 250) postMessage({ type: 'cost', ms: spent / count }), spent = count = 0
    next = Math.max(next + dt, performance.now() - 2 * dt) // slower than real time rather than ever later
  }
  setTimeout(tick, Math.max(next - performance.now(), 0))
}
