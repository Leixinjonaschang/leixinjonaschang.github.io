// Imagines beside the simulation. From the page: {model} (world_model.bin) and a port to worker.js,
// which first sends its {robot, policy} files and then the present moment whenever it is asked.
// To the page: 'ready', 'stranger' (the world model belongs to another policy), or a future
// {run, t (ms), dt (ms), poses (a row per time step and body)}.
import { Imagination } from './sim/imagine.js'
import { unpack } from './sim/pack.js'

const STEPS = 40 // 0.64 s, as in training, and what goes by until the next prediction is there

onmessage = ({ data: { model, port } }) => {
  const world = unpack(model)
  let dream
  const begin = files => {
    const policy = unpack(files.policy), same = k => policy.meta[k] === world.meta[k]
    if (!same('name') || !same('checkpoint')) return postMessage({ type: 'stranger' })
    dream = new Imagination(unpack(files.robot), policy, world)
    postMessage({ type: 'ready' })
  }
  const look = now => {
    const { robot } = dream, row = 7 * robot.nb, dt = 1000 * robot.dt
    const poses = new Float32Array(row * (STEPS + 1))
    dream.look(now, STEPS).forEach(({ k }, i) => poses.set(robot.rows(k), i * row))
    postMessage({ type: 'future', run: now.run, t: dt * now.count, dt, poses }, [poses.buffer])
  }
  port.onmessage = ({ data }) => {
    data.policy ? begin(data) : look(data)
    port.postMessage('next')
  }
}
