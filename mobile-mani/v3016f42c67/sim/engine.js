// The interactive session: the robot, its target and what stands and walks around it.
import loadMujoco from '../vendor/mujoco.js'
import { Lidar } from './lidar.js'
import { Loop } from './loop.js'
import { unpack } from './pack.js'
import { Physics } from './physics.js'
import { Policy } from './policy.js'
import { Robot } from './robot.js'
import { Aim, targetFor } from './target.js'
import { World } from './world.js'

export class Engine {
  /** ``files``: the unzipped bytes of robot, model, policy (.bin) and of the MuJoCo wasm. */
  static async create(files, seed = 1) {
    const e = new Engine(), mj = await loadMujoco({ wasmBinary: files.wasm })
    e.robot = new Robot(unpack(files.robot))
    const policy = new Policy(unpack(files.policy))
    e.lookahead = policy.lookahead, e.name = policy.name, e.Target = targetFor(policy)
    e.loop = new Loop(e.robot, policy, new Physics(mj, files.model, e.robot), new Lidar(e.robot, policy, seed))
    e.scene(Object.keys(e.robot.scenes)[0])
    return e
  }

  /** Does a nominal robot run ahead? Else the one that is drawn is the robot itself, which hides it. */
  get nominal() { return this.Target !== Aim }

  scene(name) { this.sceneName = name, this.reset() }

  reset() {
    this.world = new World(this.robot, this.sceneName)
    this.target = new this.Target(this.robot, this.lookahead.at(-1))
    this.loop.reset(this.robot.nominal(this.target.ghost.x), this.world.boxes())
    this.error = this.count = 0 // steps since the reset
    this.run = (this.run ?? 0) + 1
  }

  /** ``first``: somebody has just taken hold of the handle. */
  hold(at, first) { this.target.hold(at), first && this.target.restart(this.loop) }

  /** One policy step. */
  step() {
    const { loop, target } = this
    this.count++
    this.world.step()
    loop.step(this.lookahead.map(i => target.ahead[i]), this.world.boxes())
    target.step()
    this.error = target.off(loop.ee)
    if (!(loop.s.p[2] > -1)) this.reset() // the simulation blew up
  }

  pass() { this.world.pass(this.loop.s.p) }

  /** What the page draws; positions and quaternions (wxyz) in rows of 7. */
  frame() {
    const { d, m, hit } = this.loop.physics, { items, dog } = this.world
    const robot = new Float32Array(7 * m.nbody), ghost = this.robot.rows(this.nominal ? this.target.ahead.at(-1).k : this.loop.k), pos = d.xpos, quat = d.xquat
    for (let i = 0; i < m.nbody; i++) robot.set(pos.subarray(3 * i, 3 * i + 3), 7 * i), robot.set(quat.subarray(4 * i, 4 * i + 4), 7 * i + 3)
    const touched = items.map((_, i) => hit[i] > 0)
    touched.push(hit.subarray(this.robot.n_static).some(Boolean))
    return { robot, ghost, error: this.error, touched, items: items.map(b => b.at.slice()), dog: [...dog.at, dog.yaw, dog.dist] }
  }

  /** The present moment, for ``Imagination.look`` in another thread. */
  save() {
    const { run, count, loop, target, world } = this
    return { run, count, loop: loop.save(), target: target.save(), world: world.save() }
  }

  /** What a scene looks like before anything moves. */
  furniture() { return this.world.items.map(({ kind, fixed, at, z, h, yaw }) => ({ kind, fixed, at: [...at, z], h, yaw })) }
}
