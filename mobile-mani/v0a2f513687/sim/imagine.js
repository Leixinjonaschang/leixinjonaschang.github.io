// Imagination (src/pwbc/learning/imagination.py: _imagine_step): the closed loop goes on with the
// learned world model in the place of the simulator, without noise.
import { Dense } from './dense.js'
import { Lidar } from './lidar.js'
import { Loop } from './loop.js'
import { Policy } from './policy.js'
import { Robot } from './robot.js'
import { Target } from './target.js'
import { World } from './world.js'
import { WorldModel } from './world_model.js'

/** Does for a Loop what Physics does. */
class Imagined {
  constructor(robot, model, dense) { Object.assign(this, { robot, model, dense }) }

  reset(s) { this.s = s }

  step(cmd, boxes) {
    const { robot, model, dense, s } = this
    const geom = model.geometry(robot, s, robot.fk(s.p, s.R, s.q), boxes)
    const next = model.step(dense, s, geom, cmd)
    this.contact = next.contact
    return this.s = next.s
  }
}

export class Imagination {
  /** The unpacked files of the robot, the policy and the world model. */
  constructor(robotFile, policyFile, modelFile) {
    const robot = this.robot = new Robot(robotFile), policy = this.policy = new Policy(policyFile)
    const model = this.model = new WorldModel(modelFile)
    const dense = new Dense({ ...policy.weights(), ...model.weights() })
    policy.linear = (key, x) => dense.linear(key, x)
    policy.conv = (...image) => dense.conv(...image)
    const physics = new Imagined(robot, model, dense)
    this.loop = new Loop(robot, policy, physics, new Lidar(robot, policy))
  }

  /** {s, k, ee} now and after each of ``steps`` steps from a saved loop. ``ahead(i)``: the
   * references that the policy looks at in step i, ``boxes(i)``: the obstacles before it, asked for
   * in order. */
  rollout(saved, ahead, boxes, steps) {
    const { loop } = this, seen = () => ({ s: loop.s, k: loop.k, ee: loop.ee })
    loop.resume(saved, boxes(0))
    const path = [seen()]
    for (let i = 0; i < steps; i++) {
      loop.step(ahead(i), boxes(i + 1))
      path.push({ ...seen(), contact: loop.physics.contact })
    }
    return path
  }

  /** What follows from a saved moment of the Engine if the handle stays where it is and the moving
   * obstacles go on as they move. */
  look({ run, count, loop, target, world }, steps) {
    const { robot, policy: { lookahead } } = this, around = World.resume(robot, world)
    const coming = i => (i && around.coast(), around.boxes()), plan = Target.resume(robot, target)
    // One that plans again does so from what the robot is imagined to do.
    if (plan.renews) return this.rollout(loop, i => (i && plan.step(this.loop), lookahead.map(d => plan.ahead[d])), coming, steps)
    const handle = JSON.stringify([run, target.want]), gone = count - this.count
    // While the handle rests, the references of the last time still hold.
    if (this.handle === handle && gone < this.target.ahead.length) this.target.ahead.splice(0, gone)
    else this.target = plan
    this.handle = handle, this.count = count
    const refs = this.target.ahead
    const ahead = i => lookahead.map(d => {
      while (refs.length <= i + d) this.target.next()
      return refs[i + d]
    })
    return this.rollout(loop, ahead, coming, steps)
  }
}
