// What the robot is asked to do. The nominal robot ("ghost") follows the handle at once; a roving one sets
// out from where the robot is whenever somebody takes hold of it. The policy looks 0.4 s ahead, so the robot is given the same
// motion that much later.
import { Ghost } from './ik.js'
import { clamp, interp, wrap, yawOf } from './math.js'
import { Rover } from './rove.js'
import { approach } from './world.js'

export const GHOSTS = { whole_body: Ghost, roving: Rover }
const LEASH = 0.4 // m the goal may run ahead of the ghost's hands
const REACH = 6 // m from the origin

export class Target {
  /** ``steps``: how far ahead the policy looks. */
  constructor(robot, steps) {
    this.robot = robot
    const { start, ghost } = robot.handle // of the handle, for a base at the origin
    this.want = { p: [...start], yaw: 0 }
    this.goal = { p: [...start], vel: [0, 0, 0], yaw: [0], rate: [0] }
    this.ghost = new GHOSTS[ghost](robot, this.hands(), [0, 0, 0])
    // References from now on, the ghost's pose last.
    this.ahead = Array(steps + 1).fill(this.ghost.ref())
    this.grabs = 0
  }

  /** The ghost leaves where it is and sets out from where the robot ``{s, ee}`` is now, so that what was
   * asked for before, and where that left the ghost, no longer matters. Not for the whole body's ghost,
   * which has no ``from``. */
  restart({ s, ee }) {
    const kind = GHOSTS[this.robot.handle.ghost], steps = this.ahead.length
    if (!kind.from) return
    this.goal = { p: [...ee.p], vel: [0, 0, 0], yaw: [yawOf(ee.R)], rate: [0] }
    this.ghost = kind.from(this.robot, s, this.hands())
    this.ahead = [this.ghost.ref()], this.grabs++
    while (this.ahead.length < steps) this.next()
  }

  /** Where the person holds the handle. */
  hold({ p, yaw }) {
    const [lo, hi] = this.robot.handle.hand_z, far = Math.max(Math.hypot(p[0], p[1]) / REACH, 1)
    this.want = { p: [p[0] / far, p[1] / far, clamp(p[2], lo, hi)], yaw }
  }

  hands() {
    const { p, yaw } = this.goal, { elev_h: grid, elev, ghost } = this.robot.handle
    return GHOSTS[ghost].goal(this.robot, p, yaw[0], interp(elev, 1, grid, p[2])[0])
  }

  /** The reference one step after the last one. */
  next() {
    const { goal, want, robot: { dt, nh, handle: { pace, turn } } } = this, last = this.ahead.at(-1).ee.p
    // The goal follows the handle at the speeds of the training clips.
    const e = want.p.map((v, i) => v - (nh === 2 ? 0.5 * (last[i] + last[3 + i]) : last[i]))
    const k = Math.min(LEASH / Math.hypot(...e), 1), to = want.p.map((v, i) => v - (1 - k) * e[i])
    const yaw = goal.yaw[0] + wrap(want.yaw - goal.yaw[0])
    approach(goal.p, goal.vel, to, dt, pace)
    approach(goal.yaw, goal.rate, [yaw], dt, turn)
    this.ahead.push(this.ghost.step(this.hands()))
  }

  step() { this.next(), this.ahead.shift() }

  /** What the next references depend on, to be sent to another thread, and a target that goes on
   * from there as if the handle stayed where it is. */
  save() {
    const { want, goal, grabs, ghost: { s, x, v } } = this
    const ahead = this.ahead.map(({ x, v, ee }) => ({ x, v, ee }))
    return { want, goal, grabs, ghost: { s, x, v }, ahead }
  }

  static resume(robot, { ghost, ...rest }) {
    const target = Object.assign(Object.create(Target.prototype), { robot, ...rest })
    return target.ghost = GHOSTS[robot.handle.ghost].resume(robot, ghost), target
  }
}
