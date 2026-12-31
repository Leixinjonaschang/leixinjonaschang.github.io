// What the robot is asked to do. The nominal robot ("ghost") follows the handle at once; the policy
// looks 0.4 s ahead, so the robot is given the same motion that much later.
import { Ghost, handGoal } from './ik.js'
import { clamp, interp, wrap } from './math.js'
import { approach } from './world.js'

const START = { p: [0.478, 0, 1.05], yaw: 0 } // the handle, for a base at the origin
const LEASH = 0.4 // m the goal may run ahead of the ghost's hands
const REACH = 6 // m from the origin

export class Target {
  /** ``steps``: how far ahead the policy looks. */
  constructor(robot, steps) {
    this.robot = robot
    this.want = { p: [...START.p], yaw: START.yaw }
    this.goal = { p: [...START.p], vel: [0, 0, 0], yaw: [START.yaw], rate: [0] }
    this.ghost = new Ghost(robot, this.hands(), [0, 0, 0])
    // References from now on, the ghost's pose last.
    this.ahead = Array(steps + 1).fill(this.ghost.ref())
  }

  /** Where the person holds the handle. */
  hold({ p, yaw }) {
    const [lo, hi] = this.robot.hand_z, far = Math.max(Math.hypot(p[0], p[1]) / REACH, 1)
    this.want = { p: [p[0] / far, p[1] / far, clamp(p[2], lo, hi)], yaw }
  }

  hands() {
    const { p, yaw } = this.goal, { elev_h: grid, elev } = this.robot
    return handGoal(this.robot, p, yaw[0], interp(elev, 1, grid, p[2])[0])
  }

  /** The reference one step after the last one. */
  next() {
    const { goal, want, robot: { dt } } = this, last = this.ahead.at(-1)
    // The goal follows the handle at the speeds of the training clips.
    const e = want.p.map((v, i) => v - 0.5 * (last.ee.p[i] + last.ee.p[3 + i]))
    const k = Math.min(LEASH / Math.hypot(...e), 1), to = want.p.map((v, i) => v - (1 - k) * e[i])
    const yaw = goal.yaw[0] + wrap(want.yaw - goal.yaw[0])
    approach(goal.p, goal.vel, to, dt, { gain: 8, top: 1.3, acc: 8 })
    approach(goal.yaw, goal.rate, [yaw], dt, { gain: 6, top: 1.8, acc: 9 })
    this.ahead.push(this.ghost.step(this.hands()))
  }

  step() { this.next(), this.ahead.shift() }

  /** What the next references depend on, to be sent to another thread, and a target that goes on
   * from there as if the handle stayed where it is. */
  save() {
    const { want, goal, ghost: { s, x, v } } = this
    const ahead = this.ahead.map(({ x, v, ee }) => ({ x, v, ee }))
    return { want, goal, ghost: { s, x, v }, ahead }
  }

  static resume(robot, { ghost, ...rest }) {
    const target = Object.assign(Object.create(Target.prototype), { robot, ...rest })
    return target.ghost = Ghost.resume(robot, ghost), target
  }
}
