// What the robot is asked to do. The nominal robot ("ghost") follows the handle at once. The policy looks
// 0.4 s ahead, so the robot is given the same motion that much later. A roving ghost is a plan for the next
// moments only: twice a second it sets out again from where the robot really is, as long as the robot gets
// nearer. One that is held up keeps its plan, and it is the growing distance to it that leads the robot round.
import { Ghost } from './ik.js'
import { clamp, interp, wrap, yawOf } from './math.js'
import { Rover } from './rove.js'
import { approach } from './world.js'

export const GHOSTS = { whole_body: Ghost, roving: Rover }
const LEASH = 0.4 // m the goal may run ahead of the ghost's hands
const REACH = 6 // m from the origin
const REPLAN = 0.5 // s from one plan to the next
const NEARER = 0.02 // m that the robot has to get on for a new plan
const EARLY = 0.2 // s that a plan is ahead of the robot, which follows with a lag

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
    this.plans = this.age = this.far = 0 // how many began at the robot, and the steps since the last
  }

  /** The ghost leaves where it is and sets out from where the robot ``{s, ee}`` is now. Not for the whole
   * body's ghost, which has no ``from``. ``first``: for a new target, so that what was asked for before, and
   * where that left the ghost, no longer matters. Else only the pose is new, the speed and the way of the goal
   * go on, and the new plan takes over little by little. */
  restart({ s, ee }, first = true) {
    const { robot, ahead: old, ghost: { s: was } } = this, kind = GHOSTS[robot.handle.ghost], steps = old.length
    if (!kind.from) return
    if (first) this.goal = { p: [...ee.p], vel: [0, 0, 0], yaw: [yawOf(ee.R)], rate: [0] }
    else {
      const e = this.goal.p.map((v, i) => v - ee.p[i]), k = Math.min(LEASH / Math.hypot(...e), 1)
      this.goal.p = ee.p.map((v, i) => v + k * e[i])
    }
    this.ghost = kind.from(robot, s, this.hands())
    if (!first) Object.assign(this.ghost.s, { want: was.want, vw: was.vw, dvw: was.dvw }), this.ghost.note()
    this.ahead = [this.ghost.ref()], this.plans++
    while (this.ahead.length < steps + (first ? 0 : EARLY / robot.dt)) this.next()
    this.ahead = this.ahead.slice(-steps)
    if (first) this.age = 0, this.far = robot.handGap(ee, this.asked())
    else this.ahead = this.ahead.map((ref, i) => this.between(old[i], ref, i / (steps - 1)))
  }

  /** The reference a share ``u`` of the way from one plan to another. */
  between(a, b, u) {
    u = u * u * (3 - 2 * u)
    const x = b.x.map((v, j) => v - (1 - u) * (j === 2 ? wrap(v - a.x[j]) : v - a.x[j]))
    return this.robot.reference(x, b.v.map((v, j) => a.v[j] + u * (v - a.v[j])))
  }

  /** Whether the robot has come nearer to where its hands should be than ever since that place changed. */
  nearer({ ee }) {
    const far = this.robot.handGap(ee, this.asked()), yes = far < this.far - NEARER
    return yes && (this.far = far), yes
  }

  /** Where the hands should end up, or be by now if the ghost is a plan for the whole way. */
  asked() { return GHOSTS[this.robot.handle.ghost].from ? { p: this.want.p } : this.ahead[0].ee }

  /** Where the person holds the handle. */
  hold({ p, yaw }) {
    const [lo, hi] = this.robot.handle.hand_z, far = Math.max(Math.hypot(p[0], p[1]) / REACH, 1)
    const to = { p: [p[0] / far, p[1] / far, clamp(p[2], lo, hi)], yaw }, { want } = this
    if (yaw !== want.yaw || to.p.some((v, i) => v !== want.p[i])) this.want = to, this.far = Infinity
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

  /** One step on, and a new plan from the robot if it is time for one. */
  step(loop) {
    this.next(), this.ahead.shift()
    if (++this.age < REPLAN / this.robot.dt) return
    this.age = 0
    if (this.nearer(loop)) this.restart(loop, false)
  }

  /** What the next references depend on, to be sent to another thread, and a target that goes on
   * from there as if the handle stayed where it is. */
  save() {
    const { want, goal, plans, age, ghost: { s, x, v } } = this
    const ahead = this.ahead.map(({ x, v, ee }) => ({ x, v, ee }))
    return { want, goal, plans, age, ghost: { s, x, v }, ahead }
  }

  static resume(robot, { ghost, ...rest }) {
    const target = Object.assign(Object.create(Target.prototype), { robot, ...rest })
    return target.ghost = GHOSTS[robot.handle.ghost].resume(robot, ghost), target
  }
}
