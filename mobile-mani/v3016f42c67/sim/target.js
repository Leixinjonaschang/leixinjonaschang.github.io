// What the robot is asked to do. The nominal robot ("ghost") follows the handle at once. The policy looks
// 0.4 s ahead, so the robot is given the same motion that much later. Whenever somebody takes hold of the
// handle the ghost sets out again from the pose of the real robot, base and joints, and from there it goes all
// the way: nothing is corrected on the way, so what is asked for never leaps while the handle is held or rests.
// The ghost may pass through furniture. Not to touch it, and to get the hands as near as that allows, is up to
// the policy.
import { Ghost } from './ik.js'
import { clamp, interp, wrap, yawOf } from './math.js'
import { Rover } from './rove.js'
import { approach, REACH } from './world.js'

export const GHOSTS = { whole_body: Ghost, roving: Rover }
const LEASH = 0.4 // m the goal may run ahead of the ghost's hands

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
    this.grabs = 0 // how often somebody took hold of the handle
  }

  /** Somebody takes hold of the handle: the ghost leaves where it is and sets out from where the robot
   * ``{s, ee}`` is now, so that what was asked for before, and where that left the ghost, no longer matters.
   * A robot that drives goes on without a brake: its goal starts as far ahead of the hands as at that speed. */
  restart({ s, ee }) {
    const { p, yaw } = this.held(ee), { top } = this.robot.handle.pace, steps = this.ahead.length, w = s.w[2]
    const vel = [s.v[0] - w * (p[1] - s.p[1]), s.v[1] + w * (p[0] - s.p[0]), 0], ahead = LEASH / Math.max(top, Math.hypot(...vel))
    this.goal = { p: p.map((x, i) => x + ahead * vel[i]), vel, yaw: [yaw], rate: [w] }
    this.ghost = GHOSTS[this.robot.handle.ghost].from(this.robot, s, this.hands())
    this.ahead = [this.ghost.ref()], this.grabs++
    while (this.ahead.length < steps) this.next()
  }

  /** The pose of a handle that is in the hand, or between the two hands. */
  held({ p, R }) {
    if (this.robot.nh !== 2) return { p: [...p], yaw: yawOf(R) }
    return { p: [0, 1, 2].map(i => 0.5 * (p[i] + p[3 + i])), yaw: Math.atan2(p[3] - p[0], p[1] - p[4]) }
  }

  /** How far the hand, or the middle of two, is from the handle. */
  off(ee) { const { p } = this.held(ee); return Math.hypot(...this.want.p.map((v, i) => v - p[i])) }

  /** Where the person holds the handle. */
  hold({ p, yaw }) {
    const [lo, hi] = this.robot.handle.hand_z, far = Math.max(Math.hypot(p[0], p[1]) / REACH, 1)
    this.want = { p: [p[0] / far, p[1] / far, clamp(p[2], lo, hi)], yaw }
  }

  /** The goal of the moment. Its place is not a copy, so a Rover's arm does without its ``lead`` there, unlike in
   * Python: with it, more of 48 drags into and beside furniture touched something (5 against 1). */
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
    const target = Object.assign(Object.create(this.prototype), { robot, ...rest })
    return target.ghost = GHOSTS[robot.handle.ghost].resume(robot, ghost), target
  }
}

/** For a policy that is told where its hands are to end up and nothing else (its ``goal``): the handle itself,
 * at all times it looks at. No nominal robot runs ahead; the one there is stays where the robot starts. */
export class Aim extends Target {
  constructor(robot, steps) { super(robot, steps), this.point() }

  hold(at) { super.hold(at), this.point() }

  point() {
    const { want, robot: { nh }, ahead: [first] } = this, ee = { p: [...first.ee.p], R: [...first.ee.R] }
    this.goal = { ...this.goal, p: want.p, yaw: [want.yaw] }
    const { p, R } = GHOSTS[this.robot.handle.ghost].pose(this.hands())
    for (let i = 0; i < 3 * nh; i++) ee.p[i] = p[i]
    for (let i = 0; i < 9 * nh; i++) ee.R[i] = R[i]
    this.ahead.fill({ ...first, ee })
  }

  restart() { this.grabs++ }
  next() { this.ahead.push(this.ahead.at(-1)) }
  step() {}
}

export const targetFor = policy => (policy.goal_far ? Aim : Target)
