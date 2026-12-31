// The closed loop (src/pwbc/rollout.py: Loop.step): what the policy sees, does, and what comes of it.
import { proprioObs, targetObs } from './policy.js'
import { NA } from './robot.js'

export class Loop {
  constructor(robot, policy, physics, lidar) { Object.assign(this, { robot, policy, physics, lidar }) }

  reset(s, boxes) {
    this.physics.reset(s, boxes)
    this.see(s)
    this.h = { q1: s.q, qd1: s.qd, a1: new Float64Array(NA) }
    this.lidar.reset(s.p, s.R, this.spheres, boxes)
    this.boxes = boxes
  }

  /** What the next steps depend on, to be sent to another thread, and a loop that goes on from there. */
  save() { return { s: this.s, h: this.h, lidar: this.lidar.save() } }

  resume({ s, h, lidar }, boxes) {
    this.physics.reset(s, boxes)
    this.see(s)
    this.h = h, this.boxes = boxes
    this.lidar.resume(lidar)
  }

  see(s) {
    this.s = s, this.k = this.robot.fk(s.p, s.R, s.q), this.ee = this.robot.ee(this.k)
    this.spheres = this.robot.spheres(this.k)
  }

  /** ``ahead``: references at the policy's lookahead times, ``boxes``: where they are after the step.
   * True when the lidars scanned. */
  step(ahead, boxes) {
    const { robot, policy, s, h } = this
    this.obs = [targetObs(robot, s, this.ee, ahead), proprioObs(robot, s, h), this.lidar.image()]
    const a = policy.act(...this.obs)
    this.see(this.physics.step(robot.command(s, a), this.boxes, boxes))
    this.h = { q1: s.q, qd1: s.qd, a1: a }
    this.boxes = boxes
    return this.lidar.push(this.s.p, this.s.R, this.spheres, boxes)
  }
}
