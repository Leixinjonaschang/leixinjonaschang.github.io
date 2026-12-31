// One robot in MuJoCo with the original MJCF (src/pwbc/plain_sim.py).
import { f64, matToQuat, quatToMat, wrap } from './math.js'

const at = (view, idx) => Float64Array.from(idx, i => view[i])

export class Physics {
  /** ``mj``: the loaded @mujoco/mujoco module, ``model``: the bytes of the MJB. */
  constructor(mj, model, robot) {
    mj.FS.writeFile('/model.mjb', model)
    this.mj = mj, this.robot = robot
    this.m = mj.MjModel.from_binary_path('/model.mjb', new mj.MjVFS())
    this.m.opt.timestep = robot.timestep
    this.m.opt.disableflags = robot.disableflags
    this.d = new mj.MjData(this.m)
    this.slot = new Map(Array.from(robot.box_geom, (g, i) => [g, i]))
    this.base = new Set(robot.base_geom)
    this.hit = new Uint8Array(robot.n_boxes) // boxes touched in the last step: 1 by the base, 2 by the body
  }

  /** A box set is {c (26, 3), h (26, 3), yaw (26)}. */
  reset(s, boxes) {
    const { mj, m, d, robot: r } = this
    mj.mj_resetDataKeyframe(m, d, 0)
    d.qpos.set(s.p, 0), d.qpos.set(matToQuat(s.R), 3)
    d.qvel.set(s.v, 0), d.qvel.set(s.w, 3)
    r.qa.forEach((a, i) => { d.qpos[a] = s.q[i], d.qvel[r.va[i]] = s.qd[i], d.ctrl[r.act_q[i]] = s.qc[i] })
    r.sqa.forEach((a, i) => { d.qpos[a] = d.ctrl[r.act_s[i]] = s.st[i], d.qvel[r.sva[i]] = s.sd[i] })
    r.wva.forEach((a, i) => { d.qvel[a] = d.ctrl[r.act_w[i]] = s.wh[i] })
    this.qc = Float64Array.from(s.qc)
    const size = m.geom_size, bound = m.geom_rbound, aabb = m.geom_aabb
    r.box_geom.forEach((g, i) => {
      const h = boxes.h.subarray(3 * i, 3 * i + 3)
      size.set(r.round[i] ? [h[0], h[2], 0] : h, 3 * g)
      bound[g] = Math.hypot(...h)
      aabb.set(h, 6 * g + 3)
    })
    this.place(boxes, boxes, 1)
    mj.mj_forward(m, d)
  }

  place(a, b, u) {
    const pos = this.d.mocap_pos, quat = this.d.mocap_quat
    this.robot.box_mocap.forEach((k, i) => {
      for (let j = 3 * i; j < 3 * i + 3; j++) pos[3 * k + j - 3 * i] = a.c[j] + u * (b.c[j] - a.c[j])
      const yaw = a.yaw[i] + u * wrap(b.yaw[i] - a.yaw[i])
      quat[4 * k] = Math.cos(yaw / 2), quat[4 * k + 3] = Math.sin(yaw / 2)
      quat[4 * k + 1] = quat[4 * k + 2] = 0
    })
  }

  /** One policy step: joint commands ramped, boxes swept from ``b0`` to ``b1``. */
  step(cmd, b0, b1) {
    const { mj, m, d, robot: r } = this, ctrl = d.ctrl, n = r.substeps
    r.act_s.forEach((a, i) => { ctrl[a] = cmd.steer[i] })
    r.act_w.forEach((a, i) => { ctrl[a] = cmd.wheel[i] })
    this.hit.fill(0)
    for (let i = 1; i <= n; i++) {
      r.act_q.forEach((a, j) => { ctrl[a] = this.qc[j] + (i / n) * (cmd.qc[j] - this.qc[j]) })
      this.place(b0, b1, i / n)
      mj.mj_step(m, d)
      this.touch()
    }
    this.qc = cmd.qc
    return this.state()
  }

  touch() {
    if (!this.d.ncon) return
    const list = this.d.contact
    for (let i = 0, n = list.size(); i < n; i++) {
      const c = list.get(i), g1 = c.geom1, g2 = c.geom2
      c.delete()
      const a = this.slot.get(g1), b = this.slot.get(g2)
      if (a !== undefined || b !== undefined) this.hit[a ?? b] |= this.base.has(a === undefined ? g1 : g2) ? 1 : 2
    }
    list.delete()
  }

  state() {
    const { d, robot: r } = this, q = d.qpos, v = d.qvel
    return { p: q.slice(0, 3), R: quatToMat(q, 3), v: v.slice(0, 3), w: v.slice(3, 6), q: at(q, r.qa),
      qd: at(v, r.va), qc: this.qc, st: at(q, r.sqa), sd: at(v, r.sva), wh: at(v, r.wva) }
  }
}
