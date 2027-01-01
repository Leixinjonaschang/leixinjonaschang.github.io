// A handlebar that holds the hands: the ball moves it over the floor, the arrows up and down, and
// its ends turn it. It is always in sight, also through other things.
import * as THREE from './vendor/three.module.js'

const UP = 0.17 // m
const BLUE = 0x2f6bff, UPWARDS = new THREE.Vector3(0, 0, 1)

const paint = (opacity = 1) => new THREE.MeshBasicMaterial({ color: BLUE, depthTest: false, transparent: true, opacity, toneMapped: false })

export class Handle {
  /** ``half``: half its width, ``range``: how low and high it goes (m). */
  constructor({ half, range }) {
    this.range = range
    this.group = new THREE.Group()
    this.big = new THREE.Group() // keeps its size on the screen
    const add = (geometry, part, y = 0, z = 0, opacity = 1) => {
      const mesh = new THREE.Mesh(geometry, paint(opacity))
      mesh.position.set(0, y, z), mesh.userData.part = part, mesh.renderOrder = 10
      return mesh
    }
    const cone = new THREE.ConeGeometry(0.026, 0.045, 24).rotateX(Math.PI / 2)
    const up = add(cone, 'lift', 0, UP + 0.028), down = add(cone.clone().rotateX(Math.PI), 'lift', 0, UP - 0.028)
    this.ball = add(new THREE.SphereGeometry(0.042, 32, 24), 'move')
    this.big.add(this.ball, up, down)
    this.ends = [1, -1].map(side => add(new THREE.SphereGeometry(0.024, 24, 16), 'turn', side * half))
    const bar = add(new THREE.CylinderGeometry(0.006, 0.006, 2 * half, 12), null)
    this.drop = add(new THREE.CylinderGeometry(0.0025, 0.0025, 1, 8).rotateX(Math.PI / 2), null, 0, 0, 0.35)
    this.spot = add(new THREE.RingGeometry(0.03, 0.04, 40), null, 0, 0, 0.35)
    this.group.add(this.big, bar, this.drop, this.spot, ...this.ends)
    this.parts = { move: [this.ball], lift: [up, down], turn: this.ends }
    this.group.visible = false
    this.yaw = 0
  }

  set({ p, yaw }) { this.group.position.set(...p), this.yaw = yaw, this.group.visible = true, this.settle() }

  pose() { return { p: this.group.position.toArray(), yaw: this.yaw } }

  settle() {
    const z = this.group.position.z
    this.group.rotation.z = this.yaw
    this.drop.scale.z = z, this.drop.position.z = -z / 2, this.spot.position.z = 0.002 - z
  }

  fit(camera) {
    this.scale = THREE.MathUtils.clamp(camera.position.distanceTo(this.group.position) / 4.6, 0.6, 2)
    this.big.scale.setScalar(this.scale)
    for (const e of this.ends) e.scale.setScalar(this.scale)
  }

  /** The part nearest to the ray, within reach of a finger or a mouse. */
  pick(ray, touch) {
    const at = new THREE.Vector3()
    let best = (touch ? 0.1 : 0.06) * this.scale, part = null
    for (const [name, meshes] of Object.entries(this.parts)) for (const m of meshes) {
      const d = ray.ray.distanceToPoint(m.getWorldPosition(at)) - (name === 'move' ? 0.02 * this.scale : 0)
      if (d < best) best = d, part = name
    }
    return part
  }

  hover(part) {
    for (const [name, meshes] of Object.entries(this.parts)) for (const m of meshes) m.material.color.set(name === part ? 0x0a4be0 : BLUE)
  }

  /** Starts to drag a part; returns what to call whenever the ray moved. */
  drag(part, ray, camera) {
    const { position } = this.group, start = position.clone(), yaw = this.yaw, at = new THREE.Vector3(), plane = new THREE.Plane()
    const normal = part === 'lift' ? camera.getWorldDirection(new THREE.Vector3()).setZ(0).normalize() : UPWARDS
    plane.setFromNormalAndCoplanarPoint(normal, start)
    const angle = () => Math.atan2(at.y - start.y, at.x - start.x)
    if (!ray.ray.intersectPlane(plane, at)) at.copy(start)
    const from = at.clone(), a0 = angle()
    this.hover(part)
    return () => {
      if (!ray.ray.intersectPlane(plane, at) || at.distanceTo(camera.position) > 14) return
      if (part === 'move') position.set(start.x + at.x - from.x, start.y + at.y - from.y, start.z)
      if (part === 'lift') position.z = THREE.MathUtils.clamp(start.z + at.z - from.z, ...this.range)
      if (part === 'turn') this.yaw = yaw + angle() - a0
      this.settle()
    }
  }

  release() { this.hover(null) }
}
