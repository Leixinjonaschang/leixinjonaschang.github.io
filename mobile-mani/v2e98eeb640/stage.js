// A white studio: soft light, shadows and a faint grid on a floor that has no colour of its own.
import * as THREE from './vendor/three.module.js'
import { OrbitControls } from './vendor/OrbitControls.js'
import { RoomEnvironment } from './vendor/RoomEnvironment.js'

THREE.Object3D.DEFAULT_UP.set(0, 0, 1)

/** Fine lines every 0.5 m that fade with the distance from the centre. */
function grid() {
  const material = new THREE.ShaderMaterial({
    transparent: true, depthWrite: false, uniforms: { centre: { value: new THREE.Vector2() } },
    vertexShader: `varying vec2 p;
      void main() { vec4 w = modelMatrix * vec4(position, 1.0); p = w.xy; gl_Position = projectionMatrix * viewMatrix * w; }`,
    fragmentShader: `uniform vec2 centre; varying vec2 p;
      void main() {
        vec2 q = p / 0.5, d = abs(q - round(q)) / fwidth(q);
        float line = 1.0 - smoothstep(0.4, 1.3, min(d.x, d.y));
        gl_FragColor = vec4(vec3(0.35), 0.13 * line * exp(-0.12 * dot(p - centre, p - centre)));
      }`,
  })
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(40, 40), material)
  mesh.position.z = 0.001
  return mesh
}

export function createStage(parent) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, stencil: true })
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2))
  renderer.toneMapping = THREE.NeutralToneMapping
  renderer.shadowMap.enabled = true
  renderer.shadowMap.type = THREE.PCFShadowMap
  parent.prepend(renderer.domElement)

  const scene = new THREE.Scene(), floor = grid()
  scene.environment = new THREE.PMREMGenerator(renderer).fromScene(new RoomEnvironment(), 0.04).texture
  scene.environmentRotation.x = Math.PI / 2
  scene.environmentIntensity = 0.55
  scene.add(new THREE.HemisphereLight(0xffffff, 0xeeeeea, 1.15))
  const key = new THREE.DirectionalLight(0xffffff, 1.15), from = new THREE.Vector3(-1.8, -2.6, 5.4)
  key.castShadow = true
  key.shadow.mapSize.set(2048, 2048)
  key.shadow.radius = 5
  key.shadow.normalBias = 0.012
  Object.assign(key.shadow.camera, { left: -3.6, right: 3.6, top: 3.6, bottom: -3.6, near: 0.5, far: 12 })
  const shade = new THREE.Mesh(new THREE.PlaneGeometry(40, 40), new THREE.ShadowMaterial({ opacity: 0.13 }))
  shade.receiveShadow = true
  scene.add(key, key.target, shade, floor)

  const camera = new THREE.PerspectiveCamera(32, 1, 0.05, 60), controls = new OrbitControls(camera, renderer.domElement)
  controls.enableDamping = true
  controls.enablePan = false
  controls.maxPolarAngle = 0.49 * Math.PI
  controls.maxDistance = 11

  const resize = () => {
    const { innerWidth: w, innerHeight: h } = window
    if (!w || !h) return
    renderer.setSize(w, h, false)
    camera.aspect = w / h
    camera.updateProjectionMatrix()
  }
  addEventListener('resize', resize), resize()

  const move = new THREE.Vector3()
  let last = performance.now()
  return {
    scene, camera, controls,
    /** From ``far`` (m) at the height ``z``: enough to show the robot with its arms up and some floor to
     * either side. */
    look({ z, far }) {
      controls.target.set(0.3, 0, z)
      controls.minDistance = (1.8 / 4.6) * far
      camera.position.copy(controls.target).add(new THREE.Vector3(1.9, -3.6, 1.75).setLength(far * Math.max(1.45 / camera.aspect, 1) ** 0.4))
      controls.update()
    },
    /** The camera glides after a point of the floor. */
    follow(x, y, on) {
      const now = performance.now(), k = on ? 1 - Math.exp(-(now - last) / 700) : 0
      last = now
      move.set(x - controls.target.x, y - controls.target.y, 0).multiplyScalar(k)
      controls.target.add(move), camera.position.add(move)
      key.target.position.set(x, y, 0.5), key.position.copy(key.target.position).add(from)
      floor.material.uniforms.centre.value.set(x, y)
    },
    render() { controls.update(), renderer.render(scene, camera) },
  }
}
