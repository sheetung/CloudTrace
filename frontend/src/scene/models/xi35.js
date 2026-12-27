import * as THREE from 'three'
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js'

// The STL files share an assembly origin and use millimetres.
const MOTOR_OFFSET = 53.5
const MODEL_SCALE = 2.8
const PROP_SPIN_RATE = 24

// Balance direct light and shadow detail locally, without relighting other displays.
const finish = (color, emissiveIntensity, roughness = 0.42) =>
  new THREE.MeshStandardMaterial({
    color: new THREE.Color(color).multiplyScalar(3),
    emissive: color, emissiveIntensity, roughness, metalness: 0.08
  })

export function createXi35Model({ basePath = '/models/xi35/' } = {}) {
  const root = new THREE.Group()
  root.scale.setScalar(MODEL_SCALE / 1000)
  root.userData = { type: 'uav', visualModel: 'xi35-mesh', modelSource: 'xi35-frame' }

  const loader = new STLLoader()
  const rotors = []
  const motor = finish(0x829ab5, 0.1, 0.3)
  const front = finish(0x18e6ef, 0.56)
  const rear = finish(0xff655c, 0.56)

  const load = (file, assemble) => {
    loader.load(basePath + file, geometry => {
      geometry.computeVertexNormals()
      assemble(geometry)
    }, undefined, error => console.warn(`Failed to load XI35 part ${file}`, error))
  }

  load('frame.stl', geometry => root.add(new THREE.Mesh(geometry, finish(0xf0f6ff, 0.29))))
  load('guards.stl', geometry => root.add(new THREE.Mesh(geometry, finish(0x84a4c8, 0.15))))

  // Reuse the same motor at all four hubs and one blade mesh per diagonal.
  const d = MOTOR_OFFSET
  load('motor_fr.stl', geometry => {
    geometry.translate(d, d, 0)
    for (const x of [-d, d]) {
      for (const y of [-d, d]) {
        const mesh = new THREE.Mesh(geometry, motor)
        mesh.position.set(x, y, 0)
        root.add(mesh)
      }
    }
  })

  const addDiagonal = (file, direction) => {
    load(file, geometry => {
      // Move the source hub to the origin so spin stays concentric with the motor.
      geometry.translate(d, d * direction, 0)
      for (const x of [-d, d]) {
        const mesh = new THREE.Mesh(geometry, x > 0 ? front : rear)
        mesh.position.set(x, x * direction, 0)
        rotors.push({ mesh, direction })
        root.add(mesh)
      }
    })
  }
  addDiagonal('prop_fr.stl', 1)
  addDiagonal('prop_fl.stl', -1)

  return {
    root,
    update(deltaMilliseconds) {
      if (!root.visible) return
      const angle = PROP_SPIN_RATE * Math.min(deltaMilliseconds, 100) / 1000
      for (const { mesh, direction } of rotors) mesh.rotation.z += direction * angle
    }
  }
}
