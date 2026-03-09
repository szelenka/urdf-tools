#!/usr/bin/env python3
"""
Manual joint control for fusion2urdf exports.

Opens a single browser window with a 3D viewer (Three.js) and
a slider panel for manually positioning each joint.

The Python server handles forward kinematics via yourdfpy and
serves the mesh geometry. No dependencies beyond yourdfpy/trimesh.

Controls:
  - Sliders to set each joint angle (degrees)
  - "Center All" / "Zero All" buttons
  - Mouse left-drag to orbit, right-drag to pan, scroll to zoom
  - Ctrl+click on the 3D view to close the server

Usage:
  manual_joints.py <description_dir>

Examples:
  manual_joints.py ~/Downloads/fusion2urdf_description
"""

import sys
import json
import argparse
import threading
import webbrowser
import numpy as np
from http.server import HTTPServer, BaseHTTPRequestHandler
from validate_urdf import xacro_to_urdf

# Shared state between server thread and main
_robot = None
_mesh_cache = {}  # idx -> GLB bytes
_info = {}  # sent to browser on load
_lock = threading.Lock()
_server = None

COLORS = [
    [0.71, 0.71, 0.75],
    [0.86, 0.24, 0.24],
    [0.24, 0.63, 0.24],
    [0.24, 0.39, 0.86],
    [0.86, 0.71, 0.16],
    [0.71, 0.24, 0.86],
    [0.24, 0.78, 0.78],
    [0.86, 0.47, 0.24],
]


def _get_transforms():
    """Return current world transforms for each geometry node."""
    transforms = {}
    for node in _robot.scene.graph.nodes_geometry:
        T, geom_name = _robot.scene.graph.get(node)
        transforms[node] = T.tolist()
    return transforms


class _Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == '/':
            self._respond(200, 'text/html', _HTML.encode())
        elif self.path == '/api/info':
            self._respond(200, 'application/json', json.dumps(_info).encode())
        elif self.path.startswith('/api/mesh/'):
            idx = self.path.split('/')[-1]
            if idx in _mesh_cache:
                self._respond(200, 'model/gltf-binary', _mesh_cache[idx])
            else:
                self._respond(404, 'text/plain', b'not found')
        else:
            self._respond(404, 'text/plain', b'not found')

    def do_POST(self):
        if self.path == '/api/cfg':
            length = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(length)
            vals = json.loads(body)
            with _lock:
                cfg = np.array(vals, dtype=float)
                _robot.update_cfg(cfg)
                transforms = _get_transforms()
            self._respond(200, 'application/json', json.dumps(transforms).encode())
        elif self.path == '/api/shutdown':
            self._respond(200, 'text/plain', b'bye')
            threading.Thread(target=_server.shutdown, daemon=True).start()
        else:
            self._respond(404, 'text/plain', b'not found')

    def _respond(self, code, content_type, body):
        self.send_response(code)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, format, *args):
        pass


_HTML = """<!DOCTYPE html>
<html><head>
<meta charset="utf-8">
<title>Manual Joint Control</title>
<style>
  * { margin: 0; padding: 0; box-sizing: border-box; }
  body { display: flex; height: 100vh; overflow: hidden; font-family: monospace; background: #1a1a1a; color: #ddd; }
  #sidebar {
    width: 320px; min-width: 320px; background: #222; padding: 12px;
    overflow-y: auto; border-right: 1px solid #333;
    display: flex; flex-direction: column;
  }
  #sidebar h2 { font-size: 15px; color: #fff; margin-bottom: 8px; }
  .buttons { margin-bottom: 12px; display: flex; gap: 6px; }
  .buttons button {
    background: #333; color: #ddd; border: 1px solid #555; padding: 6px 12px;
    cursor: pointer; font-family: monospace; font-size: 12px; border-radius: 3px;
    flex: 1;
  }
  .buttons button:hover { background: #444; }
  .joint { margin-bottom: 10px; }
  .joint label { display: block; font-size: 12px; color: #aaa; margin-bottom: 2px; }
  .joint .slider-row { display: flex; align-items: center; gap: 6px; }
  .joint input[type=range] { flex: 1; accent-color: #4a9eff; height: 18px; }
  .joint .val { width: 55px; text-align: right; color: #4a9eff; font-size: 12px; flex-shrink: 0; }
  .joint .range { color: #666; font-size: 10px; }
  #viewer { flex: 1; position: relative; }
  canvas { display: block; width: 100%; height: 100%; }
  #status { position: absolute; bottom: 8px; right: 12px; color: #555; font-size: 11px; font-family: monospace; }
  .color-dot {
    display: inline-block; width: 10px; height: 10px; border-radius: 50%;
    margin-right: 5px; vertical-align: middle;
  }
</style>
</head><body>
<div id="sidebar">
  <h2>Joint Controls</h2>
  <div class="buttons">
    <button onclick="zeroAll()">Zero All</button>
    <button onclick="centerAll()">Center All</button>
  </div>
  <div id="joints"></div>
</div>
<div id="viewer">
  <canvas id="canvas"></canvas>
  <div id="status">Loading...</div>
</div>

<script type="importmap">
{
  "imports": {
    "three": "https://unpkg.com/three@0.170.0/build/three.module.js",
    "three/addons/": "https://unpkg.com/three@0.170.0/examples/jsm/"
  }
}
</script>
<script type="module">
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

let scene, camera, renderer, controls;
const meshObjects = {};  // node name -> THREE.Mesh
let info = null;
let pendingUpdate = false;
let cfgRad = [];

async function init() {
  // Fetch robot info
  const resp = await fetch('/api/info');
  info = await resp.json();

  cfgRad = new Array(info.joints.length).fill(0);

  // Build slider UI
  buildSliders();

  // Setup Three.js
  const canvas = document.getElementById('canvas');
  renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  renderer.setClearColor(0x2a2a2a);
  renderer.outputColorSpace = THREE.SRGBColorSpace;

  scene = new THREE.Scene();

  // Lights
  const ambient = new THREE.AmbientLight(0xffffff, 0.5);
  scene.add(ambient);
  const dir1 = new THREE.DirectionalLight(0xffffff, 0.8);
  dir1.position.set(1, 2, 3);
  scene.add(dir1);
  const dir2 = new THREE.DirectionalLight(0xffffff, 0.3);
  dir2.position.set(-2, -1, -1);
  scene.add(dir2);

  // Camera
  camera = new THREE.PerspectiveCamera(50, 1, 0.001, 100);

  // Controls
  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.1;

  // Load meshes
  const loader = new GLTFLoader();
  const loadPromises = info.meshes.map((m, i) => {
    return new Promise((resolve) => {
      loader.load('/api/mesh/' + m.id, (gltf) => {
        gltf.scene.traverse((child) => {
          if (child.isMesh) {
            const color = info.meshes[i].color;
            child.material = new THREE.MeshPhongMaterial({
              color: new THREE.Color(color[0], color[1], color[2]),
              flatShading: false,
              shininess: 30,
            });
          }
        });
        scene.add(gltf.scene);
        meshObjects[m.node] = gltf.scene;
        resolve();
      });
    });
  });

  await Promise.all(loadPromises);

  // Apply initial transforms
  applyTransforms(info.initial_transforms);

  // Fit camera
  fitCamera();

  // Handle resize
  onResize();
  window.addEventListener('resize', onResize);

  document.getElementById('status').textContent =
    info.meshes.length + ' meshes | ' + info.joints.length + ' joints';

  // Start render loop
  animate();
}

function fitCamera() {
  const box = new THREE.Box3();
  for (const obj of Object.values(meshObjects)) {
    box.expandByObject(obj);
  }
  const center = box.getCenter(new THREE.Vector3());
  const size = box.getSize(new THREE.Vector3());
  const maxDim = Math.max(size.x, size.y, size.z);
  const dist = maxDim * 2.0;

  camera.position.set(center.x + dist * 0.5, center.y + dist * 0.7, center.z + dist * 0.5);
  controls.target.copy(center);
  controls.update();
}

function applyTransforms(transforms) {
  for (const [node, mat] of Object.entries(transforms)) {
    const obj = meshObjects[node];
    if (!obj) continue;
    const m = new THREE.Matrix4();
    m.set(
      mat[0][0], mat[0][1], mat[0][2], mat[0][3],
      mat[1][0], mat[1][1], mat[1][2], mat[1][3],
      mat[2][0], mat[2][1], mat[2][2], mat[2][3],
      mat[3][0], mat[3][1], mat[3][2], mat[3][3]
    );
    obj.matrix.copy(m);
    obj.matrixAutoUpdate = false;
    obj.matrixWorldNeedsUpdate = true;
  }
}

function buildSliders() {
  const container = document.getElementById('joints');
  info.joints.forEach((j, i) => {
    const lowerDeg = j.lower * 57.2958;
    const upperDeg = j.upper * 57.2958;
    const colorHex = `rgb(${Math.round(j.link_color[0]*255)},${Math.round(j.link_color[1]*255)},${Math.round(j.link_color[2]*255)})`;

    const div = document.createElement('div');
    div.className = 'joint';
    div.innerHTML = `
      <label><span class="color-dot" style="background:${colorHex}"></span>${j.name} <span class="range">[${lowerDeg.toFixed(1)}, ${upperDeg.toFixed(1)}]</span></label>
      <div class="slider-row">
        <span class="val" id="val_${i}">0.0&deg;</span>
        <input type="range" id="s_${i}" min="${lowerDeg.toFixed(2)}" max="${upperDeg.toFixed(2)}"
               value="0" step="0.1">
      </div>
    `;
    container.appendChild(div);

    const slider = div.querySelector('input');
    slider.addEventListener('input', () => {
      const deg = parseFloat(slider.value);
      document.getElementById('val_' + i).textContent = deg.toFixed(1) + '\\u00B0';
      cfgRad[i] = deg / 57.2958;
      scheduleUpdate();
    });
  });
}

function scheduleUpdate() {
  if (pendingUpdate) return;
  pendingUpdate = true;
  requestAnimationFrame(sendConfig);
}

async function sendConfig() {
  pendingUpdate = false;
  try {
    const resp = await fetch('/api/cfg', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(cfgRad),
    });
    const transforms = await resp.json();
    applyTransforms(transforms);
  } catch (e) {
    document.getElementById('status').textContent = 'Connection lost';
  }
}

function onResize() {
  const viewer = document.getElementById('viewer');
  const w = viewer.clientWidth;
  const h = viewer.clientHeight;
  renderer.setSize(w, h);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}

function animate() {
  requestAnimationFrame(animate);
  controls.update();
  renderer.render(scene, camera);
}

// Global button handlers
window.zeroAll = function() {
  info.joints.forEach((j, i) => {
    document.getElementById('s_' + i).value = 0;
    document.getElementById('val_' + i).textContent = '0.0\\u00B0';
    cfgRad[i] = 0;
  });
  scheduleUpdate();
};

window.centerAll = function() {
  info.joints.forEach((j, i) => {
    const midDeg = (j.lower + j.upper) / 2.0 * 57.2958;
    document.getElementById('s_' + i).value = midDeg;
    document.getElementById('val_' + i).textContent = midDeg.toFixed(1) + '\\u00B0';
    cfgRad[i] = (j.lower + j.upper) / 2.0;
  });
  scheduleUpdate();
};

init();
</script>
</body></html>
"""


def manual_joints(description_dir):
    global _robot, _info, _server

    tmp_path = xacro_to_urdf(description_dir)
    print(f"Loading URDF: {tmp_path}")

    try:
        import yourdfpy
    except ImportError:
        print("Error: yourdfpy not installed. Run:")
        print("  pip install yourdfpy")
        sys.exit(1)

    _robot = yourdfpy.URDF.load(
        tmp_path,
        build_collision_scene_graph=False,
        load_collision_meshes=False,
    )

    print(f"Robot: {_robot.robot.name}")
    print(f"Links: {len(_robot.robot.links)}")
    print(f"Joints: {len(_robot.robot.joints)}")
    print()

    actuated = _robot.actuated_joint_names
    if not actuated:
        print("No actuated joints found (all joints are fixed).")
        print("Showing static model.")
        _robot.show(collision_geometry=False)
        return

    # Build joint info
    joints_info = []
    print("Actuated joints:")
    for i, name in enumerate(actuated):
        j = next(j for j in _robot.robot.joints if j.name == name)
        lower = j.limit.lower if j.limit else -3.14159
        upper = j.limit.upper if j.limit else 3.14159
        print(f"  [{i+1}] {name} ({j.type}): [{lower:.3f}, {upper:.3f}] rad "
              f"({lower*57.2958:.1f} to {upper*57.2958:.1f} deg)")
        joints_info.append({
            'name': name,
            'type': j.type,
            'lower': lower,
            'upper': upper,
            'link_color': COLORS[i % len(COLORS)],
        })

    # Build mesh info and cache GLB data
    meshes_info = []
    node_names = list(_robot.scene.graph.nodes_geometry)

    for idx, node in enumerate(node_names):
        T, geom_name = _robot.scene.graph.get(node)
        geom = _robot.scene.geometry[geom_name]
        glb_data = geom.export(file_type='glb')
        _mesh_cache[str(idx)] = glb_data
        color = COLORS[idx % len(COLORS)]
        meshes_info.append({
            'id': str(idx),
            'node': node,
            'geom': geom_name,
            'color': color,
        })

    # Get initial transforms
    initial_transforms = _get_transforms()

    _info = {
        'name': _robot.robot.name,
        'joints': joints_info,
        'meshes': meshes_info,
        'initial_transforms': initial_transforms,
    }

    # Start server
    _server = HTTPServer(('127.0.0.1', 0), _Handler)
    port = _server.server_address[1]

    url = f"http://127.0.0.1:{port}"
    print()
    print(f"Opening: {url}")
    print("Press Ctrl+C to stop.")
    print()
    webbrowser.open(url)

    try:
        _server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down.")
        _server.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Manual joint control for URDF models')
    parser.add_argument('description_dir', help='Path to the _description package directory')
    args = parser.parse_args()
    manual_joints(args.description_dir)
