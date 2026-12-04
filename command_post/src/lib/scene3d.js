// three.js scene of the site, built live from the Writer's map tiles (local frame).
// Walls are extruded blocks, discovered floor is a flat surface, unknown space stays empty.
// Events stand on pins with an HTML information card. Driven by the Map3D React component.
//
// Axes: local x -> three.js x, local y -> three.js -z, up -> three.js y.

import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { CSS2DRenderer, CSS2DObject } from 'three/examples/jsm/renderers/CSS2DRenderer.js';
import { CELL, TILE, UNKNOWN, WALL, EVENT_TYPES, STATES } from './protocol.js';

const WALL_HEIGHT = 0.6;  // m, drawn height of an obstacle cell
const toScene = (x, y, h = 0) => new THREE.Vector3(x, h, -y);

export function createScene(container, { onSelect }) {
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(50, 1, 0.05, 500);
  camera.position.set(-6, 14, 10);

  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  container.append(renderer.domElement);

  const labels = new CSS2DRenderer();
  labels.domElement.className = 'labels3d';
  container.append(labels.domElement);

  const controls = new OrbitControls(camera, labels.domElement);
  controls.target.set(4, 0, -4);
  controls.enableDamping = true;
  controls.maxPolarAngle = Math.PI * 0.49;  // stay above the floor

  scene.add(new THREE.HemisphereLight(0xffffff, 0x445566, 1.6));
  const sun = new THREE.DirectionalLight(0xffffff, 1.4);
  sun.position.set(8, 20, 6);
  scene.add(sun);
  const grid = new THREE.GridHelper(80, 80, 0x8899aa, 0x8899aa);
  grid.material.opacity = 0.15;
  grid.material.transparent = true;
  scene.add(grid);

  const media = matchMedia('(prefers-color-scheme: dark)');
  const applyTheme = () => { scene.background = new THREE.Color(media.matches ? 0x11151c : 0xeef1f5); };
  applyTheme();
  media.addEventListener('change', applyTheme);

  // ---------- map tiles -> walls and floor ----------

  const wallGeometry = new THREE.BoxGeometry(CELL, WALL_HEIGHT, CELL).translate(0, WALL_HEIGHT / 2, 0);
  const floorGeometry = new THREE.BoxGeometry(CELL, 0.01, CELL);
  const wallMaterial = new THREE.MeshStandardMaterial({ color: 0x5b6b80, roughness: 0.8 });
  const floorMaterial = new THREE.MeshStandardMaterial({ color: 0xbfe3c9, roughness: 1 });
  let walls = null;
  let floor = null;
  const bounds = new THREE.Box3();

  function instances(mesh, geometry, material, xy) {
    const count = xy.length / 2;
    if (!mesh || mesh.instanceMatrix.count < count) {
      if (mesh) { scene.remove(mesh); mesh.dispose(); }
      mesh = new THREE.InstancedMesh(geometry, material, Math.max(1024, Math.ceil(count * 1.5)));
      scene.add(mesh);
    }
    const m = new THREE.Matrix4();
    for (let k = 0; k < count; k++) mesh.setMatrixAt(k, m.makeTranslation(xy[2 * k], 0, -xy[2 * k + 1]));
    mesh.count = count;
    mesh.instanceMatrix.needsUpdate = true;
    return mesh;
  }

  function rebuildMap(tiles) {
    const wallCells = [];
    const floorCells = [];
    bounds.makeEmpty();
    for (const t of tiles.values()) {
      for (let j = 0; j < TILE; j++) {
        for (let i = 0; i < TILE; i++) {
          const v = t.cells[j * TILE + i];
          if (v === UNKNOWN) continue;
          const x = (t.tx * TILE + i + 0.5) * CELL;
          const y = (t.ty * TILE + j + 0.5) * CELL;
          (v === WALL ? wallCells : floorCells).push(x, y);
          bounds.expandByPoint(toScene(x, y));
        }
      }
    }
    walls = instances(walls, wallGeometry, wallMaterial, wallCells);
    floor = instances(floor, floorGeometry, floorMaterial, floorCells);
    return wallCells.length / 2;
  }

  // ---------- PEB, Writer, beacons, events ----------

  function tag(html, cls) {
    const div = document.createElement('div');
    div.className = cls;
    div.innerHTML = html;
    return new CSS2DObject(div);
  }

  const peb = new THREE.Mesh(new THREE.BoxGeometry(0.25, 0.3, 0.25), new THREE.MeshStandardMaterial({ color: 0x1f6feb }));
  peb.position.copy(toScene(0, 0, 0.15));
  const pebTag = tag('PEB', 'tag3d peb');
  pebTag.position.set(0, 0.35, 0);
  peb.add(pebTag);
  scene.add(peb);

  const writer = new THREE.Group();
  const writerBody = new THREE.Mesh(new THREE.ConeGeometry(0.18, 0.45, 16), new THREE.MeshStandardMaterial({ color: 0xf59e0b }));
  writerBody.rotation.z = -Math.PI / 2;  // cone points along +x = robot forward
  writerBody.position.y = 0.2;
  const writerTag = tag('Writer', 'tag3d writer');
  writerTag.position.set(0, 0.55, 0);
  writer.add(writerBody, writerTag);
  writer.visible = false;
  scene.add(writer);

  const markers = new THREE.Group();
  scene.add(markers);
  let trail = null;

  function disposeTree(obj) {
    obj.traverse(o => {
      if (o.geometry) o.geometry.dispose();
      if (o.material) o.material.dispose();
      if (o.element) o.element.remove();
    });
  }

  function card(ev, age) {
    const type = EVENT_TYPES[ev.type];
    return `<div class="card-head" style="background:${type.color}">${type.letter} ${type.name}</div>` +
      `<div class="card-body">${STATES[ev.state]} · severity ${ev.value}<br>beacon #${ev.seq} · ${age}</div>`;
  }

  function setEvents(events, selected, ageOf) {
    for (const child of [...markers.children]) { disposeTree(child); markers.remove(child); }
    if (trail) { scene.remove(trail); trail.geometry.dispose(); trail.material.dispose(); trail = null; }

    const byWriter = new Map();
    for (const ev of events) {
      if (!Number.isFinite(ev.x)) continue;
      if (!byWriter.has(ev.writer)) byWriter.set(ev.writer, []);
      byWriter.get(ev.writer).push(ev);
      const color = new THREE.Color(EVENT_TYPES[ev.type]?.color ?? '#64748b');

      if (ev.type === 0) {  // connectivity beacon: box on the floor, light on top, its number
        const beacon = new THREE.Group();
        beacon.position.copy(toScene(ev.x, ev.y));
        const box = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.12, 0.16),
          new THREE.MeshStandardMaterial({ color: ev.lost ? 0x000000 : 0x111827 }));
        box.position.y = 0.06;
        const light = new THREE.Mesh(new THREE.SphereGeometry(0.06, 16, 12),
          new THREE.MeshStandardMaterial({ color: ev.lost ? 0x444444 : 0x22c55e,
            emissive: ev.lost ? 0x000000 : 0x22c55e, emissiveIntensity: 0.9 }));
        light.position.y = 0.16;
        const ring = new THREE.Mesh(new THREE.RingGeometry(0.16, 0.22, 32),
          new THREE.MeshBasicMaterial({ color: ev.lost ? 0x000000 : 0x22c55e, side: THREE.DoubleSide,
            transparent: true, opacity: 0.8 }));
        ring.rotation.x = -Math.PI / 2;
        ring.position.y = 0.02;
        ring.userData.pulse = !ev.lost;
        const label = tag(`B${ev.seq}${ev.lost ? ' lost' : ''}`, `tag3d beacon${ev.lost ? ' lost' : ''}`);
        label.position.set(0, 0.45, 0);
        beacon.add(box, light, ring, label);
        markers.add(beacon);
        continue;
      }
      const pin = new THREE.Group();
      pin.position.copy(toScene(ev.x, ev.y));
      const material = new THREE.MeshStandardMaterial({
        color, emissive: color, emissiveIntensity: ev.state === 0 ? 0.6 : 0.1,
        transparent: ev.state === 2, opacity: ev.state === 2 ? 0.4 : 1,
      });
      const stick = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, 0.9, 8), material);
      stick.position.y = 0.45;
      const ball = new THREE.Mesh(new THREE.SphereGeometry(0.14, 20, 16), material.clone());
      ball.position.y = 0.95;
      const ring = new THREE.Mesh(new THREE.RingGeometry(0.2, 0.28, 32),
        new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide, transparent: true, opacity: 0.8 }));
      ring.rotation.x = -Math.PI / 2;
      ring.position.y = 0.02;
      ring.userData.pulse = ev.state === 0;
      pin.add(stick, ball, ring);

      const info = tag(card(ev, ageOf(ev)), `card3d s${ev.state}${ev.key === selected ? ' selected' : ''}`);
      info.position.set(0, 1.3, 0);
      info.element.addEventListener('pointerdown', e => { e.stopPropagation(); onSelect(ev.key); });
      info.userData.event = ev;
      pin.add(info);
      markers.add(pin);
    }

    const points = [];
    for (const frames of byWriter.values()) {
      frames.sort((a, b) => a.seq - b.seq);
      let previous = toScene(0, 0, 0.05);
      for (const f of frames) {
        const p = toScene(f.x, f.y, 0.05);
        points.push(previous, p);
        previous = p;
      }
    }
    if (points.length) {
      trail = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(points),
        new THREE.LineDashedMaterial({ color: 0x1f6feb, dashSize: 0.15, gapSize: 0.1 }));
      trail.computeLineDistances();
      scene.add(trail);
    }
  }

  // Refresh only the age line of each card (called every second)
  function refreshCards(ageOf) {
    for (const pin of markers.children) {
      for (const part of pin.children) {
        if (part.userData.event) part.element.innerHTML = card(part.userData.event, ageOf(part.userData.event));
      }
    }
  }

  function setPose(pose) {
    if (!pose) { writer.visible = false; return; }
    writer.visible = true;
    writer.position.copy(toScene(pose.x, pose.y));
    writer.rotation.y = (pose.yaw_deg || 0) * Math.PI / 180;
  }

  function focus(x, y) {
    const target = toScene(x, y);
    const offset = camera.position.clone().sub(controls.target);
    controls.target.copy(target);
    camera.position.copy(target).add(offset);
  }

  function fit() {
    if (bounds.isEmpty()) return;
    const center = bounds.getCenter(new THREE.Vector3());
    const size = bounds.getSize(new THREE.Vector3());
    const span = Math.max(size.x, size.z, 4);
    const aspect = Math.max(camera.aspect, 0.5);
    const distance = span / Math.min(aspect, 1.4);
    controls.target.copy(center);
    camera.position.set(center.x - distance * 0.3, distance * 1.05, center.z + distance * 0.7);
  }

  // ---------- render loop ----------

  function resize() {
    const w = container.clientWidth;
    const h = container.clientHeight;
    if (!w || !h) return;
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h);
    labels.setSize(w, h);
  }
  const observer = new ResizeObserver(resize);
  observer.observe(container);

  renderer.setAnimationLoop(time => {
    const pulse = 1 + 0.35 * Math.sin(time / 250);
    for (const pin of markers.children) {
      for (const part of pin.children) if (part.userData.pulse) part.scale.setScalar(pulse);
    }
    controls.update();
    renderer.render(scene, camera);
    labels.render(scene, camera);
  });

  return {
    rebuildMap, setEvents, refreshCards, setPose, focus, fit,
    dispose() {
      renderer.setAnimationLoop(null);
      observer.disconnect();
      media.removeEventListener('change', applyTheme);
      disposeTree(scene);
      controls.dispose();
      renderer.dispose();
      renderer.domElement.remove();
      labels.domElement.remove();
    },
  };
}
