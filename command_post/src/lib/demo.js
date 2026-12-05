// Demo source: plays PEB-Outside without a broker, following the report's process. A hidden floor
// plan (corridors, rooms, doors) is discovered by a simulated LiDAR as the Writer drives, and sent
// as MAP_TILE / POSE / event messages in exactly the format of MQTT_PROTOCOL.md. The Writer waits
// for the "Explore" order; Executors answer dispatch orders by taking then finishing the event.

import { CELL, TILE, UNKNOWN, FREE, WALL, MISSION, encodeTile, localToGps } from './protocol.js';

const PEB = { lat: 36.84325, lon: 10.19705, fix: true, psi_deg: 30.0, inside_ok: true };

// Scenarios. Each: free space of the hidden site (local frame, m: [xmin, xmax, ymin, ymax]), obstacles
// cut out of it, the Writer's route [x, y, drop] (drop: a beacon is dropped there), the events
// (beacon seq -> [type, severity]), and the beacon that later goes silent (null: none).
const SCENARIOS = {
  // Generic damaged building: corridors, rooms, doors
  building: {
    free: [
      [-1.0, 9.0, -0.8, 0.8], [7.2, 8.8, -0.8, 4.8], [7.2, 12.8, 3.2, 4.8], [11.2, 12.8, 3.2, 9.8],
      [2.2, 12.8, 8.2, 9.8], [2.2, 3.8, 8.2, 14.8], [2.2, 14.8, 13.2, 14.8],
      [1.0, 6.0, 1.6, 6.6], [3.5, 4.5, 0.7, 1.7], [13.6, 17.0, 2.0, 7.0], [12.7, 13.7, 5.0, 6.0],
      [5.0, 10.0, 10.6, 12.6], [6.0, 7.0, 9.7, 10.7],
    ],
    obstacles: [],
    route: [[4, 0, 1], [8, 0, 1], [8, 4, 1], [12, 4, 1], [12, 9, 1], [7, 9, 1], [3, 9, 1], [3, 14, 1], [9, 14, 1], [14, 14, 1]],
    events: { 2: [1, 140], 4: [3, 230], 6: [2, 200], 8: [4, 255], 10: [3, 180] },
    silent: 5, speed: 0.7, lidar: 4.5,
  },
  // The FabLab test room of our demonstration circuit (layout drawn from our video of the circuit):
  // open-plan room, central desk island, desks along the mural wall, bean-bag lounge, cabinets.
  // The Writer starts at the entrance (0, 0) facing inside and drives the loop back to the PEB.
  fablab: {
    free: [[-1.0, 15.0, -1.2, 9.0]],
    obstacles: [
      [3.0, 10.5, 1.6, 3.2],                                                // central desk island
      [4.0, 11.0, 7.6, 9.0],                                                // desks along the mural wall
      [13.0, 13.8, 6.4, 7.2], [14.0, 14.8, 7.2, 8.0], [13.2, 14.0, 8.1, 8.9], // bean-bag lounge
      [-1.0, 0.6, 6.5, 9.0],                                                // cabinets
      [11.5, 13.0, -1.2, -0.3],                                             // reception desk
      [14.4, 15.0, 1.5, 4.0],                                               // bookshelf
      [5.0, 5.5, 3.3, 3.8], [8.0, 8.5, 1.0, 1.5], [7.0, 7.5, 7.0, 7.5],    // chairs
      [11.6, 12.0, 4.6, 5.0],                                               // pillar
    ],
    route: [[2.5, 0, 0], [5, 0, 1], [7.5, 0, 0], [10, 0, 0], [12.5, 0.6, 0], [13.3, 2.5, 0], [13.3, 5.0, 1],
            [11, 5.4, 0], [8.5, 5.4, 1], [6, 5.4, 0], [3.5, 5.4, 0], [1.5, 5.0, 0], [1.5, 2.5, 1], [0.5, 0.6, 0], [0, 0, 0]],
    events: { 2: [3, 230], 3: [2, 200], 4: [4, 255] },   // victim alive, fire, unresponsive; 4 beacons = the magazine
    silent: null, speed: 0.6, lidar: 6.0,
    mirror: true,   // drawn with the room on the left; at the real entrance the room is on the robot's RIGHT (-y)
  },
};

// mirror a scenario across the robot's starting line (y -> -y)
function mirrored(sc) {
  if (!sc.mirror) return sc;
  const rect = ([x0, x1, y0, y1]) => [x0, x1, -y1, -y0];
  return { ...sc, free: sc.free.map(rect), obstacles: sc.obstacles.map(rect),
           route: sc.route.map(([x, y, d]) => [x, -y, d]) };
}

const ORIGIN = -12.8;      // grid starts at a tile boundary (0.8 m tiles); room for sites on either side
const SIZE = 640;          // cells per side (32 m)

export function startDemo(handle, log, name = 'building') {
  const SC = mirrored(SCENARIOS[name] || SCENARIOS.building);
  const { route: ROUTE, events: EVENTS_AT, silent: SILENT_BEACON, speed: SPEED, lidar: LIDAR_RANGE } = SC;
  const truth = new Uint8Array(SIZE * SIZE);   // 1 = free in the hidden building
  const known = new Uint8Array(SIZE * SIZE);   // UNKNOWN / FREE / WALL as discovered
  const versions = new Map();
  const dirty = new Set();
  const paint = (rects, v) => {
    for (const [x0, x1, y0, y1] of rects) {
      for (let j = Math.floor((y0 - ORIGIN) / CELL); j < Math.ceil((y1 - ORIGIN) / CELL); j++) {
        for (let i = Math.floor((x0 - ORIGIN) / CELL); i < Math.ceil((x1 - ORIGIN) / CELL); i++) truth[j * SIZE + i] = v;
      }
    }
  };
  paint(SC.free, 1);
  paint(SC.obstacles, 0);
  let seq = 0;

  const timers = [];
  const frames = [];
  const batteries = { 0x01: 96, 0x80: 100, 0x81: 99 };
  const pose = { x: 0, y: 0, yaw: 0 };
  let exploreStart = null;
  let target = 0;
  let msgId = 0;

  const every = (ms, fn) => timers.push(setInterval(fn, ms));
  const later = (ms, fn) => timers.push(setTimeout(fn, ms));
  const tS = () => Math.round((Date.now() - exploreStart) / 1000);

  function scan() {
    const ci = Math.floor((pose.x - ORIGIN) / CELL);
    const cj = Math.floor((pose.y - ORIGIN) / CELL);
    for (let r = 0; r < 240; r++) {
      const a = (r / 240) * 2 * Math.PI;
      const dx = Math.cos(a), dy = Math.sin(a);
      for (let s = 0; s * CELL < LIDAR_RANGE; s++) {
        const i = Math.floor(ci + dx * s), j = Math.floor(cj + dy * s);
        if (i < 0 || j < 0 || i >= SIZE || j >= SIZE) break;
        const k = j * SIZE + i;
        const value = truth[k] ? FREE : WALL;
        if (known[k] !== value) {
          known[k] = value;
          dirty.add(`${Math.floor(i / TILE)},${Math.floor(j / TILE)}`);
        }
        if (value === WALL) break;
      }
    }
  }

  // Send changed tiles, nearest first, a few per tick (the real Writer budget is ~5 per second)
  function sendTiles(max) {
    const near = [...dirty].map(id => id.split(',').map(Number))
      .sort((a, b) => Math.hypot(a[0] * TILE * CELL + ORIGIN - pose.x, a[1] * TILE * CELL + ORIGIN - pose.y)
        - Math.hypot(b[0] * TILE * CELL + ORIGIN - pose.x, b[1] * TILE * CELL + ORIGIN - pose.y))
      .slice(0, max);
    for (const [gi, gj] of near) {
      dirty.delete(`${gi},${gj}`);
      const cells = new Uint8Array(TILE * TILE);
      for (let j = 0; j < TILE; j++) {
        for (let i = 0; i < TILE; i++) cells[j * TILE + i] = known[(gj * TILE + j) * SIZE + gi * TILE + i];
      }
      const tx = gi + ORIGIN / (TILE * CELL), ty = gj + ORIGIN / (TILE * CELL);
      const ver = ((versions.get(`${tx},${ty}`) ?? -1) + 1) & 255;
      versions.set(`${tx},${ty}`, ver);
      handle('map', { writer: 1, tx, ty, ver, cells: encodeTile(cells) });
    }
  }

  function dropBeacon() {
    seq += 1;
    const [type, value] = EVENTS_AT[seq] || [0, 0];
    const frame = { writer: 1, msg_id: ++msgId, seq, type, value, state: 0, t_s: tS(), x: pose.x, y: pose.y };
    [frame.lat, frame.lon] = localToGps(pose.x, pose.y, PEB);  // PEB-Outside converts to GPS (report §8)
    frames.push(frame);
    handle('event', { ...frame });
  }

  function step(dt) {
    if (!exploreStart || target >= ROUTE.length) return;
    const [gx, gy, drop = 1] = ROUTE[target];
    const dx = gx - pose.x, dy = gy - pose.y;
    const dist = Math.hypot(dx, dy);
    pose.yaw = Math.atan2(dy, dx);
    if (dist <= SPEED * dt) {
      pose.x = gx;
      pose.y = gy;
      target += 1;
      if (drop) dropBeacon();
      if (target === ROUTE.length) log('DEMO: exploration finished');
    } else {
      pose.x += dx / dist * SPEED * dt;
      pose.y += dy / dist * SPEED * dt;
    }
  }

  handle('online', 'online');
  handle('peb', PEB);
  scan();       // what the Writer sees from the entrance before it starts
  sendTiles(1000);
  handle('pose', { writer: 1, x: 0, y: 0, yaw_deg: 0, t_s: 0 });

  every(250, () => {
    if (!exploreStart) return;
    step(0.25);
    scan();
    sendTiles(6);
    handle('pose', { writer: 1, x: pose.x, y: pose.y, yaw_deg: pose.yaw * 180 / Math.PI, t_s: tS() });
  });

  every(5000, () => {  // heartbeats with battery (every 10 s on the real robots)
    for (const id of [0x01, 0x80, 0x81]) {
      batteries[id] = Math.max(5, batteries[id] - (id === 1 && exploreStart ? 0.4 : 0.05));
      handle('status', { kind: 'heartbeat', robot: id, battery: Math.round(batteries[id]) });
    }
  });

  every(20000, () => {  // beacons reflood their frame (every ~60 s on the real beacons)
    for (const frame of frames) {
      const silent = SILENT_BEACON !== null && frame.seq === SILENT_BEACON && Date.now() - exploreStart > 60000;
      if (!silent) handle('event', { ...frame });
    }
  });

  later(1200, () => log('DEMO: press "Explore" on the Writer to send its GO_TRIGGER'));

  return {
    stop() {
      timers.forEach(t => { clearInterval(t); clearTimeout(t); });
    },
    onOrder(order) {
      if (order.target === 1 && order.mission_code === MISSION.EXPLORE && !exploreStart) {
        exploreStart = Date.now();
        return;
      }
      if (!order.event) return;
      const frame = frames.find(f => f.writer === order.event.writer && f.msg_id === order.event.msg_id);
      if (!frame || frame.state !== 0) return;
      // The Executor takes the event at the PEB briefing, then reaches it along the beacon trail
      later(3000, () => { frame.state = 1; handle('event', { ...frame }); });
      later(3000 + 1500 * frame.seq, () => { frame.state = 2; handle('event', { ...frame }); });
    },
  };
}
