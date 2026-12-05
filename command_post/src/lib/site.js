// Everything the Command Post knows about the site, fed by PEB-Outside messages (MQTT or the demo).
// Plain JavaScript store: React components read it through useSite() (src/lib/useSite.js).

import mqtt from 'mqtt';
import {
  EVENT_TYPES, STATES, MISSION, MISSION_NAMES, isIncident, decodeTile, gpsToLocal, localToGps,
} from './protocol.js';
import { FT, ST, decodeFrame, chainPositions, encodeGoTrigger } from './frames.js';
import { startDemo } from './demo.js';

// Robot ids of docs/protocol/frame-format.md: Writers 0x01-0x7F, Executors 0x80-0xFE
const ROBOTS = [
  { id: 0x01, kind: 'writer', name: 'Writer' },
  { id: 0x80, kind: 'executor', name: 'Executor 1' },
  { id: 0x81, kind: 'executor', name: 'Executor 2' },
];
const BEACON_LOST_S = 180;  // frames are reflooded every ~60 s (report §11)
const ROBOT_SILENT_S = 30;  // heartbeats every 10 s

function load(key, fallback) {
  try { return JSON.parse(localStorage.getItem(key)) ?? fallback; } catch { return fallback; }
}
function save(key, value) {
  try { localStorage.setItem(key, JSON.stringify(value)); } catch { /* storage unavailable */ }
}

export class Site {
  constructor() {
    this.listeners = new Set();
    this.version = 0;
    this.settings = { url: '', username: '', password: '', prefix: 'livingmap/e1', psi_deg: 0, ...load('settings', {}) };
    // the topic prefix was livingmap/peb1 before the PEB firmware's livingmap/<entrance>
    if (this.settings.prefix === 'livingmap/peb1') this.settings.prefix = 'livingmap/e1';
    this.client = null;
    this.demo = null;
    this.connectedSince = null;
    this.logLines = [];
    this.reset();
    setInterval(() => this.checkTimeouts(), 1000);
    if (this.settings.url) this.connect();
  }

  reset() {
    this.peb = null;
    this.pebOnline = null;
    this.events = new Map();     // "writer:msg_id" -> event
    this.robots = new Map(ROBOTS.map(r => [r.id, { ...r, battery: null, lastSeen: null, down: false, mission: null }]));
    this.alerts = [];
    this.dispatchQueue = [];     // event keys waiting for the operator's OK
    this.selected = null;
    this.tiles = new Map();      // "writer:tx:ty" -> {tx, ty, ver, cells}
    this.pose = null;            // Writer pose in the local frame
    this.mapVersion = 0;         // bumped when tiles or the pose change (3D view)
    this.eventsVersion = 0;      // bumped when events or the selection change
    this.writerStart = load('writerStart', {});
    this.chains = new Map();     // writer -> Map seq -> primitives (raw frames from PEB-Outside)
  }

  // ---------- store plumbing ----------

  subscribe = fn => {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  };
  getVersion = () => this.version;

  emit() {
    this.version += 1;
    for (const fn of this.listeners) fn();
  }

  log(text) {
    this.logLines.unshift(`${new Date().toLocaleTimeString()}  ${text}`);
    this.logLines.length = Math.min(this.logLines.length, 200);
  }

  alert(text, detail) {
    this.alerts.unshift({ text, detail, time: Date.now() });
    this.log(`ALERT ${text}`);
  }

  // ---------- incoming messages ----------

  handle = (kind, msg) => {
    if (kind === 'peb') this.onPeb(msg);
    else if (kind === 'online') this.onOnline(msg);
    else if (kind === 'event') this.onEvent(msg);
    else if (kind === 'map') this.onTile(msg);
    else if (kind === 'pose') this.onPose(msg);
    else if (kind === 'status') (typeof msg === 'string' ? this.onPebStatus(msg) : this.onStatus(msg));
    else if (kind === 'up') this.onRawFrame(msg);
    else if (kind === 'gps') this.onGps(msg);
    else return;
    this.emit();
  };

  // ---------- raw frames from PEB-Outside (firmware/peb/src/outside): <prefix>/up ----------

  onRawFrame(bytes) {
    const f = decodeFrame(bytes);
    if (!f) return;
    if (f.type === FT.EVENT_BEACON) this.onEventBeacon(f);
    else if (f.type === FT.MAP_TILE) this.onTile({ writer: f.origin, tx: f.tx, ty: f.ty, ver: f.ver, cells: f.cells });
    else if (f.type === FT.POSE) this.onPose({ writer: f.origin, x: f.x, y: f.y, yaw_deg: f.yaw_deg, t_s: f.t_s });
    else if (f.type === FT.STATUS_UPDATE) this.onStatusFrame(f);
  }

  onEventBeacon(f) {
    let chain = this.chains.get(f.origin);
    if (!chain) this.chains.set(f.origin, chain = new Map());
    const isNew = !chain.has(f.seq);
    chain.set(f.seq, f.prims);
    const positions = chainPositions(chain);
    const place = (msg, seq) => {
      [msg.x, msg.y] = positions.get(seq);
      if (this.peb && Number.isFinite(this.peb.lat)) [msg.lat, msg.lon] = localToGps(msg.x, msg.y, this.peb);
    };
    if (isNew) {  // a beacon that arrived late moves the beacons after it in the chain
      for (const ev of this.events.values()) if (ev.writer === f.origin && positions.has(ev.seq)) place(ev, ev.seq);
    }
    const msg = { writer: f.origin, msg_id: f.msg_id, seq: f.seq, type: f.event_type, value: f.value,
      state: this.events.get(`${f.origin}:${f.msg_id}`)?.state ?? 0, t_s: f.t_s };
    place(msg, f.seq);
    this.onEvent(msg);
    if (f.event_type === 5) this.onStatus({ kind: 'robot_down', robot: f.origin, battery: f.value });
  }

  onStatusFrame(f) {
    if (f.code === ST.ROBOT_HEARTBEAT) {
      this.onStatus({ kind: 'heartbeat', robot: f.origin, battery: f.value });
    } else if (f.code === ST.BEACON_LOW_BATTERY) {  // header = the beacon's stored frame
      const ev = this.events.get(`${f.origin}:${f.msg_id}`);
      this.onStatus({ kind: 'beacon_low_battery', writer: f.origin, seq: ev?.seq ?? '?' });
    } else if (f.code === ST.MISSION_DONE) {
      this.onStatus({ kind: 'heartbeat', robot: f.origin });
      const key = this.robots.get(f.origin)?.mission;
      const ev = key && this.events.get(key);
      if (ev) this.onEvent({ ...ev, state: 2 });
    }
  }

  onGps(text) {
    const [lat, lon] = String(text).split(',').map(Number);
    if (!Number.isFinite(lat) || !Number.isFinite(lon)) return;
    this.onPeb({ lat, lon, fix: true, psi_deg: Number(this.settings.psi_deg) || 0, inside_ok: this.peb?.inside_ok ?? true });
  }

  onPebStatus(text) {  // "online" / "offline" (last will) / "inside-silent"
    const t = String(text).replace(/"/g, '');
    this.onOnline(t === 'offline' ? 'offline' : 'online');
    if (this.peb || t === 'inside-silent') this.onPeb({ ...(this.peb || { fix: false }), inside_ok: t !== 'inside-silent' });
  }

  onPeb(msg) {
    if (this.peb && this.peb.inside_ok !== false && msg.inside_ok === false) {
      this.alert('PEB-Inside not answering', 'Cable cut or PEB-Inside destroyed: send the Writer to repair the PEB');
    }
    this.peb = msg;
    this.eventsVersion += 1;
  }

  onOnline(msg) {
    const online = String(msg).replace(/"/g, '') === 'online';
    if (this.pebOnline === true && !online) {
      this.alert('PEB-Outside offline', 'Lost the 4G link or PEB-Outside destroyed (MQTT last will)');
    }
    this.pebOnline = online;
  }

  onEvent(msg) {
    const key = `${msg.writer}:${msg.msg_id}`;
    const now = Date.now();
    let ev = this.events.get(key);
    if (!Number.isFinite(msg.x) && this.peb && Number.isFinite(msg.lat)) {
      [msg.x, msg.y] = gpsToLocal(msg.lat, msg.lon, this.peb);
    }
    if (ev) {
      ev.lastSeen = now;
      if (ev.lost) {
        ev.lost = false;
        this.log(`beacon #${ev.seq} heard again`);
      }
      // Same rule as the beacons: only a higher state replaces the stored copy (report §5)
      if (msg.state > ev.state) {
        Object.assign(ev, msg);
        this.log(`${EVENT_TYPES[ev.type]?.name} #${ev.seq} is now ${STATES[ev.state]}`);
        if (ev.state === 2) {
          for (const robot of this.robots.values()) if (robot.mission === key) robot.mission = null;
        }
        if (ev.state > 0) this.dispatchQueue = this.dispatchQueue.filter(k => k !== key);
      }
    } else {
      ev = { ...msg, key, firstSeen: now, lastSeen: now, lost: false };
      this.events.set(key, ev);
      if (isIncident(ev.type)) {
        this.log(`NEW ${EVENT_TYPES[ev.type].name} at beacon #${ev.seq}, severity ${ev.value}`);
        if (ev.state === 0) this.dispatchQueue.push(key);
      } else if (ev.type === 0) {
        this.log(`beacon #${ev.seq} deposited by Writer ${ev.writer}`);
      }
    }
    this.eventsVersion += 1;
  }

  onTile(msg) {
    const key = `${msg.writer}:${msg.tx}:${msg.ty}`;
    const old = this.tiles.get(key);
    // ver is a wrapping uint8 counter: ignore a tile older than the stored one
    if (old && Number.isFinite(old.ver) && Number.isFinite(msg.ver) && ((msg.ver - old.ver) & 255) > 127) return;
    this.tiles.set(key, { tx: msg.tx, ty: msg.ty, ver: msg.ver, cells: decodeTile(msg.cells) });
    this.mapVersion += 1;
  }

  onPose(msg) {
    this.pose = msg;
    this.mapVersion += 1;
  }

  onStatus(msg) {
    if (msg.kind === 'heartbeat' || msg.kind === 'robot_down') {
      let robot = this.robots.get(msg.robot);
      if (!robot) {
        robot = { id: msg.robot, kind: 'unknown', name: `Robot ${msg.robot}`, battery: null, lastSeen: null, down: false, mission: null };
        this.robots.set(msg.robot, robot);
      }
      robot.battery = msg.battery ?? robot.battery;
      robot.lastSeen = Date.now();
      if (msg.kind === 'robot_down' && !robot.down) {
        robot.down = true;
        this.alert(`${robot.name} is down`, `Battery ${msg.battery ?? '?'} %. Its knowledge is in its beacons: send a take-over`);
      }
    } else if (msg.kind === 'beacon_low_battery') {
      this.alert(`Beacon #${msg.seq} (Writer ${msg.writer}) low battery`, 'Send the Writer on a repair mission');
    }
  }

  // ---------- orders (GO_TRIGGER) ----------

  sendOrder(target, missionCode, label, event) {
    const order = { target, mission_code: missionCode, mission: label };
    if (event) order.event = { writer: event.writer, msg_id: event.msg_id };
    if (this.demo) {
      this.demo.onOrder(order);
    } else if (this.client?.connected) {
      // PEB-Outside takes the binary GO_TRIGGER on <prefix>/down; the JSON copy is for logs and tools
      this.client.publish(`${this.settings.prefix}/down`, encodeGoTrigger(target, missionCode), { qos: 1 });
      this.client.publish(`${this.settings.prefix}/order`, JSON.stringify(order), { qos: 1 });
    } else {
      this.log('ORDER NOT SENT: not connected to the broker');
      this.emit();
      return false;
    }
    if (missionCode === MISSION.EXPLORE) {
      this.writerStart[target] = Date.now();
      save('writerStart', this.writerStart);
    }
    this.log(`ORDER -> ${this.robots.get(target)?.name ?? `robot ${target}`}: ${label}`);
    this.emit();
    return true;
  }

  idleExecutors() {
    return [...this.robots.values()].filter(r => r.kind === 'executor' && !r.down && !r.mission);
  }

  // The operator's OK in the popup: send this Executor to the event
  dispatch(eventKey, robotId) {
    const ev = this.events.get(eventKey);
    const robot = this.robots.get(robotId);
    if (!ev || !robot) return;
    if (this.sendOrder(robotId, ev.type, MISSION_NAMES[ev.type], ev)) {
      robot.mission = eventKey;
      ev.dispatchedTo = robotId;
      this.dispatchQueue = this.dispatchQueue.filter(k => k !== eventKey);
      this.eventsVersion += 1;
      this.emit();
    }
  }

  postpone(eventKey) {
    this.dispatchQueue = this.dispatchQueue.filter(k => k !== eventKey);
    this.log(`dispatch postponed for ${eventKey}`);
    this.emit();
  }

  select(key) {
    this.selected = key;
    this.eventsVersion += 1;
    this.emit();
  }

  eventTime(ev) {
    const start = this.writerStart[ev.writer];
    return start ? start + ev.t_s * 1000 : ev.firstSeen;
  }

  // ---------- failures the Command Post detects itself (report §11) ----------

  checkTimeouts() {
    const now = Date.now();
    let changed = false;
    const listening = this.demo || (this.client?.connected && this.connectedSince &&
      now - this.connectedSince > BEACON_LOST_S * 1000);
    if (listening) {
      for (const ev of this.events.values()) {
        if (!ev.lost && now - ev.lastSeen > BEACON_LOST_S * 1000) {
          ev.lost = true;
          changed = true;
          this.alert(`Beacon #${ev.seq} (Writer ${ev.writer}) lost`,
            'No copy for 3 min. If a whole branch is silent, the broken link is the silent beacon closest to the entrance');
        }
      }
    }
    for (const robot of this.robots.values()) {
      const silent = robot.lastSeen && now - robot.lastSeen > ROBOT_SILENT_S * 1000;
      if (silent && !robot.silentAlerted && !robot.down) {
        robot.silentAlerted = true;
        changed = true;
        this.alert(`${robot.name} silent`, `No heartbeat for ${ROBOT_SILENT_S} s`);
      } else if (!silent && robot.silentAlerted) {
        robot.silentAlerted = false;
        changed = true;
      }
    }
    if (changed) {
      this.eventsVersion += 1;
      this.emit();
    }
  }

  // ---------- connection: MQTT broker or demo ----------

  connect(settings) {
    if (settings) {
      this.settings = { ...this.settings, ...settings };
      save('settings', this.settings);
    }
    this.stopDemo();
    this.disconnect();
    if (!this.settings.url) {
      this.log('Set the broker WebSocket URL first (Connection)');
      this.emit();
      return;
    }
    const { url, username, password, prefix } = this.settings;
    this.log(`connecting to ${url} …`);
    const client = mqtt.connect(url, {
      username: username || undefined,
      password: password || undefined,
      clientId: `command-post-${Math.random().toString(16).slice(2, 8)}`,
      reconnectPeriod: 3000,
      connectTimeout: 10000,
    });
    this.client = client;
    client.on('connect', () => {
      this.connectedSince = Date.now();
      client.subscribe(`${prefix}/#`, { qos: 1 });
      this.log(`connected, listening to ${prefix}/#`);
      this.emit();
    });
    client.on('close', () => this.emit());
    client.on('reconnect', () => this.emit());
    client.on('error', err => { this.log(`broker error: ${err.message}`); this.emit(); });
    client.on('message', (topic, payload) => {
      const kind = topic.slice(prefix.length + 1);
      if (kind === 'order' || kind === 'down') return;  // our own orders echoed back
      if (kind === 'up') { this.handle('up', new Uint8Array(payload)); return; }  // raw frame bytes
      const text = payload.toString();
      let msg = text;
      try { msg = JSON.parse(text); } catch { /* plain string, e.g. "online" */ }
      this.handle(kind, msg);
    });
    this.emit();
  }

  disconnect() {
    if (!this.client) return;
    this.client.end(true);
    this.client = null;
    this.connectedSince = null;
    this.log('disconnected from the broker');
    this.emit();
  }

  startDemo(scenario) {
    this.disconnect();
    this.reset();
    this.demo = startDemo(this.handle, msg => { this.log(msg); this.emit(); }, scenario);
    this.log('DEMO started: simulated PEB-Outside messages, no broker');
    this.emit();
  }

  stopDemo() {
    if (!this.demo) return;
    this.demo.stop();
    this.demo = null;
    this.log('DEMO stopped');
    this.emit();
  }

  get brokerStatus() {
    if (this.demo) return { text: 'Demo (no broker)', tone: 'off' };
    if (this.client?.connected) return { text: 'Broker connected', tone: 'ok' };
    if (this.client) return { text: 'Broker reconnecting…', tone: 'bad' };
    return { text: 'Broker disconnected', tone: 'off' };
  }

  get pebStatus() {
    if (this.pebOnline === false) return { text: 'PEB-Outside OFFLINE', tone: 'bad' };
    if (this.peb?.inside_ok === false) return { text: 'PEB-Inside not answering', tone: 'bad' };
    if (this.peb) return this.peb.fix === false ? { text: 'PEB: no GPS fix', tone: 'bad' } : { text: 'PEB online', tone: 'ok' };
    return { text: 'PEB: no data', tone: 'off' };
  }
}

export const site = new Site();
