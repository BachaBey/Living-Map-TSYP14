// Raw radio frames (docs/protocol/frame-format.md), as PEB-Outside publishes them on <prefix>/up,
// and the GO_TRIGGER the Command Post publishes on <prefix>/down. All multi-byte fields big-endian,
// last byte = XOR of every preceding byte.

export const FT = { EVENT_BEACON: 0x01, GO_TRIGGER: 0x02, STATUS_UPDATE: 0x04, MAP_TILE: 0x05, POSE: 0x06 };
export const ST = { BEACON_LOW_BATTERY: 0x01, ROBOT_HEARTBEAT: 0x02, MISSION_DONE: 0x03 };
const PRIM_TURN = 1;
const ID_COMMAND_POST = 0x00;
const TTL = 8;

const xor = bytes => bytes.reduce((x, b) => x ^ b, 0);
const be16 = (b, o) => (b[o] << 8) | b[o + 1];
const sbe16 = (b, o) => { const v = be16(b, o); return v > 0x7fff ? v - 0x10000 : v; };
const int8 = v => (v > 127 ? v - 256 : v);

const LENGTHS = { [FT.GO_TRIGGER]: 8, [FT.STATUS_UPDATE]: 8, [FT.MAP_TILE]: 73, [FT.POSE]: 14 };

// bytes -> {type, origin, msg_id, ...fields}, null if the checksum or the length is wrong
export function decodeFrame(bytes) {
  const b = bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes);
  if (b.length < 6 || xor(b.subarray(0, b.length - 1)) !== b[b.length - 1]) return null;
  const head = { type: b[0], origin: b[1], msg_id: be16(b, 2), ttl: b[4] };
  if (b[0] === FT.EVENT_BEACON) {
    const n = b[12];
    if (b.length !== 14 + 2 * n) return null;
    const prims = [];
    for (let k = 0; k < n; k++) {
      const t = b[13 + 2 * k], m = b[14 + 2 * k];
      prims.push([t, t === PRIM_TURN ? int8(m) : m]);
    }
    return {
      ...head, seq: b[5], t_s: ((b[6] << 24) >>> 0) + (b[7] << 16) + (b[8] << 8) + b[9],
      event_type: b[10], value: b[11], prims,
    };
  }
  if (LENGTHS[b[0]] !== b.length) return null;
  if (b[0] === FT.STATUS_UPDATE) return { ...head, code: b[5], value: b[6] };
  if (b[0] === FT.GO_TRIGGER) return { ...head, target: b[5], mission: b[6] };
  if (b[0] === FT.MAP_TILE) {
    return { ...head, tx: int8(b[5]), ty: int8(b[6]), ver: b[7], cells: btoa(String.fromCharCode(...b.subarray(8, 72))) };
  }
  if (b[0] === FT.POSE) {
    return { ...head, x: sbe16(b, 5) / 100, y: sbe16(b, 7) / 100, yaw_deg: sbe16(b, 9) / 100, t_s: be16(b, 11) };
  }
  return null;
}

// Chain the primitives of one Writer's beacons, in drop order, from PEB-Inside (0, 0) heading
// along the local x-axis (report section 8). seqToPrims: Map seq -> primitives.
// Returns Map seq -> [x, y] in metres. FORWARD in cm, TURN in degrees counter-clockwise.
export function chainPositions(seqToPrims) {
  const out = new Map();
  let x = 0, y = 0, h = 0;
  for (const seq of [...seqToPrims.keys()].sort((a, b) => a - b)) {
    for (const [t, m] of seqToPrims.get(seq)) {
      if (t === PRIM_TURN) h += m * Math.PI / 180;
      else { x += (m / 100) * Math.cos(h); y += (m / 100) * Math.sin(h); }
    }
    out.set(seq, [x, y]);
  }
  return out;
}

// GO_TRIGGER from the Command Post (origin 0x00). msg_id must not repeat within a minute:
// a counter kept in the browser.
export function encodeGoTrigger(target, mission) {
  let id = 0;
  try { id = (Number(localStorage.getItem('goMsgId')) || Math.floor(Math.random() * 60000)) + 1; } catch { /* */ }
  id &= 0xffff;
  try { localStorage.setItem('goMsgId', String(id)); } catch { /* storage unavailable */ }
  const f = new Uint8Array([FT.GO_TRIGGER, ID_COMMAND_POST, id >> 8, id & 0xff, TTL, target, mission, 0]);
  f[7] = xor(f.subarray(0, 7));
  return f;
}
