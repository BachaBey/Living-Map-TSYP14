// Constants and conversions shared by the Command Post, from the report and MQTT_PROTOCOL.md.

export const EVENT_TYPES = {
  0: { name: 'Connectivity beacon', letter: 'B', color: '#64748b' },
  1: { name: 'Gas leak', letter: 'G', color: '#ca8a04' },
  2: { name: 'Fire', letter: 'F', color: '#dc2626' },
  3: { name: 'Victim alive', letter: 'V', color: '#16a34a' },
  4: { name: 'Victim unresponsive', letter: '?', color: '#9333ea' },
  5: { name: 'Robot down', letter: 'R', color: '#475569' },
};
export const STATES = ['pending', 'in progress', 'done'];

// Events an Executor is sent to (all Executors are identical)
export const isIncident = type => type >= 1 && type <= 4;
export const MISSION_NAMES = { 1: 'gas', 2: 'fire', 3: 'victim alive', 4: 'victim unresponsive' };
// GO_TRIGGER mission_code (docs/protocol/frame-format.md): 0x01-0x05 = handle that event type
export const MISSION = { EXPLORE: 0x00, REPAIR: 0x80, TAKE_OVER: 0x05 };

// List order: alive victims first (most time-critical, report §7.3), then fire, gas, bodies
export const PRIORITY = { 3: 0, 2: 1, 1: 2, 4: 3, 5: 4, 0: 9 };

export const CELL = 0.05;  // m, map resolution
export const TILE = 16;    // cells per tile side
export const UNKNOWN = 0, FREE = 1, WALL = 2;

const EARTH_RADIUS = 6371000;

// Report §8, equations (2) and (3): local (x, y) in m -> GPS, from the PEB fix and heading psi
export function localToGps(x, y, peb) {
  const psi = (peb.psi_deg || 0) * Math.PI / 180;
  const east = x * Math.cos(psi) - y * Math.sin(psi);
  const north = x * Math.sin(psi) + y * Math.cos(psi);
  const lat = peb.lat + (north / EARTH_RADIUS) * 180 / Math.PI;
  const lon = peb.lon + (east / (EARTH_RADIUS * Math.cos(peb.lat * Math.PI / 180))) * 180 / Math.PI;
  return [lat, lon];
}

// Inverse of localToGps, for events that only carry lat / lon
export function gpsToLocal(lat, lon, peb) {
  const north = (lat - peb.lat) * Math.PI / 180 * EARTH_RADIUS;
  const east = (lon - peb.lon) * Math.PI / 180 * EARTH_RADIUS * Math.cos(peb.lat * Math.PI / 180);
  const psi = (peb.psi_deg || 0) * Math.PI / 180;
  return [east * Math.cos(psi) + north * Math.sin(psi), -east * Math.sin(psi) + north * Math.cos(psi)];
}

// MAP_TILE cells: 2 bits per cell, cell n = 16*j + i in byte n/4, least significant bits first
export function decodeTile(base64) {
  const bytes = Uint8Array.from(atob(base64), c => c.charCodeAt(0));
  const cells = new Uint8Array(TILE * TILE);
  for (let n = 0; n < TILE * TILE; n++) cells[n] = (bytes[n >> 2] >> ((n & 3) * 2)) & 3;
  return cells;
}

export function encodeTile(cells) {
  const bytes = new Uint8Array(TILE * TILE / 4);
  for (let n = 0; n < TILE * TILE; n++) bytes[n >> 2] |= (cells[n] & 3) << ((n & 3) * 2);
  return btoa(String.fromCharCode(...bytes));
}
