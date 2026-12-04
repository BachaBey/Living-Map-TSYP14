import { useEffect } from 'react';
import { CircleMarker, MapContainer, Marker, Polyline, TileLayer, Tooltip, useMap } from 'react-leaflet';
import L from 'leaflet';
import 'leaflet/dist/leaflet.css';
import { EVENT_TYPES, STATES, localToGps } from '../lib/protocol.js';
import { useSite } from '../lib/useSite.js';

const pebIcon = L.divIcon({ className: '', html: '<div class="peb-marker">PEB</div>', iconSize: [34, 34], iconAnchor: [17, 17] });

function eventIcon(ev) {
  const type = EVENT_TYPES[ev.type];
  return L.divIcon({
    className: '',
    html: `<div class="ev-marker s${ev.state}" style="background:${type.color}">${type.letter}</div>`,
    iconSize: [30, 30],
    iconAnchor: [15, 15],
  });
}

function position(ev, peb) {
  if (Number.isFinite(ev.lat)) return [ev.lat, ev.lon];
  if (peb && Number.isFinite(ev.x)) return localToGps(ev.x, ev.y, peb);
  return null;
}

// Centers on the PEB the first time its GPS fix arrives, and on the selected event
function Follow({ peb, focus }) {
  const map = useMap();
  const hasPeb = Boolean(peb);
  useEffect(() => { if (hasPeb) map.setView([peb.lat, peb.lon], 20); }, [hasPeb]);  // eslint-disable-line
  useEffect(() => { if (focus) map.panTo(focus); }, [focus?.[0], focus?.[1]]);     // eslint-disable-line
  useEffect(() => { setTimeout(() => map.invalidateSize(), 50); }, [map]);
  return null;
}

// Real-world map: events and beacon trail placed with the PEB's GPS fix (report §8)
export default function GpsMap({ focusKey }) {
  const site = useSite();
  const peb = site.peb && Number.isFinite(site.peb.lat) ? site.peb : null;
  const events = [...site.events.values()];
  const focused = site.events.get(focusKey);

  const trail = peb ? [[peb.lat, peb.lon]] : [];
  for (const ev of [...events].sort((a, b) => a.seq - b.seq)) {
    const p = position(ev, peb);
    if (p) trail.push(p);
  }

  return (
    <MapContainer className="gps-map" center={[36.8432, 10.1966]} zoom={17} maxZoom={22}>
      <TileLayer url="https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png" maxZoom={22} maxNativeZoom={19}
        attribution="© OpenStreetMap contributors" />
      <Follow peb={peb} focus={focused ? position(focused, peb) : null} />
      {peb && <Marker position={[peb.lat, peb.lon]} icon={pebIcon}><Tooltip>Paired Entry Beacon (entrance)</Tooltip></Marker>}
      {trail.length > 1 && <Polyline positions={trail} pathOptions={{ color: '#1f6feb', weight: 3, dashArray: '6 6' }} />}
      {events.map(ev => {
        const p = position(ev, peb);
        if (!p) return null;
        if (ev.type === 0) {
          return (
            <CircleMarker key={ev.key} center={p} radius={6}
              pathOptions={{ color: ev.lost ? '#000' : '#fff', weight: 2, fillColor: '#64748b', fillOpacity: 1 }}>
              <Tooltip>Beacon #{ev.seq}{ev.lost ? ' (LOST)' : ''}</Tooltip>
            </CircleMarker>
          );
        }
        return (
          <Marker key={ev.key} position={p} icon={eventIcon(ev)} eventHandlers={{ click: () => site.select(ev.key) }}>
            <Tooltip>{EVENT_TYPES[ev.type].name} — {STATES[ev.state]}</Tooltip>
          </Marker>
        );
      })}
    </MapContainer>
  );
}
