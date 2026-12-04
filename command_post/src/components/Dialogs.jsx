import { useEffect, useRef, useState } from 'react';
import { EVENT_TYPES } from '../lib/protocol.js';
import { useSite } from '../lib/useSite.js';
import { DispatchButtons } from './Panels.jsx';

// Short two-tone beep when a new event arrives (Web Audio, no file needed)
function beep() {
  try {
    const ctx = new AudioContext();
    for (const [i, freq] of [880, 660].entries()) {
      const osc = ctx.createOscillator();
      const gain = ctx.createGain();
      osc.frequency.value = freq;
      gain.gain.value = 0.12;
      osc.connect(gain).connect(ctx.destination);
      osc.start(ctx.currentTime + i * 0.18);
      osc.stop(ctx.currentTime + i * 0.18 + 0.15);
    }
  } catch { /* audio blocked until the page has been clicked */ }
}

// Popup for each new event: the operator gives the OK to send an Executor in
export function DispatchPopup({ onShow }) {
  const site = useSite();
  const key = site.dispatchQueue[0];
  const ev = key && site.events.get(key);
  const lastBeeped = useRef(null);

  useEffect(() => {
    if (ev && lastBeeped.current !== key) {
      lastBeeped.current = key;
      beep();
      onShow?.(key);
    }
  }, [key]);  // eslint-disable-line react-hooks/exhaustive-deps

  if (!ev) return null;
  const type = EVENT_TYPES[ev.type];
  const waiting = site.dispatchQueue.length - 1;
  return (
    <div className="overlay" role="alertdialog" aria-labelledby="dispatch-title">
      <div className="popup">
        <div className="popup-head" style={{ background: type.color }}>
          <span className="popup-letter">{type.letter}</span>
          <div>
            <div className="popup-kicker">Event detected</div>
            <h2 id="dispatch-title">{type.name}</h2>
          </div>
        </div>
        <div className="popup-body">
          <p>
            Found at beacon <b>#{ev.seq}</b>, {Number.isFinite(ev.x) ? <>{ev.x.toFixed(1)} m, {ev.y.toFixed(1)} m from the entrance, </> : null}
            severity <b>{ev.value}</b>/255.
          </p>
          <p className="muted">Send an Executor in? PEB-Outside forwards the order, and PEB-Inside briefs the Executor at the entrance.</p>
          <DispatchButtons eventKey={key} />
          <button className="link" onClick={() => site.postpone(key)}>Later</button>
          {waiting > 0 && <p className="muted small">{waiting} more event{waiting > 1 ? 's' : ''} waiting</p>}
        </div>
      </div>
    </div>
  );
}

export function SettingsDialog({ open, onClose }) {
  const site = useSite();
  const [form, setForm] = useState(site.settings);
  useEffect(() => { if (open) setForm(site.settings); }, [open]);  // eslint-disable-line react-hooks/exhaustive-deps
  if (!open) return null;
  const field = (name, label, props = {}) => (
    <label>
      {label}
      <input value={form[name]} onChange={e => setForm({ ...form, [name]: e.target.value })} autoComplete="off" {...props} />
    </label>
  );
  return (
    <div className="overlay" onClick={onClose}>
      <form className="popup settings" onClick={e => e.stopPropagation()}
        onSubmit={e => { e.preventDefault(); site.connect(form); onClose(); }}>
        <div className="popup-body">
          <h2>Connection to PEB-Outside</h2>
          <p className="muted small">
            PEB-Outside publishes over WiFi / 4G to an MQTT broker; the Command Post connects to the same broker.
            Browsers need its WebSocket address (ws:// on the local network, wss:// on the internet).
          </p>
          {field('url', 'Broker WebSocket URL', { placeholder: 'wss://broker.example.com:8884/mqtt', inputMode: 'url' })}
          {field('username', 'Username')}
          {field('password', 'Password', { type: 'password' })}
          {field('prefix', 'Topic prefix: livingmap/<entrance> of the PEB pair', { placeholder: 'livingmap/e1' })}
          {field('psi_deg', 'ψ: heading of the entrance, degrees from east (magnetometer)', { inputMode: 'decimal', placeholder: '0' })}
          <div className="buttons">
            {site.client && <button type="button" onClick={() => { site.disconnect(); onClose(); }}>Disconnect</button>}
            <button type="button" onClick={onClose}>Cancel</button>
            <button type="submit" className="primary">Connect</button>
          </div>
        </div>
      </form>
    </div>
  );
}
