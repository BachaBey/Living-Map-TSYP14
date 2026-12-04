import { useState } from 'react';
import { EVENT_TYPES, MISSION, PRIORITY, STATES, isIncident, localToGps } from '../lib/protocol.js';
import { ago, useNow, useSite } from '../lib/useSite.js';

function Dot({ type }) {
  const t = EVENT_TYPES[type] || EVENT_TYPES[0];
  return <span className="dot" style={{ background: t.color }}>{t.letter}</span>;
}

function StateBadge({ state }) {
  return <span className={`state s${state}`}>{STATES[state]}</span>;
}

export function EventDetails() {
  const site = useSite();
  const now = useNow();
  const ev = site.events.get(site.selected);
  if (!ev) return null;
  const type = EVENT_TYPES[ev.type];
  const gps = Number.isFinite(ev.lat) ? [ev.lat, ev.lon]
    : site.peb && Number.isFinite(ev.x) ? localToGps(ev.x, ev.y, site.peb) : null;
  const assigned = ev.dispatchedTo && site.robots.get(ev.dispatchedTo);
  const rows = [
    ['State', <StateBadge key="s" state={ev.state} />],
    ['Severity', `${ev.value} / 255`],
    ['Found', `${ago(site.eventTime(ev), now)} (t+${ev.t_s} s)`],
    ['Beacon', `#${ev.seq} of Writer ${ev.writer}`],
    ['Position', Number.isFinite(ev.x) ? `${ev.x.toFixed(1)} m, ${ev.y.toFixed(1)} m from the PEB` : 'unknown'],
    ['GPS', gps ? `${gps[0].toFixed(6)}, ${gps[1].toFixed(6)}` : 'unknown'],
  ];
  if (assigned) rows.push(['Executor', assigned.name]);

  return (
    <section className="card details">
      <div className="details-head">
        <Dot type={ev.type} />
        <h2>{type.name}</h2>
        <button className="icon" onClick={() => site.select(null)} aria-label="Close">×</button>
      </div>
      <dl>{rows.map(([k, v]) => <div key={k}><dt>{k}</dt><dd>{v}</dd></div>)}</dl>
      {ev.lost && <p className="warn">The beacon of this event is silent (lost).</p>}
      {isIncident(ev.type) && ev.state === 0 && !site.dispatchQueue.includes(ev.key) && (
        <DispatchButtons eventKey={ev.key} />
      )}
    </section>
  );
}

// Executor choice + send, shared by the details card and the dispatch popup
export function DispatchButtons({ eventKey, onDone }) {
  const site = useSite();
  const idle = site.idleExecutors();
  const [robotId, setRobotId] = useState(null);
  const chosen = idle.find(r => r.id === robotId) || idle[0];
  if (!idle.length) return <p className="warn">No Executor available: all are on a mission or down.</p>;
  return (
    <div className="dispatch-row">
      {idle.length > 1 && (
        <select value={chosen.id} onChange={e => setRobotId(Number(e.target.value))} aria-label="Executor">
          {idle.map(r => <option key={r.id} value={r.id}>{r.name}</option>)}
        </select>
      )}
      <button className="primary" onClick={() => { site.dispatch(eventKey, chosen.id); onDone?.(); }}>
        OK — send {chosen.name}
      </button>
    </div>
  );
}

export function EventList() {
  const site = useSite();
  const now = useNow();
  const [showDone, setShowDone] = useState(false);
  const all = [...site.events.values()].filter(ev => ev.type !== 0);
  const events = all
    .filter(ev => showDone || ev.state !== 2)
    .sort((a, b) => a.state - b.state || (PRIORITY[a.type] ?? 9) - (PRIORITY[b.type] ?? 9) || a.seq - b.seq);
  const open = all.filter(ev => ev.state !== 2).length;

  return (
    <section className="card">
      <div className="card-title">
        <h2>Events <span className="count">{open}</span></h2>
        <label className="toggle"><input type="checkbox" checked={showDone} onChange={e => setShowDone(e.target.checked)} /> done</label>
      </div>
      <ul className="list">
        {!events.length && <li className="empty">No events reported yet</li>}
        {events.map(ev => (
          <li key={ev.key} className={site.selected === ev.key ? 'active' : ''}>
            <button className="row" onClick={() => site.select(ev.key)}>
              <Dot type={ev.type} />
              <span className="main">
                <span className="title">{EVENT_TYPES[ev.type].name}</span>
                <span className="sub">
                  Beacon #{ev.seq} · severity {ev.value} · {ago(site.eventTime(ev), now)}{ev.lost ? ' · beacon LOST' : ''}
                </span>
              </span>
              <StateBadge state={ev.state} />
            </button>
          </li>
        ))}
      </ul>
    </section>
  );
}

export function RobotList() {
  const site = useSite();
  const now = useNow();
  return (
    <section className="card">
      <h2>Robots</h2>
      <ul className="list">
        {[...site.robots.values()].map(robot => {
          const silent = robot.lastSeen && now - robot.lastSeen > 30000;
          const mission = robot.mission && site.events.get(robot.mission);
          let status = 'no heartbeat yet';
          if (robot.down) status = 'DOWN';
          else if (silent) status = `silent, last heard ${ago(robot.lastSeen, now)}`;
          else if (mission) status = `on mission: ${EVENT_TYPES[mission.type].name} #${mission.seq} (${STATES[mission.state]})`;
          else if (robot.lastSeen) status = robot.kind === 'executor' ? 'available, waiting at the PEB' : `OK, heard ${ago(robot.lastSeen, now)}`;
          return (
            <li key={robot.id} className="robot">
              <span className="main">
                <span className="title">{robot.name} <span className="muted">· ID {robot.id}</span></span>
                <span className={`sub${robot.down || silent ? ' bad' : ''}`}>{status}</span>
              </span>
              {robot.battery !== null && (
                <span className={`battery${robot.battery < 20 ? ' low' : ''}`} title={`${robot.battery} %`}>
                  <span style={{ width: `${Math.max(0, Math.min(100, robot.battery))}%` }} />
                  <em>{robot.battery}%</em>
                </span>
              )}
              <span className="robot-actions">
                {robot.kind === 'writer' && (
                  <>
                    <button onClick={() => site.sendOrder(robot.id, MISSION.EXPLORE, 'explore')}>Explore</button>
                    <button onClick={() => site.sendOrder(robot.id, MISSION.REPAIR, 'repair')} title="Replace a lost beacon or a destroyed PEB">Repair</button>
                  </>
                )}
                {(robot.down || silent) && <TakeOver robot={robot} />}
              </span>
            </li>
          );
        })}
      </ul>
    </section>
  );
}

function TakeOver({ robot }) {
  const site = useSite();
  const candidates = [...site.robots.values()].filter(r => r.id !== robot.id && r.kind === robot.kind && !r.down);
  if (!candidates.length) return null;
  return (
    <select defaultValue="" aria-label="Take over"
      onChange={e => { site.sendOrder(Number(e.target.value), MISSION.TAKE_OVER, `take over from ${robot.name}`); e.target.value = ''; }}>
      <option value="" disabled>Take over with…</option>
      {candidates.map(r => <option key={r.id} value={r.id}>{r.name}</option>)}
    </select>
  );
}

export function AlertList() {
  const site = useSite();
  const now = useNow();
  return (
    <section className="card">
      <h2>Alerts <span className={`count${site.alerts.length ? ' bad' : ''}`}>{site.alerts.length}</span></h2>
      <ul className="list">
        {!site.alerts.length && <li className="empty">No failures detected</li>}
        {site.alerts.slice(0, 50).map(a => (
          <li key={a.time + a.text} className="alert">
            <span className="main">
              <span className="title">{a.text}</span>
              <span className="sub">{a.detail} · {ago(a.time, now)}</span>
            </span>
          </li>
        ))}
      </ul>
    </section>
  );
}

export function LogPanel() {
  const site = useSite();
  return (
    <section className="card">
      <h2>Log</h2>
      <ul className="log">{site.logLines.map((line, i) => <li key={site.logLines.length - i}>{line}</li>)}</ul>
    </section>
  );
}
