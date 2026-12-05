import { useState } from 'react';
import Map3D from './components/Map3D.jsx';
import GpsMap from './components/GpsMap.jsx';
import { AlertList, EventDetails, EventList, LogPanel, RobotList } from './components/Panels.jsx';
import { DispatchPopup, SettingsDialog } from './components/Dialogs.jsx';
import { useSite } from './lib/useSite.js';

const PANELS = [
  ['events', 'Events'],
  ['robots', 'Robots'],
  ['alerts', 'Alerts'],
  ['log', 'Log'],
];

export default function App() {
  const site = useSite();
  const [view, setView] = useState('3d');
  const [panel, setPanel] = useState('events');  // panel shown on small screens
  const [settingsOpen, setSettingsOpen] = useState(false);
  const [focusKey, setFocusKey] = useState(null);
  const broker = site.brokerStatus;
  const peb = site.pebStatus;
  const openEvents = [...site.events.values()].filter(ev => ev.type !== 0 && ev.state !== 2).length;

  const focus = key => {
    setFocusKey(key);
    site.select(key);
  };

  return (
    <div className="app">
      <header className="topbar">
        <h1>Living Map <span>Command Post</span></h1>
        <div className="status">
          {site.demo && <span className="badge-demo">SIMULATION</span>}
          <span className={`pill ${peb.tone}`}>{peb.text}</span>
          <span className={`pill ${broker.tone}`}>{broker.text}</span>
        </div>
        <div className="actions">
          <button onClick={() => setSettingsOpen(true)}>Connection</button>
          <button onClick={() => (site.demo ? site.stopDemo() : site.startDemo())}>
            {site.demo ? 'Stop demo' : 'Demo'}
          </button>
        </div>
      </header>

      <main className="layout">
        <section className="viewer">
          <div className="view-tabs" role="tablist">
            <button role="tab" aria-selected={view === '3d'} onClick={() => setView('3d')}>3D site map</button>
            <button role="tab" aria-selected={view === 'gps'} onClick={() => setView('gps')}>GPS map</button>
          </div>
          {view === '3d' ? <Map3D focusKey={focusKey} /> : <GpsMap focusKey={focusKey} />}
        </section>

        <aside className="side">
          <nav className="panel-tabs" role="tablist">
            {PANELS.map(([id, label]) => (
              <button key={id} role="tab" aria-selected={panel === id} onClick={() => setPanel(id)}>
                {label}
                {id === 'events' && openEvents > 0 && <span className="count">{openEvents}</span>}
                {id === 'alerts' && site.alerts.length > 0 && <span className="count bad">{site.alerts.length}</span>}
              </button>
            ))}
          </nav>
          <div className="panels" data-panel={panel}>
            <div data-for="events"><EventDetails /><EventList /></div>
            <div data-for="robots"><RobotList /></div>
            <div data-for="alerts"><AlertList /></div>
            <div data-for="log"><LogPanel /></div>
          </div>
        </aside>
      </main>

      <DispatchPopup onShow={focus} />
      <SettingsDialog open={settingsOpen} onClose={() => setSettingsOpen(false)} />
    </div>
  );
}
