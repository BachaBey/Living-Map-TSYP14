import { useEffect, useRef } from 'react';
import { createScene } from '../lib/scene3d.js';
import { ago, useSite } from '../lib/useSite.js';

// ?camera=http://tsyp.local:8090/stream shows the Writer's camera (MJPEG from the vision script)
const CAMERA_URL = new URLSearchParams(location.search).get('camera');

// Live 3D model of the site: walls from the Writer's map tiles, Writer, PEB, trail, event cards
export default function Map3D({ focusKey }) {
  const site = useSite();
  const container = useRef(null);
  const scene = useRef(null);
  const seen = useRef({ map: -1, events: -1, fitted: false });

  useEffect(() => {
    scene.current = createScene(container.current, { onSelect: key => site.select(key) });
    const ageOf = ev => ago(site.eventTime(ev));
    const tick = setInterval(() => scene.current?.refreshCards(ageOf), 1000);
    return () => {
      clearInterval(tick);
      scene.current.dispose();
      scene.current = null;
      seen.current = { map: -1, events: -1, fitted: false };
    };
  }, [site]);

  // Push store changes into the scene; tiles are batched by the version counters
  useEffect(() => {
    const s = scene.current;
    if (!s) return;
    if (seen.current.map !== site.mapVersion) {
      seen.current.map = site.mapVersion;
      const wallCells = s.rebuildMap(site.tiles);
      s.setPose(site.pose);
      if (!seen.current.fitted && wallCells > 300) {
        s.fit();
        seen.current.fitted = true;
      }
    }
    if (seen.current.events !== site.eventsVersion) {
      seen.current.events = site.eventsVersion;
      s.setEvents([...site.events.values()], site.selected, ev => ago(site.eventTime(ev)));
    }
  });

  useEffect(() => {
    const ev = site.events.get(focusKey);
    if (ev && Number.isFinite(ev.x)) scene.current?.focus(ev.x, ev.y);
  }, [focusKey, site]);

  return (
    <div className="view3d" ref={container}>
      <div className="view-tools">
        <button onClick={() => scene.current?.fit()} title="Show the whole map">Fit</button>
        {site.pose && (
          <button onClick={() => scene.current?.focus(site.pose.x, site.pose.y)} title="Center on the Writer">
            Writer
          </button>
        )}
      </div>
      {CAMERA_URL && (
        <div className="camera-feed">
          <div className="camera-head">Writer camera · live detection</div>
          <img src={CAMERA_URL} alt="Writer camera stream" />
        </div>
      )}
      {site.tiles.size === 0 && (
        <div className="view-empty">The map appears here as the Writer explores the site</div>
      )}
    </div>
  );
}
