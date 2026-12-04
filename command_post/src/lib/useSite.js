import { useEffect, useState, useSyncExternalStore } from 'react';
import { site } from './site.js';

// Re-renders the component whenever the site store changes
export function useSite() {
  useSyncExternalStore(site.subscribe, site.getVersion);
  return site;
}

// Current time, refreshed every second (for "12 s ago" texts)
export function useNow(period = 1000) {
  const [now, setNow] = useState(Date.now());
  useEffect(() => {
    const id = setInterval(() => setNow(Date.now()), period);
    return () => clearInterval(id);
  }, [period]);
  return now;
}

export function ago(ms, now = Date.now()) {
  const s = Math.max(0, Math.round((now - ms) / 1000));
  if (s < 60) return `${s} s ago`;
  if (s < 3600) return `${Math.floor(s / 60)} min ${s % 60} s ago`;
  return `${Math.floor(s / 3600)} h ${Math.floor((s % 3600) / 60)} min ago`;
}
