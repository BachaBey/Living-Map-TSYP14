import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';
import App from './App.jsx';
import './styles.css';
import { site } from './lib/site.js';
import { MISSION } from './lib/protocol.js';

const params = new URLSearchParams(location.search);

// index.html?broker=ws://tsyp.local:9001 connects straight to that broker (prefix: &prefix=..., default livingmap/peb1)
if (params.get('broker')) {
  site.connect({ url: params.get('broker'), prefix: params.get('prefix') || site.settings.prefix });
}

// index.html?demo starts the demo and the Writer's exploration on its own (handy for the pitch)
if (params.has('demo')) {
  site.startDemo();
  setTimeout(() => site.sendOrder(1, MISSION.EXPLORE, 'explore'), 1500);
}

createRoot(document.getElementById('root')).render(
  <StrictMode>
    <App />
  </StrictMode>,
);
