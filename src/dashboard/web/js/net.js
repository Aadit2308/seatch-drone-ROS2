// Talks to the dashboard server: one live stream in, one command call out.
export async function command(body) {
  try {
    const r = await fetch('/api/command', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
    return await r.json();
  } catch { return { ok: false, message: 'No connection to the simulation' }; }
}
export function connect(onState, onLink) {
  const s = new EventSource('/api/stream');
  s.onmessage = e => { onLink(true); onState(JSON.parse(e.data)); };
  s.onerror = () => onLink(false);        // the browser reconnects by itself
  return s;
}
