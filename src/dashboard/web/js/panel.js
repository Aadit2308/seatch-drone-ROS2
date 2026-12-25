// Everything outside the 3D view: lists, numbers, buttons.
import { command } from './net.js';
import { colorOf } from './fleet3d.js';
const $ = id => document.getElementById(id), mmss = s => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
const STATE = { READY: 'Ready', RUNNING: 'Running', PAUSED: 'Paused', SUCCESS: 'Mission complete', FAILED: 'Mission failed' };
let toastTimer;
export function toast(text, ok = true) { const t = $('toast'); t.textContent = text; t.className = ok ? 'show' : 'show bad'; clearTimeout(toastTimer); toastTimer = setTimeout(() => { t.className = ''; }, 3200); }
export async function run(body) { const r = await command(body); if (r.message) toast(r.message, r.ok); return r; }

export class Panel {
  constructor(app) {
    this.app = app; this.mode = 'search'; this.rows = new Map(); this.state = 'READY';
    document.querySelectorAll('[data-mode]').forEach(b => { b.onclick = () => this.setMode(b.dataset.mode); });
    $('go').onclick = () => run({ service: 'mission', command: { READY: 'start', RUNNING: 'pause', PAUSED: 'resume' }[this.state] || 'reset', mode: this.mode });
    $('home').onclick = () => run({ service: 'mission', command: 'return_home' });
    $('reset').onclick = async () => { const r = await run({ service: 'mission', command: 'reset' }); if (r.ok) { app.fleet.clearTrails(); $('log').textContent = ''; } };
    $('all').onclick = () => { const all = [...this.rows.keys()]; app.select(app.selected.size === all.length ? [] : all); };
    $('add').onclick = () => run({ service: 'fleet', action: 'add' });
    $('aim').onclick = () => app.setAim(!app.aim);
    $('weather').onchange = e => run({ service: 'environment', weather: e.target.value });
    $('difficulty').onchange = e => run({ service: 'environment', difficulty: e.target.value });
    $('seed').onchange = e => run({ service: 'environment', seed: Math.max(0, parseInt(e.target.value, 10) || 0) });
    document.querySelectorAll('[data-cam]').forEach(b => { b.onclick = () => app.setCamera(b.dataset.cam); });
    for (const k of ['trails', 'routes', 'cells']) $(k).onchange = e => { app.show[k] = e.target.checked; };
    $('quality').onchange = e => app.setQuality(e.target.value);
  }
  setMode(m) { this.mode = m; document.querySelectorAll('[data-mode]').forEach(b => b.setAttribute('aria-pressed', b.dataset.mode === m)); }
  camera(c) { document.querySelectorAll('[data-cam]').forEach(b => b.setAttribute('aria-pressed', b.dataset.cam === c)); }
  link(ok) { if (!ok) $('state').textContent = 'No connection'; }
  row(name) {
    const li = document.createElement('li'); li.tabIndex = 0; li.innerHTML = '<div class="top"><b></b><em></em></div><div class="nums"><span></span><span></span><span></span><span></span></div><div class="bar"><i></i></div><div class="tools"><button class="small">Follow</button><button class="small">Break down</button><button class="small">Remove</button></div>';
    li.querySelector('b').textContent = name.replace('drone_', 'Drone '); li.querySelector('b').style.borderLeft = `4px solid ${colorOf(name)}`; li.querySelector('b').style.paddingLeft = '6px';
    const pick = e => { const s = this.app.selected; if (e.shiftKey || e.ctrlKey || e.metaKey) this.app.select(s.has(name) ? [...s].filter(n => n !== name) : [...s, name]); else this.app.select(s.size === 1 && s.has(name) ? [] : [name]); };
    li.onclick = pick; li.onkeydown = e => { if (e.target === li && (e.key === 'Enter' || e.key === ' ')) { e.preventDefault(); pick(e); } };
    const [f, b, r] = li.querySelectorAll('button'); f.onclick = e => { e.stopPropagation(); this.app.follow(name); }; b.onclick = e => { e.stopPropagation(); run({ service: 'fleet', action: 'fault', drone: name }); }; b.title = 'Simulate a motor fault'; r.onclick = e => { e.stopPropagation(); run({ service: 'fleet', action: 'remove', drone: name }); };
    const cell = li.querySelectorAll('.nums span'); return { li, em: li.querySelector('em'), cell, bar: li.querySelector('.bar i') };
  }
  update(s) {
    const m = s.mission, f = s.fleet, sel = this.app.selected; if (!m.state) return; this.state = m.state;
    $('state').textContent = STATE[m.state] || m.state; $('clock').textContent = mmss(m.elapsed) + (m.mode === 'search' && m.state !== 'READY' ? ` of ${mmss(m.limit)}` : '');
    $('go').textContent = { READY: 'Start', RUNNING: 'Pause', PAUSED: 'Resume' }[m.state] || 'New mission'; $('home').disabled = m.state !== 'RUNNING'; document.querySelectorAll('[data-mode]').forEach(b => { b.disabled = m.state !== 'READY'; });
    const air = f.filter(d => ['FLYING', 'HOLDING', 'RETURNING'].includes(d.state)).length, bad = f.filter(d => d.state === 'FAILED').length;
    const counts = [[f.length, 'Drones'], [air, 'In the air'], [m.arrived, 'Arrived'], [bad, 'Lost']], key = counts.join(); if (key !== this.countKey) { this.countKey = key; $('counts').innerHTML = counts.map(([n, t]) => `<div><b>${n}</b><span>${t}</span></div>`).join(''); }
    for (const [n, r] of this.rows) if (!f.some(d => d.name === n)) { r.li.remove(); this.rows.delete(n); }
    for (const d of f) {
      let r = this.rows.get(d.name); if (!r) { r = this.row(d.name); this.rows.set(d.name, r); const next = [...this.rows.keys()].sort(); const after = next[next.indexOf(d.name) + 1]; $('list').insertBefore(r.li, after ? this.rows.get(after).li : null); }
      r.li.classList.toggle('on', sel.has(d.name)); r.em.textContent = d.detail; r.em.className = d.state === 'FAILED' ? 'bad' : d.state === 'RETURNING' ? 'warn' : '';
      const p = s.poses[d.name] || [0, 0]; r.cell[0].textContent = `${Math.round(p[0])}, ${Math.round(p[1])}`; r.cell[1].textContent = `${Math.max(0, d.agl).toFixed(0)} m up`; r.cell[2].textContent = `Battery ${Math.round(d.battery)}%`; r.cell[2].className = d.battery < 20 ? 'bad' : d.battery < 40 ? 'warn' : '';
      r.cell[3].textContent = d.link > .45 ? 'Signal ok' : d.link > .2 ? 'Weak' : 'No signal'; r.cell[3].className = d.link > .45 ? '' : d.link > .2 ? 'warn' : 'bad'; r.cell[3].title = `Delay ${d.latency} ms, ${Math.round(d.loss * 100)}% lost`; r.bar.style.width = `${d.progress * 100}%`;
      r.li.title = d.goal ? `Destination ${d.goal.map(v => Math.round(v)).join(', ')}` : 'No destination';
    }
    const n = sel.size; $('hint').textContent = this.app.aim ? 'Click a point on the map. Escape cancels.' : n ? `${n} drone${n > 1 ? 's' : ''} selected. Right-click the map to send ${n > 1 ? 'them' : 'it'}.` : 'Select drones here or on the map. Shift-click selects more.'; $('aim').disabled = !n; $('aim').textContent = this.app.aim ? 'Cancel' : 'Set destination'; $('all').textContent = n && n === f.length ? 'Select none' : 'Select all';
    const search = m.mode === 'search' && !(m.state === 'READY' && this.mode === 'manual'), pct = Math.round(m.completion * 100), html = search ? `<h2>People found</h2><div class="big">${m.found.length} of ${m.total}</div><div class="meter"><i style="width:${pct}%"></i></div><dl><dt>Area searched</dt><dd>${Math.round(m.coverage * 100)}%</dd></dl>` : `<h2>Destinations</h2><div class="big">${pct}%</div><div class="meter"><i style="width:${pct}%"></i></div><dl><dt>Drones arrived</dt><dd>${m.arrived}</dd></dl>`;
    if (html !== this.progHtml) { this.progHtml = html; $('progress').innerHTML = html; }
    const e = s.env; if (e.weather) { const w = Math.hypot(...e.wind); const h = `<dt>Now</dt><dd>${e.weather}</dd><dt>Wind</dt><dd>${w.toFixed(1)} m/s</dd><dt>Visibility</dt><dd>${e.visibility} m</dd><dt>No-fly zones</dt><dd>${e.zones.length}</dd>`; if (h !== this.airHtml) { this.airHtml = h; $('air').innerHTML = h; }
      if (document.activeElement !== $('difficulty')) $('difficulty').value = e.difficulty; if (document.activeElement !== $('seed')) $('seed').value = e.seed; $('difficulty').disabled = $('seed').disabled = m.state !== 'READY'; }
    const l = s.load; if (l.sim_mb) { const h = `<dt>Simulation speed</dt><dd>${s.rtf.toFixed(2)}×</dd><dt>Screen</dt><dd>${this.app.fps} fps</dd><dt>Simulation RAM</dt><dd>${(l.sim_mb / 1000).toFixed(2)} GB</dd><dt>All RAM</dt><dd>${(l.ram_used / 1000).toFixed(1)} of ${(l.ram_total / 1000).toFixed(1)} GB</dd><dt>CPU</dt><dd>${Math.round(l.cpu)}%</dd><dt>GPU</dt><dd>${l.gpu == null ? 'not measured' : Math.round(l.gpu) + '%'}</dd>`; if (h !== this.perfHtml) { this.perfHtml = h; $('perf').innerHTML = h; } }
    for (const v of s.events) { const d = document.createElement('div'); d.className = v.kind; const t = document.createElement('time'); t.textContent = mmss(v.t); const x = document.createElement('span'); x.textContent = v.text; d.append(t, x); $('log').append(d); while ($('log').children.length > 60) $('log').firstChild.remove(); $('log').scrollTop = 1e6; }
  }
}
