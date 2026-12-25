// Sets up the 3D view and the camera, and connects it to the panels and the simulation.
import * as T from '../vendor/three.js';
import { HeightMap, Trees, buildBackdrop, buildGround, buildStructures } from './terrain.js';
import { Sky } from './sky.js';
import { Fleet3D } from './fleet3d.js';
import { Panel, run, toast } from './panel.js';
import { connect } from './net.js';

const QUALITY = { low: { ratio: .75, shadow: 0, trees: 60, tex: 1024, aa: false }, medium: { ratio: 1, shadow: 1024, trees: 140, tex: 1024 }, high: { ratio: 1.5, shadow: 2048, trees: 260, tex: 2048 } };
const canvas = document.getElementById('view'), labels = document.getElementById('labels');

function fail(text) { document.body.insertAdjacentHTML('beforeend', '<div id="toast" class="show bad" style="bottom:50%"></div>'); document.body.lastChild.textContent = text; }

async function start() {
  let renderer; try { renderer = new T.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' }); } catch { fail('This browser cannot show 3D graphics. Turn on hardware acceleration or try another browser.'); return; }
  const data = await (await fetch('/api/map')).json(), map = new HeightMap(data), scene = new T.Scene(), cam = new T.PerspectiveCamera(50, 1, .5, 4000);
  const world = new T.Group(); world.rotation.x = -Math.PI / 2; world.updateMatrixWorld(); scene.add(world);        // inside "world": ENU, the same axes as Gazebo and ROS
  const toView = v => new T.Vector3(v.x, v.z, -v.y), toENU = v => new T.Vector3(v.x, -v.z, v.y);
  const loader = new T.TextureLoader(), loadGround = async n => { const t = await loader.loadAsync(`/ground_${n}.png`); t.colorSpace = T.SRGBColorSpace; t.anisotropy = 8; return t; };
  const ground = buildGround(map, await loadGround(1024)), gmat = ground.children[0].levels[0].object.material, trees = new Trees(data.obstacles), solid = buildStructures(data.obstacles);
  world.add(ground, buildBackdrop(map), solid, trees.group);
  const sky = new Sky(scene), controls = new T.OrbitControls(cam, canvas); controls.enableDamping = true; controls.maxDistance = 600; controls.minDistance = 4; controls.maxPolarAngle = 1.52;
  renderer.toneMapping = T.ACESFilmicToneMapping; renderer.toneMappingExposure = 1.12; renderer.shadowMap.type = T.PCFShadowMap;

  const keys = new Set(), app = {
    selected: new Set(), aim: false, fps: 0, show: { trails: true, routes: true, cells: false }, cameraMode: 'free', followed: null, state: null,
    fleet: new Fleet3D(world, map), renderer, scene, cam, controls, map,
    select(list) { this.selected = new Set(list); if (!list.length) this.setAim(false); if (this.cameraMode === 'follow' && list.length === 1) this.followed = list[0]; if (this.state) panel.update({ ...this.state, events: [] }); },
    setAim(on) { this.aim = on && this.selected.size > 0; canvas.classList.toggle('aim', this.aim); if (this.state) panel.update({ ...this.state, events: [] }); },
    follow(name) { this.followed = name; this.setCamera('follow'); },
    setCamera(mode) {
      if (mode === 'follow') { this.followed = this.fleet.drones.has(this.followed) ? this.followed : [...this.selected][0] || [...this.fleet.drones.keys()].sort()[0]; if (!this.followed) return; }
      this.cameraMode = mode; panel.camera(mode); controls.enableRotate = mode !== 'top'; this.flying = null;
      if (mode === 'top') { controls.target.set(0, 0, 0); cam.position.set(0, 430, .4); } if (mode === 'free' && cam.position.y > 300) { cam.position.set(-175, 95, 120); controls.target.set(-30, 15, 0); }
      if (mode === 'follow') { const p = toView(this.fleet.drones.get(this.followed).pos); controls.target.copy(p); cam.position.copy(p).add(new T.Vector3(-17, 8, 9)); }
    },
    async setQuality(q) {
      const o = QUALITY[q]; document.getElementById('quality').value = q; renderer.setPixelRatio(Math.min(devicePixelRatio, 2) * o.ratio); renderer.shadowMap.enabled = sky.sun.castShadow = o.shadow > 0;
      if (o.shadow) { sky.sun.shadow.mapSize.set(o.shadow, o.shadow); sky.sun.shadow.map?.dispose(); sky.sun.shadow.map = null; } trees.reach = o.trees; trees.last.set(1e9, 0, 0);
      scene.traverse(m => { if (m.material) m.material.needsUpdate = true; }); if (gmat.map.image.width !== o.tex) { const old = gmat.map; gmat.map = await loadGround(o.tex); old.dispose(); } resize();
    } };
  window.app = app;
  const panel = new Panel(app);
  const resize = () => { renderer.setSize(innerWidth, innerHeight, false); cam.aspect = innerWidth / innerHeight; cam.updateProjectionMatrix(); }; addEventListener('resize', resize);
  cam.position.set(-190, 88, 112); controls.target.set(-52, 12, 2); app.setQuality({ lightweight: 'low', balanced: 'medium', high: 'high' }[data.profile] || 'medium');

  // ---------- picking ----------
  const ray = new T.Raycaster(), setRay = e => { ray.setFromCamera(new T.Vector2(e.clientX / innerWidth * 2 - 1, 1 - e.clientY / innerHeight * 2), cam); };
  const pickPoint = e => { setRay(e); const g = map.hit(toENU(ray.ray.origin), toENU(ray.ray.direction)), b = ray.intersectObject(solid, true)[0]; if (b && (!g || b.distance < toView(g).distanceTo(cam.position))) return toENU(b.point); return g; };
  const screen = p => { const v = toView(p).project(cam); return v.z > 1 ? null : [(v.x + 1) / 2 * innerWidth, (1 - v.y) / 2 * innerHeight]; };
  const pickDrone = e => { let best = null, bd = 24; for (const [n, d] of app.fleet.drones) { const s = screen(d.pos); if (!s) continue; const r = Math.hypot(s[0] - e.clientX, s[1] - e.clientY); if (r < bd) { bd = r; best = n; } } return best; };
  async function send(e) {
    if (!app.selected.size) { toast('Select one or more drones first', false); return; } const p = pickPoint(e); if (!p) { toast('That point is outside the map', false); return; }
    const r = await run({ service: 'assign', drones: [...app.selected], x: p.x, y: p.y, land: document.getElementById('land').checked }); if (r.ok) { app.setAim(false); if (app.state.mission.state === 'READY') panel.setMode('manual'); }
  }
  let down = null; canvas.addEventListener('pointerdown', e => { down = [e.clientX, e.clientY, e.button]; }); canvas.addEventListener('contextmenu', e => e.preventDefault());
  canvas.addEventListener('pointerup', e => {
    if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 5) return; const button = down[2]; down = null;
    if (button === 2 || app.aim) { send(e); return; } const n = pickDrone(e); if (n) app.select(e.shiftKey ? (app.selected.has(n) ? [...app.selected].filter(x => x !== n) : [...app.selected, n]) : [n]); else if (!e.shiftKey) app.select([]);
  });
  addEventListener('keydown', e => { if (/INPUT|SELECT/.test(e.target.tagName)) return; if (e.key === 'Escape') app.setAim(false); keys.add(e.key.toLowerCase()); }); addEventListener('keyup', e => keys.delete(e.key.toLowerCase())); addEventListener('blur', () => keys.clear());

  // ---------- live state ----------
  connect(s => { app.state = s; if (!s.mission.state) return; for (const n of app.selected) if (!s.fleet.some(d => d.name === n)) app.selected.delete(n); app.fleet.sync(s, app.selected, app.show); panel.update(s); }, ok => panel.link(ok));

  const tags = new Map(); function drawLabels() {
    const live = new Set(), put = (key, text, cls, p) => { const s = screen(p); if (!s) return; live.add(key); let t = tags.get(key); if (!t) { t = document.createElement('span'); labels.append(t); tags.set(key, t); } if (t.textContent !== text) t.textContent = text; if (t.className !== cls) t.className = cls; t.style.transform = `translate(${s[0] | 0}px,${s[1] | 0}px) translate(-50%,-26px)`; };
    for (const [n, d] of app.fleet.drones) put(n, n.slice(-2), app.selected.has(n) ? 'on' : d.state, d.pos); (app.state?.mission.found || []).forEach((p, i) => put('p' + i, `Person ${i + 1}`, 'person', new T.Vector3(p[0], p[1], p[2] + 5)));
    for (const [k, t] of tags) if (!live.has(k)) { t.remove(); tags.delete(k); }
  }
  let last = performance.now(), frames = 0, mark = last;
  app.frame = now => {
    const dt = Math.min(.1, (now - last) / 1000); last = now; frames++; if (now - mark > 1000) { app.fps = Math.round(frames * 1000 / (now - mark)); frames = 0; mark = now; }
    const eye = toENU(cam.position), s = app.state, running = !s || s.mission.state !== 'PAUSED'; app.fleet.update(dt, running ? now / 1000 : 0, eye);
    if (app.cameraMode === 'follow') { const d = app.fleet.drones.get(app.followed); if (!d) app.setCamera('free'); else { const move = toView(d.pos).sub(controls.target); controls.target.add(move); cam.position.add(move); } }
    else if (keys.size) { const f = new T.Vector3(); cam.getWorldDirection(f); if (app.cameraMode === 'top') f.set(0, 0, -1); f.y = 0; f.normalize(); const r = new T.Vector3(-f.z, 0, f.x), v = new T.Vector3(), k = c => keys.has(c); if (k('w') || k('arrowup')) v.add(f); if (k('s') || k('arrowdown')) v.sub(f); if (k('d') || k('arrowright')) v.add(r); if (k('a') || k('arrowleft')) v.sub(r); if (k('e')) v.y++; if (k('q')) v.y--; v.multiplyScalar(dt * Math.max(25, cam.position.distanceTo(controls.target) * .7)); cam.position.add(v); controls.target.add(v); }
    controls.update(); const e2 = toENU(cam.position), floor = map.at(e2.x, e2.y) + 1.5; if (cam.position.y < floor) cam.position.y = floor;
    sky.update(dt, s?.env.weather, s?.env.wind, cam.position, controls.target, running, app.cameraMode === 'top'); trees.update(e2); renderer.render(scene, cam); drawLabels();
  };
  renderer.setAnimationLoop(t => app.frame(t));
}
start().catch(e => { console.error(e); fail(`The 3D view could not start: ${e.message}`); });
