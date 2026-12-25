// Drones, trails, routes, destinations, people found, no-fly zones. ENU metres inside the "world" group.
import * as T from '../vendor/three.js';
const COLORS = ['#ff7a1a', '#2f9bff', '#ffd21f', '#39c46a', '#ff5fa2', '#9a7bff', '#19c9c9', '#ff4b3a', '#b5e02a', '#e8a3ff', '#5fd0ff', '#ffb27a', '#8df0b8', '#d6b04c', '#c0c8ff'];
export const colorOf = name => COLORS[(parseInt(name.slice(-2), 10) - 1) % COLORS.length];
const TRAIL = 400;

export class Fleet3D {
  constructor(world, map) {
    this.world = world; this.map = map; this.drones = new Map(); this.people = new T.Group(); this.zones = new T.Group(); this.cells = null; world.add(this.people, this.zones);
    const body = new T.BoxGeometry(.42, .26, .12), arm = new T.BoxGeometry(.95, .045, .035), hub = new T.CylinderGeometry(.05, .05, .1, 8); hub.rotateX(Math.PI / 2);
    const parts = [arm.clone().rotateZ(Math.PI / 4), arm.clone().rotateZ(-Math.PI / 4)]; [[1, 1], [1, -1], [-1, 1], [-1, -1]].forEach(([x, y]) => parts.push(hub.clone().translate(x * .35, y * .35, .05)));
    this.geo = { body, frame: T.mergeGeometries(parts), rotor: new T.CircleGeometry(.25, 16), blade: new T.BoxGeometry(.48, .04, .01), ring: new T.RingGeometry(1.5, 1.8, 40), pin: new T.TorusGeometry(2.2, .16, 6, 32), pole: new T.CylinderGeometry(.1, .1, 1, 6).rotateX(Math.PI / 2).translate(0, 0, .5) };
    this.mat = { frame: new T.MeshLambertMaterial({ color: '#23262a' }), rotor: new T.MeshBasicMaterial({ color: '#dfe6ea', transparent: true, opacity: .28, side: T.DoubleSide, depthWrite: false }), dead: new T.MeshLambertMaterial({ color: '#4a4a4a' }) };
  }
  add(name) {
    const c = colorOf(name), g = this.geo, d = { color: c, target: null, pos: new T.Vector3(), quat: new T.Quaternion(), fresh: true, state: '' };
    d.root = new T.Group(); d.model = new T.Group(); d.model.scale.setScalar(2.4);       // drawn 2.4x life size so it can be seen
    d.paint = new T.MeshLambertMaterial({ color: c }); d.body = new T.Mesh(g.body, d.paint); const f = new T.Mesh(g.frame, this.mat.frame); d.body.castShadow = f.castShadow = true; d.model.add(d.body, f);
    d.blades = [[1, 1], [1, -1], [-1, 1], [-1, -1]].map(([x, y]) => { const r = new T.Mesh(g.rotor, this.mat.rotor), b = new T.Mesh(g.blade, this.mat.frame); r.position.set(x * .35, y * .35, .11); b.position.copy(r.position); d.model.add(r, b); return b; });
    d.ring = new T.Mesh(g.ring, new T.MeshBasicMaterial({ color: '#ffffff', side: T.DoubleSide, transparent: true, opacity: .9 })); d.ring.visible = false; d.root.add(d.model, d.ring); this.world.add(d.root);
    d.trailData = new Float32Array(TRAIL * 3); d.count = 0; d.trail = new T.Line(new T.BufferGeometry().setAttribute('position', new T.BufferAttribute(d.trailData, 3)), new T.LineBasicMaterial({ color: c, transparent: true, opacity: .75 }));
    d.route = new T.Line(new T.BufferGeometry(), new T.LineDashedMaterial({ color: c, dashSize: 2.2, gapSize: 1.6 })); d.trail.frustumCulled = d.route.frustumCulled = false;
    d.pin = new T.Group(); const pm = new T.MeshBasicMaterial({ color: c }); d.pole = new T.Mesh(g.pole, pm); d.pin.add(new T.Mesh(g.pin, pm), d.pole); d.pin.visible = false; this.world.add(d.trail, d.route, d.pin);
    this.drones.set(name, d); return d;
  }
  remove(name) {
    const d = this.drones.get(name); this.drones.delete(name); this.world.remove(d.root, d.trail, d.route, d.pin);
    [d.paint, d.ring.material, d.trail.geometry, d.trail.material, d.route.geometry, d.route.material, d.pole.material].forEach(x => x.dispose());
  }
  sync(s, selected, show) {
    for (const n of [...this.drones.keys()]) if (!s.poses[n]) this.remove(n);
    for (const [n, p] of Object.entries(s.poses)) { const d = this.drones.get(n) || this.add(n); d.target = p; }
    for (const f of s.fleet) {
      const d = this.drones.get(f.name); if (!d) continue; d.state = f.state; d.body.material = f.state === 'FAILED' ? this.mat.dead : d.paint; d.spin = !['READY', 'LANDED'].includes(f.state) && f.agl > .3;
      d.ring.visible = selected.has(f.name); d.pin.visible = !!f.goal; if (f.goal) { const g = this.map.at(f.goal[0], f.goal[1]); d.pin.position.set(f.goal[0], f.goal[1], g + .4); d.pole.scale.z = Math.max(1, f.goal[2] - g); }
      d.trail.visible = show.trails; d.route.visible = show.routes;
    }
    for (const [n, p] of Object.entries(s.paths)) { const d = this.drones.get(n); if (!d) continue; d.route.geometry.dispose(); d.route.geometry = new T.BufferGeometry().setFromPoints(p.map(q => new T.Vector3(...q))); d.route.computeLineDistances(); }
    this.syncPeople(s.mission.found || []); this.syncZones(s.env.zones || []); this.syncCells(s.mission.cells || '', show.cells);
  }
  clearTrails() { for (const d of this.drones.values()) d.count = 0; }
  syncPeople(list) {
    while (this.people.children.length > list.length) this.people.remove(this.people.children.at(-1));
    for (let i = this.people.children.length; i < list.length; i++) {
      const g = new T.Group(), m = new T.MeshLambertMaterial({ color: '#e8391f' }), b = new T.Mesh(new T.CapsuleGeometry(.45, 1.1, 4, 8), m); b.rotation.x = Math.PI / 2; b.position.z = 1; const h = new T.Mesh(new T.SphereGeometry(.38, 10, 8), new T.MeshLambertMaterial({ color: '#e0ac86' })); h.position.z = 2.3;
      const beam = new T.Mesh(new T.CylinderGeometry(.7, .7, 60, 12, 1, true).rotateX(Math.PI / 2), new T.MeshBasicMaterial({ color: '#ffd23a', transparent: true, opacity: .32, depthWrite: false, side: T.DoubleSide, fog: false })); beam.position.z = 30; g.add(b, h, beam); g.position.set(...list[i]); this.people.add(g);
    }
  }
  syncZones(list) {
    const key = list.map(z => z.id + z.x).join(); if (key === this.zoneKey) return; this.zoneKey = key;
    this.zones.children.forEach(c => { c.geometry.dispose(); c.material.dispose(); }); this.zones.clear();
    for (const z of list) {
      const w = new T.Mesh(new T.CylinderGeometry(z.r, z.r, 90, 48, 1, true).rotateX(Math.PI / 2), new T.MeshBasicMaterial({ color: '#d4281c', transparent: true, opacity: .12, side: T.DoubleSide, depthWrite: false })); w.position.set(z.x, z.y, 45); this.zones.add(w);
      const pts = []; for (let i = 0; i <= 72; i++) { const a = i / 36 * Math.PI, x = z.x + z.r * Math.cos(a), y = z.y + z.r * Math.sin(a); pts.push(new T.Vector3(x, y, this.map.at(x, y) + .8)); }
      this.zones.add(new T.Line(new T.BufferGeometry().setFromPoints(pts), new T.LineBasicMaterial({ color: '#ff2a18' })));
    }
  }
  syncCells(bits, show) {
    if (!bits) return; const side = Math.round(Math.sqrt(bits.length)), step = 30, start = -step * (side - 1) / 2;
    if (!this.cells || this.cells.side !== side) {
      if (this.cells) this.world.remove(this.cells); const p = [], c = []; for (let j = 0; j < side; j++) for (let i = 0; i < side; i++) { const x = start + i * step, y = start + j * step; p.push(x, y, this.map.at(x, y) + 3); c.push(1, 1, 1); }
      const g = new T.BufferGeometry(); g.setAttribute('position', new T.Float32BufferAttribute(p, 3)); g.setAttribute('color', new T.Float32BufferAttribute(c, 3)); this.cells = new T.Points(g, new T.PointsMaterial({ size: 9, sizeAttenuation: false, vertexColors: true })); this.cells.side = side; this.world.add(this.cells);
    }
    this.cells.visible = show; const c = this.cells.geometry.attributes.color; for (let i = 0; i < bits.length; i++) bits[i] === '1' ? c.setXYZ(i, .1, .75, .25) : c.setXYZ(i, 1, 1, 1); c.needsUpdate = true;
  }
  update(dt, time, eye) {
    const k = 1 - Math.exp(-dt * 9), q = new T.Quaternion(), v = new T.Vector3();
    for (const d of this.drones.values()) {
      if (!d.target) continue; v.set(d.target[0], d.target[1], d.target[2]); q.set(d.target[3], d.target[4], d.target[5], d.target[6]);
      if (d.fresh || d.pos.distanceTo(v) > 25) { d.pos.copy(v); d.quat.copy(q); d.fresh = false; d.count = 0; } else { d.pos.lerp(v, k); d.quat.slerp(q, k); }
      d.root.position.copy(d.pos); d.model.quaternion.copy(d.quat); d.model.position.z = .15; if (d.spin) d.blades.forEach((b, i) => { b.rotation.z = time * (i % 3 ? 31 : -31) + i; });
      if (d.ring.visible) d.ring.scale.setScalar(Math.max(1, eye.distanceTo(d.pos) / 90));
      const a = d.trailData, n = d.count, L = (n - 1) * 3; if (!n || Math.hypot(a[L] - d.pos.x, a[L + 1] - d.pos.y, a[L + 2] - d.pos.z) > 1) {
        if (n === TRAIL) { a.copyWithin(0, 3); d.count--; } a.set([d.pos.x, d.pos.y, d.pos.z], d.count * 3); d.count++; d.trail.geometry.attributes.position.needsUpdate = true; } d.trail.geometry.setDrawRange(0, d.count);
    }
  }
}
