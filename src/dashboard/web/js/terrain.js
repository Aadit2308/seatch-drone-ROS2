// The map: ground with level of detail, buildings, trees, distant hills. Coordinates are ENU metres (z up).
import * as T from '../vendor/three.js';

export class HeightMap {
  constructor(m) {
    this.n = m.n; this.size = m.size;
    const raw = Uint8Array.from(atob(m.heights), c => c.charCodeAt(0));
    this.h = Float32Array.from(raw, v => v / 255 * m.height);
  }
  at(x, y) {
    const k = this.n - 1, s = this.size;
    const c = Math.min(k - 1e-3, Math.max(0, (x + s / 2) / s * k)), r = Math.min(k - 1e-3, Math.max(0, (s / 2 - y) / s * k));
    const i = c | 0, j = r | 0, a = c - i, b = r - j, h = this.h, n = this.n;
    return (h[j * n + i] * (1 - a) + h[j * n + i + 1] * a) * (1 - b) + (h[(j + 1) * n + i] * (1 - a) + h[(j + 1) * n + i + 1] * a) * b;
  }
  normal(x, y) {       // wide sampling hides the 8-bit steps of the heightmap
    const d = 2.4;
    return new T.Vector3(this.at(x - d, y) - this.at(x + d, y), this.at(x, y - d) - this.at(x, y + d), 2 * d).normalize();
  }
  /** First point where a ray (ENU) meets the ground, or null. */
  hit(o, d) {
    let t = 0, prev = 0;
    for (let i = 0; i < 900; i++) {
      const x = o.x + d.x * t, y = o.y + d.y * t, z = o.z + d.z * t, inside = Math.abs(x) <= this.size / 2 && Math.abs(y) <= this.size / 2;
      const gap = z - (inside ? this.at(x, y) : 0);
      if (gap <= 0) {
        if (!inside) return null;
        let a = prev, b = t;
        for (let k = 0; k < 14; k++) { const m = (a + b) / 2; if (o.z + d.z * m > this.at(o.x + d.x * m, o.y + d.y * m)) a = m; else b = m; }
        return new T.Vector3(o.x + d.x * b, o.y + d.y * b, o.z + d.z * b);
      }
      prev = t; t += Math.max(0.4, gap * 0.35);
      if (t > 1500) break;
    }
    return null;
  }
}

function noiseTexture() {
  const c = document.createElement('canvas'); c.width = c.height = 128;
  const g = c.getContext('2d'), d = g.createImageData(128, 128);
  for (let i = 0; i < d.data.length; i += 4) { const v = 150 + Math.random() * 105; d.data[i] = d.data[i + 1] = d.data[i + 2] = v; d.data[i + 3] = 255; }
  g.putImageData(d, 0, 0);
  const t = new T.CanvasTexture(c); t.wrapS = t.wrapT = T.RepeatWrapping; t.generateMipmaps = true; return t;
}

/** 8 x 8 chunks, three detail levels each, with skirts that hide the cracks between levels. */
export function buildGround(map, texture) {
  const group = new T.Group(), chunks = 8, cells = (map.n - 1) / chunks, step = map.size / (map.n - 1);
  const mat = new T.MeshLambertMaterial({ map: texture });
  const detail = { value: noiseTexture() };
  mat.onBeforeCompile = s => {
    s.uniforms.detailMap = detail;
    s.fragmentShader = 'uniform sampler2D detailMap;\n' + s.fragmentShader.replace('#include <map_fragment>',
      '#include <map_fragment>\n diffuseColor.rgb *= 0.62 + 0.24*texture2D(detailMap, vMapUv*70.0).r + 0.24*texture2D(detailMap, vMapUv*19.0).r;');
  };
  for (let cy = 0; cy < chunks; cy++) for (let cx = 0; cx < chunks; cx++) {
    const lod = new T.LOD();
    const mx = -map.size / 2 + (cx + .5) * cells * step, my = map.size / 2 - (cy + .5) * cells * step;
    lod.position.set(mx, my, 0);
    [[1, 0], [2, 130], [4, 280]].forEach(([s, dist]) => {
      const n = cells / s, P = [], N = [], U = [], I = [];
      const add = (i, j, drop) => {
        const x = -map.size / 2 + (cx * cells + i * s) * step, y = map.size / 2 - (cy * cells + j * s) * step;
        P.push(x - mx, y - my, map.at(x, y) - drop); const m = map.normal(x, y); N.push(m.x, m.y, m.z);
        U.push((x + map.size / 2) / map.size, (y + map.size / 2) / map.size); return P.length / 3 - 1;
      };
      for (let j = 0; j <= n; j++) for (let i = 0; i <= n; i++) add(i, j, 0);
      for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) { const a = j * (n + 1) + i, b = a + n + 1; I.push(a, b, a + 1, a + 1, b, b + 1); }
      const edge = [];
      for (let i = 0; i < n; i++) edge.push([i, 0]); for (let j = 0; j < n; j++) edge.push([n, j]);
      for (let i = n; i > 0; i--) edge.push([i, n]); for (let j = n; j > 0; j--) edge.push([0, j]);
      const low = edge.map(([i, j]) => add(i, j, 3));
      edge.forEach(([i, j], k) => { const [p, q] = edge[(k + 1) % edge.length], a = j * (n + 1) + i, b = q * (n + 1) + p, c = low[k], d = low[(k + 1) % low.length]; I.push(a, b, c, b, d, c); });
      const g = new T.BufferGeometry();
      g.setAttribute('position', new T.Float32BufferAttribute(P, 3)); g.setAttribute('normal', new T.Float32BufferAttribute(N, 3));
      g.setAttribute('uv', new T.Float32BufferAttribute(U, 2)); g.setIndex(I);
      const m = new T.Mesh(g, mat); m.receiveShadow = true; lod.addLevel(m, dist);
    });
    group.add(lod);
  }
  return group;
}

/** Hills outside the playable map so it does not end in a cliff. Scenery only. */
export function buildBackdrop(map) {
  const rings = 34, seg = 128, P = [], C = [], I = [], half = map.size / 2, col = new T.Color(), grass = new T.Color('#566b3a'), rock = new T.Color('#837c70'), snow = new T.Color('#e6eaf0');
  for (let r = 0; r <= rings; r++) for (let s = 0; s < seg; s++) {
    const a = s / seg * 2 * Math.PI, k = Math.pow(r / rings, 1.8), sq = half / Math.max(Math.abs(Math.cos(a)), Math.abs(Math.sin(a)));
    const d = sq * (1 - k) + (sq * .3 + 1500) * k, x = Math.cos(a) * d, y = Math.sin(a) * d;
    const edge = map.at(Math.max(-half, Math.min(half, x)), Math.max(-half, Math.min(half, y))), f = Math.min(1, (d - sq) / 260);
    const hills = 34 + 30 * Math.sin(x * .011 + 1) * Math.cos(y * .009) + 26 * Math.sin(x * .023 + y * .017) + k * 130 * (0.6 + 0.4 * Math.sin(a * 7 + 2) + .25 * Math.sin(a * 17));
    const z = edge * (1 - f) + Math.max(4, hills) * f - (r === 0 ? .15 : 0);
    P.push(x, y, z); const w = 8 * Math.sin(x * .05) * Math.cos(y * .06);
    col.copy(grass).lerp(rock, T.MathUtils.smoothstep(z + w, 40, 85)).lerp(snow, T.MathUtils.smoothstep(z + w, 90, 125)); C.push(col.r, col.g, col.b);
  }
  for (let r = 0; r < rings; r++) for (let s = 0; s < seg; s++) { const a = r * seg + s, b = r * seg + (s + 1) % seg; I.push(a, a + seg, b, b, a + seg, b + seg); }
  const g = new T.BufferGeometry(); g.setAttribute('position', new T.Float32BufferAttribute(P, 3)); g.setAttribute('color', new T.Float32BufferAttribute(C, 3)); g.setIndex(I); g.computeVertexNormals();
  return new T.Mesh(g, new T.MeshLambertMaterial({ vertexColors: true }));
}

function wallTexture(base, glass, frame) {
  const c = document.createElement('canvas'); c.width = c.height = 128; const g = c.getContext('2d');
  g.fillStyle = base; g.fillRect(0, 0, 128, 128);
  for (let i = 0; i < 500; i++) { g.fillStyle = `rgba(${Math.random() < .5 ? '0,0,0' : '255,255,255'},.05)`; g.fillRect(Math.random() * 128, Math.random() * 128, 5, 2); }
  if (glass) { g.fillStyle = frame; g.fillRect(36, 30, 56, 62); g.fillStyle = glass; g.fillRect(41, 35, 21, 52); g.fillRect(66, 35, 21, 52); g.fillStyle = 'rgba(255,255,255,.25)'; g.fillRect(41, 35, 21, 14); }
  else for (let x = 0; x < 128; x += 16) { g.fillStyle = 'rgba(0,0,0,.13)'; g.fillRect(x, 0, 3, 128); }
  const t = new T.CanvasTexture(c); t.wrapS = t.wrapT = T.RepeatWrapping; t.colorSpace = T.SRGBColorSpace; t.anisotropy = 4; return t;
}

/** Buildings merged per material: a handful of draw calls for the whole map. */
export function buildStructures(obstacles) {
  const group = new T.Group(), sets = {};
  const mats = {
    house: { map: wallTexture('#e6dac2', '#4b5a66', '#8a6a4a') }, block: { map: wallTexture('#c9b79d', '#51626f', '#efe9dc') },
    hangar: { map: wallTexture('#93a1a8', null) }, tower: { map: wallTexture('#dedad0', '#3f5666', '#c44f1c') },
    roof: { color: '#8a4030' }, flat: { color: '#5b5f62' }, mast: { color: '#c5402c' }, lamp: { color: '#ff3b2a', emissive: '#ff2a1a' } };
  const put = (k, g, o, z) => { g.rotateZ(o.yaw || 0); g.translate(o.x, o.y, z); (sets[k] ||= []).push(g.index ? g.toNonIndexed() : g); };
  const box = (sx, sy, h) => {
    const g = new T.BoxGeometry(sx, sy, h), uv = g.attributes.uv, nor = g.attributes.normal, pos = g.attributes.position;
    for (let i = 0; i < uv.count; i++) { const u = Math.abs(nor.getX(i)) > .5 ? pos.getY(i) + sy / 2 : pos.getX(i) + sx / 2; uv.setXY(i, u / 3, (pos.getZ(i) + h / 2) / 3); }
    return g;
  };
  for (const o of obstacles) {
    const h = o.top - o.base;
    if (o.kind === 'tree') continue;
    if (o.kind === 'mast') {
      const c = new T.CylinderGeometry(.18, .4, h, 6); c.rotateX(Math.PI / 2); put('mast', c, o, o.base + h / 2); put('lamp', new T.SphereGeometry(.5, 8, 6), o, o.top);
      continue;
    }
    const gable = o.kind === 'house' ? Math.min(2.6, h * .38) : 0, wall = h - gable - (gable ? 0 : .3);
    put(o.kind, box(o.sx, o.sy, wall), o, o.base + wall / 2);
    if (gable) {
      const a = o.sx / 2 + .35, b = o.sy / 2 + .4, g = new T.BufferGeometry(), v = [];
      const tri = (...p) => p.forEach(q => v.push(...q)), A = [-a, -b, 0], B = [a, -b, 0], C = [a, b, 0], D = [-a, b, 0], E = [-a, 0, gable], F = [a, 0, gable];
      tri(A, B, F, A, F, E, C, D, E, C, E, F, D, A, E, B, C, F); g.setAttribute('position', new T.Float32BufferAttribute(v, 3)); g.setAttribute('uv', new T.Float32BufferAttribute(new Array(v.length / 3 * 2).fill(0), 2)); g.computeVertexNormals();
      put('roof', g, o, o.top - gable);
    } else put('flat', new T.BoxGeometry(o.sx + .4, o.sy + .4, .3), o, o.top - .15);
  }
  for (const [k, list] of Object.entries(sets)) {
    const m = new T.Mesh(T.mergeGeometries(list), new T.MeshLambertMaterial(mats[k])); m.castShadow = m.receiveShadow = true; group.add(m); list.forEach(g => g.dispose());
  }
  return group;
}

/** Instanced trees, detailed near the camera and simple far away. */
export class Trees {
  constructor(obstacles) {
    this.list = obstacles.filter(o => o.kind === 'tree');
    const paint = (g, c) => { const n = g.attributes.position.count, a = new Float32Array(n * 3), k = new T.Color(c); for (let i = 0; i < n; i++) a.set([k.r, k.g, k.b], i * 3); g.setAttribute('color', new T.BufferAttribute(a, 3)); g.deleteAttribute('uv'); return g.toNonIndexed(); };
    const cone = (r, h, z, s, c) => { const g = new T.ConeGeometry(r, h, s); g.rotateX(Math.PI / 2); g.translate(0, 0, z); return paint(g, c); };
    const trunk = () => { const g = new T.CylinderGeometry(.05, .08, .3, 5); g.rotateX(Math.PI / 2); g.translate(0, 0, .15); return paint(g, '#5b4330'); };
    const near = T.mergeGeometries([trunk(), cone(.5, .42, .4, 9, '#2c4a2b'), cone(.4, .38, .6, 9, '#35572f'), cone(.27, .34, .83, 9, '#406536')]);
    const far = T.mergeGeometries([cone(.46, .8, .6, 5, '#34552f')]);
    const mat = new T.MeshLambertMaterial({ vertexColors: true, flatShading: true });
    this.near = new T.InstancedMesh(near, mat, this.list.length); this.far = new T.InstancedMesh(far, mat, this.list.length);
    this.near.castShadow = true; this.near.frustumCulled = this.far.frustumCulled = false;
    this.group = new T.Group(); this.group.add(this.near, this.far); this.reach = 140; this.last = new T.Vector3(1e9, 0, 0);
  }
  update(cam) {                     // cam in ENU
    if (cam.distanceTo(this.last) < 6) return;
    this.last.copy(cam); let a = 0, b = 0; const m = new T.Matrix4(), q = new T.Quaternion(), up = new T.Vector3(0, 0, 1), c = new T.Color();
    this.list.forEach((o, i) => {
      const h = o.top - o.base; q.setFromAxisAngle(up, i * 2.4); m.compose(new T.Vector3(o.x, o.y, o.base), q, new T.Vector3(o.sx, o.sx, h));
      c.setHSL(.29 + .05 * Math.sin(i * 7), .1, .75 + .2 * Math.sin(i * 3.1));
      if (Math.hypot(o.x - cam.x, o.y - cam.y, o.base - cam.z) < this.reach) { this.near.setMatrixAt(a, m); this.near.setColorAt(a++, c); } else { this.far.setMatrixAt(b, m); this.far.setColorAt(b++, c); }
    });
    for (const [x, n] of [[this.near, a], [this.far, b]]) { x.count = n; x.instanceMatrix.needsUpdate = true; if (x.instanceColor) x.instanceColor.needsUpdate = true; }
  }
}
