// Sun, sky, fog, rain. Follows the weather coming from the simulation.
import * as T from '../vendor/three.js';
const LOOK = {   //  zenith, horizon, sun strength, sky light, clouds, rain, fog density
  clear: ['#3f7fc4', '#c3d9e8', 2.8, 2.3, .25, 0, .0007], windy: ['#4a80b8', '#c9d8e2', 2.4, 2.3, .5, 0, .0009],
  rain: ['#6d7f8d', '#a9b4ba', 1.0, 2.2, .85, .6, .0024], fog: ['#a9b3b8', '#c9cfd1', .9, 2.4, .8, 0, .0060], storm: ['#434f5b', '#7f8a92', .5, 1.9, 1, 1, .0036] };
export class Sky {
  constructor(scene) {
    this.sun = new T.DirectionalLight('#fff0d8', 3); this.light = new T.HemisphereLight('#cfe3f5', '#6b6a4c', 1.5);
    this.dir = new T.Vector3(.5, .72, .42).normalize(); scene.add(this.sun, this.sun.target, this.light);
    const c = this.sun.shadow.camera; c.left = c.bottom = -150; c.right = c.top = 150; c.near = 10; c.far = 700; this.sun.shadow.bias = -.0006; this.sun.shadow.normalBias = .6;
    scene.fog = this.fog = new T.FogExp2('#c3d9e8', .0007);
    this.u = { top: { value: new T.Color() }, low: { value: new T.Color() }, sun: { value: this.dir }, cloud: { value: .3 }, time: { value: 0 }, glow: { value: 1 } };
    this.dome = new T.Mesh(new T.SphereGeometry(1800, 32, 16), new T.ShaderMaterial({ side: T.BackSide, depthWrite: false, fog: false, uniforms: this.u,
      vertexShader: 'varying vec3 v; void main(){ v=position; gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.); }',
      fragmentShader: `varying vec3 v; uniform vec3 top,low,sun; uniform float cloud,time,glow;
      float h(vec2 p){return fract(sin(dot(p,vec2(127.1,311.7)))*43758.5);} float n(vec2 p){vec2 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);return mix(mix(h(i),h(i+vec2(1,0)),f.x),mix(h(i+vec2(0,1)),h(i+vec2(1,1)),f.x),f.y);}
      void main(){ vec3 d=normalize(v); float e=max(d.y,0.); vec3 c=mix(low,top,pow(e,.55)); float s=max(dot(d,sun),0.); c+=glow*(vec3(1.,.85,.6)*pow(s,350.)*1.5+vec3(1.,.8,.5)*pow(s,8.)*.12);
      if(d.y>.02){vec2 p=d.xz/(d.y+.12)*1.6+time*.006; float f=.5*n(p)+.25*n(p*2.1)+.13*n(p*4.3)+.07*n(p*8.7); float k=smoothstep(.72-cloud*.5,.95-cloud*.35,f)*smoothstep(.02,.2,d.y); c=mix(c,mix(vec3(.97),low*.95,cloud*.75),k*.85);}
      gl_FragColor=vec4(c,1.);
      #include <colorspace_fragment>
      }` }));
    scene.add(this.dome);
    const N = 2600, p = new Float32Array(N * 6); this.seed = Float32Array.from({ length: N * 3 }, Math.random);
    this.rain = new T.LineSegments(new T.BufferGeometry().setAttribute('position', new T.BufferAttribute(p, 3)), new T.LineBasicMaterial({ color: '#dbe6ee', transparent: true, opacity: .35, fog: false }));
    this.rain.frustumCulled = false; scene.add(this.rain); this.now = LOOK.clear.map(v => typeof v === 'string' ? new T.Color(v) : v); this.t = 0;
  }
  update(dt, weather, wind, eye, focus, moving, overview) {
    const to = LOOK[weather] || LOOK.clear, k = Math.min(1, dt / 2.5), n = this.now; if (moving) this.t += dt;
    to.forEach((v, i) => { if (typeof v === 'string') n[i].lerp(new T.Color(v), k); else n[i] += (v - n[i]) * k; });
    this.u.top.value.copy(n[0]); this.u.low.value.copy(n[1]); this.sun.intensity = n[2]; this.light.intensity = n[3]; this.u.cloud.value = n[4]; this.u.glow.value = n[2] / 3; this.u.time.value = this.t;
    this.fog.color.copy(n[1]); this.fog.density = overview ? n[6] * .2 : n[6]; this.dome.position.copy(eye);
    this.sun.target.position.copy(focus); this.sun.position.copy(focus).addScaledVector(this.dir, 300);
    this.rain.visible = n[5] > .03 && !overview;
    if (this.rain.visible) {
      const a = this.rain.geometry.attributes.position, S = 70, w = wind || [0, 0]; const m = Math.floor(this.seed.length / 3 * n[5]);
      for (let i = 0; i < m; i++) { const f = (this.seed[i * 3 + 1] - this.t * .55) % 1, y = eye.y + ((f + 1) % 1 - .5) * S, x = eye.x + (this.seed[i * 3] - .5) * S, z = eye.z + (this.seed[i * 3 + 2] - .5) * S; a.setXYZ(i * 2, x, y, z); a.setXYZ(i * 2 + 1, x + w[0] * .05, y - 1.3, z - w[1] * .05); }
      a.needsUpdate = true; this.rain.geometry.setDrawRange(0, m * 2);
    }
  }
}
