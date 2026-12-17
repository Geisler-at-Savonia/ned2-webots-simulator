// The 3D view of the robot and its table, and the handles that drag the gripper with the mouse.
// It shows what the simulator reports and calculates no movement itself. ned2_panel.html loads it when it is needed.
// Uses three.js 0.181.2 (MIT licence, three-LICENSE.txt). model.json comes from tools/make_view.py.
// Everything is in metres in the robot's base frame, z up, as in PyNiryo.
import * as THREE from './three.module.min.js';

const { Vector3, Matrix4, Group, Mesh, Color } = THREE;
const HOME = { around: -0.8, up: 0.42, far: 0.98, at: [0.13, 0.0, 0.15] };         // where the picture is taken from
const VIEWS = { reset: HOME, above: { around: -Math.PI, up: 1.5, far: 1.1, at: [0.17, 0, 0.05] }, side: { around: -Math.PI / 2, up: 0.06, far: 1.0, at: [0.17, 0, 0.17] } };
const PART = { red: '#cf2b2b', green: '#1f8f3d', blue: '#1f54cf' };
const LOOK = { blue: ['#1a64cc', 0.42, 0.0], dark: ['#1a1b1e', 0.5, 0.0], metal: ['#b4b8bf', 0.32, 0.75], light: ['#e2e2dc', 0.5, 0.0], lamp: ['#3f8cff', 0.4, 0.0], jaw: ['#2c2d31', 0.45, 0.0] };
const AXIS = { x: '#e5484d', y: '#30a46c', z: '#3e7bfa' };
const HANDLE = { ball: '#ffb224', ring: '#b07cff', bad: '#e5484d' };
const PATH = { calm: '#2f7de1', lit: '#ff8a1f' };
const WAYS = { x: 'x', y: 'y', z: 'z', ring: 'turn', ball: 'drag me' };
const LOW = 0.26;                   // seen from lower than this (radians), the ball moves in the plane of the picture
const bytes = text => Uint8Array.from(atob(text), c => c.charCodeAt(0)).buffer;

export async function open(hooks) { // hooks: send(what, values), say(text, bad), pick(line), version
  const here = name => new URL(name, import.meta.url).href;
  const answer = await fetch(here('model.json?' + hooks.version));
  if (!answer.ok) throw new Error('model.json is missing');
  const model = await answer.json();
  const root = document.createElement('div'), words = {};
  root.className = 'view3d';
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });        // throws when there is no WebGL
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  const canvas = renderer.domElement;
  canvas.tabIndex = 0;
  canvas.setAttribute('aria-label', 'The robot in 3D. The same movements are possible with the buttons under “Move by hand”.');
  root.append(canvas);
  for (const key of ['x', 'y', 'z', 'height']) { words[key] = document.createElement('span'); words[key].className = 'word ' + key; root.append(words[key]); }

  // ---------------------------------------------------------------- light
  const scene = new THREE.Scene(), eye = new THREE.PerspectiveCamera(38, 1, 0.02, 12);
  eye.up.set(0, 0, 1);
  const studio = new THREE.Scene();                       // soft lamps around the scene, seen only as reflections
  const lamp = (size, at, power) => { const m = new Mesh(new THREE.BoxGeometry(...size), new THREE.MeshBasicMaterial({ color: new Color(power, power, power) })); m.position.set(...at); studio.add(m); };
  studio.add(new Mesh(new THREE.SphereGeometry(20, 16, 8), new THREE.MeshBasicMaterial({ color: new Color(0.62, 0.64, 0.68), side: THREE.BackSide })));
  lamp([8, 8, 0.1], [0, 0, 9], 5); lamp([0.1, 6, 4], [9, 2, 4], 2.5); lamp([6, 0.1, 4], [-2, -9, 3], 1.8);
  const maker = new THREE.PMREMGenerator(renderer);
  scene.environment = maker.fromScene(studio, 0.04).texture;
  scene.environmentIntensity = 0.42;
  maker.dispose();
  const sun = new THREE.DirectionalLight('#fff6ea', 2.1);
  sun.position.set(0.35, -0.75, 1.5); sun.target.position.set(0.15, 0, 0);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048); sun.shadow.radius = 5; sun.shadow.bias = -0.0004; sun.shadow.normalBias = 0.002;
  Object.assign(sun.shadow.camera, { left: -0.75, right: 0.75, top: 0.75, bottom: -0.75, near: 0.4, far: 3 });
  scene.add(sun, sun.target);

  // ---------------------------------------------------------------- building blocks
  const stuff = (colour, rough = 0.6, metal = 0, more = {}) => new THREE.MeshStandardMaterial({ color: colour, roughness: rough, metalness: metal, ...more });
  const linear = c => new Color().setRGB(...c);
  const solid = (geometry, material, shadow = true) => { const m = new Mesh(geometry, material); m.castShadow = m.receiveShadow = shadow; return m; };
  const block = (size, at, material) => { const m = solid(new THREE.BoxGeometry(...size), material); m.position.set(...at); return m; };
  const rod = (radius, length, material, parts = 32) => solid(new THREE.CylinderGeometry(radius, radius, length, parts).rotateX(Math.PI / 2), material);
  const fixed = (object, numbers) => { object.matrix.fromArray(numbers); object.matrixAutoUpdate = false; return object; };
  const picture = name => { const t = new THREE.TextureLoader().load(here(name), () => draw()); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8; return t; };
  const looks = Object.fromEntries(Object.entries(LOOK).map(([name, values]) => [name, stuff(...values)]));
  const shapes = {};
  for (const [name, m] of Object.entries(model.meshes)) {
    const p = new Uint16Array(bytes(m.points)), ways = new Int8Array(bytes(m.ways)), g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(Float32Array.from(p, (v, i) => m.low[i % 3] + v * m.scale), 3));
    g.setAttribute('normal', new THREE.BufferAttribute(Float32Array.from(ways, v => v / 127), 3));
    g.setIndex(new THREE.BufferAttribute(m.wide ? new Uint32Array(bytes(m.triangles)) : new Uint16Array(bytes(m.triangles)), 1));
    shapes[name] = g;
  }
  const table = block([0.9, 0.8, 0.03], [0.15, 0, -0.0152], stuff('#bfa989', 0.8));
  scene.add(table);

  // ---------------------------------------------------------------- the robot
  const joints = [], grip = [];                           // the turning parts; what the mouse can take hold of
  let parent = scene;
  model.links.forEach((link, n) => {
    const place = fixed(new Group(), link.place), turn = new Group();
    place.add(turn); parent.add(place);
    for (const shape of link.shapes) {
      const m = fixed(solid(shapes[shape.mesh], looks[shape.look]), shape.place);
      turn.add(m);
      if (n === model.links.length - 1) grip.push(m);
    }
    if (n) joints.push(turn);
    if (n === model.camera.link) {
      const box = fixed(new Group(), model.camera.place), lens = rod(0.008, 0.003, stuff('#08090c', 0.1));
      lens.rotation.y = Math.PI / 2; lens.position.x = 0.005;
      box.add(block([0.009, 0.037, 0.037], [0, 0, 0], looks.dark), lens);
      turn.add(box);
    }
    parent = turn;
  });
  const hand = parent, body = new Group(), last = grip.length;
  hand.add(body);
  let mounted = '', pieces_ = [], fingers = [0, 0];
  function mount(key) {                                   // put this tool on the arm
    if (key === mounted) return;
    mounted = key; pieces_ = []; body.clear(); grip.length = last;
    const add = (into, s) => { const m = solid(shapes[s.mesh], looks[s.look]); into.add(m); grip.push(m); return m; };
    for (const s of model.tools[key].body) fixed(add(body, s), s.place);
    for (const p of model.tools[key].pieces) {
      const g = new Group(), half = new Group();
      half.rotation.z = p.half ? Math.PI : 0;
      g.add(half); body.add(g);
      p.shapes.forEach(s => add(half, s));
      pieces_.push({ g, p });
    }
    jaws();
  }
  function jaws() {                                       // where the jaws and the arms that carry them are now
    const t = model.tools[mounted];
    for (const { g, p } of pieces_) {
      const k = Math.max(0, Math.min(1, (fingers[p.side > 0 ? 0 : 1] - t.from) / (t.to - t.from))) * (p.at.length - 1), n = Math.min(Math.floor(k), p.at.length - 2);
      const [x, y, z, turn, long] = p.at[n].map((v, i) => v + (k - n) * (p.at[n + 1][i] - v));
      g.position.set(x, y, z); g.rotation.x = turn; g.scale.z = long;
    }
  }
  mount('GRIPPER_1');
  const glow = stuff('#c8ccd2', 0.4);
  const ring = solid(new THREE.CylinderGeometry(model.ring.radius, model.ring.radius, 0.004, 64, 1, true).rotateX(Math.PI / 2), glow, false);
  ring.position.z = model.ring.height;
  scene.add(ring);
  const flange = new Matrix4().fromArray(model.flange), tcp = new Matrix4();
  const tool = new Matrix4(), tip = new Vector3();        // where the tool tip is now

  // ---------------------------------------------------------------- the things on the table
  const things = new Group(), parts = new Map(), belts = new Map();
  scene.add(things);
  const pictures = { sheet: picture('workspace_1.jpg'), belt: picture('belt.png'), first: picture('clip_marker_first.png'), other: picture('clip_marker.png') };
  const black = stuff('#1b1c20', 0.6);
  let built = '';
  const pieces = (list, into) => {
    for (const s of list) {
      const m = s.box ? block(s.box, s.at, stuff(linear(s.colour), 0.55)) : rod(...s.rod, stuff(linear(s.colour), 0.5));
      if (s.rod) { m.position.set(...s.at); m.quaternion.setFromAxisAngle(new Vector3(...s.turn), s.turn[3]); }
      into.add(m);
    }
  };
  function sheet(t) {
    const g = new Group(), paper = new THREE.BufferGeometry(), half = 0.105;
    paper.setAttribute('position', new THREE.Float32BufferAttribute([-half, half, 0, -half, -half, 0, half, -half, 0, half, half, 0], 3));
    paper.setAttribute('uv', new THREE.Float32BufferAttribute([0, 0, 1, 0, 1, 1, 0, 1], 2));
    paper.setAttribute('normal', new THREE.Float32BufferAttribute([0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1], 3));
    paper.setIndex([0, 1, 2, 0, 2, 3]);
    const m = new Mesh(paper, stuff('#d2d2d2', 0.95, 0, { map: pictures.sheet }));
    m.receiveShadow = true; m.position.z = (t.height || 0) + 0.0006;
    g.add(m);
    if (t.height) g.add(block([0.21, 0.21, t.height], [0, 0, t.height / 2], black));
    return g;
  }
  function belt(t) {
    const g = new Group(), map = pictures.belt.clone(), sensor = t.sensor === undefined ? 0.12 : t.sensor;
    map.wrapS = THREE.RepeatWrapping; map.repeat.set(7, 1);
    pieces(model.belt.shapes, g);
    const band = new Mesh(new THREE.PlaneGeometry(0.70, 0.14), stuff('#ffffff', 0.9, 0, { map }));
    band.receiveShadow = true; band.position.z = model.belt.top + 0.0004;
    const eyes = new Group(), beam = new Mesh(new THREE.BoxGeometry(0.0012, 0.15, 0.0012), new THREE.MeshBasicMaterial({ color: '#ff5a4d' }));
    pieces(model.belt.eye, eyes);
    beam.position.set(0, -0.005, model.belt.top + 0.008);
    eyes.add(beam); eyes.position.x = sensor;
    g.add(band, eyes);
    if (t.markers !== false) {
      const [along, across, first] = Array.isArray(t.markers) ? t.markers : [0.11, 0.176, 0], top = model.belt.clip_top;
      [[1, -1], [-1, -1], [-1, 1], [1, 1]].forEach(([a, b], k) => {
        const x = sensor + a * along / 2, y = b * across / 2, disc = rod(0.017, 0.0042, black);
        disc.position.set(x, y, top - 0.0022);
        const face = new Mesh(new THREE.CircleGeometry(0.0165, 32), stuff('#ffffff', 0.95, 0, { map: k === first ? pictures.first : pictures.other }));
        face.position.set(x, y, top + 0.0004);
        g.add(block([0.030, 0.022, 0.022], [x, b * 0.074, 0.030], black), block([0.010, 0.012, 0.026], [x, y, 0.048], black), disc, face);
      });
    }
    belts.set(t.n, { map, beam });
    return g;
  }
  function part(t) {
    const m = solid(t.shape === 'circle' ? new THREE.CylinderGeometry(0.015, 0.015, 0.012, 48).rotateX(Math.PI / 2) : new THREE.BoxGeometry(0.03, 0.03, 0.012), stuff(PART[t.colour], 0.5));
    m.matrixAutoUpdate = false;
    m.matrix.makeRotationZ(t.turn * Math.PI / 180).setPosition(t.x, t.y, t.z || 0.006);
    parts.set(t.n, m);
    return m;
  }
  const outlines = new Group();                           // where the robot believes a workspace is, when that is not where it lies
  scene.add(outlines);
  let outlined = '';

  // ---------------------------------------------------------------- the handles at the tool tip
  const handles = new Group(), frameAxes = new Group(), targets = [];
  const paint = {};
  const overlay = (colour, opacity = 0.95) => new THREE.MeshBasicMaterial({ color: colour, transparent: true, opacity, depthTest: false, depthWrite: false });
  function handle(key, colour, shown, grab) {             // what is seen, and a wider invisible body that is easier to hit
    paint[key] = overlay(colour);
    const g = new Group();
    for (const geometry of shown) { const m = new Mesh(geometry, paint[key]); m.renderOrder = key === 'ball' ? 12 : 11; g.add(m); }
    const body = new Mesh(grab, new THREE.MeshBasicMaterial({ visible: false }));
    body.userData.key = key;
    targets.push(body); g.add(body);
    return g;
  }
  // Sizes in screen pixels; the group is scaled so that they stay the same from near and far.
  const arrow = (key, turn) => handle(key, AXIS[key], [new THREE.CylinderGeometry(1.6, 1.6, 46, 12).translate(0, 37, 0), new THREE.ConeGeometry(6.5, 17, 20).translate(0, 68, 0)].map(turn),
    turn(new THREE.CylinderGeometry(10, 10, 66, 8).translate(0, 48, 0)));
  const arrows = new Group(), upright = new Group();
  arrows.add(arrow('x', g => g.rotateZ(-Math.PI / 2)), arrow('y', g => g), arrow('z', g => g.rotateX(Math.PI / 2)));
  upright.add(handle('ring', HANDLE.ring, [new THREE.TorusGeometry(92, 1.7, 8, 96)], new THREE.TorusGeometry(92, 9, 6, 48)),
    handle('ball', HANDLE.ball, [new THREE.SphereGeometry(8.5, 24, 16)], new THREE.SphereGeometry(15, 12, 8)));
  handles.add(arrows, upright);
  handles.visible = false;
  const plumb = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new Vector3(), new Vector3(0, 0, -1)]), new THREE.LineBasicMaterial({ color: '#ffffff', transparent: true, opacity: 0.75 }));
  const foot = new Mesh(new THREE.RingGeometry(0.0065, 0.0085, 40), new THREE.MeshBasicMaterial({ color: '#ffffff', transparent: true, opacity: 0.85 }));
  const string = new Mesh(new THREE.CylinderGeometry(1, 1, 1, 8).rotateX(Math.PI / 2), overlay(HANDLE.ball, 0.8));         // from the tip to the mouse
  string.visible = false; string.renderOrder = 10;
  function axes(into, size) {                             // three small arrows: x red, y green, z blue
    for (const key of 'xyz') {
      const look = overlay(AXIS[key], 0.8), way = { x: g => g.rotateZ(-Math.PI / 2), y: g => g, z: g => g.rotateX(Math.PI / 2) }[key];
      for (const geometry of [new THREE.CylinderGeometry(0.0012, 0.0012, size, 8).translate(0, size / 2, 0), new THREE.ConeGeometry(0.004, 0.011, 16).translate(0, size + 0.005, 0)]) {
        const m = new Mesh(way(geometry), look); m.renderOrder = 9; into.add(m);
      }
    }
    into.matrixAutoUpdate = false;
    return into;
  }
  axes(frameAxes, 0.05);                                  // the chosen frame, at its origin
  scene.add(handles, plumb, foot, string, frameAxes);

  // ---------------------------------------------------------------- the planned path of the program
  // Quiet as long as nobody asks: one thin line and a dot for each target. Names and directions only for the line of the
  // program that the cursor is in, or that runs, and for the dot under the mouse.
  const path = new Group(), shownAxes = [], labels = [];
  const calm = new THREE.MeshBasicMaterial({ color: PATH.calm, transparent: true, opacity: 0.5, depthWrite: false }), bright = overlay(PATH.lit, 0.95);
  const dot = new THREE.SphereGeometry(1, 16, 12);
  let dots = [], lit = () => false, near = null, coding = false, shownTarget = null;
  scene.add(path);
  for (let n = 0; n < 4; n++) {
    const word = document.createElement('span');
    word.className = 'word target'; root.append(word); labels.push(word);
    shownAxes.push(axes(new Group(), 0.032)); scene.add(shownAxes[n]);
  }
  function plan(steps) {
    path.traverse(o => { if (o.geometry && o.geometry !== dot) o.geometry.dispose(); });
    path.clear(); dots = []; near = null;
    for (const [n, step] of steps.entries()) {
      const points = step.points.map(p => new Vector3(p[0] / 1000, p[1] / 1000, p[2] / 1000)).filter((p, n, all) => !n || p.distanceTo(all[n - 1]) > 0.0005);
      if (points.length > 1) {
        const line = new Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(points), Math.min(4 * points.length, 160), 0.0009, 5), calm);
        line.userData.step = [n, step.lines];
        path.add(line);
      }
      const at = new Vector3(...step.at.slice(0, 3)), same = dots.find(d => d.at.distanceTo(at) < 0.002);
      if (same) { same.steps.push([n, step.lines]); continue; }
      const ball = new Mesh(dot, calm);
      ball.position.copy(at);
      path.add(ball);
      dots.push({ at, ball, steps: [[n, step.lines]], line: step.lines[0], target: step.at, t: step.t, name: step.label || step.at.slice(0, 3).map(v => v.toFixed(3)).join(', ') });
    }
    light(lit);
  }
  function light(which) {                                 // which(number of the step, its lines): is it looked at now?
    lit = which;
    const on = ([n, lines]) => coding && lit(n, lines);
    for (const o of path.children) if (o.userData.step) { o.material = on(o.userData.step) ? bright : calm; o.renderOrder = o.material === bright ? 8 : 0; }
    for (const d of dots) { d.lit = d.steps.some(on); d.ball.material = d.lit || d === near ? bright : calm; d.ball.renderOrder = d.lit || d === near ? 8 : 0; }
    draw();
  }
  const named = () => shownTarget ? [shownTarget] : coding ? [...(near ? [near] : []), ...dots.filter(d => d.lit && d !== near)].slice(0, 4) : [];
  function dotUnder(e) {
    const box = canvas.getBoundingClientRect(), [x, y] = [e.clientX - box.left, e.clientY - box.top];
    let best = null, least = 11;
    for (const d of coding ? dots : []) {
      const p = d.at.clone().project(eye), far = Math.hypot((p.x + 1) / 2 * box.width - x, (1 - p.y) / 2 * box.height - y);
      if (p.z < 1 && far < least) { least = far; best = d; }
    }
    return best;
  }

  // ---------------------------------------------------------------- drawing, only when something has changed
  let state = null, view = { ...HOME, at: new Vector3(...HOME.at) }, wide = 1, high = 1, planned = false, shown = true;
  let over = null, drag = null, beat = 0, ids = Date.now() % 1e6, reason = '';
  function draw() { if (!planned && shown) { planned = true; requestAnimationFrame(paintAll); } }
  function paintAll() {
    planned = false;
    if (!root.isConnected || !wide || !high) return;
    const far = view.far * Math.max(1, 1.35 / (wide / high));                        // a narrow picture is taken from further away
    eye.position.set(Math.cos(view.up) * Math.cos(view.around), Math.cos(view.up) * Math.sin(view.around), Math.sin(view.up)).multiplyScalar(far).add(view.at);
    eye.lookAt(view.at);
    eye.updateMatrixWorld();
    scene.updateMatrixWorld();
    tool.copy(hand.matrixWorld).multiply(flange).multiply(tcp);
    tip.setFromMatrixPosition(tool);
    const at = drag ? drag.to : tip, scale = 2 * Math.tan(eye.fov * Math.PI / 360) * at.distanceTo(eye.position) / high;
    handles.position.copy(at); handles.scale.setScalar(scale);
    handles.visible = !reason && !coding;
    path.visible = coding;
    for (const d of dots) d.ball.scale.setScalar(2 * Math.tan(eye.fov * Math.PI / 360) * d.at.distanceTo(eye.position) / high * (d.lit || d === near ? 5 : 3.4));
    const told = named();
    shownAxes.forEach((g, n) => { g.visible = n < told.length; if (g.visible) g.matrix.copy(pose(told[n].target)); });
    for (const key in paint) {
      const bad = drag && state.blocked && key === (drag.key === 'grip' ? 'ball' : drag.key);
      paint[key].color.set(bad ? HANDLE.bad : AXIS[key] || HANDLE[key]);
      paint[key].opacity = drag ? (drag.key === key || drag.key === 'grip' && key === 'ball' ? 1 : 0.25) : over === key ? 1 : over ? 0.55 : 0.85;
      if (!bad && (over === key || drag && drag.key === key)) paint[key].color.lerp(new Color('#ffffff'), 0.35);
    }
    plumb.position.copy(tip); plumb.scale.z = Math.max(tip.z, 0.0001); foot.position.set(tip.x, tip.y, 0.0016);
    plumb.visible = foot.visible = tip.z > 0.004 && Math.abs(tip.x - 0.15) < 0.45 && Math.abs(tip.y) < 0.4;
    string.visible = !!drag && drag.to.distanceTo(tip) > 0.004;
    if (string.visible) {
      string.position.copy(tip).lerp(drag.to, 0.5); string.lookAt(drag.to);
      string.scale.set(1.2 * scale, 1.2 * scale, tip.distanceTo(drag.to));
      string.material.color.set(state.blocked ? HANDLE.bad : HANDLE.ball);
    }
    scene.updateMatrixWorld();
    renderer.render(scene, eye);
    const write = (key, spot, text) => {
      const p = spot && spot.clone().project(eye), e = words[key] || key;
      e.style.display = p && p.z < 1 ? '' : 'none';
      if (p) { e.textContent = text; e.style.transform = `translate(${((p.x + 1) / 2 * wide).toFixed(1)}px, ${((1 - p.y) / 2 * high).toFixed(1)}px)`; }
    };
    for (const key of 'xyz') write(key, handles.visible && new Vector3(...[...'xyz'].map(a => a === key ? 87 : 0)).applyMatrix4(arrows.matrixWorld), key);
    labels.forEach((word, n) => write(word, n < told.length && told[n].at, !told[n] ? '' : told[n] === near ? `${near.name} · line ${near.line} · after ${near.t.toFixed(1)} s` : told[n].name));
    write('height', plumb.visible && !reason && (drag || over) && new Vector3(tip.x, tip.y, Math.min(tip.z / 2, 0.06)), Math.round(tip.z * 1000) + ' mm above the table');
  }
  new ResizeObserver(() => {
    const box = root.getBoundingClientRect();
    [wide, high] = [Math.round(box.width), Math.round(box.height)];
    if (!wide || !high) return;
    renderer.setPixelRatio(Math.min(devicePixelRatio || 1, 2));
    renderer.setSize(wide, high, false);
    eye.aspect = wide / high; eye.updateProjectionMatrix();
    draw();
  }).observe(root);
  canvas.addEventListener('webglcontextrestored', draw);

  // ---------------------------------------------------------------- the mouse
  const caster = new THREE.Raycaster();
  function aim(e) {
    const box = canvas.getBoundingClientRect();
    caster.setFromCamera(new THREE.Vector2((e.clientX - box.left) / box.width * 2 - 1, 1 - (e.clientY - box.top) / box.height * 2), eye);
    return caster.ray;
  }
  function under(e) {               // the handle under the mouse, or "grip" for the gripper itself
    if (reason || !state || coding) return null;
    aim(e);
    const hits = caster.intersectObjects(targets, false);
    if (hits.length) return (hits.find(h => h.object.userData.key === 'ball') || hits[0]).object.userData.key;
    return caster.intersectObjects(grip, false).length ? 'grip' : null;
  }
  const axisOf = key => new Vector3().setFromMatrixColumn(arrows.matrixWorld, 'xyz'.indexOf(key)).normalize();
  function spot(ray) {              // where the mouse points, in the plane or on the line this handle moves in
    const d = drag;
    if (d.axis) {                   // the point of the line that is nearest to the mouse's ray
      const w = d.from.clone().sub(ray.origin), b = d.axis.dot(ray.direction), k = 1 - b * b;
      return k < 0.01 ? null : d.from.clone().addScaledVector(d.axis, (b * ray.direction.dot(w) - d.axis.dot(w)) / k);
    }
    const p = ray.intersectPlane(d.plane, new Vector3());
    return p && p.distanceTo(eye.position) < 4 ? p : null;
  }
  const limit = (v, low, high_) => Math.max(low, Math.min(high_, v));
  function follow(e) {
    const p = spot(aim(e)), d = drag;
    if (!p) return;
    if (d.key === 'ring') {
      const angle = Math.atan2(p.y - d.from.y, p.x - d.from.x);
      if (d.last !== null) d.turn += Math.atan2(Math.sin(angle - d.last), Math.cos(angle - d.last));
      d.last = angle;
    } else {
      if (!d.grab) d.grab = p.clone().sub(d.from);        // so that the gripper does not jump to the mouse
      d.to.copy(p).sub(d.grab);
      d.to.set(limit(d.to.x, -0.5, 0.5), limit(d.to.y, -0.5, 0.5), limit(d.to.z, 0.001, 0.6));
    }
    tell();
    draw();
  }
  function tell(last) {
    const d = drag;
    if (!last && Date.now() - d.told < 30) return;
    d.told = Date.now();
    hooks.send('drag', { id: d.id, at: [d.to.x, d.to.y, d.to.z].map(v => +v.toFixed(5)), turn: +d.turn.toFixed(4), ...(last ? { last: true } : {}) });
  }
  function drop() {
    if (!drag) return;
    clearInterval(beat);
    if (drag.moved) tell(true);
    drag = null;
    guide();
    draw();
  }
  let moving = null;                // turning or shifting the picture
  canvas.addEventListener('pointerdown', e => {
    if (e.button > 2) return;
    canvas.focus({ preventScroll: true });
    canvas.setPointerCapture(e.pointerId);
    const key = e.button === 0 && !e.shiftKey ? under(e) : null, target = e.button === 0 && !e.shiftKey ? dotUnder(e) : null;
    if (target) { hooks.pick(target.line); return; }
    if (!key) { moving = { x: e.clientX, y: e.clientY, shift: e.button !== 0 || e.shiftKey }; canvas.style.cursor = 'grabbing'; return; }
    drag = { key, id: ++ids, from: tip.clone(), to: tip.clone(), turn: 0, last: null, told: 0, moved: false, x: e.clientX, y: e.clientY, grab: null,
      axis: 'xyz'.includes(key) ? axisOf(key) : null };
    const flat = key === 'ring' || view.up > LOW ? new Vector3(0, 0, 1) : eye.getWorldDirection(new Vector3());
    drag.plane = new THREE.Plane().setFromNormalAndCoplanarPoint(flat, tip);
    const first = spot(aim(e));
    if (first && key === 'ring') drag.last = Math.atan2(first.y - tip.y, first.x - tip.x);
    else if (first) drag.grab = first.sub(tip);
    canvas.style.cursor = 'grabbing';
    draw();
  });
  canvas.addEventListener('pointermove', e => {
    if (drag) {
      if (!drag.moved) {
        if (Math.hypot(e.clientX - drag.x, e.clientY - drag.y) < 3) return;
        drag.moved = true;
        beat = setInterval(() => tell(), 100);            // also while the mouse rests: without news the arm stops
      }
      follow(e);
    } else if (moving) {
      const [dx, dy] = [e.clientX - moving.x, e.clientY - moving.y];
      [moving.x, moving.y] = [e.clientX, e.clientY];
      if (moving.shift) {
        const step = 2 * Math.tan(eye.fov * Math.PI / 360) * view.far / high;
        view.at.addScaledVector(new Vector3().setFromMatrixColumn(eye.matrixWorld, 0), -dx * step).addScaledVector(new Vector3().setFromMatrixColumn(eye.matrixWorld, 1), dy * step);
        view.at.clampScalar(-0.6, 0.9);
      } else {
        view.around -= dx * 0.008;
        view.up = limit(view.up + dy * 0.008, 0.02, 1.55);
      }
      draw();
    } else if (e.pointerType === 'mouse') {
      const now = under(e), spot = dotUnder(e);
      if (spot !== near) { near = spot; canvas.style.cursor = near ? 'pointer' : ''; light(lit); }
      if (now !== over) { over = now; canvas.style.cursor = now ? 'grab' : ''; canvas.title = ''; draw(); }
    }
  });
  const let_go = () => { drop(); moving = null; canvas.style.cursor = over ? 'grab' : ''; };
  canvas.addEventListener('pointerup', let_go);
  canvas.addEventListener('pointercancel', let_go);
  canvas.addEventListener('lostpointercapture', let_go);
  canvas.addEventListener('pointerleave', () => { if (!drag && over) { over = null; draw(); } if (near) { near = null; light(lit); } });
  canvas.addEventListener('contextmenu', e => e.preventDefault());
  window.addEventListener('blur', let_go);
  canvas.addEventListener('wheel', e => {                 // the page scrolls as usual until the picture has been clicked
    if (document.activeElement !== canvas && !e.ctrlKey) return;
    e.preventDefault();
    view.far = limit(view.far * Math.exp(limit(e.deltaY * (e.deltaMode ? 20 : 1), -120, 120) * 0.0015), 0.25, 2.6);
    draw();
  }, { passive: false });

  // ---------------------------------------------------------------- news from the simulator
  function guide() {
    if (reason) hooks.say(reason);
    else if (drag && state.blocked) hooks.say('The arm cannot get there while the gripper points this way: out of its reach, or a joint is at its limit.', true);
    else hooks.say(view.up > LOW ? 'Drag the yellow ball or the gripper to move at the same height, an arrow for one direction, the violet ring to turn the gripper.'
      : 'Drag the yellow ball or the gripper up, down and sideways, an arrow for one direction, the violet ring to turn the gripper.');
  }
  return {
    root,
    state(s) {                      // ten times a second: what lies where
      state = { ...s, blocked: state ? state.blocked : false };
      reason = s.on_real || s.mirror.on ? 'The picture follows the real robot.' : s.running ? 'A program is moving the robot.'
        : s.collision ? 'The arm has hit something. Clear the collision first.' : '';
      if (reason && drag) { clearInterval(beat); drag = null; }
      tcp.copy(pose(s.tcp));
      mount(s.mounted);
      const key = JSON.stringify([s.table.sheets.map(t => [t.x, t.y, t.turn, t.height]), s.table.belts.map(t => [t.x, t.y, t.turn, t.sensor, t.markers]),
        s.table.parts.map(t => [t.n, t.colour, t.shape])]);
      if (key !== built) {
        built = key;
        things.traverse(o => { if (o.geometry) o.geometry.dispose(); });
        things.clear(); parts.clear(); belts.clear();
        for (const [kind, make] of [['sheets', sheet], ['belts', belt]]) for (const t of s.table[kind]) {
          const g = make(t);
          g.position.set(t.x, t.y, 0); g.rotation.z = t.turn * Math.PI / 180;
          things.add(g);
        }
        for (const t of s.table.parts) things.add(part(t));
      }
      for (const t of s.table.belts) belts.get(t.n).beam.material.color.set(t.part_at_sensor ? '#ffd24a' : '#ff5a4d');
      const wrong = JSON.stringify(Object.entries(s.taught).filter(([name]) => s.off[name] === null || s.off[name] > 3));
      if (wrong !== outlined) {
        outlined = wrong;
        outlines.clear();
        for (const [, points] of JSON.parse(wrong)) {
          const line = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(points.map(p => new Vector3(p[0], p[1], p[2] + 0.002))), new THREE.LineDashedMaterial({ color: '#b06f00', dashSize: 0.009, gapSize: 0.006 }));
          line.computeLineDistances(); outlines.add(line);
        }
      }
      // the chosen frame: the tool seen from the base, times the way back from the pose in that frame
      scene.updateMatrixWorld();
      const base = new Matrix4().copy(hand.matrixWorld).multiply(flange).multiply(tcp);
      if (!s.moving) {
        const frame = base.multiply(pose(s.pose).invert());
        frameAxes.matrix.copy(s.frame ? frame : new Matrix4());
        arrows.quaternion.setFromRotationMatrix(frameAxes.matrix);
      }
      frameAxes.visible = !!s.frame;
      guide();
      draw();
    },
    news(m) {                       // up to thirty times a second: what moves
      m.q.forEach((q, n) => { joints[n].rotation.z = q; });
      fingers = m.fingers;
      jaws();
      for (const [n, p] of Object.entries(m.parts)) {
        const o = parts.get(+n);
        if (o) o.matrix.set(p[0], p[3], p[6], p[9], p[1], p[4], p[7], p[10], p[2], p[5], p[8], p[11], 0, 0, 0, 1);
      }
      for (const [n, way] of Object.entries(m.belts)) if (belts.get(+n)) belts.get(+n).map.offset.x = -way / 0.10 % 1;
      glow.emissive.set(m.led); glow.emissiveIntensity = m.led ? 1.4 : 0; glow.color.set(m.led ? '#20242c' : '#c8ccd2');
      if (state && state.blocked !== m.blocked) { state.blocked = m.blocked; guide(); }
      draw();
    },
    look(name) { const v = VIEWS[name]; view = { ...v, at: new Vector3(...v.at) }; guide(); draw(); },
    show(on, program) {
      if (on === shown && !!program === coding) return;
      shown = on; coding = !!program; shownTarget = near = null;
      if (!on || coding) drop();
      light(lit);
    },
    plan, light,
    target(name, at) { shownTarget = at ? { name, target: at, at: new Vector3(...at.slice(0, 3)) } : null; draw(); },    // a saved position that is pointed at
    dots: () => dots.map(d => {     // for tests: the dots and their places on the screen
      const p = d.at.clone().project(eye), box = canvas.getBoundingClientRect();
      return { name: d.name, line: d.line, lit: !!d.lit, x: box.left + (p.x + 1) / 2 * box.width, y: box.top + (1 - p.y) / 2 * box.height };
    }),
    dragging: () => !!drag,
    where: key => {                 // for tests: the place of a handle on the screen
      const at = { ball: [0, 0, 0], x: [60, 0, 0], y: [0, 60, 0], z: [0, 0, 60] }[key], box = canvas.getBoundingClientRect();
      const p = key === 'ring' ? new Vector3(92, 0, 0).applyMatrix4(upright.matrixWorld) : new Vector3(...at).applyMatrix4(arrows.matrixWorld);
      p.project(eye);
      return [box.left + (p.x + 1) / 2 * box.width, box.top + (1 - p.y) / 2 * box.height];
    },
  };
}
const pose = ([x, y, z, roll, pitch, yaw]) => new Matrix4().makeRotationFromEuler(new THREE.Euler(roll, pitch, yaw, 'ZYX')).setPosition(x, y, z);
