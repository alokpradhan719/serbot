/* =====================================================================
   SafePath – 3D MAP VIEW  (ADDED – does not change any mapping logic)
   ---------------------------------------------------------------------
   Draws the SAME occupancy grid, robot pose, scan rays, plan and trail
   that app.js already builds – just in 3D with Three.js.

   Nothing here moves the robot or edits the map. It only READS:
     SafePath.map, .pose, .tele, .lastRays, .plan, .trail, .target,
     .startCell, .endCell, .home, .cellCm, .S
   and calls SafePath.pick(cell) when you click a cell while
   "Set start" / "Set end" is active.

   Coordinates
     map cm   : x → right, y → down (same as the 2D view; "ahead" = up)
     3D world : X = map x, Z = map y, Y = height (all in cm)
                origin = centre of the HOME cell
     heading  : the 2D angle th (deg, y-down screen) becomes rotation.y = -th

   Honesty rules
     - The robot pose is the dashboard's ESTIMATE (timed moves, no encoders).
       The badge in the corner says so.
     - Obstacle blocks are NOT real object heights. The ultrasonic sensors only
       see at 10.4 cm (front) and 6.8 cm (rear). Block height shows how sure
       the map is (log-odds), and is labelled that way in the legend.
     - Echo points are real measured distances, placed using the estimated pose.
   ===================================================================== */
(function () {
  'use strict';
  const SP = window.SP || {};
  const $ = s => document.querySelector(s);
  const wrap = $('#canvasWrap'), host = $('#view3d'), msg = $('#v3Msg');
  if (!wrap || !host) return;

  /* ------------------------- view switch (2D / 3D) ------------------------- */
  let mode = '3d', disabled3d = false, dirtyMap = true, renderer = null;
  try { mode = localStorage.getItem('safepath.view') || '3d'; } catch (e) { /* ignore */ }
  function setMode(m) {
    mode = m;
    wrap.classList.toggle('is3d', m === '3d');
    document.querySelectorAll('#viewSeg button').forEach(b => b.classList.toggle('on', b.dataset.view === m));
    try { localStorage.setItem('safepath.view', m); } catch (e) { /* ignore */ }
    if (m === '3d' && !disabled3d) { resize(); dirtyMap = true; }
    else window.dispatchEvent(new Event('resize'));          // let the 2D canvas re-fit
  }
  document.querySelectorAll('#viewSeg button').forEach(b => b.addEventListener('click', () => setMode(b.dataset.view)));

  function fail(text) {
    disabled3d = true;
    msg.textContent = text; msg.classList.add('show');
    host.querySelector('.v3bar').style.display = 'none';
  }
  if (!window.THREE) { setMode('2d'); fail('3D library did not load (js/vendor/three.min.js missing). The 2D map still works.'); return; }
  const T = window.THREE;

  /* ------------------------------ settings -------------------------------- */
  // Visual approximation of the robot (cm). Not a CAD model – change freely.
  const BOT = {
    len: 22, wid: 14,               // chassis plate
    plateY: 4.6,                    // plate height above floor
    wheelR: 3.3, wheelW: 2.6, wheelX: -4.5,
    frontX: 7.5,                    // servo axis, forward of robot centre
    frontH: 10.4,                   // front HC-SR04 centre height (measured)
    rearX: -11.0,                   // rear sensor, behind robot centre
    rearH: 6.8                      // rear HC-SR04 centre height (measured)
  };
  const BEAM_HALF_DEG = 15;         // HC-SR04 beam is roughly ±15°
  const MAX_POINTS = 6000;
  const C = {
    free: 0x1d3550, driven: 0x2a5b78, touched: 0x152233,
    occHi: 0xe9eef5, occLo: 0x9fb2c8, weak: 0xe9eef5, dyn: 0xff9f43,
    accent: 0x35d0ba, accent2: 0x3aa0ff, ok: 0x4ade80, warn: 0xffb547, err: 0xff5d6c,
    rear: 0xb892ff, target: 0xb892ff
  };
  const layers = { beams: true, points: true, trail: true, grid: true };
  try { Object.assign(layers, JSON.parse(localStorage.getItem('safepath.layers3d') || '{}')); } catch (e) { /* ignore */ }

  /* ------------------------------- renderer ------------------------------- */
  try {
    renderer = new T.WebGLRenderer({ antialias: true, alpha: true, powerPreference: 'high-performance' });
  } catch (e) {
    setMode('2d'); fail('This browser/GPU cannot start WebGL, so the 3D view is off. The 2D map still works.'); return;
  }
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = T.PCFSoftShadowMap;
  renderer.domElement.style.position = 'absolute';
  renderer.domElement.style.inset = '0';
  host.prepend(renderer.domElement);

  const scene = new T.Scene();
  scene.fog = new T.Fog(0x0a1018, 900, 3200);
  const camera = new T.PerspectiveCamera(45, 1, 1, 20000);
  camera.position.set(-260, 300, 300);
  const controls = new T.OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true; controls.dampingFactor = 0.08;
  controls.maxPolarAngle = Math.PI * 0.47; controls.minDistance = 30; controls.maxDistance = 4000;
  controls.screenSpacePanning = false;

  // lights
  scene.add(new T.HemisphereLight(0xbfd8ff, 0x0a0f16, 0.55));
  const sun = new T.DirectionalLight(0xffffff, 0.95);
  sun.position.set(-200, 420, 160); sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -450, right: 450, top: 450, bottom: -450, near: 10, far: 1500 });
  sun.shadow.bias = -0.0008;
  scene.add(sun, sun.target);
  const rim = new T.DirectionalLight(0x3aa0ff, 0.35); rim.position.set(300, 160, -300); scene.add(rim);

  // ground
  const ground = new T.Mesh(new T.PlaneGeometry(12000, 12000),
    new T.MeshStandardMaterial({ color: 0x0a1119, roughness: 0.95, metalness: 0 }));
  ground.rotation.x = -Math.PI / 2; ground.position.y = -0.05; ground.receiveShadow = true;
  scene.add(ground);
  let grid = null;

  /* --------------------------- occupancy grid ----------------------------- */
  const unitBox = new T.BoxGeometry(1, 1, 1); unitBox.translate(0, 0.5, 0);   // base sits on y = 0
  let cap = 0, meshes = null;
  function makeInst(mat, shadow) {
    const m = new T.InstancedMesh(unitBox, mat, cap);
    m.instanceMatrix.setUsage(T.DynamicDrawUsage);
    m.instanceColor = new T.InstancedBufferAttribute(new Float32Array(cap * 3).fill(1), 3);   // before first render
    m.instanceColor.setUsage(T.DynamicDrawUsage);
    m.count = 0; m.castShadow = !!shadow; m.receiveShadow = true; m.frustumCulled = false;
    scene.add(m); return m;
  }
  function buildMeshes(size) {
    if (meshes) for (const k in meshes) { scene.remove(meshes[k]); meshes[k].dispose(); }
    cap = size * size;
    meshes = {
      free: makeInst(new T.MeshStandardMaterial({ color: 0xffffff, roughness: 0.85, metalness: 0.05 })),
      touched: makeInst(new T.MeshStandardMaterial({ color: C.touched, roughness: 0.9, transparent: true, opacity: 0.55 })),
      occ: makeInst(new T.MeshStandardMaterial({ color: 0xffffff, roughness: 0.45, metalness: 0.1, emissive: 0x0c2a3a, emissiveIntensity: 0.6 }), true),
      weak: makeInst(new T.MeshStandardMaterial({ color: C.weak, roughness: 0.5, transparent: true, opacity: 0.28, depthWrite: false })),
      dyn: makeInst(new T.MeshStandardMaterial({ color: C.dyn, roughness: 0.5, emissive: C.dyn, emissiveIntensity: 0.35, transparent: true, opacity: 0.8 }), true)
    };
  }

  const M4 = new T.Matrix4(), COL = new T.Color(), cLo = new T.Color(C.occLo), cHi = new T.Color(C.occHi);
  let lastHash = null, lastMapRef = null, lastCell = 0, lastBuild = 0;
  const homeCm = () => { const a = api(), cs = +a.cellCm; return { x: (a.home.x + 0.5) * cs, y: (a.home.y + 0.5) * cs }; };
  const toW = (cmx, cmy, h0) => { const h = homeCm(); return new T.Vector3(cmx - h.x, h0 || 0, cmy - h.y); };

  function mapHash(m) {
    let h = m.dyn.size * 7919 + m.size;
    const L = m.L, V = m.visited;
    for (let k = 0; k < L.length; k++) {
      const q = (L[k] * 4) | 0;
      if (q || V[k]) h = (Math.imul(h, 31) + q * 3 + V[k] + k) | 0;
    }
    return h;
  }

  function rebuildMap() {
    const a = api(), m = a.map; if (!m) return;
    const cs = m.cellCm, N = m.size, now = Date.now();
    if (!meshes || cap !== N * N) buildMeshes(N);
    if (m !== lastMapRef || cs !== lastCell) { lastMapRef = m; lastCell = cs; rebuildGrid(m); }
    syncPointsMap();
    const hash = mapHash(m);
    if (!dirtyMap && hash === lastHash && m.dyn.size === 0) return;
    lastHash = hash; dirtyMap = false;
    const hc = homeCm();
    const n = { free: 0, touched: 0, occ: 0, weak: 0, dyn: 0 };
    const put = (mesh, key, x, y, sx, h, color) => {
      M4.makeScale(sx, h, sx);
      M4.setPosition((x + 0.5) * cs - hc.x, 0, (y + 0.5) * cs - hc.y);
      mesh.setMatrixAt(n[key], M4);
      if (color !== undefined) mesh.setColorAt(n[key], COL.set(color));
      n[key]++;
    };
    for (let y = 0; y < N; y++) for (let x = 0; x < N; x++) {
      const k = m.i(x, y), st = m.state(x, y);
      if (st === SP.FREE) {
        if (m.dynBlocked(x, y, now)) put(meshes.dyn, 'dyn', x, y, cs * 0.8, 18);
        else put(meshes.free, 'free', x, y, cs * 0.96, 0.8, m.visited[k] ? C.driven : C.free);
      } else if (st === SP.OCC) {
        if (m.weak(x, y)) put(meshes.weak, 'weak', x, y, cs * 0.94, 8);
        else {
          const conf = Math.min(1, Math.max(0, (m.L[k] - 0.8) / 3.2));        // 0..1 from log-odds
          const h = 8 + 16 * conf;                                             // 8–24 cm: certainty, not real height
          COL.copy(cLo).lerp(cHi, conf);
          put(meshes.occ, 'occ', x, y, cs * 0.97, h, COL.getHex());
        }
      } else if (m.L[k] !== 0) {
        put(meshes.touched, 'touched', x, y, cs * 0.96, 0.4);
      }
    }
    for (const key in meshes) {
      meshes[key].count = n[key];
      meshes[key].instanceMatrix.needsUpdate = true;
      if (meshes[key].instanceColor) meshes[key].instanceColor.needsUpdate = true;
    }
  }

  function rebuildGrid(m) {
    if (grid) { scene.remove(grid); grid.geometry.dispose(); grid.material.dispose(); }
    const cs = m.cellCm, N = m.size, a = api();
    grid = new T.GridHelper(N * cs, N, 0x2a3e57, 0x16222f);
    grid.material.transparent = true; grid.material.opacity = 0.55; grid.material.depthWrite = false;
    // grid is centred on world origin = home-cell centre → shift by the home cell's offset from the map centre
    const mid = (N * cs) / 2, hc = { x: (a.home.x + 0.5) * cs, y: (a.home.y + 0.5) * cs };
    grid.position.set(mid - hc.x, 0.9, mid - hc.y);
    grid.visible = layers.grid;
    scene.add(grid);
  }

  /* ------------------------------ robot model ----------------------------- */
  const mat = (color, o = {}) => new T.MeshStandardMaterial(Object.assign({ color, roughness: 0.6, metalness: 0.1 }, o));
  function box(w, h, d, m, x, y, z) { const b = new T.Mesh(new T.BoxGeometry(w, h, d), m); b.position.set(x, y, z); b.castShadow = true; b.receiveShadow = true; return b; }
  function cyl(r, h, m, seg = 24) { const c = new T.Mesh(new T.CylinderGeometry(r, r, h, seg), m); c.castShadow = true; return c; }

  function makeHCSR04() {                       // faces +X; origin = centre of the transducers
    const g = new T.Group();
    g.add(box(0.16, 2.0, 4.5, mat(0x1f5fbf, { roughness: 0.5 }), -0.5, 0, 0));          // blue PCB
    const can = mat(0xc8d2dc, { metalness: 0.8, roughness: 0.3 }), mesh = mat(0x222831, { roughness: 0.9 });
    for (const z of [-1.3, 1.3]) {
      const c = cyl(0.8, 1.2, can); c.rotation.z = Math.PI / 2; c.position.set(0.15, 0, z); g.add(c);
      const f = cyl(0.62, 0.05, mesh); f.rotation.z = Math.PI / 2; f.position.set(0.77, 0, z); g.add(f);
    }
    g.add(box(0.3, 0.35, 0.9, mat(0xc8d2dc, { metalness: 0.7 }), -0.4, 0.75, 0));      // crystal
    return g;
  }

  const robot = new T.Group(); scene.add(robot);
  (function buildRobot() {
    const acrylic = mat(0x18263a, { roughness: 0.35, metalness: 0.2, transparent: true, opacity: 0.92 });
    robot.add(box(BOT.len, 0.4, BOT.wid, acrylic, 0, BOT.plateY, 0));                       // lower plate
    robot.add(box(BOT.len * 0.78, 0.35, BOT.wid * 0.9, acrylic, -1, BOT.plateY + 3.2, 0));  // upper plate
    const brass = mat(0xd4b26a, { metalness: 0.8, roughness: 0.3 });
    for (const [x, z] of [[-9, -5.5], [-9, 5.5], [6, -5.5], [6, 5.5]]) { const s = cyl(0.3, 3.2, brass, 8); s.position.set(x - 1, BOT.plateY + 1.6, z); robot.add(s); }
    // yellow BO gear motors + wheels
    const yellow = mat(0xf2c230, { roughness: 0.5 }), rubber = mat(0x15181d, { roughness: 0.95 }), hub = mat(0xf2c230, { roughness: 0.4 });
    for (const side of [-1, 1]) {
      robot.add(box(6.5, 2.2, 2.0, yellow, BOT.wheelX + 1.5, BOT.wheelR, side * (BOT.wid / 2 - 1.6)));
      const w = cyl(BOT.wheelR, BOT.wheelW, rubber, 32); w.rotation.x = Math.PI / 2;
      w.position.set(BOT.wheelX, BOT.wheelR, side * (BOT.wid / 2 + BOT.wheelW / 2 - 0.2)); robot.add(w);
      const h = cyl(1.6, BOT.wheelW + 0.1, hub, 6); h.rotation.x = Math.PI / 2; h.position.copy(w.position); robot.add(h);
    }
    const caster = new T.Mesh(new T.SphereGeometry(1.3, 16, 12), mat(0xc8d2dc, { metalness: 0.8, roughness: 0.25 }));
    caster.position.set(8, 1.3, 0); caster.castShadow = true; robot.add(caster);
    // electronics
    robot.add(box(4.3, 2.6, 4.3, mat(0xc0262d, { roughness: 0.5 }), -5, BOT.plateY + 1.5, 0));      // L298N
    robot.add(box(2.4, 2.0, 3.6, mat(0x111111, { roughness: 0.4, metalness: 0.5 }), -5, BOT.plateY + 3.6 - 0.6, -0.3)); // heatsink
    robot.add(box(5.2, 0.4, 2.8, mat(0x101418, { roughness: 0.4 }), 0.5, BOT.plateY + 3.6, 0));     // ESP32 board
    robot.add(box(1.8, 0.5, 1.6, mat(0xb9c3cf, { metalness: 0.85, roughness: 0.3 }), 1.8, BOT.plateY + 4.0, 0)); // RF can
    robot.add(box(7.5, 2.0, 5.5, mat(0x1c2a44, { roughness: 0.6 }), -5.5, BOT.plateY + 4.8, 0));    // battery pack
    const led = new T.Mesh(new T.BoxGeometry(BOT.len * 0.8, 0.25, 0.25), new T.MeshBasicMaterial({ color: C.accent }));
    led.position.set(-1, BOT.plateY + 0.35, BOT.wid / 2); robot.add(led);
    const led2 = led.clone(); led2.position.z = -BOT.wid / 2; robot.add(led2);
    // front: SG90 servo on a small mast, HC-SR04 rotates on top at 10.4 cm
    const servoBlue = mat(0x2d6fd6, { roughness: 0.45 });
    robot.add(box(2.3, 2.2, 1.25, servoBlue, BOT.frontX, BOT.plateY + 1.3, 0));
    robot.add(box(0.6, BOT.frontH - BOT.plateY - 3.6, 0.6, mat(0x2a3646), BOT.frontX, (BOT.plateY + 2.4 + BOT.frontH - 1.2) / 2, 0));
    robot.add(box(BOT.len - 2, 0.12, 0.12, mat(0x35d0ba, { emissive: 0x35d0ba, emissiveIntensity: .8 }), -0.5, BOT.plateY + 3.5, 0));
  })();
  robot.traverse(o => { if (o.isMesh) o.castShadow = true; });

  const head = new T.Group();                    // rotates with the servo
  head.position.set(BOT.frontX, BOT.frontH, 0);
  const horn = box(0.9, 0.3, 3.2, mat(0xf1f5f9), 0, -1.25, 0); head.add(horn);
  const frontSensor = makeHCSR04(); frontSensor.position.set(0.6, 0, 0); head.add(frontSensor);
  robot.add(head);
  const rearSensor = makeHCSR04(); rearSensor.rotation.y = Math.PI; rearSensor.position.set(BOT.rearX, BOT.rearH, 0);
  robot.add(rearSensor);
  robot.add(box(0.5, BOT.rearH - BOT.plateY, 1.6, mat(0x2a3646), BOT.rearX + 0.6, (BOT.rearH + BOT.plateY) / 2 - 0.5, 0));

  // selection ring under the robot
  const ring = new T.Mesh(new T.RingGeometry(15, 16.5, 48), new T.MeshBasicMaterial({ color: C.accent, transparent: true, opacity: 0.55, side: T.DoubleSide }));
  ring.rotation.x = -Math.PI / 2; ring.position.y = 0.6; robot.add(ring);
  const arrow = new T.Mesh(new T.ConeGeometry(2.6, 6, 3), new T.MeshBasicMaterial({ color: C.accent }));
  arrow.rotation.z = -Math.PI / 2; arrow.position.set(19.5, 0.8, 0); arrow.scale.y = 1; robot.add(arrow);

  /* ------------------------------ sensor beams ---------------------------- */
  function makeBeam(color) {
    const g = new T.ConeGeometry(Math.tan(BEAM_HALF_DEG * Math.PI / 180), 1, 32, 1, true);
    g.rotateZ(Math.PI / 2); g.translate(0.5, 0, 0);          // apex at origin, opens along +X, length 1
    const cone = new T.Mesh(g, new T.MeshBasicMaterial({ color, transparent: true, opacity: 0.13, side: T.DoubleSide, depthWrite: false, blending: T.AdditiveBlending }));
    const lineG = new T.BufferGeometry().setFromPoints([new T.Vector3(0, 0, 0), new T.Vector3(1, 0, 0)]);
    const line = new T.Line(lineG, new T.LineBasicMaterial({ color, transparent: true, opacity: 0.9 }));
    const dot = new T.Mesh(new T.SphereGeometry(1.6, 16, 12), new T.MeshBasicMaterial({ color }));
    const grp = new T.Group(); grp.add(cone, line, dot);
    return { grp, cone, line, dot };
  }
  const beamF = makeBeam(C.accent), beamR = makeBeam(C.rear);
  beamF.grp.position.set(1.5, 0, 0); frontSensor.add(beamF.grp);      // follows servo angle
  beamR.grp.position.set(1.5, 0, 0); rearSensor.add(beamR.grp);       // rearSensor is already turned 180°
  function setBeam(b, d, maxTrust, safe) {
    const valid = d > 0 && d <= maxTrust * 1.6;
    const len = valid ? d : 40;
    b.cone.scale.set(len, len, len);
    b.line.scale.set(len, 1, 1);
    b.dot.visible = valid; b.dot.position.x = len;
    const col = !valid ? 0x5b6778 : d < safe ? C.err : d < safe + 10 ? C.warn : null;
    b.cone.material.opacity = valid ? 0.14 : 0.05;
    b.line.material.opacity = valid ? 0.9 : 0.25;
    if (col !== null) { b.cone.material.color.setHex(col); b.line.material.color.setHex(col); b.dot.material.color.setHex(col); }
    else { const base = b === beamF ? C.accent : C.rear; b.cone.material.color.setHex(base); b.line.material.color.setHex(base); b.dot.material.color.setHex(base); }
  }

  /* --------------------- last scan fan + echo point cloud ------------------ */
  const scanFan = new T.Group(); scene.add(scanFan);
  const dotTex = (() => {
    const c = document.createElement('canvas'); c.width = c.height = 64;
    const g = c.getContext('2d'), gr = g.createRadialGradient(32, 32, 0, 32, 32, 32);
    gr.addColorStop(0, 'rgba(255,255,255,1)'); gr.addColorStop(0.45, 'rgba(255,255,255,.9)'); gr.addColorStop(1, 'rgba(255,255,255,0)');
    g.fillStyle = gr; g.fillRect(0, 0, 64, 64);
    return new T.CanvasTexture(c);
  })();
  const pGeo = new T.BufferGeometry();
  const pPos = new Float32Array(MAX_POINTS * 3), pCol = new Float32Array(MAX_POINTS * 3);
  pGeo.setAttribute('position', new T.BufferAttribute(pPos, 3).setUsage(T.DynamicDrawUsage));
  pGeo.setAttribute('color', new T.BufferAttribute(pCol, 3).setUsage(T.DynamicDrawUsage));
  pGeo.setDrawRange(0, 0);
  const points = new T.Points(pGeo, new T.PointsMaterial({ size: 4.5, map: dotTex, vertexColors: true, transparent: true, depthWrite: false, depthTest: false, sizeAttenuation: true, alphaTest: 0.05 }));
  points.frustumCulled = false; points.renderOrder = 5; scene.add(points);
  let pN = 0, pHead = 0, lastRaysRef = null, pointsMapRef = null;
  const raw = [];                               // echo points in map cm, so they survive home/cell changes
  function resetPoints() { pN = 0; pHead = 0; raw.length = 0; pGeo.setDrawRange(0, 0); clearFan(); }
  // a new / loaded / cleared map starts a fresh point cloud
  function syncPointsMap() { const m = api().map; if (m !== pointsMapRef) { pointsMapRef = m; resetPoints(); } }
  // app.js calls this right after every scan, even while the 2D view is shown
  SP.onScan = lr => { syncPointsMap(); lastRaysRef = lr; ingestScan(lr); };
  function addPoint(cmx, cmy, h, rear) {
    const i = pHead; pHead = (pHead + 1) % MAX_POINTS; pN = Math.min(MAX_POINTS, pN + 1);
    raw[i] = [cmx, cmy, h, rear];
    writePoint(i);
  }
  function writePoint(i) {
    const [cmx, cmy, h, rear] = raw[i], hc = homeCm();
    pPos[i * 3] = cmx - hc.x; pPos[i * 3 + 1] = h; pPos[i * 3 + 2] = cmy - hc.y;
    COL.setHex(rear ? C.rear : C.accent);
    pCol[i * 3] = COL.r; pCol[i * 3 + 1] = COL.g; pCol[i * 3 + 2] = COL.b;
  }
  function clearFan() { while (scanFan.children.length) { const c = scanFan.children.pop(); c.geometry.dispose(); c.material.dispose(); } }

  // a new scan arrived (app.js replaced lastRays): draw its fan and keep its echo points
  function ingestScan(lr) {
    clearFan();
    if (!lr || !lr.rays) return;
    const a = api(), maxTrust = +(a.S && a.S.maxTrust) || 150;
    const rr = lr.rays.find(r => r.rear);
    const headDeg = rr ? rr.th - 180 : (SP.HEAD_DEG ? SP.HEAD_DEG[a.pose.h] : 0);   // facing during the scan
    const hr = headDeg * Math.PI / 180;
    const pts = [], cols = [];
    for (const r of lr.rays) {
      const rear = !!r.rear, t = r.th * Math.PI / 180;
      // physical sensor origin (front: servo axis ahead of centre, rear: behind centre)
      const ox = lr.x + Math.cos(hr) * (rear ? BOT.rearX : BOT.frontX) + Math.cos(t) * (rear ? 0 : 2);
      const oy = lr.y + Math.sin(hr) * (rear ? BOT.rearX : BOT.frontX) + Math.sin(t) * (rear ? 0 : 2);
      const hgt = rear ? BOT.rearH : BOT.frontH, valid = r.d > 0 && r.d <= maxTrust;
      const len = r.d > 0 ? Math.min(r.d, maxTrust) : 60;
      const ex = ox + Math.cos(t) * len, ey = oy + Math.sin(t) * len;
      const p0 = toW(ox, oy, hgt), p1 = toW(ex, ey, hgt);
      pts.push(p0, p1);
      COL.setHex(rear ? C.rear : C.accent2);
      const k = valid ? 1 : 0.25;
      cols.push(COL.r * k, COL.g * k, COL.b * k, COL.r * k, COL.g * k, COL.b * k);
      if (valid) addPoint(ex, ey, hgt, rear);
    }
    const g = new T.BufferGeometry().setFromPoints(pts);
    g.setAttribute('color', new T.Float32BufferAttribute(cols, 3));
    const fan = new T.LineSegments(g, new T.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.55 }));
    fan.userData.born = performance.now();
    scanFan.add(fan);
    pGeo.setDrawRange(0, pN);
    pGeo.attributes.position.needsUpdate = true; pGeo.attributes.color.needsUpdate = true;
  }

  /* ------------------------- path, trail, markers ------------------------- */
  let pathMesh = null, trailMesh = null, pathKey = '', trailKey = '';
  function tubeFrom(cells, radius, material, y) {
    if (!cells || cells.length < 2) return null;
    const cs = +api().cellCm, cp = new T.CurvePath();
    const P = cells.map(c => toW((c.x + 0.5) * cs, (c.y + 0.5) * cs, y));
    for (let i = 1; i < P.length; i++) cp.add(new T.LineCurve3(P[i - 1], P[i]));
    const m = new T.Mesh(new T.TubeGeometry(cp, Math.max(2, (P.length - 1) * 2), radius, 8, false), material);
    return m;
  }
  const pathMat = new T.MeshBasicMaterial({ color: C.accent, transparent: true, opacity: 0.9 });
  const trailMat = new T.MeshBasicMaterial({ color: C.accent, transparent: true, opacity: 0.22, depthWrite: false });
  function updatePath() {
    const a = api(), p = a.plan, key = p ? p.map(c => c.x + ',' + c.y).join(';') + '|' + a.cellCm + '|' + a.home.x + ',' + a.home.y : '';
    if (key !== pathKey) {
      pathKey = key;
      if (pathMesh) { scene.remove(pathMesh); pathMesh.geometry.dispose(); pathMesh = null; }
      if (p) { pathMesh = tubeFrom(p, 1.3, pathMat, 3.2); if (pathMesh) scene.add(pathMesh); }
    }
    const tr = a.trail || [], tkey = tr.length + '|' + (tr.length ? tr[tr.length - 1].x + ',' + tr[tr.length - 1].y : '') + '|' + a.cellCm;
    if (tkey !== trailKey) {
      trailKey = tkey;
      if (trailMesh) { scene.remove(trailMesh); trailMesh.geometry.dispose(); trailMesh = null; }
      const homeStart = [{ x: a.home.x, y: a.home.y }].concat(tr);
      trailMesh = tubeFrom(tr.length ? homeStart : null, 2.6, trailMat, 1.6);
      if (trailMesh) { trailMesh.visible = layers.trail; scene.add(trailMesh); }
    }
  }

  function label(text, color) {
    const c = document.createElement('canvas'); c.width = 128; c.height = 128;
    const g = c.getContext('2d');
    g.fillStyle = color; g.beginPath(); g.arc(64, 64, 54, 0, Math.PI * 2); g.fill();
    g.fillStyle = '#06131c'; g.font = '700 64px system-ui, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
    g.fillText(text, 64, 68);
    const s = new T.Sprite(new T.SpriteMaterial({ map: new T.CanvasTexture(c), depthTest: false }));
    s.scale.set(14, 14, 1); s.renderOrder = 10;
    return s;
  }
  function makeMarker(text, color) {
    const g = new T.Group();
    const hex = new T.Color(color).getHex();
    const pole = new T.Mesh(new T.CylinderGeometry(0.6, 0.6, 26, 8), new T.MeshBasicMaterial({ color: hex, transparent: true, opacity: 0.7 }));
    pole.position.y = 13; g.add(pole);
    const base = new T.Mesh(new T.RingGeometry(7, 9, 40), new T.MeshBasicMaterial({ color: hex, side: T.DoubleSide, transparent: true, opacity: 0.85 }));
    base.rotation.x = -Math.PI / 2; base.position.y = 1.2; g.add(base);
    const s = label(text, color); s.position.y = 32; g.add(s);
    g.visible = false; scene.add(g); return g;
  }
  const mkHome = makeMarker('⌂', '#64748b'), mkStart = makeMarker('S', '#4ade80'), mkEnd = makeMarker('E', '#ffb547');
  const mkTarget = new T.Mesh(new T.TorusGeometry(10, 0.9, 10, 48), new T.MeshBasicMaterial({ color: C.target }));
  mkTarget.rotation.x = -Math.PI / 2; mkTarget.visible = false; scene.add(mkTarget);
  function placeMarker(mk, cell) {
    if (!cell) { mk.visible = false; return; }
    const cs = +api().cellCm;
    mk.position.copy(toW((cell.x + 0.5) * cs, (cell.y + 0.5) * cs, mk === mkTarget ? 2 : 0));
    mk.visible = true;
  }

  /* ------------------------------- camera ------------------------------- */
  let follow = true, tween = null;
  const v3 = (x, y, z) => new T.Vector3(x, y, z);
  function flyTo(pos, target, ms = 700) {
    tween = { p0: camera.position.clone(), t0: controls.target.clone(), p1: pos, t1: target, start: performance.now(), ms };
  }
  function stepTween(now) {
    if (!tween) return;
    let k = Math.min(1, (now - tween.start) / tween.ms); k = k < 0.5 ? 4 * k * k * k : 1 - Math.pow(-2 * k + 2, 3) / 2;
    camera.position.lerpVectors(tween.p0, tween.p1, k);
    controls.target.lerpVectors(tween.t0, tween.t1, k);
    if (k >= 1) tween = null;
  }
  function mapBoundsW() {
    const a = api(), m = a.map, b = m && m.knownBounds(), cs = +a.cellCm;
    const box3 = new T.Box3();
    box3.expandByPoint(robot.position);
    if (b) { box3.expandByPoint(toW(b.x0 * cs, b.y0 * cs, 0)); box3.expandByPoint(toW((b.x1 + 1) * cs, (b.y1 + 1) * cs, 0)); }
    else { box3.expandByPoint(robot.position.clone().add(v3(-150, 0, -150))); box3.expandByPoint(robot.position.clone().add(v3(150, 0, 150))); }
    return box3;
  }
  function fit(top) {
    const b = mapBoundsW(), c = b.getCenter(new T.Vector3()), s = b.getSize(new T.Vector3());
    const r = Math.max(180, Math.max(s.x, s.z) * 0.6);
    const dist = r / Math.tan((camera.fov * Math.PI / 180) / 2) * (camera.aspect < 1 ? 1.5 : 1.05);
    if (top) flyTo(v3(c.x, dist * 1.05, c.z + 0.01), c);
    else {
      const dir = camera.position.clone().sub(controls.target); dir.y = 0;
      if (dir.lengthSq() < 1) dir.set(-1, 0, 1);
      dir.normalize();
      flyTo(c.clone().add(dir.multiplyScalar(dist * 0.62)).add(v3(0, dist * 0.72, 0)), c);
    }
  }
  $('#v3Fit').addEventListener('click', () => { setFollow(false); fit(false); });
  $('#v3Top').addEventListener('click', () => { setFollow(false); fit(true); });
  $('#v3Persp').addEventListener('click', () => {
    const t = robot.position.clone();
    flyTo(t.clone().add(v3(-170, 190, 210)), t);
  });
  function setFollow(on) { follow = on; $('#v3Follow').classList.toggle('on', on); }
  $('#v3Follow').addEventListener('click', () => setFollow(!follow));
  // panning (right-drag / shift-drag) means "I want to look elsewhere" → stop following
  renderer.domElement.addEventListener('pointerdown', e => { if (e.button === 2 || e.shiftKey || e.ctrlKey || e.metaKey) setFollow(false); tween = null; }, true);
  renderer.domElement.addEventListener('wheel', () => { tween = null; }, { passive: true });

  document.querySelectorAll('.v3btn[data-layer]').forEach(b => {
    const k = b.dataset.layer; b.classList.toggle('on', !!layers[k]);
    b.addEventListener('click', () => {
      layers[k] = !layers[k]; b.classList.toggle('on', layers[k]);
      try { localStorage.setItem('safepath.layers3d', JSON.stringify(layers)); } catch (e) { /* ignore */ }
      applyLayers();
    });
  });
  function applyLayers() {
    beamF.grp.visible = beamR.grp.visible = scanFan.visible = layers.beams;
    points.visible = layers.points;
    if (trailMesh) trailMesh.visible = layers.trail;
    if (grid) grid.visible = layers.grid;
  }

  /* ------------------------ hover + click to pick ------------------------- */
  const ray = new T.Raycaster(), ndc = new T.Vector2(), floor = new T.Plane(new T.Vector3(0, 1, 0), 0), hit = new T.Vector3();
  const hoverEl = $('#v3Hover');
  function cellAt(e) {
    const r = renderer.domElement.getBoundingClientRect();
    ndc.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
    ray.setFromCamera(ndc, camera);
    if (!ray.ray.intersectPlane(floor, hit)) return null;
    const a = api(), cs = +a.cellCm, hc = homeCm();
    return { x: Math.floor((hit.x + hc.x) / cs), y: Math.floor((hit.z + hc.y) / cs) };
  }
  const toolOn = () => document.querySelector('.tool.on');
  renderer.domElement.addEventListener('pointermove', e => {
    if (e.buttons) { hoverEl.classList.remove('show'); return; }
    const c = cellAt(e), a = api(), m = a.map;
    if (!c || !m || !m.inB(c.x, c.y)) { hoverEl.classList.remove('show'); return; }
    const st = m.state(c.x, c.y), L = m.L[m.i(c.x, c.y)], p = 1 / (1 + Math.exp(-L));
    const kind = st === SP.FREE ? (m.dynBlocked(c.x, c.y) ? 'Temporary obstacle' : m.visited[m.i(c.x, c.y)] ? 'Free · robot drove here' : 'Free (seen by sensor)')
      : st === SP.OCC ? (m.weak(c.x, c.y) ? 'Obstacle · unconfirmed' : 'Obstacle') : (L !== 0 ? 'Unknown · weak evidence' : 'Unknown');
    const cs = +a.cellCm, fx = (c.x - a.home.x) * cs / 100, fy = (a.home.y - c.y) * cs / 100;
    hoverEl.innerHTML = `<b>${kind}</b><br><small>(${fx.toFixed(2)} m, ${fy.toFixed(2)} m) · occupied ${(p * 100).toFixed(0)}%</small>`;
    hoverEl.classList.add('show');
  });
  renderer.domElement.addEventListener('pointerleave', () => hoverEl.classList.remove('show'));
  let downAt = null;
  renderer.domElement.addEventListener('pointerdown', e => { downAt = { x: e.clientX, y: e.clientY }; });
  renderer.domElement.addEventListener('pointerup', e => {
    if (!downAt || Math.hypot(e.clientX - downAt.x, e.clientY - downAt.y) > 6) return;
    if (!toolOn() || !api().pick) return;
    const c = cellAt(e); if (c) api().pick(c);
  });

  /* -------------------------------- loop -------------------------------- */
  const api = () => window.SafePath;
  let shownX = null, shownZ = 0, shownH = 0, shownServo = 0, lastT = performance.now();
  const shortest = (from, to) => { let d = ((to - from + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI; return from + d; };

  function resize() {
    if (!renderer) return;
    const w = host.clientWidth, h = host.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    renderer.domElement.style.width = w + 'px'; renderer.domElement.style.height = h + 'px';
    camera.aspect = w / h; camera.updateProjectionMatrix();
  }
  if (window.ResizeObserver) new ResizeObserver(resize).observe(host); else window.addEventListener('resize', resize);

  function frame(now) {
    requestAnimationFrame(frame);
    if (mode !== '3d' || document.hidden) return;
    const a = api(); if (!a || !a.map) return;
    const dt = Math.min(0.1, (now - lastT) / 1000); lastT = now;
    wrap.classList.toggle('picking', !!toolOn());

    if (now - lastBuild > 200) { lastBuild = now; rebuildMap(); updatePath(); }
    if (a.lastRays !== lastRaysRef) { lastRaysRef = a.lastRays; ingestScan(a.lastRays); }   // fallback if the hook was missed
    // home cell or cell size can change (new / loaded map) → reposition stored echo points
    const hcKey = a.home.x + ',' + a.home.y + ',' + a.cellCm;
    if (hcKey !== frame.hcKey) { frame.hcKey = hcKey; for (let i = 0; i < pN; i++) writePoint(i); pGeo.attributes.position.needsUpdate = true; }

    // robot = dashboard's estimated pose (smoothed only for display)
    const p = a.pose, hc = homeCm();
    const tx = p.cx - hc.x, tz = p.cy - hc.y, th = -(SP.HEAD_DEG ? SP.HEAD_DEG[p.h] : 0) * Math.PI / 180;
    if (shownX === null) { shownX = tx; shownZ = tz; shownH = th; fit(false); }
    const k = 1 - Math.exp(-dt * 9);
    shownX += (tx - shownX) * k; shownZ += (tz - shownZ) * k;
    shownH += (shortest(shownH, th) - shownH) * k;
    robot.position.set(shownX, 0, shownZ); robot.rotation.y = shownH;

    // servo + live beams (real telemetry from /api/status)
    const t = a.tele || {}, servoRad = ((+t.servo || 90) - 90) * Math.PI / 180;
    shownServo += (servoRad - shownServo) * (1 - Math.exp(-dt * 12));
    head.rotation.y = shownServo;
    const maxTrust = +(a.S && a.S.maxTrust) || 150, safe = +(a.S && a.S.safeCm) || 25;
    setBeam(beamF, +t.front, maxTrust, safe);
    setBeam(beamR, +t.back, maxTrust, safe);
    ring.material.opacity = 0.35 + 0.25 * Math.sin(now / 400);

    // markers
    const home = { x: a.home.x, y: a.home.y }, sc = a.startCell, ec = a.endCell;
    placeMarker(mkHome, sc && sc.x === home.x && sc.y === home.y ? null : home);
    placeMarker(mkStart, sc); placeMarker(mkEnd, ec); placeMarker(mkTarget, a.target);
    if (mkTarget.visible) mkTarget.rotation.z += dt * 1.5;
    if (meshes && meshes.dyn.count) meshes.dyn.material.emissiveIntensity = 0.3 + 0.25 * Math.sin(now / 250);

    // fade the last scan fan a little after it was taken
    for (const f of scanFan.children) f.material.opacity = Math.max(0.18, 0.75 - (now - f.userData.born) / 6000);

    // camera
    stepTween(now);
    if (follow && !tween) {
      const d = robot.position.clone().sub(controls.target);
      d.multiplyScalar(1 - Math.exp(-dt * 3));
      controls.target.add(d); camera.position.add(d);
    }
    controls.update();
    sun.position.set(controls.target.x - 200, 420, controls.target.z + 160);
    sun.target.position.copy(controls.target);
    renderer.render(scene, camera);
  }

  window.SafePath3D = {
    camera, controls, scene,
    cellToScreen(c) {                                   // for tests: where a map cell appears on screen
      const cs = +api().cellCm, v = toW((c.x + 0.5) * cs, (c.y + 0.5) * cs, 0).project(camera), r = renderer.domElement.getBoundingClientRect();
      return { x: r.left + (v.x + 1) / 2 * r.width, y: r.top + (1 - v.y) / 2 * r.height };
    },
    get pointCount() { return pN; }
  };

  applyLayers();
  setMode(mode);
  requestAnimationFrame(t => { lastT = t; resize(); frame(t); });
})();
