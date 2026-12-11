/* 3D 视图：根据 map.json 建场景，按 Gazebo 回传的真实位姿渲染小车。
 * 物理在 Gazebo 里算，这里只负责"看得见"。
 * 依赖 three.min.js（全局 THREE）。
 */
window.Sim3D = (function () {
  "use strict";

  const WALL_H = 0.9;
  const CAR_COLOR = 0xf43f5e;
  const ACCENT = 0x38bdf8;
  const PALETTE = [0x0e7490, 0x4d7c0f, 0x7c3aed, 0xb45309, 0xbe123c, 0x1d4ed8, 0x047857, 0xa21caf];

  let renderer = null, scene = null, camera = null, car = null, trail = null;
  let host = null, inited = false, raf = 0;
  let COLS = 0, ROWS = 0, CELL = 0.5, W = 0, DEPTH = 0, CX = 0, CZ = 0;
  let rooms = [], roomColor = {}, startW = { x: 0, y: 0 };
  const tracePts = [];
  const cam = { mode: "orbit", theta: 0.85, phi: 0.95, dist: 18, tx: 0, tz: 0 };

  function toWorld(c, r) { return { x: (c + 0.5) * CELL, y: (r + 0.5) * CELL }; }

  function initHost(el) {
    host = el;
    renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setSize(host.clientWidth, host.clientHeight);
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.outputEncoding = THREE.sRGBEncoding;
    host.appendChild(renderer.domElement);
    camera = new THREE.PerspectiveCamera(48, host.clientWidth / host.clientHeight, 0.1, 300);
    bindControls();
    window.addEventListener("resize", resize);
    inited = true;
    loop();
  }

  function bindControls() {
    let drag = false, btn = 0, lx = 0, ly = 0;
    renderer.domElement.addEventListener("mousedown", (e) => { drag = true; btn = e.button; lx = e.clientX; ly = e.clientY; });
    window.addEventListener("mouseup", () => { drag = false; });
    window.addEventListener("mousemove", (e) => {
      if (!drag || cam.mode === "follow") return;
      const dx = e.clientX - lx, dy = e.clientY - ly;
      lx = e.clientX; ly = e.clientY;
      if (btn === 2) { cam.tx -= dx * 0.012; cam.tz -= dy * 0.012; }
      else { cam.theta -= dx * 0.006; cam.phi = Math.max(0.12, Math.min(1.5, cam.phi - dy * 0.006)); }
    });
    renderer.domElement.addEventListener("wheel", (e) => {
      if (cam.mode === "follow") return;
      cam.dist = Math.max(3, Math.min(80, cam.dist * (1 + e.deltaY * 0.001)));
      e.preventDefault();
    }, { passive: false });
    renderer.domElement.addEventListener("contextmenu", (e) => e.preventDefault());
  }

  function makeLabel(text, colorHex) {
    const cv = document.createElement("canvas");
    cv.width = 256; cv.height = 72;
    const ctx = cv.getContext("2d");
    ctx.fillStyle = "rgba(8,15,30,.86)";
    ctx.beginPath();
    if (ctx.roundRect) ctx.roundRect(4, 6, 248, 60, 14); else ctx.rect(4, 6, 248, 60);
    ctx.fill();
    ctx.strokeStyle = "#" + colorHex.toString(16).padStart(6, "0");
    ctx.lineWidth = 4;
    ctx.beginPath();
    if (ctx.roundRect) ctx.roundRect(4, 6, 248, 60, 14); else ctx.rect(4, 6, 248, 60);
    ctx.stroke();
    ctx.fillStyle = "#f8fafc";
    ctx.font = "bold 30px Microsoft YaHei, sans-serif";
    ctx.textAlign = "center"; ctx.textBaseline = "middle";
    ctx.fillText(text, 128, 38);
    const tex = new THREE.CanvasTexture(cv);
    tex.encoding = THREE.sRGBEncoding;
    const spr = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false }));
    spr.scale.set(1.5, 0.42, 1);
    return spr;
  }

  function build(map) {
    if (!inited) return;
    if (scene) disposeScene();

    const grid = map.grid || [];
    COLS = map.cols; ROWS = map.rows;
    // 米/格：map.json 的字段是 cell_size（Gazebo 生成器也用它），
    // 别写成 map.cell —— 改了格宽后 3D 会与物理尺度对不上
    CELL = map.cell_size || map.cell || 0.5;
    W = COLS * CELL; DEPTH = ROWS * CELL; CX = W / 2; CZ = DEPTH / 2;
    const MARKERS = map.markers || {};
    rooms = Object.keys(MARKERS).filter((n) => n !== "起点");
    roomColor = {};
    rooms.forEach((n, i) => { roomColor[n] = PALETTE[i % PALETTE.length]; });

    cam.dist = Math.max(W, DEPTH) * 1.05;
    cam.tx = CX; cam.tz = CZ; cam.phi = 0.95; cam.mode = cam.mode || "orbit";

    scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0b1220);
    scene.fog = new THREE.Fog(0x0b1220, Math.max(W, DEPTH) * 1.6, Math.max(W, DEPTH) * 3.6);

    scene.add(new THREE.AmbientLight(0xffffff, 0.62));
    const sun = new THREE.DirectionalLight(0xffffff, 0.85);
    sun.position.set(CX + 8, 14, CZ + 6);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    const sd = sun.shadow.camera;
    const half = Math.max(W, DEPTH) * 0.8;
    sd.left = -half; sd.right = half; sd.top = half; sd.bottom = -half; sd.near = 1; sd.far = 60;
    scene.add(sun);
    scene.add(new THREE.HemisphereLight(0x93c5fd, 0x1e293b, 0.45));

    const base = new THREE.Mesh(
      new THREE.BoxGeometry(W + 0.6, 0.16, DEPTH + 0.6),
      new THREE.MeshStandardMaterial({ color: 0x16233b, roughness: 0.95 })
    );
    base.position.set(CX, -0.10, CZ);
    base.receiveShadow = true;
    scene.add(base);

    const floorGeo = new THREE.BoxGeometry(CELL * 0.98, 0.06, CELL * 0.98);
    const wallGeo = new THREE.BoxGeometry(CELL, WALL_H, CELL);
    const wallMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.7, metalness: 0.05 });
    const floorMats = {};

    function nearestRoom(c, r) {
      let best = null, bd = 1e9;
      for (const n of rooms) {
        const m = MARKERS[n];
        const d = (c - m[0]) ** 2 + (r - m[1]) ** 2;
        if (d < bd) { bd = d; best = n; }
      }
      return best;
    }

    for (let r = 0; r < ROWS; r++) {
      for (let c = 0; c < COLS; c++) {
        const rowStr = grid[r] || "";
        const ch = rowStr[c] || ".";
        const p = toWorld(c, r);
        if (ch === "#") {
          const wall = new THREE.Mesh(wallGeo, wallMat);
          wall.position.set(p.x, WALL_H / 2, p.y);
          wall.castShadow = true; wall.receiveShadow = true;
          scene.add(wall);
        } else {
          const rn = nearestRoom(c, r);
          const col = rn ? roomColor[rn] : 0x1e293b;
          if (!floorMats[col]) floorMats[col] = new THREE.MeshStandardMaterial({ color: col, roughness: 0.85 });
          const f = new THREE.Mesh(floorGeo, floorMats[col]);
          f.position.set(p.x, 0, p.y);
          f.receiveShadow = true;
          scene.add(f);
        }
      }
    }

    for (const n of rooms) {
      const m = MARKERS[n], p = toWorld(m[0], m[1]), col = roomColor[n];
      const disc = new THREE.Mesh(
        new THREE.CylinderGeometry(CELL * 0.36, CELL * 0.36, 0.03, 24),
        new THREE.MeshStandardMaterial({ color: col, emissive: col, emissiveIntensity: 0.45, roughness: 0.5 })
      );
      disc.position.set(p.x, 0.06, p.y);
      scene.add(disc);
      const pole = new THREE.Mesh(
        new THREE.CylinderGeometry(0.012, 0.012, 0.5, 8),
        new THREE.MeshStandardMaterial({ color: 0x64748b })
      );
      pole.position.set(p.x, 0.3, p.y);
      scene.add(pole);
      const lab = makeLabel(n, col);
      lab.position.set(p.x, 0.78, p.y);
      scene.add(lab);
    }

    const sp = MARKERS["起点"] || [Math.floor(COLS / 2), ROWS - 1];
    startW = toWorld(sp[0], sp[1]);
    const startDisc = new THREE.Mesh(
      new THREE.CylinderGeometry(CELL * 0.4, CELL * 0.4, 0.03, 24),
      new THREE.MeshStandardMaterial({ color: ACCENT, emissive: ACCENT, emissiveIntensity: 0.5 })
    );
    startDisc.position.set(startW.x, 0.07, startW.y);
    scene.add(startDisc);
    const startLab = makeLabel("起点", ACCENT);
    startLab.position.set(startW.x, 0.72, startW.y);
    scene.add(startLab);

    car = new THREE.Group();
    const body = new THREE.Mesh(
      new THREE.BoxGeometry(CELL * 0.66, 0.20, CELL * 0.48),
      new THREE.MeshStandardMaterial({ color: CAR_COLOR, roughness: 0.35, metalness: 0.25 })
    );
    body.position.y = 0.20; body.castShadow = true; car.add(body);
    const cabin = new THREE.Mesh(
      new THREE.BoxGeometry(CELL * 0.34, 0.14, CELL * 0.4),
      new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.3, metalness: 0.4 })
    );
    cabin.position.set(-CELL * 0.04, 0.34, 0);
    cabin.castShadow = true;
    car.add(cabin);
    const nose = new THREE.Mesh(
      new THREE.ConeGeometry(CELL * 0.13, CELL * 0.22, 3),
      new THREE.MeshStandardMaterial({ color: 0xfbbf24, emissive: 0xfbbf24, emissiveIntensity: 0.4 })
    );
    nose.rotation.z = -Math.PI / 2;
    nose.position.set(CELL * 0.42, 0.20, 0);
    car.add(nose);
    const wheelGeo = new THREE.CylinderGeometry(0.075, 0.075, 0.05, 14);
    const wheelMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.8 });
    for (const wx of [0.17, -0.17]) for (const wz of [0.13, -0.13]) {
      const wh = new THREE.Mesh(wheelGeo, wheelMat);
      wh.rotation.x = Math.PI / 2;
      wh.position.set(wx * CELL, 0.09, wz * CELL);
      car.add(wh);
    }
    const halo = new THREE.Mesh(
      new THREE.RingGeometry(0.34, 0.4, 32),
      new THREE.MeshBasicMaterial({ color: ACCENT, side: THREE.DoubleSide, transparent: true, opacity: 0.45 })
    );
    halo.rotation.x = -Math.PI / 2;
    halo.position.y = 0.02;
    car.add(halo);

    car.position.set(startW.x, 0, startW.y);
    car.rotation.y = Math.PI / 2;
    scene.add(car);

    clearTrace();
  }

  function disposeScene() {
    scene.traverse((o) => {
      if (o.geometry) o.geometry.dispose();
      if (o.material) {
        const mats = Array.isArray(o.material) ? o.material : [o.material];
        mats.forEach((m) => { if (m.map) m.map.dispose(); m.dispose(); });
      }
    });
    scene = null; car = null; trail = null;
  }

  function setPose(x, y, yaw) {
    if (!car) return;
    car.position.set(x, 0, y);
    car.rotation.y = -yaw;
    const last = tracePts[tracePts.length - 1];
    if (!last || Math.hypot(last.x - x, last.y - y) > 0.08) {
      tracePts.push({ x: x, y: y });
      updateTrace();
    }
    if (cam.mode === "follow") { cam.tx = x; cam.tz = y; }
  }

  function updateTrace() {
    if (!scene) return;
    if (trail) { scene.remove(trail); trail.geometry.dispose(); trail.material.dispose(); }
    const pts = tracePts.map((p) => new THREE.Vector3(p.x, 0.05, p.y));
    const geo = new THREE.BufferGeometry().setFromPoints(pts.length ? pts : [new THREE.Vector3()]);
    trail = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: ACCENT, transparent: true, opacity: 0.9 }));
    scene.add(trail);
  }

  function clearTrace() {
    tracePts.length = 0;
    if (trail && scene) { scene.remove(trail); trail.geometry.dispose(); trail.material.dispose(); }
    trail = null;
  }

  function setView(mode) {
    cam.mode = mode;
    if (mode === "top") cam.phi = 0.06;
    if (mode === "orbit") { cam.phi = 0.95; cam.tx = CX; cam.tz = CZ; }
  }

  function updateCamera() {
    if (!camera) return;
    if (cam.mode === "follow" && car) {
      camera.up.set(0, 1, 0);
      const yaw = -car.rotation.y;
      const bx = car.position.x - Math.cos(yaw) * 1.4;
      const bz = car.position.z - Math.sin(yaw) * 1.4;
      camera.position.set(bx, 1.5, bz);
      camera.lookAt(car.position.x + Math.cos(yaw) * 1.6, 0.35, car.position.z + Math.sin(yaw) * 1.6);
      return;
    }
    if (cam.mode === "top") camera.up.set(0, 0, -1); else camera.up.set(0, 1, 0);
    const sp = Math.sin(cam.phi);
    camera.position.set(
      cam.tx + cam.dist * sp * Math.cos(cam.theta),
      cam.dist * Math.cos(cam.phi),
      cam.tz + cam.dist * sp * Math.sin(cam.theta)
    );
    camera.lookAt(cam.tx, 0, cam.tz);
  }

  function resize() {
    if (!renderer || !host) return;
    const w = host.clientWidth, h = host.clientHeight;
    if (w === 0 || h === 0) return;
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h);
  }

  function loop() {
    raf = requestAnimationFrame(loop);
    if (!scene) return;
    updateCamera();
    renderer.render(scene, camera);
  }

  return {
    init(hostEl) { if (!inited) { initHost(hostEl); } else { resize(); } },
    build, setPose, setView, clearTrace, resize,
    get mode() { return cam.mode; }
  };
})();
