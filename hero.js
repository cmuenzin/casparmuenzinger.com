// Hero: a slow camera flight through a point cloud map.
// A robot follows a planned path through a quiet outdoor scene; the camera
// trails it. The ground breathes slowly and a soft scan pulse runs outwards
// from the robot now and then. The scene is one tile of length L that repeats
// seamlessly, so the flight never ends. Plain canvas 2D, no dependencies.

(() => {
  const canvas = document.getElementById("cloud");
  if (!canvas) return;
  const ctx = canvas.getContext("2d");
  const reduced = window.matchMedia("(prefers-reduced-motion: reduce)").matches;

  // ---------- deterministic randomness ----------
  let seed = 11;
  const rand = () => ((seed = (seed * 16807) % 2147483647) - 1) / 2147483646;

  // ---------- world ----------
  const L = 128;                 // tile length; everything is periodic in z
  const K = (Math.PI * 2) / L;
  const SPEED = 1.4;             // metres per second
  const FAR = 96;                // nothing is drawn beyond this depth
  const ROBOT_AHEAD = 10;        // robot distance in front of the camera
  const BREATH_MS = 26000;       // period of the slow ground motion

  const pathX = (z) => 3.4 * Math.sin(2 * K * z + 0.6) + 1.5 * Math.sin(5 * K * z + 2.1);

  // flatter close to the path, rolling further out
  const sideOf = (x, z) => {
    const s = Math.min(1, Math.abs(x - pathX(z)) / 15);
    return s * s;
  };
  const ground0 = (x, z) =>
    sideOf(x, z) * (1.5 * Math.sin(0.13 * x + 3 * K * z) + 1.0 * Math.sin(0.07 * x - 4 * K * z + 1.3)) +
    0.1 * Math.sin(0.4 * x + 9 * K * z);
  // two slow components, blended over time, give the ground a gentle swell
  const breathA = (x, z) => sideOf(x, z) * 0.6 * Math.sin(0.09 * x + 2 * K * z + 0.5);
  const breathB = (x, z) => sideOf(x, z) * 0.6 * Math.cos(0.11 * x - 3 * K * z);

  // point storage: position, swell weights, shade
  const P = { x: [], y: [], z: [], a: [], b: [], s: [] };
  const add = (x, y, z, a, b, s) => { P.x.push(x); P.y.push(y); P.z.push(z); P.a.push(a); P.b.push(b); P.s.push(s); };

  // ground, sampled in rows like accumulated scan lines
  const ROW = 0.55, COL = 0.3, HALF = 19;
  for (let z = 0; z < L; z += ROW) {
    const cxp = pathX(z);
    for (let x = cxp - HALF; x <= cxp + HALF; x += COL) {
      if (rand() < 0.07) continue;
      const jx = x + (rand() - 0.5) * 0.12, jz = z + (rand() - 0.5) * 0.06;
      add(jx, ground0(jx, jz), jz, breathA(jx, jz), breathB(jx, jz), 1);
    }
  }

  // objects stand on the ground and move with its swell
  const placeAside = (minOff, maxOff) => {
    const z = rand() * L;
    const side = rand() < 0.5 ? -1 : 1;
    const x = pathX(z) + side * (minOff + rand() * (maxOff - minOff));
    return [x, z];
  };
  const anchor = (x, z) => [ground0(x, z), breathA(x, z), breathB(x, z)];

  // walls: thin vertical slabs at an angle
  for (let n = 0; n < 11; n++) {
    const [x0, z0] = placeAside(4, 11);
    const len = 3 + rand() * 5, h = 2.2 + rand() * 3.8, ang = (rand() - 0.5) * 1.6;
    const [g, a, b] = anchor(x0, z0);
    const ex = Math.cos(ang), ez = Math.sin(ang);
    for (let u = -len / 2; u <= len / 2; u += 0.2) {
      for (let v = 0; v <= h; v += 0.26) {
        if (rand() < 0.06) continue;
        add(x0 + ex * u, g + v, z0 + ez * u, a, b, 0.85);
      }
    }
  }

  // boxes: crates and small containers
  for (let n = 0; n < 12; n++) {
    const [x0, z0] = placeAside(3.2, 10);
    const w = 1 + rand() * 1.6, d = 1 + rand() * 1.6, h = 0.7 + rand() * 1.3;
    const [g, a, b] = anchor(x0, z0);
    const st = 0.2;
    for (let u = -w / 2; u <= w / 2; u += st) {
      for (let v = 0; v <= h; v += st) {
        add(x0 + u, g + v, z0 - d / 2, a, b, 0.85);
        add(x0 + u, g + v, z0 + d / 2, a, b, 0.7);
      }
      for (let k = -d / 2; k <= d / 2; k += st) add(x0 + u, g + h, z0 + k, a, b, 0.75);
    }
    for (let k = -d / 2; k <= d / 2; k += st) {
      for (let v = 0; v <= h; v += st) {
        add(x0 - w / 2, g + v, z0 + k, a, b, 0.8);
        add(x0 + w / 2, g + v, z0 + k, a, b, 0.8);
      }
    }
  }

  // trees: a trunk and an evenly sampled canopy (Fibonacci sphere, no clumping)
  const GOLD = Math.PI * (3 - Math.sqrt(5));
  for (let n = 0; n < 12; n++) {
    const [x0, z0] = placeAside(4, 13);
    const r = 0.8 + rand() * 0.7, hc = 2.4 + rand() * 1.2;
    const [g, a, b] = anchor(x0, z0);
    for (let v = 0; v < hc - r * 0.6; v += 0.22) {
      for (let k = 0; k < 4; k++) {
        const phi = (k / 4) * Math.PI * 2;
        add(x0 + 0.14 * Math.cos(phi), g + v, z0 + 0.14 * Math.sin(phi), a, b, 0.8);
      }
    }
    const m = Math.round((4 * Math.PI * r * r) / 0.11);
    for (let i = 0; i < m; i++) {
      const yy = 1 - (2 * (i + 0.5)) / m, rr = Math.sqrt(1 - yy * yy), th = GOLD * i;
      add(x0 + r * rr * Math.cos(th), g + hc + r * 0.7 * yy, z0 + r * rr * Math.sin(th), a, b, 0.6);
    }
  }

  const N = P.x.length;
  const PX = Float32Array.from(P.x), PY = Float32Array.from(P.y), PZ = Float32Array.from(P.z);
  const PA = Float32Array.from(P.a), PB = Float32Array.from(P.b), PS = Float32Array.from(P.s);

  // ---------- camera ----------
  let W = 0, H = 0, DPR = 1, cx = 0, cy = 0, focal = 0, narrow = false;
  let sy = 0, cyw = 1, sp = 0, cp = 1, ox = 0, oy = 0;
  const out = [0, 0];
  // x and y in world units, z relative to the camera; returns depth or -1
  const project = (x, y, z) => {
    x -= ox; y -= oy;
    const x1 = cyw * x - sy * z;
    const z1 = sy * x + cyw * z;
    const y2 = cp * y - sp * z1;
    const z2 = sp * y + cp * z1;
    if (z2 < 0.5) return -1;
    out[0] = cx + (focal * x1) / z2;
    out[1] = cy - (focal * y2) / z2;
    return z2;
  };
  const wrap = (dz) => dz - L * Math.floor(dz / L);

  const resize = () => {
    const r = canvas.getBoundingClientRect();
    DPR = Math.min(window.devicePixelRatio || 1, 2);
    W = Math.max(1, Math.round(r.width * DPR));
    H = Math.max(1, Math.round(r.height * DPR));
    canvas.width = W; canvas.height = H;
    narrow = r.width < 760;
    cx = W * (narrow ? 0.5 : 0.6);
    cy = H * (narrow ? 0.36 : 0.38);
    focal = Math.min(W * (narrow ? 0.85 : 0.6), H * 1.1);
    if (!running) draw(performance.now());
  };

  // ---------- drawing ----------
  const BUCKETS = 12;
  const bx = Array.from({ length: BUCKETS }, () => new Float32Array(N * 2));
  const bn = new Int32Array(BUCKETS);
  const GRID_B = 6;
  const gridSegs = Array.from({ length: GRID_B }, () => []);

  const smooth = (e0, e1, v) => {
    const t = Math.min(1, Math.max(0, (v - e0) / (e1 - e0)));
    return t * t * (3 - 2 * t);
  };
  const ease = (t) => (t <= 0 ? 0 : t >= 1 ? 1 : 1 - Math.pow(1 - t, 3));
  const fog = (d) => smooth(3, 13, d) * (1 - smooth(34, FAR, d));

  const REVEAL_MS = 2800, PULSE_MS = 9000;
  let px = 0, py = 0, pxT = 0, pyT = 0;   // pointer parallax
  let travelled = 34;                       // metres flown; drives the camera
  let t0 = performance.now(), lastNow = t0;

  const draw = (now) => {
    const t = reduced ? 1e9 : now - t0;
    if (!reduced) travelled += SPEED * Math.min(Math.max(now - lastNow, 0), 50) / 1000;
    lastNow = now;
    const reveal = reduced ? 1e9 : ease(t / REVEAL_MS) * 120;

    const camZ = travelled;
    const camX = 0.85 * pathX(camZ + ROBOT_AHEAD * 0.6);
    const camY = 2.4;
    const lookZ = 26, lookX = 0.5 * (pathX(camZ + ROBOT_AHEAD) + pathX(camZ + lookZ)) - camX;
    px += (pxT - px) * 0.04; py += (pyT - py) * 0.04;
    const yaw = Math.atan2(lookX, lookZ) + 0.025 * px;
    const pitch = Math.atan2(1.1 - camY, Math.hypot(lookX, lookZ)) - 0.012 * py;
    sy = Math.sin(yaw); cyw = Math.cos(yaw); sp = Math.sin(pitch); cp = Math.cos(pitch);
    ox = camX; oy = camY;

    const ph = (t / BREATH_MS) * Math.PI * 2;
    const ws = Math.sin(ph), wc = Math.cos(ph);

    const robotZ = camZ + ROBOT_AHEAD, robotX = pathX(robotZ);
    // soft pulse ring, after the reveal
    const pt = reduced ? -1 : (t - REVEAL_MS) / PULSE_MS;
    const pulseR = pt > 0 ? (pt % 1) * 90 : -100;
    const pulseA = pt > 0 ? 0.35 * (1 - (pt % 1)) : 0;

    ctx.clearRect(0, 0, W, H);

    // ground grid, bucketed by opacity
    for (const s of gridSegs) s.length = 0;
    const gridOn = Math.min(1, reveal / 40);
    const gx0 = Math.round(camX / 2) * 2;
    const zStart = Math.ceil((camZ + 2) / 2) * 2;
    for (let gx = gx0 - 24; gx <= gx0 + 24; gx += 2) {
      const edge = 1 - Math.abs(gx - camX) / 26;
      for (let gz = zStart; gz < camZ + FAR; gz += 2) {
        const d0 = project(gx, -0.05, gz - camZ);
        if (d0 < 0) continue;
        const ax = out[0], ay = out[1];
        if (project(gx, -0.05, gz + 2 - camZ) < 0) continue;
        const a = edge * fog(d0) * gridOn;
        if (a < 0.08) continue;
        gridSegs[Math.min(GRID_B - 1, Math.floor(a * GRID_B))].push(ax, ay, out[0], out[1]);
      }
    }
    for (let gz = zStart; gz < camZ + FAR; gz += 2) {
      if (project(gx0 - 24, -0.05, gz - camZ) < 0) continue;
      const ax = out[0], ay = out[1];
      if (project(gx0 + 24, -0.05, gz - camZ) < 0) continue;
      const a = fog(gz - camZ) * gridOn;
      if (a < 0.08) continue;
      gridSegs[Math.min(GRID_B - 1, Math.floor(a * GRID_B))].push(ax, ay, out[0], out[1]);
    }
    ctx.lineWidth = DPR * 0.8;
    ctx.strokeStyle = "rgb(110,116,112)";
    for (let b = 0; b < GRID_B; b++) {
      const s = gridSegs[b];
      if (!s.length) continue;
      ctx.globalAlpha = 0.12 * ((b + 0.5) / GRID_B);
      ctx.beginPath();
      for (let k = 0; k < s.length; k += 4) { ctx.moveTo(s[k], s[k + 1]); ctx.lineTo(s[k + 2], s[k + 3]); }
      ctx.stroke();
    }
    ctx.globalAlpha = 1;

    // points
    bn.fill(0);
    for (let i = 0; i < N; i++) {
      const rz = wrap(PZ[i] - camZ);
      if (rz > FAR) continue;
      const d = project(PX[i], PY[i] + ws * PA[i] + wc * PB[i], rz);
      if (d < 0) continue;
      const sx = out[0], syy = out[1];
      if (sx < -4 || sx > W + 4 || syy < -4 || syy > H + 4) continue;
      const rx = PX[i] - robotX, rr = rz - ROBOT_AHEAD;
      const dist = Math.sqrt(rx * rx + rr * rr);
      const vis = Math.min(1, Math.max(0, (reveal - dist) / 8));
      if (vis <= 0) continue;
      let a = fog(d) * PS[i] * vis;
      const off = dist - pulseR;
      if (off > -6 && off < 1.5) a += pulseA * Math.exp(-(off * off) / 4) * fog(d);
      if (a <= 0.03) continue;
      const b = Math.min(BUCKETS - 1, Math.floor(a * BUCKETS));
      const k = bn[b]++;
      bx[b][k * 2] = sx; bx[b][k * 2 + 1] = syy;
    }
    ctx.fillStyle = "rgb(78,84,81)";
    for (let b = 0; b < BUCKETS; b++) {
      const n = bn[b];
      if (!n) continue;
      const f = b / (BUCKETS - 1);
      ctx.globalAlpha = 0.05 + 0.5 * f;
      const s = DPR * (0.85 + 0.6 * f);
      const arr = bx[b];
      for (let k = 0; k < n; k++) ctx.fillRect(arr[k * 2] - s / 2, arr[k * 2 + 1] - s / 2, s, s);
    }
    ctx.globalAlpha = 1;

    // planned path ahead of the robot, and a short trail behind it
    const pathLen = reduced ? 44 : 44 * ease((t - REVEAL_MS * 0.5) / 2400);
    ctx.fillStyle = "#004225";
    for (let s = -5; s < pathLen; s += 0.4) {
      const z = robotZ + s, x = pathX(z);
      const y = ground0(x, z) + ws * breathA(x, z) + wc * breathB(x, z) + 0.04;
      const d = project(x, y, z - camZ);
      if (d < 0) continue;
      const lead = s < 0 ? 0.4 * (1 + s / 5) : 1 - smooth(pathLen - 12, pathLen, s);
      ctx.globalAlpha = Math.max(0, 0.9 * lead * smooth(1, 4, d) * (1 - smooth(30, 60, d)));
      const r = DPR * Math.max(1, 2.4 - d * 0.04);
      ctx.beginPath();
      ctx.arc(out[0], out[1], r, 0, Math.PI * 2);
      ctx.fill();
    }

    // robot
    {
      const y = ground0(robotX, robotZ) + ws * breathA(robotX, robotZ) + wc * breathB(robotX, robotZ) + 0.1;
      const d = project(robotX, y, ROBOT_AHEAD);
      const on = reduced ? 1 : ease((t - 600) / 1200);
      if (d > 0 && on > 0) {
        const s = DPR * Math.max(2.5, 7 - d * 0.12);
        ctx.globalAlpha = 0.16 * on;
        ctx.beginPath(); ctx.arc(out[0], out[1], s * 2.4, 0, Math.PI * 2); ctx.fill();
        ctx.globalAlpha = on;
        ctx.beginPath(); ctx.arc(out[0], out[1], s, 0, Math.PI * 2); ctx.fill();
      }
    }
    ctx.globalAlpha = 1;
  };

  // ---------- loop ----------
  let running = false, visible = true;
  const frame = (now) => {
    if (!running) return;
    draw(now);
    requestAnimationFrame(frame);
  };
  const start = () => {
    if (reduced || running || !visible || document.hidden) return;
    running = true;
    lastNow = performance.now();
    requestAnimationFrame(frame);
  };
  const stop = () => { running = false; };

  new ResizeObserver(resize).observe(canvas);
  new IntersectionObserver(([e]) => {
    visible = e.isIntersecting;
    visible ? start() : stop();
  }).observe(canvas);
  document.addEventListener("visibilitychange", () => (document.hidden ? stop() : start()));
  if (!reduced) {
    window.addEventListener("pointermove", (e) => {
      pxT = e.clientX / window.innerWidth - 0.5;
      pyT = e.clientY / window.innerHeight - 0.5;
    }, { passive: true });
  }

  resize();
  t0 = lastNow = performance.now();
  if (reduced) draw(t0); else start();
})();
