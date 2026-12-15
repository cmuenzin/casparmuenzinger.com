// Hero: a simulated LiDAR scan of a small outdoor scene.
// A spinning sensor reveals the point cloud once on load, a planned path is
// traced through it, then the camera drifts slowly and a robot follows the path.
// Plain canvas 2D, no dependencies.

(() => {
  const canvas = document.getElementById("cloud");
  if (!canvas) return;
  const ctx = canvas.getContext("2d");
  const reduced = window.matchMedia("(prefers-reduced-motion: reduce)").matches;

  // ---------- deterministic randomness ----------
  let seed = 7;
  const rand = () => ((seed = (seed * 16807) % 2147483647) - 1) / 2147483646;

  // ---------- scene ----------
  const SENSOR_H = 1.7;
  const MAX_RANGE = 72;
  const deg = Math.PI / 180;

  const terrain = (x, z) => {
    const far = Math.min(1, Math.max(0, (z - 4) / 22));
    return (
      far * 2.3 * (0.55 * Math.sin(0.11 * x + 0.4) * Math.cos(0.085 * z) +
                   0.45 * Math.sin(0.05 * x - 0.07 * z + 1.3)) +
      0.18 * Math.sin(0.35 * x + 0.2 * z) + 0.1 * Math.sin(0.9 * x - 0.5 * z)
    );
  };

  // vertical slabs and low walls: [x1, z1, x2, z2, height]
  const walls = [
    [-8.5, 15.5, -5.0, 15.8, 5.2],
    [7.0, 25.5, 11.5, 25.0, 5.8],
    [-19.0, 33.0, -7.0, 37.0, 1.3],
    [13.0, 14.0, 16.0, 19.0, 0.9],
  ];

  // distance along the ray (in the xz-plane) to the nearest wall, if any
  const hitWall = (dx, dz) => {
    let best = Infinity, bestH = 0;
    for (const [x1, z1, x2, z2, h] of walls) {
      const ex = x2 - x1, ez = z2 - z1;
      const den = dx * ez - dz * ex;
      if (Math.abs(den) < 1e-9) continue;
      const t = (x1 * ez - z1 * ex) / den;      // along ray
      const u = (x1 * dz - z1 * dx) / den;      // along wall
      if (t > 0.5 && u >= 0 && u <= 1 && t < best) { best = t; bestH = h; }
    }
    return [best, bestH];
  };

  const AZ_MIN = -78 * deg, AZ_MAX = 78 * deg;
  const pts = [];      // x, y, z, azimuth fraction (0..1), shade
  const elevations = [];
  for (let k = 0; k < 32; k++) elevations.push(-(1.05 + k * 0.72) * deg);
  for (let k = 0; k < 14; k++) elevations.push((k * 0.72) * deg);

  const AZ_STEPS = 430;
  for (let i = 0; i < AZ_STEPS; i++) {
    const az = AZ_MIN + (AZ_MAX - AZ_MIN) * (i / (AZ_STEPS - 1));
    const dx = Math.sin(az), dz = Math.cos(az);
    const [tw, hw] = hitWall(dx, dz);
    for (const e of elevations) {
      const tanE = Math.tan(e);
      const tGround = e < 0 ? SENSOR_H / -tanE : Infinity;
      let x, y, z, shade;
      const yAtWall = SENSOR_H + tw * tanE;
      if (tw < tGround && tw < MAX_RANGE && yAtWall > 0 && yAtWall < hw) {
        x = tw * dx; z = tw * dz; y = yAtWall; shade = 0.85;
      } else if (tGround < MAX_RANGE) {
        const t = tGround * (1 + (rand() - 0.5) * 0.012);
        x = t * dx; z = t * dz; y = terrain(x, z); shade = 1;
      } else continue;
      if (rand() < 0.12) continue;                     // dropouts, like a real sensor
      pts.push(x, y, z, (az - AZ_MIN) / (AZ_MAX - AZ_MIN), shade);
    }
  }
  // a few stray returns above the scene
  for (let i = 0; i < 60; i++) {
    const az = AZ_MIN + rand() * (AZ_MAX - AZ_MIN);
    const t = 10 + rand() * 45;
    pts.push(t * Math.sin(az), 3 + rand() * 7, t * Math.cos(az), (az - AZ_MIN) / (AZ_MAX - AZ_MIN), 0.6);
  }
  const N = pts.length / 5;

  // planned path (Catmull-Rom through waypoints), sampled as dots
  const way = [[0, 1.2], [0.6, 4.5], [2.4, 8.5], [1.4, 12.5], [-1.6, 16.5], [-2.6, 20.5],
               [0.2, 24.5], [3.3, 28], [4.4, 32], [3.6, 36]];
  const path = [];
  for (let s = 0; s < way.length - 1; s++) {
    const p0 = way[Math.max(0, s - 1)], p1 = way[s], p2 = way[s + 1], p3 = way[Math.min(way.length - 1, s + 2)];
    for (let k = 0; k < 18; k++) {
      const t = k / 18, t2 = t * t, t3 = t2 * t;
      const cr = (a, b, c, d) => 0.5 * (2 * b + (-a + c) * t + (2 * a - 5 * b + 4 * c - d) * t2 + (-a + 3 * b - 3 * c + d) * t3);
      const x = cr(p0[0], p1[0], p2[0], p3[0]);
      const z = cr(p0[1], p1[1], p2[1], p3[1]);
      path.push([x, terrain(x, z) + 0.04, z]);
    }
  }

  // ---------- camera ----------
  let W = 0, H = 0, DPR = 1, cx = 0, cy = 0, focal = 0, narrow = false;
  const cam = { x: 0.4, y: 6.4, z: -10.5 };
  const target = { x: 1.6, y: 0, z: 22 };
  let yaw0 = 0, pitch0 = 0;
  {
    const dx = target.x - cam.x, dy = target.y - cam.y, dz = target.z - cam.z;
    yaw0 = Math.atan2(dx, dz);
    pitch0 = Math.atan2(dy, Math.hypot(dx, dz));
  }

  const resize = () => {
    const r = canvas.getBoundingClientRect();
    DPR = Math.min(window.devicePixelRatio || 1, 2);
    W = Math.max(1, Math.round(r.width * DPR));
    H = Math.max(1, Math.round(r.height * DPR));
    canvas.width = W; canvas.height = H;
    narrow = r.width < 760;
    cx = W * (narrow ? 0.5 : 0.62);
    cy = H * (narrow ? 0.38 : 0.4);
    focal = Math.min(W * (narrow ? 0.9 : 0.62), H * 1.15);
    if (!running) draw(performance.now());
  };

  // ---------- drawing ----------
  const BUCKETS = 10;
  const bx = Array.from({ length: BUCKETS }, () => new Float32Array(N * 2));
  const bn = new Int32Array(BUCKETS);
  const bs = new Float32Array(BUCKETS);

  let yaw = yaw0, pitch = pitch0;
  let px = 0, py = 0, pxT = 0, pyT = 0;  // pointer parallax
  let sy = 0, cyw = 1, sp = 0, cp = 1, ox = 0, oy = 0, oz = 0;

  const setView = () => {
    sy = Math.sin(yaw); cyw = Math.cos(yaw);
    sp = Math.sin(pitch); cp = Math.cos(pitch);
  };
  // returns depth, writes screen coords into out
  const out = [0, 0];
  const project = (x, y, z) => {
    x -= ox; y -= oy; z -= oz;
    const x1 = cyw * x - sy * z;
    const z1 = sy * x + cyw * z;
    const y2 = cp * y - sp * z1;
    const z2 = sp * y + cp * z1;
    if (z2 < 0.5) return -1;
    out[0] = cx + (focal * x1) / z2;
    out[1] = cy - (focal * y2) / z2;
    return z2;
  };

  const ease = (t) => (t <= 0 ? 0 : t >= 1 ? 1 : 1 - Math.pow(1 - t, 3));
  const SCAN_MS = 2200, PATH_MS = 2400, LOOP_MS = 16000;
  let t0 = performance.now();

  const draw = (now) => {
    const t = reduced ? 1e9 : now - t0;
    const sweep = reduced ? 1 : ease(t / SCAN_MS);
    const pathT = reduced ? 1 : ease((t - SCAN_MS * 0.75) / PATH_MS);

    // slow drift plus pointer parallax
    px += (pxT - px) * 0.04; py += (pyT - py) * 0.04;
    const drift = reduced ? 0 : Math.sin(t / 9000);
    yaw = yaw0 + 0.03 * drift + 0.025 * px;
    pitch = pitch0 + 0.008 * Math.sin(t / 13000) - 0.012 * py;
    ox = cam.x + 0.6 * drift; oy = cam.y; oz = cam.z;
    setView();

    ctx.clearRect(0, 0, W, H);

    // ground grid
    ctx.lineWidth = DPR * 0.8;
    for (let gx = -24; gx <= 24; gx += 2) {
      const a = 0.11 * (1 - Math.abs(gx) / 26);
      ctx.strokeStyle = `rgba(110,116,112,${a})`;
      ctx.beginPath();
      let started = false;
      for (let gz = 0; gz <= 44; gz += 2) {
        if (project(gx, -0.05, gz) < 0) { started = false; continue; }
        started ? ctx.lineTo(out[0], out[1]) : ctx.moveTo(out[0], out[1]);
        started = true;
      }
      ctx.stroke();
    }
    for (let gz = 0; gz <= 44; gz += 2) {
      const a = 0.12 * (1 - gz / 48);
      ctx.strokeStyle = `rgba(110,116,112,${a})`;
      ctx.beginPath();
      if (project(-24, -0.05, gz) > 0) {
        ctx.moveTo(out[0], out[1]);
        if (project(24, -0.05, gz) > 0) ctx.lineTo(out[0], out[1]);
      }
      ctx.stroke();
    }

    // points, bucketed by opacity
    bn.fill(0);
    const fade = 0.06; // fraction of sweep over which a point fades in
    for (let i = 0; i < N; i++) {
      const j = i * 5;
      const vis = Math.min(1, Math.max(0, (sweep - pts[j + 3]) / fade + 1));
      if (vis <= 0) continue;
      const d = project(pts[j], pts[j + 1], pts[j + 2]);
      if (d < 0) continue;
      const sx = out[0], syy = out[1];
      if (sx < -4 || sx > W + 4 || syy < -4 || syy > H + 4) continue;
      let a = Math.min(1, (d - 3) / 16) * (1 - (d - 6) / 72) * pts[j + 4] * vis;
      if (a <= 0.03) continue;
      const b = Math.min(BUCKETS - 1, Math.floor(a * BUCKETS));
      const k = bn[b]++;
      bx[b][k * 2] = sx; bx[b][k * 2 + 1] = syy;
    }
    ctx.fillStyle = "rgb(78,84,81)";
    for (let b = 0; b < BUCKETS; b++) {
      const n = bn[b];
      if (!n) continue;
      ctx.globalAlpha = 0.06 + 0.5 * (b / (BUCKETS - 1));
      const s = DPR * (0.85 + 0.55 * (b / (BUCKETS - 1)));
      const arr = bx[b];
      for (let k = 0; k < n; k++) ctx.fillRect(arr[k * 2] - s / 2, arr[k * 2 + 1] - s / 2, s, s);
    }
    ctx.globalAlpha = 1;

    // planned path
    const shown = Math.floor(path.length * pathT);
    ctx.fillStyle = "#004225";
    for (let i = 0; i < shown; i++) {
      const d = project(path[i][0], path[i][1], path[i][2]);
      if (d < 0) continue;
      ctx.globalAlpha = Math.max(0.15, 0.85 * (1 - d / 60));
      const s = DPR * Math.max(1.4, 3.2 - d * 0.05);
      ctx.beginPath();
      ctx.arc(out[0], out[1], s / 2, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.globalAlpha = 1;

    // robot following the path, once the path is drawn
    if (!reduced && pathT >= 1) {
      const u = ((t - SCAN_MS * 0.75 - PATH_MS) % LOOP_MS) / LOOP_MS;
      const f = u * (path.length - 1);
      const i = Math.floor(f), r = f - i;
      const a = path[i], b = path[Math.min(i + 1, path.length - 1)];
      const d = project(a[0] + (b[0] - a[0]) * r, a[1] + (b[1] - a[1]) * r + 0.05, a[2] + (b[2] - a[2]) * r);
      if (d > 0) {
        const edge = Math.min(1, u * 12, (1 - u) * 12);
        const s = DPR * Math.max(2.5, 7 - d * 0.12);
        ctx.globalAlpha = 0.18 * edge;
        ctx.fillStyle = "#004225";
        ctx.beginPath(); ctx.arc(out[0], out[1], s * 2.4, 0, Math.PI * 2); ctx.fill();
        ctx.globalAlpha = edge;
        ctx.beginPath(); ctx.arc(out[0], out[1], s, 0, Math.PI * 2); ctx.fill();
        ctx.globalAlpha = 1;
      }
    }
  };

  // ---------- loop ----------
  let running = false, visible = true, last = 0;
  const frame = (now) => {
    if (!running) return;
    const settled = now - t0 > SCAN_MS + PATH_MS;
    if (!settled || now - last > 32) { draw(now); last = now; } // ~30 fps once settled
    requestAnimationFrame(frame);
  };
  const start = () => {
    if (reduced || running || !visible || document.hidden) return;
    running = true;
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
  t0 = performance.now();
  if (reduced) draw(t0); else start();
})();
