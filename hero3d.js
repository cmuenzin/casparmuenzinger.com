// Hero: a robot drives a planned loop through a scene, the camera trails it.
// Settings come from the canvas' data-hero attribute (the site) or from the URL
// (the lab in lab/). Two scenes (apartment, hills) and two modes:
//   map      the point cloud is a finished map, all of it visible
//   explore  the map starts empty; a simulated LiDAR on the robot reveals the
//            points it can actually see (line of sight, range, vertical field)
// The scene is a triangle mesh. Map points are sampled on a regular grid on its
// surfaces (calm, no sensor noise); visibility is tested by raycasting against
// the mesh with three-mesh-bvh.

import * as THREE from "three";
import { MeshBVH } from "three-mesh-bvh";

const canvas = document.getElementById("cloud");
const q = new URLSearchParams(canvas.dataset.hero ?? location.search);
const SCENE = q.get("scene") === "hills" ? "hills" : "home";
const reduced = matchMedia("(prefers-reduced-motion: reduce)").matches;
const MODE = q.get("mode") === "map" || reduced ? "map" : "explore";
const DCM = [5, 6, 7, 8].includes(+q.get("density")) ? +q.get("density") : 7;   // point spacing in cm
const GUIDE = ["waypoints", "vector", "goal", "none"].includes(q.get("guide")) ? q.get("guide") : "goal";

let seed = 5;
const rand = () => ((seed = (seed * 16807) % 2147483647) - 1) / 2147483646;

// ---------------------------------------------------------------- geometry
// Triangles go into one array for the BVH; points into another for drawing.
const tris = [];
const pts = [];     // x, y, z, shade
const addPoint = (x, y, z, shade) => pts.push(x, y, z, shade);

// a rectangle spanned by origin o and edge vectors u, v, sampled on a grid
const quad = (o, u, v, step, shade) => {
  const lu = Math.hypot(...u), lv = Math.hypot(...v);
  const p = (a, b) => [o[0] + u[0] * a + v[0] * b, o[1] + u[1] * a + v[1] * b, o[2] + u[2] * a + v[2] * b];
  const c = [p(0, 0), p(1, 0), p(1, 1), p(0, 1)];
  tris.push(...c[0], ...c[1], ...c[2], ...c[0], ...c[2], ...c[3]);
  const nu = Math.max(1, Math.round(lu / step)), nv = Math.max(1, Math.round(lv / step));
  for (let i = 0; i <= nu; i++) {
    for (let j = 0; j <= nv; j++) {
      const a = (i + (rand() - 0.5) * 0.3) / nu, b = (j + (rand() - 0.5) * 0.3) / nv;
      const P = p(Math.min(1, Math.max(0, a)), Math.min(1, Math.max(0, b)));
      addPoint(P[0], P[1], P[2], shade);
    }
  }
};

// axis-aligned box from (x0, y0, z0) to (x1, y1, z1); bottom face left out
const boxes = [];   // footprints for the path planner
const box = (x0, y0, z0, x1, y1, z1, step = 0.006 * DCM + 0.015, shade = 0.9) => {
  boxes.push([x0, y0, z0, x1, y1, z1]);
  const dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
  quad([x0, y1, z0], [dx, 0, 0], [0, 0, dz], step, shade);            // top
  quad([x0, y0, z0], [dx, 0, 0], [0, dy, 0], step, shade);            // front
  quad([x0, y0, z1], [dx, 0, 0], [0, dy, 0], step, shade);            // back
  quad([x0, y0, z0], [0, 0, dz], [0, dy, 0], step, shade);            // left
  quad([x1, y0, z0], [0, 0, dz], [0, dy, 0], step, shade);            // right
};

// ---------------------------------------------------------------- planner
// Occupancy grid from everything that reaches below 1 m, a brushfire distance
// map for clearance, A* between goals with a cost that keeps the robot away
// from walls, then a light smoothing that never leaves free space.
const planLoop = (goals, x0, z0, x1, z1, radius) => {
  const RES = 0.05;
  const nx = Math.round((x1 - x0) / RES), nz = Math.round((z1 - z0) / RES);
  const idx = (i, j) => i * nz + j;
  const dist = new Float32Array(nx * nz).fill(Infinity);
  const queue = [];
  for (const [bx0, by0, bz0, bx1, , bz1] of boxes) {
    if (by0 > 1.0) continue;
    const i0 = Math.max(0, Math.floor((bx0 - x0) / RES)), i1 = Math.min(nx - 1, Math.floor((bx1 - x0) / RES));
    const j0 = Math.max(0, Math.floor((bz0 - z0) / RES)), j1 = Math.min(nz - 1, Math.floor((bz1 - z0) / RES));
    for (let i = i0; i <= i1; i++) for (let j = j0; j <= j1; j++) {
      if (dist[idx(i, j)] !== 0) { dist[idx(i, j)] = 0; queue.push(i, j); }
    }
  }
  // brushfire (8-connected, approximate euclidean)
  const nb = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, Math.SQRT2], [1, -1, Math.SQRT2], [-1, 1, Math.SQRT2], [-1, -1, Math.SQRT2]];
  for (let h = 0; h < queue.length; h += 2) {
    const i = queue[h], j = queue[h + 1], d = dist[idx(i, j)];
    for (const [di, dj, w] of nb) {
      const a = i + di, b = j + dj;
      if (a < 0 || b < 0 || a >= nx || b >= nz) continue;
      const nd = d + w * RES;
      if (nd < dist[idx(a, b)] - 1e-6) { dist[idx(a, b)] = nd; queue.push(a, b); }
    }
  }
  const free = (i, j) => i >= 0 && j >= 0 && i < nx && j < nz && dist[idx(i, j)] > radius;
  const cost = (i, j) => 1 + 6 * Math.max(0, 0.55 - dist[idx(i, j)]) / 0.55;
  const toCell = ([x, z]) => [Math.round((x - x0) / RES), Math.round((z - z0) / RES)];

  const astar = (s, g) => {
    const N = nx * nz, gScore = new Float32Array(N).fill(Infinity), from = new Int32Array(N).fill(-1);
    const heap = [];   // [f, cell]
    const push = (f, c) => {
      heap.push([f, c]);
      for (let k = heap.length - 1; k > 0;) {
        const p = (k - 1) >> 1;
        if (heap[p][0] <= heap[k][0]) break;
        [heap[p], heap[k]] = [heap[k], heap[p]]; k = p;
      }
    };
    const pop = () => {
      const top = heap[0], last = heap.pop();
      if (heap.length) {
        heap[0] = last;
        for (let k = 0; ;) {
          const l = 2 * k + 1, r = l + 1; let m = k;
          if (l < heap.length && heap[l][0] < heap[m][0]) m = l;
          if (r < heap.length && heap[r][0] < heap[m][0]) m = r;
          if (m === k) break;
          [heap[m], heap[k]] = [heap[k], heap[m]]; k = m;
        }
      }
      return top;
    };
    const hf = (i, j) => Math.hypot(i - g[0], j - g[1]);
    const sc = idx(...s), gc = idx(...g);
    gScore[sc] = 0; push(hf(...s), sc);
    while (heap.length) {
      const [, c] = pop();
      if (c === gc) break;
      const i = Math.floor(c / nz), j = c % nz;
      for (const [di, dj, w] of nb) {
        const a = i + di, b = j + dj;
        if (!free(a, b)) continue;
        const n = idx(a, b), ng = gScore[c] + w * cost(a, b);
        if (ng < gScore[n]) { gScore[n] = ng; from[n] = c; push(ng + hf(a, b), n); }
      }
    }
    if (from[gc] === -1) console.warn("planner: no path", s, g);
    const out = [];
    for (let c = gc; c !== -1; c = from[c]) out.push([x0 + Math.floor(c / nz) * RES, z0 + (c % nz) * RES]);
    return out.reverse();
  };

  let loop = [];
  for (let k = 0; k < goals.length; k++) {
    const seg = astar(toCell(goals[k]), toCell(goals[(k + 1) % goals.length]));
    loop.push(...seg.slice(0, -1));
  }
  // circular moving average, only where the result stays clear of obstacles
  const n = loop.length;
  for (let pass = 0; pass < 4; pass++) {
    const W = 6, next = [];
    for (let k = 0; k < n; k++) {
      let sx = 0, sz = 0;
      for (let o = -W; o <= W; o++) { const q = loop[(k + o + n) % n]; sx += q[0]; sz += q[1]; }
      const c = [sx / (2 * W + 1), sz / (2 * W + 1)], ci = toCell(c);
      next.push(free(ci[0], ci[1]) && dist[idx(ci[0], ci[1])] > radius + 0.03 ? c : loop[k]);
    }
    loop = next;
  }
  // thin out to about every 0.25 m for the spline
  const thin = [loop[0]];
  for (const q of loop) {
    const l = thin[thin.length - 1];
    if (Math.hypot(q[0] - l[0], q[1] - l[1]) >= 0.25) thin.push(q);
  }
  return thin;
};

let world;   // { path: [[x, z]...], speed, range, sensorH, elev: [min, max], cam, fog, ground(x, z) }

const HOME_GOALS = [[3.0, 2.3], [7.6, 1.6], [8.4, 3.4], [6.9, 7.6], [7.8, 8.5], [8.4, 7.4],
                    [1.5, 7.7], [2.2, 8.9], [2.8, 7.4], [2.6, 3.4]];

if (SCENE === "home") {
  // ---------- apartment, 10 x 10 m, no ceiling ----------
  const H = 2.5, T = 0.12, S = DCM / 100, WS = 0.72;
  const wall = (shade) => (x0, z0, x1, z1) => box(x0, 0, z0, x1, H, z1, S, shade);
  // wall along x at z, from xa to xb, with openings [from, to, bottom, top]
  const wallX = (z, xa, xb, holes = []) => {
    let x = xa;
    for (const [a, b, lo, hi] of holes) {
      if (a > x) box(x, 0, z - T / 2, a, H, z + T / 2, S, WS);
      if (lo > 0) box(a, 0, z - T / 2, b, lo, z + T / 2, S, WS);
      if (hi < H) box(a, hi, z - T / 2, b, H, z + T / 2, S, WS);
      x = b;
    }
    if (x < xb) box(x, 0, z - T / 2, xb, H, z + T / 2, S, WS);
  };
  const wallZ = (x, za, zb, holes = []) => {
    let z = za;
    for (const [a, b, lo, hi] of holes) {
      if (a > z) box(x - T / 2, 0, z, x + T / 2, H, a, S, WS);
      if (lo > 0) box(x - T / 2, 0, a, x + T / 2, lo, b, S, WS);
      if (hi < H) box(x - T / 2, hi, a, x + T / 2, H, b, S, WS);
      z = b;
    }
    if (z < zb) box(x - T / 2, 0, z, x + T / 2, H, zb, S, WS);
  };
  const DOOR = (a, b) => [a, b, 0, 2.05];
  const WIN = (a, b) => [a, b, 0.9, 2.1];

  // floor
  quad([0, 0, 0], [10, 0, 0], [0, 0, 10], 0.0067 * DCM + 0.027, 0.55);   // floor
  // outer walls with windows
  wallX(0, 0, 10, [WIN(1.2, 2.6), WIN(3.6, 5.0), WIN(7.0, 8.6)]);
  wallX(10, 0, 10, [WIN(1.4, 2.8), WIN(6.6, 8.2)]);
  wallZ(0, 0, 10, [WIN(5.3, 6.2)]);
  wallZ(10, 0, 10, [WIN(1.0, 2.2)]);
  // interior walls with doors
  wallX(5, 0, 10, [DOOR(2.0, 3.0), DOOR(7.5, 8.5)]);
  wallX(6.5, 0, 10, [DOOR(1.4, 2.6), DOOR(6.4, 7.6)]);
  wallZ(6, 0, 5, [[1.6, 3.4, 0, 2.2]]);
  wallZ(5, 6.5, 10);

  // living room: sofa, coffee table, sideboard, bookshelf, dining table with chairs
  box(0.15, 0, 1.0, 1.05, 0.42, 3.2);                     // sofa seat
  box(0.15, 0.42, 1.0, 0.38, 0.85, 3.2);                  // sofa back
  box(0.38, 0.42, 1.0, 1.05, 0.6, 1.2);                   // arm
  box(0.38, 0.42, 3.0, 1.05, 0.6, 3.2);                   // arm
  const table = (x0, z0, x1, z1, h, leg = 0.05) => {
    box(x0, h - 0.04, z0, x1, h, z1);
    for (const [x, z] of [[x0, z0], [x1 - leg, z0], [x0, z1 - leg], [x1 - leg, z1 - leg]]) box(x, 0, z, x + leg, h - 0.04, z + leg, 0.04);
  };
  const chair = (x, z, facing) => {           // facing: +1 back towards +z, -1 towards -z
    table(x, z, x + 0.45, z + 0.45, 0.46, 0.04);
    const bz = facing > 0 ? z + 0.41 : z;
    box(x, 0.46, bz, x + 0.45, 0.95, bz + 0.04, 0.04);
  };
  table(1.6, 1.6, 2.4, 2.6, 0.4);                         // coffee table
  box(2.0, 0, 0.12, 4.0, 0.5, 0.55);                      // sideboard
  // bookshelf: sides, back and boards
  box(4.4, 0, 0.12, 4.44, 1.9, 0.48); box(5.56, 0, 0.12, 5.6, 1.9, 0.48);
  for (let k = 0; k < 6; k++) box(4.44, 0.02 + k * 0.37, 0.12, 5.56, 0.05 + k * 0.37, 0.48, 0.04);
  table(3.6, 3.5, 5.2, 4.4, 0.75);                        // dining table
  chair(3.75, 3.0, -1); chair(4.55, 3.0, -1);
  chair(3.75, 4.5, 1); chair(4.55, 4.5, 1);

  // kitchen: counters, upper cabinets, fridge
  box(9.35, 0, 0.12, 9.94, 0.9, 4.0);
  box(6.12, 0, 0.12, 9.35, 0.9, 0.7);
  box(9.6, 1.5, 0.12, 9.94, 2.2, 4.0);
  box(6.12, 1.5, 0.12, 9.35, 2.2, 0.45);
  box(9.25, 0, 4.15, 9.94, 2.0, 4.88);

  // hall: shoe rack
  box(4.2, 0, 5.08, 5.4, 0.5, 5.4);

  // bedroom: bed with headboard, wardrobe, nightstand
  box(3.2, 0, 7.9, 4.85, 0.5, 9.88);
  box(4.75, 0.5, 7.9, 4.88, 1.05, 9.88);
  box(0.12, 0, 7.0, 0.72, 2.1, 9.0);
  box(4.35, 0, 9.9 - 0.45, 4.75, 0.5, 9.88);

  // office: desk, chair, shelf
  table(8.0, 9.2, 9.85, 9.88, 0.75);
  chair(8.7, 8.6, -1);
  box(9.5, 0, 7.0, 9.88, 1.8, 8.5);
  for (let k = 1; k < 5; k++) box(9.5, k * 0.45 - 0.02, 7.0, 9.88, k * 0.45 + 0.02, 8.5, 0.04);

  world = {
    // rooms in turn: living room, kitchen, office, bedroom, back through the hall
    // a small loop in each room instead of turning on the spot
    goals: [[8.4, 3.4], [7.8, 8.5], [2.2, 8.9], [3.0, 2.3]],   // one per room, for the goal guide
    path: planLoop(HOME_GOALS, 0, 0, 10, 10, 0.24),
    speed: 0.5, range: 9, sensorH: 0.45, elev: [-0.55, 0.5],
    cam: { heading: true, back: 4.6, up: 4.4, ahead: 2.0, lookUp: 0.3 },
    wave: { period: 3.6, speed: 2.4, amp: 0.03, band: 0.42 },
    cell: 0.3, ring: 0.2,
    fog: [1.5, 3.5, 15, 23],
    size: 0.045,
    ground: () => 0,
  };
} else {
  // ---------- hills: rolling ground around a closed loop ----------
  const R = 24, EXT = 64, STEP = 0.0333 * DCM + 0.053, SEG = 0.8;
  const loop = (a) => {
    const r = R + 3.5 * Math.sin(3 * a + 0.4) + 1.8 * Math.sin(5 * a + 2.0);
    return [r * Math.cos(a), r * Math.sin(a) * 0.8];
  };
  const path = [];
  for (let k = 0; k < 48; k++) path.push(loop((k / 48) * Math.PI * 2));
  const distToPath = (x, z) => {
    let m = Infinity;
    for (const [px, pz] of path) m = Math.min(m, (px - x) ** 2 + (pz - z) ** 2);
    return Math.sqrt(m);
  };
  const height = (x, z) => {
    const s = Math.min(1, distToPath(x, z) / 14);
    const w = s * s;
    return w * (3.6 * Math.sin(0.11 * x + 0.3) * Math.cos(0.09 * z) + 2.4 * Math.sin(0.06 * x - 0.08 * z + 1.3)) +
      0.12 * Math.sin(0.35 * x + 0.25 * z);
  };
  // mesh for raycasting: coarse grid of triangles
  const n = Math.round((2 * EXT) / SEG);
  const hgrid = new Float32Array((n + 1) * (n + 1));
  for (let i = 0; i <= n; i++) for (let j = 0; j <= n; j++) hgrid[i * (n + 1) + j] = height(-EXT + i * SEG, -EXT + j * SEG);
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) {
    const x0 = -EXT + i * SEG, z0 = -EXT + j * SEG, x1 = x0 + SEG, z1 = z0 + SEG;
    const h00 = hgrid[i * (n + 1) + j], h10 = hgrid[(i + 1) * (n + 1) + j];
    const h01 = hgrid[i * (n + 1) + j + 1], h11 = hgrid[(i + 1) * (n + 1) + j + 1];
    tris.push(x0, h00, z0, x1, h10, z0, x1, h11, z1, x0, h00, z0, x1, h11, z1, x0, h01, z1);
  }
  // bilinear height on the mesh, so the points lie exactly on it
  const meshH = (x, z) => {
    const fi = (x + EXT) / SEG, fj = (z + EXT) / SEG;
    const i = Math.min(n - 1, Math.max(0, Math.floor(fi))), j = Math.min(n - 1, Math.max(0, Math.floor(fj)));
    const u = fi - i, v = fj - j;
    const h00 = hgrid[i * (n + 1) + j], h10 = hgrid[(i + 1) * (n + 1) + j];
    const h01 = hgrid[i * (n + 1) + j + 1], h11 = hgrid[(i + 1) * (n + 1) + j + 1];
    return u >= v ? h00 + (h10 - h00) * u + (h11 - h10) * v : h00 + (h11 - h01) * u + (h01 - h00) * v;
  };
  for (let x = -EXT; x <= EXT; x += STEP) {
    for (let z = -EXT; z <= EXT; z += STEP) {
      const jx = x + (rand() - 0.5) * 0.08, jz = z + (rand() - 0.5) * 0.08;
      addPoint(jx, meshH(jx, jz) + 0.01, jz, 1);
    }
  }
  world = {
    path, speed: 1.3, range: 34, sensorH: 0.9, elev: [-0.4, 0.3],
    cam: { back: 8, up: 2.8, ahead: 8, lookUp: 0.6, toRobot: 0.55 },
    goals: path.filter((_, k) => k % 6 === 0),
    wave: { period: 3.6, speed: 9, amp: 0.12, band: 0.42 },
    cell: 1.2, ring: 0.8,
    fog: [3, 12, 32, 56],
    size: 0.16,
    ground: meshH,
  };
}

// ---------------------------------------------------------------- BVH
const meshGeo = new THREE.BufferGeometry();
meshGeo.setAttribute("position", new THREE.Float32BufferAttribute(tris, 3));
const bvh = new MeshBVH(meshGeo);

// ---------------------------------------------------------------- path
const curve = new THREE.CatmullRomCurve3(
  world.path.map(([x, z]) => new THREE.Vector3(x, world.ground(x, z), z)), true, "centripetal", 0.5);
const PATH_LEN = curve.getLength();
const pathAt = (s, target = new THREE.Vector3()) => {
  const u = (((s / PATH_LEN) % 1) + 1) % 1;
  curve.getPointAt(u, target);
  target.y = world.ground(target.x, target.z);
  return target;
};

// ---------------------------------------------------------------- renderer
const renderer = new THREE.WebGLRenderer({ canvas, antialias: false, alpha: true, powerPreference: "low-power" });
renderer.setClearColor(0x000000, 0);
const camera = new THREE.PerspectiveCamera(50, 1, 0.1, 200);
const scene = new THREE.Scene();

const N = pts.length / 4;
const pos = new Float32Array(N * 3), shade = new Float32Array(N), seen = new Float32Array(N);
for (let i = 0; i < N; i++) {
  pos[i * 3] = pts[i * 4]; pos[i * 3 + 1] = pts[i * 4 + 1]; pos[i * 3 + 2] = pts[i * 4 + 2];
  shade[i] = pts[i * 4 + 3];
}
seen.fill(MODE === "explore" ? -1 : -100);

const cloudGeo = new THREE.BufferGeometry();
cloudGeo.setAttribute("position", new THREE.BufferAttribute(pos, 3));
cloudGeo.setAttribute("aShade", new THREE.BufferAttribute(shade, 1));
// time each point was last in the sensor's line of sight; the wave moves only these
const visT = new Float32Array(N).fill(-1000);
const visAttr = new THREE.BufferAttribute(visT, 1).setUsage(THREE.DynamicDrawUsage);
cloudGeo.setAttribute("aVis", visAttr);
const seenAttr = new THREE.BufferAttribute(seen, 1);
seenAttr.setUsage(THREE.DynamicDrawUsage);
cloudGeo.setAttribute("aSeen", seenAttr);

const uniforms = {
  uTime: { value: 0 },
  uScale: { value: 1 },
  uSize: { value: world.size },
  uFog: { value: new THREE.Vector4(...world.fog) },
  uGlobal: { value: 1 },
  uDPR: { value: 1 },
  uWave: { value: new THREE.Vector4(0, 0, 0, -100) },
  uWave2: { value: new THREE.Vector4(0, 0, 0, -100) },
  uWaveP: { value: new THREE.Vector4(world.wave.speed, world.wave.amp, world.range, world.wave.band) },
};
const cloudMat = new THREE.ShaderMaterial({
  uniforms,
  transparent: true,
  depthWrite: false,
  vertexShader: /* glsl */ `
    attribute float aShade;
    attribute float aSeen;
    attribute float aVis;
    uniform float uTime, uScale, uSize, uGlobal, uDPR;
    uniform vec4 uFog;
    uniform vec4 uWave;    // origin of the current measurement, time it was sent
    uniform vec4 uWave2;   // the one before, still travelling
    uniform vec4 uWaveP;   // speed, amplitude, range, band (s)
    varying float vA;
    varying float vFresh;
    varying float vWave;
    void main() {
      // the measurement travels outwards as a wave; where it passes, points
      // swing once, briefly and gently, along the direction away from the robot
      vec3 p = position;
      float env = 0.0;
      for (int k = 0; k < 2; k++) {
        vec4 w = k == 0 ? uWave : uWave2;
        float r = distance(p, w.xyz);
        float tau = uTime - w.w - r / uWaveP.x;      // time since the front passed
        if (tau > 0.0 && tau < uWaveP.w && r < uWaveP.z && uTime - aVis < 4.0) {
          float fall = sqrt(1.0 - r / uWaveP.z);
          float bump = sin(3.14159 * tau / uWaveP.w);   // up once and back down, slowly
          p.y += uWaveP.y * bump * fall;
          float glow = tau < 0.22 ? sin(3.14159 * tau / 0.22) : 0.0;   // narrow bright front
          env = max(env, glow * fall);
        }
      }
      vWave = env;
      vec4 mv = modelViewMatrix * vec4(p, 1.0);
      float d = -mv.z;
      float fog = smoothstep(uFog.x, uFog.y, d) * (1.0 - smoothstep(uFog.z, uFog.w, d));
      float vis = 1.0, fresh = 0.0;
      if (aSeen > -50.0) {
        if (aSeen < 0.0) vis = 0.0;
        else {
          float age = uTime - aSeen;
          vis = smoothstep(0.0, 0.9, age);
          fresh = 1.0 - smoothstep(0.0, 2.8, age);
        }
      }
      vA = fog * aShade * vis * uGlobal;
      vFresh = fresh;
      gl_Position = projectionMatrix * mv;
      gl_PointSize = vA < 0.01 ? 0.0 : clamp(uSize * uScale / d, uDPR, 1.7 * uDPR);
    }`,
  fragmentShader: /* glsl */ `
    varying float vA;
    varying float vFresh;
    varying float vWave;
    void main() {
      vec3 graphite = vec3(78.0, 84.0, 81.0) / 255.0;
      vec3 green = vec3(0.0, 66.0, 37.0) / 255.0;
      vec3 c = mix(graphite, green, 0.55 * vFresh);
      c = mix(c, green, 0.6 * vWave);
      gl_FragColor = vec4(c, vA * (0.42 + 0.4 * vFresh + 1.1 * vWave));
    }`,
});
scene.add(new THREE.Points(cloudGeo, cloudMat));


// the robot (a dot with a halo and a ring when it sends) and the guide markers
const MARK = 64;
const markPos = new Float32Array(MARK * 3), markA = new Float32Array(MARK), markS = new Float32Array(MARK);
const markGeo = new THREE.BufferGeometry();
markGeo.setAttribute("position", new THREE.BufferAttribute(markPos, 3).setUsage(THREE.DynamicDrawUsage));
markGeo.setAttribute("aA", new THREE.BufferAttribute(markA, 1).setUsage(THREE.DynamicDrawUsage));
markGeo.setAttribute("aS", new THREE.BufferAttribute(markS, 1).setUsage(THREE.DynamicDrawUsage));
const markR = new Float32Array(MARK);
markGeo.setAttribute("aRing", new THREE.BufferAttribute(markR, 1).setUsage(THREE.DynamicDrawUsage));
const markMat = new THREE.ShaderMaterial({
  uniforms: { uDPR: { value: 1 }, uGlobal: uniforms.uGlobal },
  transparent: true,
  depthWrite: false,
  depthTest: false,
  vertexShader: /* glsl */ `
    attribute float aA;
    attribute float aS;
    attribute float aRing;
    uniform float uDPR, uGlobal;
    varying float vA;
    varying float vRing;
    void main() {
      vA = aA * uGlobal;
      vRing = aRing;
      gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      gl_PointSize = aS * uDPR;
    }`,
  fragmentShader: /* glsl */ `
    varying float vA;
    varying float vRing;
    void main() {
      float r = length(gl_PointCoord - 0.5) * 2.0;
      float disk = 1.0 - smoothstep(0.75, 1.0, r);
      float ring = 1.0 - smoothstep(0.0, 0.12, abs(r - 0.86));
      float a = vA * mix(disk, ring, vRing);
      if (a < 0.005) discard;
      gl_FragColor = vec4(0.0, 66.0 / 255.0, 37.0 / 255.0, a);
    }`,
});
const marks = new THREE.Points(markGeo, markMat);
marks.frustumCulled = false;   // positions change every frame
scene.add(marks);

// heading vector: a short arrow on the floor
const arrowPos = new Float32Array(6 * 3);
const arrowGeo = new THREE.BufferGeometry();
arrowGeo.setAttribute("position", new THREE.BufferAttribute(arrowPos, 3).setUsage(THREE.DynamicDrawUsage));
const arrow = new THREE.LineSegments(arrowGeo, new THREE.LineBasicMaterial({ color: 0x004225, transparent: true, opacity: 0.8, depthTest: false }));
arrow.frustumCulled = false;
arrow.visible = GUIDE === "vector";
scene.add(arrow);

// goal: a ring lying on the floor, drawn as a line in the world
const makeGoal = () => {
  const mat = new THREE.LineBasicMaterial({ color: 0x004225, transparent: true, opacity: 0, depthTest: false });
  const ringPts = [];
  for (let k = 0; k < 64; k++) { const a = (k / 64) * Math.PI * 2; ringPts.push(Math.cos(a), 0, Math.sin(a)); }
  const ringGeo = new THREE.BufferGeometry();
  ringGeo.setAttribute("position", new THREE.Float32BufferAttribute(ringPts, 3));
  const ring = new THREE.LineLoop(ringGeo, mat);
  const g = new THREE.Group();
  g.add(ring);
  g.userData = { ring, mat };
  g.visible = false;
  scene.add(g);
  return g;
};
const goalNext = makeGoal(), goalPrev = makeGoal();
const placeGoal = (g, [, x, z], opacity, scale) => {
  g.visible = opacity > 0.01;
  if (!g.visible) return;
  g.position.set(x, world.ground(x, z) + 0.015, z);
  g.userData.ring.scale.setScalar(world.ring * scale);
  g.userData.mat.opacity = opacity;
};

// guide data: waypoints at a fixed spacing on the path, and where each goal lies on it
const guideCells = [], guideGoals = [];
{
  const C = world.cell, n = Math.round(PATH_LEN / C);
  for (let k = 0; k < n; k++) {
    const sA = (k / n) * PATH_LEN, pt = pathAt(sA);
    guideCells.push([sA, pt.x, pt.z]);
  }
  for (const [gx, gz] of world.goals) {
    let best = 0, bd = Infinity;
    for (let sA = 0; sA < PATH_LEN; sA += 0.05) {
      const pt = pathAt(sA), dd = (pt.x - gx) ** 2 + (pt.z - gz) ** 2;
      if (dd < bd) { bd = dd; best = sA; }
    }
    const bp = pathAt(best);
    guideGoals.push([best, bp.x, bp.z]);   // on the path, so the robot drives right over it
  }
  guideGoals.sort((a, b) => a[0] - b[0]);
}

// ---------------------------------------------------------------- exploration
const order = new Uint32Array(N);
for (let i = 0; i < N; i++) order[i] = i;
for (let i = N - 1; i > 0; i--) { const j = Math.floor(rand() * (i + 1)); [order[i], order[j]] = [order[j], order[i]]; }
let cursor = 0;
const ray = new THREE.Ray();
const sensor = new THREE.Vector3();
const R2 = world.range * world.range;
const [EMIN, EMAX] = world.elev;

// test a slice of the points for line of sight from the sensor: marks them as
// currently visible, and in exploration reveals the ones not yet seen
// stops after maxRays or after budgetMs of wall time, whichever comes first
const scan = (time, maxChecks, maxRays, budgetMs) => {
  let rays = 0, changed = false;
  const t0 = performance.now();
  for (let c = 0; c < maxChecks && rays < maxRays; c++) {
    if ((rays & 63) === 63 && performance.now() - t0 > budgetMs) break;
    const i = order[cursor];
    cursor = cursor + 1 === N ? 0 : cursor + 1;
    const dx = pos[i * 3] - sensor.x, dy = pos[i * 3 + 1] - sensor.y, dz = pos[i * 3 + 2] - sensor.z;
    const d2 = dx * dx + dy * dy + dz * dz;
    if (d2 > R2 || d2 < 0.04) continue;
    const d = Math.sqrt(d2);
    const el = Math.asin(dy / d);
    if (el < EMIN || el > EMAX) continue;
    rays++;
    ray.origin.copy(sensor);
    ray.direction.set(dx / d, dy / d, dz / d);
    const hit = bvh.raycastFirst(ray, THREE.DoubleSide, 0, d - 0.06);
    if (!hit) {
      visT[i] = time;
      changed = true;
      if (seen[i] >= 0 || seen[i] < -50) continue;
      // the point appears when a measurement wave reaches it: the current one
      // if it has not passed yet, otherwise the next
      const O = uniforms.uWave.value, spd = world.wave.speed;
      const rr = Math.hypot(pos[i * 3] - O.x, pos[i * 3 + 1] - O.y, pos[i * 3 + 2] - O.z);
      const now = O.w + rr / spd;
      seen[i] = now >= time ? now : O.w + world.wave.period + d / spd;
    }
  }
  if (changed) { seenAttr.needsUpdate = true; visAttr.needsUpdate = true; }
};

// ---------------------------------------------------------------- loop
let W = 1, H = 1, narrow = false;
const resize = () => {
  const r = canvas.getBoundingClientRect();
  const dpr = Math.min(devicePixelRatio || 1, 2);
  W = Math.max(1, r.width); H = Math.max(1, r.height);
  narrow = W < 760;
  renderer.setPixelRatio(dpr);
  renderer.setSize(W, H, false);
  camera.aspect = W / H;
  camera.fov = narrow ? 58 : 42;
  // shift the scene right of the text and a little up
  camera.setViewOffset(W, H, narrow ? 0 : -W * 0.12, H * 0.05, W, H);
  camera.updateProjectionMatrix();
  uniforms.uScale.value = (H * dpr) / (2 * Math.tan((camera.fov * Math.PI) / 360));
  markMat.uniforms.uDPR.value = dpr;
  uniforms.uDPR.value = dpr;
};
new ResizeObserver(resize).observe(canvas);
resize();

const robot = new THREE.Vector3(), tmp = new THREE.Vector3(), look = new THREE.Vector3();
const camPos = new THREE.Vector3(), camLook = new THREE.Vector3(), heading = new THREE.Vector3();
let waveIdx = -1;
let travelled = 0, lastNow = performance.now(), startT = lastNow, lap = 0, first = true;
let px = 0, py = 0, pxT = 0, pyT = 0;
addEventListener("pointermove", (e) => { pxT = e.clientX / innerWidth - 0.5; pyT = e.clientY / innerHeight - 0.5; }, { passive: true });

const smooth = (a, b, v) => { const t = Math.min(1, Math.max(0, (v - a) / (b - a))); return t * t * (3 - 2 * t); };

const frame = (now) => {
  const dt = Math.min(Math.max(now - lastNow, 0), 50) / 1000;
  lastNow = now;
  const t = (now - startT) / 1000;
  if (!reduced && !q.has("still")) travelled += world.speed * dt;   // ?still: robot and camera stand, for inspecting the wave
  uniforms.uTime.value = t;

  // in exploration, fade out and start over after each lap
  const l = Math.floor(travelled / PATH_LEN);
  if (MODE === "explore") {
    const into = travelled - l * PATH_LEN;
    const fadeOut = 1 - smooth(PATH_LEN - 3 * world.speed, PATH_LEN - 0.2 * world.speed, into);
    const fadeIn = l === 0 ? 1 : smooth(0, 1.5 * world.speed, into);
    uniforms.uGlobal.value = Math.min(fadeOut, fadeIn);
    if (l !== lap) { seen.fill(-1); seenAttr.needsUpdate = true; lap = l; }
  } else {
    uniforms.uGlobal.value = reduced ? 1 : smooth(0, 1.2, t);
  }

  pathAt(travelled, robot);
  sensor.set(robot.x, robot.y + world.sensorH, robot.z);
  // a new measurement at a low rate, sent from the sensor as a wave
  const wi = reduced ? -1 : Math.floor(t / world.wave.period);
  if (wi !== waveIdx && wi >= 0) {
    waveIdx = wi;
    uniforms.uWave2.value.copy(uniforms.uWave.value);
    uniforms.uWave.value.set(sensor.x, sensor.y, sensor.z, wi * world.wave.period);
  }
  scan(t, 60000, first ? 12000 : 1800, first ? 40 : 3);
  first = false;

  const c = world.cam;
  let wantPos, k;
  if (c.orbit) {
    // slow orbit around a target that drifts after the robot
    look.copy(c.center).lerp(robot, c.follow).setY(c.lookUp);
    const az = c.az0 + c.spin * (reduced ? 0 : t);
    wantPos = new THREE.Vector3(look.x + Math.sin(az) * c.dist, c.up, look.z - Math.cos(az) * c.dist);
    k = 1 - Math.exp(-dt * 0.6);
  } else if (c.heading) {
    // chase camera behind the robot's smoothed heading
    pathAt(travelled + 0.4, tmp);
    const hx = tmp.x - robot.x, hz = tmp.z - robot.z, hl = Math.hypot(hx, hz) || 1;
    if (heading.lengthSq() === 0) heading.set(hx / hl, 0, hz / hl);
    heading.lerp(tmp.set(hx / hl, 0, hz / hl), 1 - Math.exp(-dt * 0.9)).normalize();
    wantPos = robot.clone().addScaledVector(heading, -c.back).setY(robot.y + c.up);
    look.copy(robot).addScaledVector(heading, c.ahead).setY(robot.y + c.lookUp);
    k = 1 - Math.exp(-dt * 2.5);
  } else {
    // chase camera
    pathAt(travelled - c.back, tmp);
    wantPos = tmp.clone().setY(tmp.y + c.up);
    pathAt(travelled + c.ahead, look);
    look.lerp(robot, c.toRobot).setY(look.y + c.lookUp);
    k = 1 - Math.exp(-dt * 1.6);
  }
  if (camPos.lengthSq() === 0) { camPos.copy(wantPos); camLook.copy(look); }
  camPos.lerp(wantPos, k); camLook.lerp(look, k);
  px += (pxT - px) * 0.04; py += (pyT - py) * 0.04;
  camera.position.copy(camPos);
  camera.position.y += -py * 0.25;
  camera.lookAt(camLook);
  camera.rotateY(-px * 0.04);

  let m = 0;
  const mark = (x, y, z, a, size, ring = 0) => {
    if (m >= MARK) return;
    markPos[m * 3] = x; markPos[m * 3 + 1] = y; markPos[m * 3 + 2] = z;
    markA[m] = a; markS[m] = size; markR[m] = ring; m++;
  };
  const ahead = (sA) => ((sA - travelled) % PATH_LEN + PATH_LEN * 1.5) % PATH_LEN - PATH_LEN * 0.5;

  // guide: waypoints on the path ahead, fixed in the world; they fade in ahead and out once passed
  if (GUIDE === "waypoints") {
    const C = world.cell;
    for (const [sA, x, z] of guideCells) {
      const ds = ahead(sA);
      if (ds < -C * 1.5 || ds > C * 7) continue;
      const a = ds < 0 ? 1 + ds / (C * 1.5) : 1 - smooth(C * 4, C * 7, ds);
      mark(x, world.ground(x, z) + 0.02, z, 0.75 * a, 4);
    }
  }
  // guide: the next goal as a pin on the floor; the goal just reached widens and fades
  if (GUIDE === "goal") {
    const fwd = (sA) => ((sA - travelled) % PATH_LEN + PATH_LEN) % PATH_LEN;
    let next = guideGoals[0], prev = guideGoals[0];
    for (const g of guideGoals) {
      if (fwd(g[0]) < fwd(next[0])) next = g;
      if (fwd(g[0]) > fwd(prev[0])) prev = g;
    }
    const sinceReached = (PATH_LEN - fwd(prev[0])) / world.speed;    // seconds
    const grow = smooth(0, 0.8, sinceReached);
    placeGoal(goalNext, next, 0.85 * grow, 0.75 + 0.25 * grow);
    const fade = 1 - smooth(0, 0.9, sinceReached);
    placeGoal(goalPrev, prev, 0.85 * fade, 1 + 0.5 * (1 - fade));
  }
  // guide: heading vector
  if (GUIDE === "vector") {
    pathAt(travelled + 0.3, tmp);
    const hx = tmp.x - robot.x, hz = tmp.z - robot.z, hl = Math.hypot(hx, hz) || 1;
    const ux = hx / hl, uz = hz / hl, L = SCENE === "hills" ? 2.4 : 0.7, y = robot.y + 0.03;
    const tipX = robot.x + ux * L, tipZ = robot.z + uz * L, hb = L * 0.22;
    const seg = [robot.x + ux * 0.15, y, robot.z + uz * 0.15, tipX, y, tipZ,
      tipX, y, tipZ, tipX - (ux * 0.9 - uz * 0.5) * hb, y, tipZ - (uz * 0.9 + ux * 0.5) * hb,
      tipX, y, tipZ, tipX - (ux * 0.9 + uz * 0.5) * hb, y, tipZ - (uz * 0.9 - ux * 0.5) * hb];
    arrowPos.set(seg);
    arrowGeo.attributes.position.needsUpdate = true;
  }

  // robot: halo and core, plus a ring that leaves the dot when a measurement is sent
  const since = t - uniforms.uWave.value.w;
  if (!reduced && since >= 0 && since < 0.7) {
    const e = since / 0.7;
    mark(robot.x, robot.y + 0.05, robot.z, 0.28 * (1 - e) * (1 - e), 12 + 30 * Math.sqrt(e), 1);
  }
  mark(robot.x, robot.y + 0.05, robot.z, 0.16, 26);
  mark(robot.x, robot.y + 0.05, robot.z, 1, 10);
  markGeo.setDrawRange(0, m);
  for (const n of ["position", "aA", "aS", "aRing"]) markGeo.attributes[n].needsUpdate = true;

  renderer.render(scene, camera);
};

let running = false, visible = true;
const tick = (now) => { if (!running) return; frame(now); requestAnimationFrame(tick); };
const start = () => {
  if (reduced || running || !visible || document.hidden) return;
  running = true; lastNow = performance.now(); requestAnimationFrame(tick);
};
const stop = () => { running = false; };
new IntersectionObserver(([e]) => { visible = e.isIntersecting; visible ? start() : stop(); }).observe(canvas);
document.addEventListener("visibilitychange", () => (document.hidden ? stop() : start()));

if (reduced) { travelled = PATH_LEN * 0.1; frame(performance.now()); } else start();
