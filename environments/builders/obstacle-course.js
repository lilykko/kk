import * as T from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import {
  mulberry32,
  createBarkTexture,
  createWoodSlatTexture,
  createForestGroundTextures,
  createRockTextures,
  createStylizedRockGeometry,
  createGrassTuftGeometry,
  createFernClusterGeometry,
  createOutdoorSkyDome,
  createOutdoorEnvironmentMap,
} from '../core/scene-kit.js';
import {
  createObbCollider,
  makeBox3FromCollider,
} from '../core/colliders.js';

function smoothstep(edge0, edge1, x) {
  const t = Math.max(0, Math.min(1, (x - edge0) / (edge1 - edge0)));
  return t * t * (3 - 2 * t);
}

// Navigable figure-loop dirt trail segments connecting Start -> Sections 1..5 -> Finish
const TRAIL_SEGMENTS = [
  // Start (0,0) -> Section 1 center -> Section 2 Rock Gate -> North turnaround
  [[0.0, 0.0], [0.05, 1.35]],
  [[0.05, 1.35], [1.18, 2.45]],
  [[1.18, 2.45], [2.28, 2.62]],
  [[2.28, 2.62], [1.35, 3.22]],
  [[1.35, 3.22], [-0.95, 2.82]],
  // Section 3 Fallen Logs -> West passage -> Section 5 Finish clearing -> back to Start
  [[-0.95, 2.82], [-1.52, 1.48]],
  [[-1.52, 1.48], [-1.05, -0.45]],
  [[-1.05, -0.45], [-0.52, -2.65]],
  [[-0.52, -2.65], [0.35, -1.65]],
  [[0.35, -1.65], [0.0, 0.0]],
  // Section 4 Stepping Stone & Low Platform spur
  [[0.22, -0.82], [1.05, -1.05]],
  [[1.05, -1.05], [2.82, -1.68]],
];

function distToSegment2D(px, pz, ax, az, bx, bz) {
  const abx = bx - ax;
  const abz = bz - az;
  const lenSq = abx * abx + abz * abz;
  const t = lenSq > 1e-8 ? Math.max(0, Math.min(1, ((px - ax) * abx + (pz - az) * abz) / lenSq)) : 0;
  return Math.hypot(px - (ax + abx * t), pz - (az + abz * t));
}

export function distanceToCourseTrail(x, z) {
  let minD = Infinity;
  for (let i = 0; i < TRAIL_SEGMENTS.length; i++) {
    const [a, b] = TRAIL_SEGMENTS[i];
    const d = distToSegment2D(x, z, a[0], a[1], b[0], b[1]);
    if (d < minD) minD = d;
  }
  return minD;
}

const ORIGIN_TERRAIN_OFFSET =
  (0.052 * Math.sin(0.5) * Math.cos(-0.2) +
  0.042 * Math.exp(-(1.2 * 1.2 + 2.2 * 2.2) / 1.4) -
  0.038 * Math.exp(-(0.9 * 0.9 + 1.5 * 1.5) / 1.2)) / 0.75;

export function sampleCourseHeight(x, z) {
  const r = Math.hypot(x, z);
  const trailD = distanceToCourseTrail(x, z);

  // Smooth gentle terrain undulations across the obstacle clearing (h(0,0) === 0)
  const clearingFade = 1 - smoothstep(4.6, 11.5, r) * 0.65;
  const startCalm = smoothstep(0.35, 1.35, r);

  // Flatten cleanly under Section 4 stepping stones & low platform pad so stones sit stably
  const stepPadDist = Math.hypot((x - 1.85) * 0.62, z + 1.32);
  const stepFlatten = 1 - 0.96 * (1 - smoothstep(0.95, 1.85, stepPadDist));

  const wave =
    0.052 * Math.sin(x * 0.68 + 0.5) * Math.cos(z * 0.56 - 0.2) +
    0.042 * Math.exp(-((x + 1.2) ** 2 + (z + 2.2) ** 2) / 1.4) -
    0.038 * Math.exp(-((x - 0.9) ** 2 + (z - 1.5) ** 2) / 1.2) -
    ORIGIN_TERRAIN_OFFSET * 0.75;

  // Gentle Section 5 low terrain ridge swell around SW path (-1.3, -1.7)
  const swRidge = 0.046 * Math.exp(-((x + 1.35) ** 2 + (z + 1.85) ** 2) / 1.35) * startCalm;

  let h = (wave + swRidge) * clearingFade * startCalm * stepFlatten;

  // Subtle grassy verge lip outside packed dirt trail
  h += 0.011 * smoothstep(0.42, 0.86, trailD) * startCalm * stepFlatten;

  // Encircling outer forest valley slopes rising naturally from 4.6m to 28m
  const outerBlend = smoothstep(4.6, 12.2, r);
  const ridge =
    1.95 +
    1.05 * Math.sin(x * 0.16 + z * 0.13) +
    0.85 * Math.cos(x * 0.13 - z * 0.18) +
    0.42 * Math.sin(x * 0.29 - z * 0.24);
  h += outerBlend * ridge;

  return h;
}

export function sampleCourseTerrain(x, z) {
  const eps = 0.02;
  const h = sampleCourseHeight(x, z);
  const hx = sampleCourseHeight(x + eps, z) - sampleCourseHeight(x - eps, z);
  const hz = sampleCourseHeight(x, z + eps) - sampleCourseHeight(x, z - eps);
  const dx = hx / (2 * eps);
  const dz = hz / (2 * eps);
  const invLen = 1 / Math.hypot(dx, 1, dz);
  const nx = -dx * invLen;
  const ny = invLen;
  const nz = -dz * invLen;
  const slopeRad = Math.acos(Math.max(-1, Math.min(1, ny)));
  const slopeDeg = (slopeRad * 180) / Math.PI;

  return {
    hit: true,
    height: h,
    normal: { x: nx, y: ny, z: nz },
    slopeRad,
    slopeDeg,
    walkable: slopeDeg <= 38,
    surfaceName: 'Ground',
  };
}

function mapGridCoord(u) {
  return 5.8 * u + 22.2 * Math.sign(u) * Math.abs(u) ** 3;
}

function buildCourseTerrainMesh(groundMat) {
  const seg = 192;
  const cols = seg + 1;
  const vertCount = cols * cols;
  const positions = new Float32Array(vertCount * 3);
  const uvs = new Float32Array(vertCount * 2);
  const colors = new Float32Array(vertCount * 3);

  const cTrailCore = new T.Color(0x9a7d5c);
  const cTrailPebble = new T.Color(0x8e8677);
  const cVerge = new T.Color(0x747d4c);
  const cGrassA = new T.Color(0x527a42);
  const cGrassB = new T.Color(0x658b4c);
  const cForestFloor = new T.Color(0x436638);
  const tmpCol = new T.Color();

  for (let iz = 0; iz <= seg; iz++) {
    const vz = (iz / seg) * 2 - 1;
    const z = mapGridCoord(vz);
    for (let ix = 0; ix <= seg; ix++) {
      const ux = (ix / seg) * 2 - 1;
      const x = mapGridCoord(ux);
      const idx = iz * cols + ix;

      const s = sampleCourseTerrain(x, z);
      positions[idx * 3 + 0] = x;
      positions[idx * 3 + 1] = s.height;
      positions[idx * 3 + 2] = z;

      uvs[idx * 2 + 0] = (x + 28) / 56;
      uvs[idx * 2 + 1] = (z + 28) / 56;

      const trailD = distanceToCourseTrail(x, z);
      const n1 = 0.5 + 0.5 * Math.sin(x * 1.45 + z * 1.05);
      const n2 = 0.5 + 0.5 * Math.cos(x * 0.62 - z * 0.84);
      const jitter = (n1 - 0.5) * 0.1;

      const vergeT = smoothstep(0.42 + jitter, 0.72 + jitter * 0.5, trailD);
      const grassT = smoothstep(0.68, 1.18, trailD);
      const outerT = smoothstep(5.4, 15.5, Math.hypot(x, z));

      // Crushed gravel tone under Section 4 stepping-stone pad
      const stepPadT = 1 - smoothstep(0.55, 1.35, Math.hypot((x - 1.95) * 0.68, z + 1.36));
      tmpCol.copy(cTrailCore).lerp(cTrailPebble, stepPadT * 0.72 + n1 * 0.15);
      tmpCol.lerp(cVerge, vergeT);

      const meadow = cGrassA.clone().lerp(cGrassB, n2 * 0.75);
      meadow.lerp(cForestFloor, outerT * 0.65);
      tmpCol.lerp(meadow, grassT);

      colors[idx * 3 + 0] = tmpCol.r;
      colors[idx * 3 + 1] = tmpCol.g;
      colors[idx * 3 + 2] = tmpCol.b;
    }
  }

  const indices = new Uint32Array(seg * seg * 6);
  let ptr = 0;
  for (let iz = 0; iz < seg; iz++) {
    for (let ix = 0; ix < seg; ix++) {
      const a = iz * cols + ix;
      const b = a + 1;
      const c = a + cols;
      const d = c + 1;
      indices[ptr++] = a;
      indices[ptr++] = c;
      indices[ptr++] = b;
      indices[ptr++] = b;
      indices[ptr++] = c;
      indices[ptr++] = d;
    }
  }

  const geom = new T.BufferGeometry();
  geom.setAttribute('position', new T.BufferAttribute(positions, 3));
  geom.setAttribute('uv', new T.BufferAttribute(uvs, 2));
  geom.setAttribute('color', new T.BufferAttribute(colors, 3));
  geom.setIndex(new T.BufferAttribute(indices, 1));
  geom.computeVertexNormals();

  const ground = new T.Mesh(geom, groundMat);
  ground.name = 'Ground';
  ground.receiveShadow = true;
  ground.castShadow = false;
  return ground;
}

function makeObstacleRecord(name, object, collider, steppable = false) {
  const box = makeBox3FromCollider(collider);
  const center = new T.Vector3();
  const size = new T.Vector3();
  box.getCenter(center);
  box.getSize(size);
  return {
    name,
    object,
    collider,
    box,
    center,
    size,
    minX: box.min.x,
    maxX: box.max.x,
    minZ: box.min.z,
    maxZ: box.max.z,
    minY: box.min.y,
    maxY: box.max.y,
    steppable,
  };
}

function buildFallenLogGroup(name, { length, radius, barkMat, mossMat, seed = 1 }) {
  const rng = mulberry32(seed);
  const group = new T.Group();
  group.name = name;

  const trunk = new T.Mesh(new T.CylinderGeometry(radius * 0.88, radius, length, 11), barkMat);
  trunk.rotation.z = Math.PI / 2;
  trunk.castShadow = true;
  trunk.receiveShadow = true;
  group.add(trunk);

  // Tapered end cap / splintered collar
  const knot = new T.Mesh(new T.CylinderGeometry(radius * 0.28, radius * 0.46, 0.28, 7), barkMat);
  knot.position.set(length * 0.16, radius * 0.82, 0.03);
  knot.rotation.set(0.32, 0, -0.58);
  knot.castShadow = true;
  group.add(knot);

  const stub = new T.Mesh(new T.CylinderGeometry(radius * 0.22, radius * 0.36, 0.22, 7), barkMat);
  stub.position.set(-length * 0.24, radius * 0.68, -0.04);
  stub.rotation.set(-0.38, 0, 0.62);
  stub.castShadow = true;
  group.add(stub);

  const mossA = new T.Mesh(new T.DodecahedronGeometry(radius * 0.68, 1), mossMat);
  mossA.position.set(-length * 0.08, radius * 0.78, 0.02);
  mossA.scale.set(2.1, 0.38, 0.85);
  mossA.receiveShadow = true;
  group.add(mossA);

  const mossB = new T.Mesh(new T.DodecahedronGeometry(radius * 0.55, 1), mossMat);
  mossB.position.set(length * 0.26, radius * 0.66, -0.01);
  mossB.scale.set(1.5, 0.36, 0.82);
  mossB.rotation.y = (rng() - 0.5) * 0.4;
  mossB.receiveShadow = true;
  group.add(mossB);

  return group;
}

function buildRootStumpGroup(name, { radius = 0.21, height = 0.42, barkMat, mossMat, seed = 11 }) {
  const rng = mulberry32(seed);
  const group = new T.Group();
  group.name = name;

  const core = new T.Mesh(new T.CylinderGeometry(radius * 0.74, radius * 1.05, height, 10), barkMat);
  core.position.y = height * 0.5;
  core.castShadow = true;
  core.receiveShadow = true;
  group.add(core);

  // 4 organic buttress root limbs hugging the stump base
  for (let i = 0; i < 4; i++) {
    const ang = (i / 4) * Math.PI * 2 + rng() * 0.35;
    const rootLimb = new T.Mesh(new T.CylinderGeometry(0.036, 0.072, 0.34, 7), barkMat);
    rootLimb.position.set(Math.cos(ang) * radius * 0.92, 0.10, Math.sin(ang) * radius * 0.92);
    rootLimb.rotation.set(0, -ang, -0.82);
    rootLimb.castShadow = true;
    rootLimb.receiveShadow = true;
    group.add(rootLimb);
  }

  const moss = new T.Mesh(new T.DodecahedronGeometry(radius * 0.76, 1), mossMat);
  moss.position.set(0.02, height * 0.96, 0);
  moss.scale.set(1.05, 0.34, 1.0);
  moss.receiveShadow = true;
  group.add(moss);

  return group;
}

function buildLowStoneWallGroup(name, { length = 1.12, width = 0.26, height = 0.28, rockMat, mossMat }) {
  const group = new T.Group();
  group.name = name;

  const plinth = new T.Mesh(new T.BoxGeometry(length, height * 0.42, width), rockMat);
  plinth.position.y = height * 0.21;
  plinth.castShadow = true;
  plinth.receiveShadow = true;
  group.add(plinth);

  // 3 stepped natural stone cap blocks
  const capSpecs = [
    { x: -length * 0.31, w: length * 0.34, h: height * 0.58, d: width * 0.94 },
    { x: 0.01, w: length * 0.33, h: height * 0.64, d: width * 0.98 },
    { x: length * 0.32, w: length * 0.32, h: height * 0.52, d: width * 0.92 },
  ];
  for (const cs of capSpecs) {
    const slab = new T.Mesh(new T.BoxGeometry(cs.w, cs.h, cs.d), rockMat);
    slab.position.set(cs.x, height * 0.42 + cs.h * 0.5, 0);
    slab.castShadow = true;
    slab.receiveShadow = true;
    group.add(slab);
  }

  const moss = new T.Mesh(new T.DodecahedronGeometry(0.10, 1), mossMat);
  moss.position.set(-length * 0.16, height * 1.02, 0.02);
  moss.scale.set(1.6, 0.28, 0.85);
  group.add(moss);

  return group;
}

function createBeveledSteppingStoneGeometry(hx = 0.26, hz = 0.29, totalHeight = 0.032, bevelSize = 0.095, seed = 1) {
  const rng = mulberry32(seed);
  const sides = 8;
  const topPts = [];
  const basePts = [];
  for (let i = 0; i < sides; i++) {
    const ang = (i / sides) * Math.PI * 2 + 0.22;
    const radScale = 0.88 + rng() * 0.20;
    const tx = Math.cos(ang) * hx * radScale;
    const tz = Math.sin(ang) * hz * radScale;
    const bx = tx + Math.cos(ang) * bevelSize;
    const bz = tz + Math.sin(ang) * bevelSize;
    topPts.push([tx, tz]);
    basePts.push([bx, bz]);
  }

  const pos = [];
  const uvs = [];
  const pushTri = (a, b, c) => {
    pos.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
    uvs.push(
      a[0] * 1.6 + 0.5, a[2] * 1.6 + 0.5,
      b[0] * 1.6 + 0.5, b[2] * 1.6 + 0.5,
      c[0] * 1.6 + 0.5, c[2] * 1.6 + 0.5,
    );
  };

  // Top flat plateau at Y = totalHeight (CCW winding looking from +Y -> topPts ordered +ang is CW in XZ, so reverse for +Y normal)
  const topCenter = [0, totalHeight, 0];
  for (let i = 0; i < sides; i++) {
    const next = (i + 1) % sides;
    const t0 = [topPts[i][0], totalHeight, topPts[i][1]];
    const t1 = [topPts[next][0], totalHeight, topPts[next][1]];
    pushTri(topCenter, t1, t0);

    // Gentle chamfered skirt from Y=0 (embedded slightly into ground) up to Y=totalHeight
    const b0 = [basePts[i][0], 0, basePts[i][1]];
    const b1 = [basePts[next][0], 0, basePts[next][1]];
    pushTri(t0, t1, b1);
    pushTri(t0, b1, b0);
  }

  const geom = new T.BufferGeometry();
  geom.setAttribute('position', new T.Float32BufferAttribute(pos, 3));
  geom.setAttribute('uv', new T.Float32BufferAttribute(uvs, 2));
  geom.computeVertexNormals();
  geom.computeBoundingBox();
  return geom;
}

function buildLowPlatformGroup(name, { width = 0.90, depth = 0.76, height = 0.038, stoneMat, woodMat }) {
  const group = new T.Group();
  group.name = name;

  // Beveled stone/gravel foundation apron with gentle ~14 deg perimeter slope
  const baseGeom = createBeveledSteppingStoneGeometry(width * 0.46, depth * 0.46, height * 0.58, 0.095, 404);
  const base = new T.Mesh(baseGeom, stoneMat);
  base.name = name;
  base.receiveShadow = true;
  base.castShadow = true;
  group.add(base);

  // Solid sub-deck plate flush just 2mm below plank tops so raycasts between seams never drop to ground
  const subDeck = new T.Mesh(new T.BoxGeometry(width * 0.88, height * 0.42, depth * 0.86), stoneMat);
  subDeck.name = name;
  subDeck.position.set(0, height * 0.58 + height * 0.21 - 0.002, 0);
  subDeck.receiveShadow = true;
  group.add(subDeck);

  // 5 flat cedar deck planks (odd count keeps center z=0 on a solid plank; total height ~0.038m)
  const plankCount = 5;
  const plankH = height * 0.42;
  const seamGap = 0.005;
  const usableD = depth * 0.86;
  const plankD = (usableD - seamGap * (plankCount - 1)) / plankCount;
  const plankGeom = new T.BoxGeometry(width * 0.88, plankH, plankD);
  for (let i = 0; i < plankCount; i++) {
    const p = new T.Mesh(plankGeom, woodMat);
    p.name = name;
    const zOff = -usableD * 0.5 + plankD * 0.5 + i * (plankD + seamGap);
    p.position.set(0, height * 0.58 + plankH * 0.5, zOff);
    p.castShadow = true;
    p.receiveShadow = true;
    group.add(p);
  }

  return group;
}

function createBroadleafTrunkGeometry() {
  const parts = [];
  const main = new T.CylinderGeometry(0.082, 0.142, 1.68, 9);
  main.translate(0, 0.84, 0);
  parts.push(main);

  for (let i = 0; i < 4; i++) {
    const ang = (i / 4) * Math.PI * 2 + 0.25;
    const root = new T.CylinderGeometry(0.042, 0.078, 0.34, 6);
    root.translate(0, 0.15, 0);
    root.rotateZ(0.46);
    root.rotateY(ang);
    root.translate(Math.cos(ang) * 0.06, -0.02, Math.sin(ang) * 0.06);
    parts.push(root);
  }

  const branches = [
    { len: 0.70, rTop: 0.030, rBot: 0.054, rx: 0.44, rz: 0.36, y: 1.26, ry: 0.5 },
    { len: 0.64, rTop: 0.026, rBot: 0.050, rx: -0.36, rz: 0.42, y: 1.34, ry: 2.6 },
    { len: 0.60, rTop: 0.025, rBot: 0.046, rx: 0.24, rz: -0.45, y: 1.30, ry: 4.5 },
  ];
  for (const b of branches) {
    const g = new T.CylinderGeometry(b.rTop, b.rBot, b.len, 7);
    g.translate(0, b.len * 0.5, 0);
    g.rotateX(b.rx);
    g.rotateZ(b.rz);
    g.rotateY(b.ry);
    g.translate(0, b.y, 0);
    parts.push(g);
  }

  const merged = mergeGeometries(parts, false);
  for (const p of parts) p.dispose();
  return merged;
}

function createPineTrunkGeometry() {
  const trunk = new T.CylinderGeometry(0.055, 0.125, 2.35, 8);
  trunk.translate(0, 1.175, 0);
  return trunk;
}

function createPineFoliageGeometry() {
  const tiers = [
    { r: 0.84, h: 1.18, y: 1.38 },
    { r: 0.68, h: 1.04, y: 2.02 },
    { r: 0.49, h: 0.92, y: 2.62 },
    { r: 0.30, h: 0.76, y: 3.16 },
  ];
  const parts = tiers.map((t) => {
    const c = new T.ConeGeometry(t.r, t.h, 8);
    c.translate(0, t.y, 0);
    return c;
  });
  const merged = mergeGeometries(parts, false);
  for (const p of parts) p.dispose();
  return merged;
}

export function buildNaturalObstacleCourse({ renderer } = {}) {
  const rng = mulberry32(202611);
  const maxAnisotropy = renderer?.capabilities?.getMaxAnisotropy?.() ?? 4;

  const root = new T.Group();
  root.name = 'env-obstacle-park';

  const walkableMeshes = [];
  const obstacles = [];
  const decorObjects = [];
  const steppableMeshes = [];

  // 1. Sky Dome & Outdoor Environment Map
  const sunDir = new T.Vector3(0.54, 0.66, 0.46).normalize();
  const skyDome = createOutdoorSkyDome({
    zenithColor: 0x6ea9dc,
    horizonColor: 0xdceae0,
    groundColor: 0x7c8d71,
    sunColor: 0xfff1d2,
    sunDir,
    radius: 58,
  });
  root.add(skyDome);
  decorObjects.push(skyDome);

  const envResult = createOutdoorEnvironmentMap(renderer, {
    skyColor: 0xcde3f5,
    groundColor: 0x6e7d5d,
    sunColor: 0xfff1d6,
  });

  // 2. Continuous Terrain Ground Mesh
  const groundTex = createForestGroundTextures(maxAnisotropy);
  const groundMat = new T.MeshStandardMaterial({
    map: groundTex.map,
    roughnessMap: groundTex.roughnessMap,
    bumpMap: groundTex.bumpMap,
    bumpScale: 0.011,
    vertexColors: true,
    roughness: 0.92,
    metalness: 0.0,
  });
  const groundMesh = buildCourseTerrainMesh(groundMat);
  root.add(groundMesh);
  walkableMeshes.push(groundMesh);

  // 3. Shared Materials
  const rockTex = createRockTextures(maxAnisotropy);
  const rockMat = new T.MeshStandardMaterial({
    map: rockTex.map,
    roughnessMap: rockTex.roughnessMap,
    bumpMap: rockTex.bumpMap,
    bumpScale: 0.015,
    color: 0xa1a39c,
    roughness: 0.87,
    metalness: 0.02,
  });
  const stepStoneMat = new T.MeshStandardMaterial({
    map: rockTex.map,
    roughnessMap: rockTex.roughnessMap,
    bumpMap: rockTex.bumpMap,
    bumpScale: 0.01,
    color: 0xb7b4aa,
    roughness: 0.82,
    metalness: 0.03,
  });
  const barkTex = createBarkTexture(maxAnisotropy);
  const barkMat = new T.MeshStandardMaterial({
    map: barkTex,
    roughness: 0.92,
    metalness: 0.0,
  });
  const woodTex = createWoodSlatTexture(maxAnisotropy);
  const woodDeckMat = new T.MeshStandardMaterial({
    map: woodTex,
    roughness: 0.68,
    metalness: 0.02,
  });
  const mossMat = new T.MeshStandardMaterial({
    color: 0x5c8347,
    roughness: 0.92,
    metalness: 0.0,
  });

  // 4. Category A — Avoidable Obstacles (Sphere, Capsule, Cylinder, OBB Colliders)
  // Section 1 (Isolated Boulders) + Section 2 (Narrow Rock Gate) + Flanking Boulders
  const boulderSpecs = [
    { name: 'Obstacle_Rock_S1_Left', x: -0.72, z: 1.18, r: 0.27, colR: 0.27, sat: [[0.24, -0.14, 0.12]] },
    { name: 'Obstacle_Rock_S1_Right', x: 0.78, z: 1.72, r: 0.29, colR: 0.29, sat: [[-0.22, 0.16, 0.13]] },
    { name: 'Obstacle_Boulder_GateLeft', x: 1.56, z: 2.76, r: 0.33, colR: 0.32, sat: [[-0.24, -0.18, 0.16]] },
    { name: 'Obstacle_Boulder_GateRight', x: 2.98, z: 2.48, r: 0.34, colR: 0.33, sat: [[0.25, 0.16, 0.17]] },
    { name: 'Obstacle_Boulder_SE_Edge', x: 2.42, z: -2.72, r: 0.31, colR: 0.31, sat: [[0.24, -0.15, 0.14]] },
    { name: 'Obstacle_Rock_SW_Finish', x: -1.68, z: -3.12, r: 0.28, colR: 0.28, sat: [[-0.22, 0.14, 0.13]] },
  ];

  boulderSpecs.forEach((bs, idx) => {
    const cluster = new T.Group();
    cluster.name = bs.name;
    const groundY = sampleCourseHeight(bs.x, bs.z);

    const mainGeom = createStylizedRockGeometry(1400 + idx * 41, { radius: bs.r, detail: 2, squashY: 0.74 });
    const mainRock = new T.Mesh(mainGeom, rockMat);
    mainRock.position.set(0, bs.r * 0.42, 0);
    mainRock.rotation.y = rng() * Math.PI * 2;
    mainRock.castShadow = true;
    mainRock.receiveShadow = true;
    cluster.add(mainRock);

    bs.sat.forEach(([ox, oz, sr], sIdx) => {
      const satGeom = createStylizedRockGeometry(1700 + idx * 59 + sIdx * 13, {
        radius: sr,
        detail: 1,
        squashY: 0.68,
      });
      const satMesh = new T.Mesh(satGeom, rockMat);
      const localDy = sampleCourseHeight(bs.x + ox, bs.z + oz) - groundY;
      satMesh.position.set(ox, localDy + sr * 0.36, oz);
      satMesh.rotation.y = rng() * Math.PI * 2;
      satMesh.castShadow = true;
      satMesh.receiveShadow = true;
      cluster.add(satMesh);
    });

    cluster.position.set(bs.x, groundY, bs.z);
    root.add(cluster);

    const collider = {
      type: 'sphere',
      x: bs.x,
      y: groundY + bs.r * 0.42,
      z: bs.z,
      radius: bs.colR,
    };
    obstacles.push(makeObstacleRecord(bs.name, cluster, collider, false));
  });

  // Section 3 & South Fallen Logs (exact Capsule Colliders so rotated ends never inflate into oversized AABBs)
  const logSpecs = [
    { name: 'Obstacle_Log_NW', x: -1.95, z: 2.38, len: 1.42, r: 0.125, ry: 0.62 },
    { name: 'Obstacle_Log_West', x: -2.55, z: 0.48, len: 1.32, r: 0.115, ry: -0.52 },
    { name: 'Obstacle_Log_South', x: 0.88, z: -2.98, len: 1.14, r: 0.105, ry: 0.26 },
  ];
  logSpecs.forEach((ls, idx) => {
    const logObj = buildFallenLogGroup(ls.name, {
      length: ls.len,
      radius: ls.r,
      barkMat,
      mossMat,
      seed: 310 + idx * 17,
    });
    const groundY = sampleCourseHeight(ls.x, ls.z);
    const centerY = groundY + ls.r * 0.72;
    const axX = Math.cos(ls.ry);
    const axZ = -Math.sin(ls.ry);
    const halfLen = ls.len * 0.5 - ls.r * 0.3;
    const hA = sampleCourseHeight(ls.x - axX * halfLen, ls.z - axZ * halfLen);
    const hB = sampleCourseHeight(ls.x + axX * halfLen, ls.z + axZ * halfLen);
    const pitch = Math.atan2(hB - hA, halfLen * 2);

    logObj.position.set(ls.x, centerY, ls.z);
    logObj.rotation.y = ls.ry;
    logObj.rotation.z = pitch;
    root.add(logObj);

    const collider = {
      type: 'capsule',
      ax: ls.x - axX * halfLen,
      ay: hA + ls.r * 0.72,
      az: ls.z - axZ * halfLen,
      bx: ls.x + axX * halfLen,
      by: hB + ls.r * 0.72,
      bz: ls.z + axZ * halfLen,
      radius: ls.r + 0.015,
    };
    obstacles.push(makeObstacleRecord(ls.name, logObj, collider, false));
  });

  // Rooted Stumps (Cylinder Colliders)
  const stumpSpecs = [
    { name: 'Obstacle_RootStump_West', x: -1.62, z: -0.52, r: 0.21, colR: 0.29, h: 0.42 },
    { name: 'Obstacle_RootArch_SW', x: -2.52, z: -2.02, r: 0.22, colR: 0.31, h: 0.48 },
  ];
  stumpSpecs.forEach((ss, idx) => {
    const stump = buildRootStumpGroup(ss.name, {
      radius: ss.r,
      height: ss.h,
      barkMat,
      mossMat,
      seed: 500 + idx * 29,
    });
    const groundY = sampleCourseHeight(ss.x, ss.z) - 0.02;
    stump.position.set(ss.x, groundY, ss.z);
    stump.rotation.y = rng() * Math.PI * 2;
    root.add(stump);

    const collider = {
      type: 'cylinder',
      x: ss.x,
      z: ss.z,
      radius: ss.colR,
      minY: groundY,
      maxY: groundY + ss.h + 0.06,
    };
    obstacles.push(makeObstacleRecord(ss.name, stump, collider, false));
  });

  // Low Natural Stone Retaining Wall (OBB Collider)
  const wallSpec = { name: 'Obstacle_LowWall_North', x: 0.18, z: 3.62, len: 1.12, w: 0.26, h: 0.28, ry: -0.14 };
  const wallObj = buildLowStoneWallGroup(wallSpec.name, {
    length: wallSpec.len,
    width: wallSpec.w,
    height: wallSpec.h,
    rockMat,
    mossMat,
  });
  const wallGy = sampleCourseHeight(wallSpec.x, wallSpec.z) - 0.01;
  wallObj.position.set(wallSpec.x, wallGy, wallSpec.z);
  wallObj.rotation.y = wallSpec.ry;
  root.add(wallObj);
  obstacles.push(
    makeObstacleRecord(
      wallSpec.name,
      wallObj,
      createObbCollider(
        wallSpec.x,
        wallGy + wallSpec.h * 0.5,
        wallSpec.z,
        wallSpec.len * 0.5,
        wallSpec.h * 0.5,
        wallSpec.w * 0.5,
        wallSpec.ry,
      ),
      false,
    ),
  );

  // 5. Category B — Traversable Terrain Features (Stepping Stones & Low Timber/Slate Platform)
  const stepStoneSpecs = [
    { name: 'Obstacle_StepStone_01', x: 1.05, z: -1.09, hx: 0.24, hz: 0.28, h: 0.028, ry: -0.32 },
    { name: 'Obstacle_StepStone_02', x: 1.59, z: -1.27, hx: 0.24, hz: 0.28, h: 0.032, ry: -0.32 },
    { name: 'Obstacle_StepStone_03', x: 2.13, z: -1.45, hx: 0.24, hz: 0.28, h: 0.035, ry: -0.32 },
  ];
  stepStoneSpecs.forEach((ss, idx) => {
    const geom = createBeveledSteppingStoneGeometry(ss.hx, ss.hz, ss.h, 0.10, 700 + idx * 19);
    const stone = new T.Mesh(geom, stepStoneMat);
    stone.name = ss.name;
    const gy = sampleCourseHeight(ss.x, ss.z) - 0.003;
    stone.position.set(ss.x, gy, ss.z);
    stone.rotation.y = ss.ry;
    stone.castShadow = true;
    stone.receiveShadow = true;
    root.add(stone);

    steppableMeshes.push(stone);
    obstacles.push(
      makeObstacleRecord(
        ss.name,
        stone,
        createObbCollider(
          ss.x,
          gy + ss.h * 0.5,
          ss.z,
          ss.hx + 0.09,
          ss.h * 0.5,
          ss.hz + 0.09,
          ss.ry,
        ),
        true,
      ),
    );
  });

  // Low Natural Platform at end of stepping stone lane
  const platSpec = { name: 'Obstacle_LowPlatform_SE', x: 2.74, z: -1.65, w: 0.90, d: 0.76, h: 0.038, ry: -0.34 };
  const platObj = buildLowPlatformGroup(platSpec.name, {
    width: platSpec.w,
    depth: platSpec.d,
    height: platSpec.h,
    stoneMat: stepStoneMat,
    woodMat: woodDeckMat,
  });
  const platGy = sampleCourseHeight(platSpec.x, platSpec.z) - 0.002;
  platObj.position.set(platSpec.x, platGy, platSpec.z);
  platObj.rotation.y = platSpec.ry;
  root.add(platObj);
  steppableMeshes.push(platObj);
  obstacles.push(
    makeObstacleRecord(
      platSpec.name,
      platObj,
      createObbCollider(
        platSpec.x,
        platGy + platSpec.h * 0.5,
        platSpec.z,
        platSpec.w * 0.5,
        platSpec.h * 0.5,
        platSpec.d * 0.5,
        platSpec.ry,
      ),
      true,
    ),
  );

  // 6. Perimeter Tree Trunks (Tight Cylinder Colliders; Canopies are Decor_ InstancedMeshes)
  const broadleafTrunkGeom = createBroadleafTrunkGeometry();
  const pineTrunkGeom = createPineTrunkGeometry();
  const pineFoliageGeom = createPineFoliageGeometry();
  const broadleafLobeGeom = new T.IcosahedronGeometry(1.0, 2);

  const broadleafMat = new T.MeshStandardMaterial({ color: 0xffffff, roughness: 0.86, metalness: 0.0 });
  const pineMat = new T.MeshStandardMaterial({ color: 0xffffff, roughness: 0.88, metalness: 0.0 });

  const innerTreeSpecs = [
    { x: -3.25, z: 2.85, type: 'pine', scale: 1.04 },
    { x: 3.45, z: 3.25, type: 'broadleaf', scale: 1.06 },
    { x: -3.55, z: -0.95, type: 'broadleaf', scale: 1.08 },
    { x: 3.58, z: -0.45, type: 'pine', scale: 1.05 },
    { x: -3.15, z: -3.18, type: 'pine', scale: 1.02 },
    { x: 3.38, z: -3.35, type: 'broadleaf', scale: 1.04 },
    { x: -1.65, z: 3.65, type: 'broadleaf', scale: 0.98 },
    { x: 2.25, z: 3.72, type: 'pine', scale: 1.02 },
  ];

  const outerBroadleafTrees = [];
  const outerPineTrees = [];
  const allBroadleafTrees = [];
  const allPineTrees = [];

  innerTreeSpecs.forEach((ts, idx) => {
    const gy = sampleCourseHeight(ts.x, ts.z) - 0.04;
    const yaw = rng() * Math.PI * 2;
    const trunkGeom = ts.type === 'pine' ? pineTrunkGeom : broadleafTrunkGeom;
    const trunkMesh = new T.Mesh(trunkGeom, barkMat);
    trunkMesh.name = `Obstacle_TreeTrunk_${idx + 1}`;
    trunkMesh.position.set(ts.x, gy, ts.z);
    trunkMesh.rotation.y = yaw;
    trunkMesh.scale.setScalar(ts.scale);
    trunkMesh.castShadow = true;
    trunkMesh.receiveShadow = true;
    root.add(trunkMesh);

    const collider = {
      type: 'cylinder',
      x: ts.x,
      z: ts.z,
      radius: 0.145 * ts.scale,
      minY: gy,
      maxY: gy + 1.65 * ts.scale,
    };
    obstacles.push(makeObstacleRecord(trunkMesh.name, trunkMesh, collider, false));

    const placed = { x: ts.x, y: gy, z: ts.z, yaw, scale: ts.scale };
    if (ts.type === 'pine') allPineTrees.push(placed);
    else allBroadleafTrees.push(placed);
  });

  // Outer Woodland Backdrop Trees (5.3m - 23.5m radius)
  for (let i = 0; i < 82; i++) {
    const angle = (i / 82) * Math.PI * 2 + (rng() - 0.5) * 0.14;
    const rad = 5.3 + Math.pow(rng(), 0.72) * 18.2;
    const tx = Math.cos(angle) * rad;
    const tz = Math.sin(angle) * rad;
    const gy = sampleCourseHeight(tx, tz) - 0.06;
    const sc = 1.05 + rng() * 0.55;
    const yaw = rng() * Math.PI * 2;
    const placed = { x: tx, y: gy, z: tz, yaw, scale: sc };
    if (rng() < 0.52) {
      outerPineTrees.push(placed);
      allPineTrees.push(placed);
    } else {
      outerBroadleafTrees.push(placed);
      allBroadleafTrees.push(placed);
    }
  }

  const dummy = new T.Object3D();
  const colorTmp = new T.Color();

  if (outerBroadleafTrees.length > 0) {
    const outerBroad = new T.InstancedMesh(broadleafTrunkGeom, barkMat, outerBroadleafTrees.length);
    outerBroad.name = 'Decor_OuterBroadleafTrunks';
    outerBroad.castShadow = true;
    outerBroad.receiveShadow = true;
    outerBroadleafTrees.forEach((tp, i) => {
      dummy.position.set(tp.x, tp.y, tp.z);
      dummy.rotation.set(0, tp.yaw, 0);
      dummy.scale.setScalar(tp.scale);
      dummy.updateMatrix();
      outerBroad.setMatrixAt(i, dummy.matrix);
    });
    outerBroad.instanceMatrix.needsUpdate = true;
    outerBroad.computeBoundingSphere();
    root.add(outerBroad);
    decorObjects.push(outerBroad);
  }

  if (outerPineTrees.length > 0) {
    const outerPine = new T.InstancedMesh(pineTrunkGeom, barkMat, outerPineTrees.length);
    outerPine.name = 'Decor_OuterPineTrunks';
    outerPine.castShadow = true;
    outerPine.receiveShadow = true;
    outerPineTrees.forEach((tp, i) => {
      dummy.position.set(tp.x, tp.y, tp.z);
      dummy.rotation.set(0, tp.yaw, 0);
      dummy.scale.setScalar(tp.scale);
      dummy.updateMatrix();
      outerPine.setMatrixAt(i, dummy.matrix);
    });
    outerPine.instanceMatrix.needsUpdate = true;
    outerPine.computeBoundingSphere();
    root.add(outerPine);
    decorObjects.push(outerPine);
  }

  // Broadleaf canopies (Decor_)
  const broadleafLobes = [
    [0.0, 2.08, 0.0, 0.66],
    [-0.43, 1.84, 0.22, 0.50],
    [0.41, 1.88, -0.23, 0.52],
    [0.14, 1.80, 0.43, 0.47],
    [-0.22, 1.90, -0.41, 0.48],
    [0.05, 2.40, -0.05, 0.44],
  ];
  const broadleafPalette = [
    new T.Color(0x558345),
    new T.Color(0x63914e),
    new T.Color(0x4b773d),
    new T.Color(0x739c57),
  ];
  if (allBroadleafTrees.length > 0) {
    const canopyInst = new T.InstancedMesh(
      broadleafLobeGeom,
      broadleafMat,
      allBroadleafTrees.length * broadleafLobes.length,
    );
    canopyInst.name = 'Decor_BroadleafCanopies';
    canopyInst.castShadow = true;
    canopyInst.receiveShadow = true;
    let lobeIdx = 0;
    allBroadleafTrees.forEach((tp, ti) => {
      const cosY = Math.cos(tp.yaw);
      const sinY = Math.sin(tp.yaw);
      for (let li = 0; li < broadleafLobes.length; li++) {
        const [ox, oy, oz, rad] = broadleafLobes[li];
        const rx = ox * cosY - oz * sinY;
        const rz = ox * sinY + oz * cosY;
        const rScale = rad * tp.scale * (0.9 + rng() * 0.16);
        dummy.position.set(tp.x + rx * tp.scale, tp.y + oy * tp.scale, tp.z + rz * tp.scale);
        dummy.rotation.set(rng() * 0.4, rng() * Math.PI, rng() * 0.4);
        dummy.scale.set(rScale * 1.1, rScale * 0.86, rScale * 1.06);
        dummy.updateMatrix();
        canopyInst.setMatrixAt(lobeIdx, dummy.matrix);
        colorTmp.copy(broadleafPalette[(ti + li) % broadleafPalette.length]);
        colorTmp.offsetHSL((rng() - 0.5) * 0.02, (rng() - 0.5) * 0.04, (rng() - 0.5) * 0.05);
        canopyInst.setColorAt(lobeIdx, colorTmp);
        lobeIdx++;
      }
    });
    canopyInst.instanceMatrix.needsUpdate = true;
    if (canopyInst.instanceColor) canopyInst.instanceColor.needsUpdate = true;
    canopyInst.computeBoundingSphere();
    root.add(canopyInst);
    decorObjects.push(canopyInst);
  }

  // Pine foliage cones (Decor_)
  const pinePalette = [
    new T.Color(0x3a613b),
    new T.Color(0x466f44),
    new T.Color(0x325635),
    new T.Color(0x4f784a),
  ];
  if (allPineTrees.length > 0) {
    const pineInst = new T.InstancedMesh(pineFoliageGeom, pineMat, allPineTrees.length);
    pineInst.name = 'Decor_PineCanopies';
    pineInst.castShadow = true;
    pineInst.receiveShadow = true;
    allPineTrees.forEach((tp, i) => {
      dummy.position.set(tp.x, tp.y, tp.z);
      dummy.rotation.set(0, tp.yaw, 0);
      dummy.scale.setScalar(tp.scale);
      dummy.updateMatrix();
      pineInst.setMatrixAt(i, dummy.matrix);
      colorTmp.copy(pinePalette[i % pinePalette.length]);
      colorTmp.offsetHSL((rng() - 0.5) * 0.018, (rng() - 0.5) * 0.04, (rng() - 0.5) * 0.05);
      pineInst.setColorAt(i, colorTmp);
    });
    pineInst.instanceMatrix.needsUpdate = true;
    if (pineInst.instanceColor) pineInst.instanceColor.needsUpdate = true;
    pineInst.computeBoundingSphere();
    root.add(pineInst);
    decorObjects.push(pineInst);
  }

  // 7. Category B/C Low Surface Roots (flush <= 1.5cm visual root ridges in Section 5)
  const surfaceRootSpecs = [
    { x: -1.45, z: -1.35, ry: 0.42, len: 0.72 },
    { x: -1.05, z: -2.05, ry: -0.58, len: 0.65 },
  ];
  const rootParts = [];
  for (const sr of surfaceRootSpecs) {
    const gy = sampleCourseHeight(sr.x, sr.z);
    const rg = new T.CylinderGeometry(0.015, 0.022, sr.len, 7);
    rg.rotateZ(Math.PI / 2);
    rg.rotateY(sr.ry);
    rg.scale(1, 0.55, 1);
    rg.translate(sr.x, gy + 0.004, sr.z);
    rootParts.push(rg);
  }
  const mergedSurfaceRoots = mergeGeometries(rootParts, false);
  for (const p of rootParts) p.dispose();
  const surfaceRootsMesh = new T.Mesh(mergedSurfaceRoots, barkMat);
  surfaceRootsMesh.name = 'Decor_LowSurfaceRoots';
  surfaceRootsMesh.receiveShadow = true;
  root.add(surfaceRootsMesh);
  decorObjects.push(surfaceRootsMesh);

  // 8. Category C — Instanced Bushes, Ferns, Grass Tufts, Wildflowers, Trailside Pebbles, Finish Cairns
  const bushCoords = [];
  for (let i = 0; i < 42; i++) {
    const bx = (rng() - 0.5) * 14.0;
    const bz = (rng() - 0.5) * 14.0;
    if (Math.hypot(bx, bz) < 4.15 && distanceToCourseTrail(bx, bz) < 1.05) continue;
    if (Math.hypot(bx, bz) < 4.15 && obstacles.some((o) => Math.hypot(bx - o.center.x, bz - o.center.z) < 0.72)) continue;
    bushCoords.push({ x: bx, z: bz, s: 0.17 + rng() * 0.14 });
  }
  if (bushCoords.length > 0) {
    const bushGeom = new T.DodecahedronGeometry(1.0, 1);
    const bushMat = new T.MeshStandardMaterial({ color: 0xffffff, roughness: 0.9, metalness: 0.0 });
    const bushInst = new T.InstancedMesh(bushGeom, bushMat, bushCoords.length);
    bushInst.name = 'Decor_UnderstoryBushes';
    bushInst.castShadow = true;
    bushInst.receiveShadow = true;
    bushCoords.forEach((bc, idx) => {
      const gy = sampleCourseHeight(bc.x, bc.z);
      dummy.position.set(bc.x, gy + bc.s * 0.42, bc.z);
      dummy.rotation.set(0, rng() * Math.PI * 2, 0);
      dummy.scale.set(bc.s * 1.2, bc.s * 0.78, bc.s * 1.1);
      dummy.updateMatrix();
      bushInst.setMatrixAt(idx, dummy.matrix);
      colorTmp.setHex(idx % 3 === 0 ? 0x4f7642 : idx % 3 === 1 ? 0x5f8849 : 0x6c924f);
      bushInst.setColorAt(idx, colorTmp);
    });
    bushInst.instanceMatrix.needsUpdate = true;
    if (bushInst.instanceColor) bushInst.instanceColor.needsUpdate = true;
    bushInst.computeBoundingSphere();
    root.add(bushInst);
    decorObjects.push(bushInst);
  }

  const fernCoords = [];
  for (let i = 0; i < 82; i++) {
    const fx = (rng() - 0.5) * 10.5;
    const fz = (rng() - 0.5) * 10.5;
    const td = distanceToCourseTrail(fx, fz);
    if (td < 0.76 || td > 4.6) continue;
    fernCoords.push({ x: fx, z: fz, s: 0.7 + rng() * 0.48 });
  }
  if (fernCoords.length > 0) {
    const fernGeom = createFernClusterGeometry();
    const fernMat = new T.MeshStandardMaterial({ color: 0xffffff, roughness: 0.84, metalness: 0.0, side: T.DoubleSide });
    const fernInst = new T.InstancedMesh(fernGeom, fernMat, fernCoords.length);
    fernInst.name = 'Decor_Ferns';
    fernInst.receiveShadow = true;
    fernCoords.forEach((fc, idx) => {
      const gy = sampleCourseHeight(fc.x, fc.z);
      dummy.position.set(fc.x, gy - 0.005, fc.z);
      dummy.rotation.set((rng() - 0.5) * 0.14, rng() * Math.PI * 2, (rng() - 0.5) * 0.14);
      dummy.scale.setScalar(fc.s);
      dummy.updateMatrix();
      fernInst.setMatrixAt(idx, dummy.matrix);
      colorTmp.setHex(idx % 2 === 0 ? 0x4f7c3f : 0x628e48);
      fernInst.setColorAt(idx, colorTmp);
    });
    fernInst.instanceMatrix.needsUpdate = true;
    if (fernInst.instanceColor) fernInst.instanceColor.needsUpdate = true;
    fernInst.computeBoundingSphere();
    root.add(fernInst);
    decorObjects.push(fernInst);
  }

  const grassCoords = [];
  for (let i = 0; i < 240; i++) {
    const gx = (rng() - 0.5) * 9.6;
    const gz = (rng() - 0.5) * 9.6;
    if (distanceToCourseTrail(gx, gz) < 0.65) continue;
    grassCoords.push({ x: gx, z: gz, s: 0.66 + rng() * 0.62 });
  }
  if (grassCoords.length > 0) {
    const grassGeom = createGrassTuftGeometry();
    const grassMat = new T.MeshStandardMaterial({ color: 0xffffff, roughness: 0.86, metalness: 0.0, side: T.DoubleSide });
    const grassInst = new T.InstancedMesh(grassGeom, grassMat, grassCoords.length);
    grassInst.name = 'Decor_GrassTufts';
    grassInst.receiveShadow = true;
    grassCoords.forEach((gc, idx) => {
      const gy = sampleCourseHeight(gc.x, gc.z);
      dummy.position.set(gc.x, gy - 0.004, gc.z);
      dummy.rotation.set(0, rng() * Math.PI * 2, 0);
      dummy.scale.setScalar(gc.s);
      dummy.updateMatrix();
      grassInst.setMatrixAt(idx, dummy.matrix);
      colorTmp.setHex(idx % 3 === 0 ? 0x668d4a : idx % 3 === 1 ? 0x769952 : 0x597e42);
      grassInst.setColorAt(idx, colorTmp);
    });
    grassInst.instanceMatrix.needsUpdate = true;
    if (grassInst.instanceColor) grassInst.instanceColor.needsUpdate = true;
    grassInst.computeBoundingSphere();
    root.add(grassInst);
    decorObjects.push(grassInst);
  }

  const flowerCoords = [];
  for (let i = 0; i < 64; i++) {
    const fx = (rng() - 0.5) * 8.4;
    const fz = (rng() - 0.5) * 8.4;
    if (distanceToCourseTrail(fx, fz) < 0.72) continue;
    flowerCoords.push({ x: fx, z: fz });
  }
  if (flowerCoords.length > 0) {
    const flowerGeom = new T.DodecahedronGeometry(0.022, 0);
    const flowerMat = new T.MeshStandardMaterial({ color: 0xffffff, roughness: 0.75, metalness: 0.0 });
    const flowerInst = new T.InstancedMesh(flowerGeom, flowerMat, flowerCoords.length);
    flowerInst.name = 'Decor_Wildflowers';
    const flowerPalette = [0xf2df9b, 0xf6f3ea, 0xd4c2ec, 0xe8b594];
    flowerCoords.forEach((fc, idx) => {
      const gy = sampleCourseHeight(fc.x, fc.z);
      dummy.position.set(fc.x, gy + 0.055 + rng() * 0.04, fc.z);
      dummy.rotation.set(rng(), rng(), rng());
      dummy.scale.set(1.1, 0.7, 1.1);
      dummy.updateMatrix();
      flowerInst.setMatrixAt(idx, dummy.matrix);
      colorTmp.setHex(flowerPalette[idx % flowerPalette.length]);
      flowerInst.setColorAt(idx, colorTmp);
    });
    flowerInst.instanceMatrix.needsUpdate = true;
    if (flowerInst.instanceColor) flowerInst.instanceColor.needsUpdate = true;
    flowerInst.computeBoundingSphere();
    root.add(flowerInst);
    decorObjects.push(flowerInst);
  }

  // Subtle decorative stacked finish cairn posts outside the south clearing boundary
  const cairnGroup = new T.Group();
  cairnGroup.name = 'Decor_FinishCairns';
  for (const [cx, cz] of [[-1.08, -3.72], [0.22, -3.76]]) {
    const gy = sampleCourseHeight(cx, cz);
    const post = new T.Mesh(new T.CylinderGeometry(0.036, 0.044, 0.34, 8), woodDeckMat);
    post.position.set(cx, gy + 0.17, cz);
    post.castShadow = true;
    const cap = new T.Mesh(new T.CylinderGeometry(0.048, 0.048, 0.045, 8), mossMat);
    cap.position.set(cx, gy + 0.34, cz);
    cairnGroup.add(post, cap);
  }
  root.add(cairnGroup);
  decorObjects.push(cairnGroup);

  root.updateMatrixWorld(true);

  return {
    root,
    groundMesh,
    walkableMeshes,
    obstacles,
    decorObjects,
    steppableMeshes,
    hasExtendedGround: true,
    playableLimit: 3.95,
    maxPlannerSlopeDeg: 28,
    terrainSampler: sampleCourseTerrain,
    lighting: {
      bgColor: 0xd9e6dc,
      fogColor: 0xd9e6dc,
      fogNear: 14,
      fogFar: 44,
      hemiSky: 0xd9edfc,
      hemiGround: 0x627051,
      hemiIntensity: 1.16,
      keyColor: 0xfff1d6,
      keyIntensity: 2.32,
      keyPosition: [8.2, 11.6, 6.4],
      fillColor: 0xc0d9ec,
      fillIntensity: 0.54,
      fillPosition: [-6.4, 5.6, -5.2],
      exposure: 1.04,
      shadowBounds: 5.2,
      envMap: envResult?.texture || null,
      envTarget: envResult?.target || null,
    },
  };
}
