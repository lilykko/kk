import * as T from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import {
  mulberry32,
  createBarkTexture,
  createForestGroundTextures,
  createRockTextures,
  createStylizedRockGeometry,
  createGrassTuftGeometry,
  createFernClusterGeometry,
  createOutdoorSkyDome,
  createOutdoorEnvironmentMap,
} from '../core/scene-kit.js';

function smoothstep(edge0, edge1, x) {
  const t = Math.max(0, Math.min(1, (x - edge0) / (edge1 - edge0)));
  return t * t * (3 - 2 * t);
}

export function trailCenterX(z) {
  return 0.92 * Math.sin(z * 0.54) + 0.26 * Math.sin(z * 1.12);
}

function trailSlopeX(z) {
  return 0.92 * 0.54 * Math.cos(z * 0.54) + 0.26 * 1.12 * Math.cos(z * 1.12);
}

export function distanceToTrail(x, z) {
  const cx = trailCenterX(z);
  const dcx = trailSlopeX(z);
  return Math.abs(x - cx) / Math.hypot(1, dcx);
}

function rawHillField(x, z) {
  const mainClimb = 0.42 * Math.sin(z * 0.46) - 0.14 * z * Math.exp(-0.32 * z * z);
  const crossSwell = 0.14 * (Math.cos(x * 0.44) - 1);
  const midWave =
    0.075 * Math.sin(x * 0.56) * Math.sin(z * 0.46) +
    0.048 * (Math.cos(0.76 * x - 0.56 * z) - 1);
  return mainClimb + crossSwell + midWave;
}

const ORIGIN_KNOLL_OFFSET =
  0.14 * Math.sin(0.4) * Math.cos(-0.3) +
  0.12 * Math.exp(-(2.45 * 2.45 + 1.35 * 1.35) / 1.55) +
  0.14 * Math.exp(-(2.35 * 2.35 + 1.55 * 1.55) / 1.65);

export function sampleForestHeight(x, z) {
  const r = Math.hypot(x, z);
  const perp = distanceToTrail(x, z);
  const offTrail = smoothstep(0.62, 1.28, perp);

  // Inner clearing rolling terrain (flattened smoothly toward (0,0) -> height === 0)
  const clearingAtten = 1 - smoothstep(4.8, 13.0, r) * 0.55;
  let h = rawHillField(x, z) * clearingAtten;

  // Subtle grassy verge rise flanking the compacted dirt path (zero at trail center)
  h += 0.015 * smoothstep(0.44, 0.94, perp);

  // Rolling meadow knolls outside the trail corridor
  const knoll =
    0.14 * Math.sin(x * 0.72 + 0.4) * Math.cos(z * 0.58 - 0.3) +
    0.12 * Math.exp(-((x + 2.45) ** 2 + (z - 1.35) ** 2) / 1.55) +
    0.14 * Math.exp(-((x - 2.35) ** 2 + (z + 1.55) ** 2) / 1.65) -
    ORIGIN_KNOLL_OFFSET;
  h += offTrail * knoll * (1 - smoothstep(5.0, 11.0, r) * 0.65);

  // Two rising outer hillside embankments peaking just outside playableLimit (sustained 27-34 deg flank)
  const bankA = 0.88 * Math.exp(-((x + 4.35) ** 2 + (z - 3.35) ** 2) / 1.85);
  const bankB = 0.84 * Math.exp(-((x - 4.35) ** 2 + (z + 3.25) ** 2) / 1.85);
  h += offTrail * (bankA + bankB);

  // Encircling outer forest valley ridges rising smoothly out to ±28m
  const outerBlend = smoothstep(4.5, 11.8, r);
  const trailOpenFactor = 0.25 + 0.75 * smoothstep(0.8, 2.6, perp);
  const ridgeWave =
    2.15 +
    1.18 * Math.sin(x * 0.17 + z * 0.11) +
    0.92 * Math.cos(x * 0.12 - z * 0.19) +
    0.48 * Math.sin(x * 0.31 - z * 0.27);
  h += outerBlend * trailOpenFactor * ridgeWave;

  return h;
}

export function sampleForestTerrain(x, z) {
  const eps = 0.02;
  const h = sampleForestHeight(x, z);
  const hx = sampleForestHeight(x + eps, z) - sampleForestHeight(x - eps, z);
  const hz = sampleForestHeight(x, z + eps) - sampleForestHeight(x, z - eps);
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

function buildForestTerrainMesh(groundMat) {
  const seg = 192;
  const cols = seg + 1;
  const vertCount = cols * cols;
  const positions = new Float32Array(vertCount * 3);
  const uvs = new Float32Array(vertCount * 2);
  const colors = new Float32Array(vertCount * 3);

  const cTrailCore = new T.Color(0x9a7d5c);
  const cTrailLight = new T.Color(0xad906d);
  const cVerge = new T.Color(0x7c804e);
  const cGrassA = new T.Color(0x557c44);
  const cGrassB = new T.Color(0x678d4e);
  const cForestFloor = new T.Color(0x46693a);
  const cSteepEarth = new T.Color(0x6f6550);
  const tmpCol = new T.Color();

  for (let iz = 0; iz <= seg; iz++) {
    const vz = (iz / seg) * 2 - 1;
    const z = mapGridCoord(vz);
    for (let ix = 0; ix <= seg; ix++) {
      const ux = (ix / seg) * 2 - 1;
      const x = mapGridCoord(ux);
      const idx = iz * cols + ix;

      const sample = sampleForestTerrain(x, z);
      const h = sample.height;
      positions[idx * 3 + 0] = x;
      positions[idx * 3 + 1] = h;
      positions[idx * 3 + 2] = z;

      uvs[idx * 2 + 0] = (x + 28) / 56;
      uvs[idx * 2 + 1] = (z + 28) / 56;

      const perp = distanceToTrail(x, z);
      const n1 = 0.5 + 0.5 * Math.sin(x * 1.35 + z * 0.92);
      const n2 = 0.5 + 0.5 * Math.cos(x * 0.55 - z * 0.78);
      const trailJitter = (n1 - 0.5) * 0.12;

      // Dirt trail core -> mossy verge -> dappled forest meadow
      const vergeT = smoothstep(0.46 + trailJitter, 0.80 + trailJitter * 0.5, perp);
      const grassT = smoothstep(0.76, 1.32, perp);
      const outerShadeT = smoothstep(5.5, 16.0, Math.hypot(x, z));

      tmpCol.copy(cTrailCore).lerp(cTrailLight, n1 * 0.45);
      tmpCol.lerp(cVerge, vergeT);

      const meadow = cGrassA.clone().lerp(cGrassB, n2 * 0.75);
      meadow.lerp(cForestFloor, outerShadeT * 0.65);
      tmpCol.lerp(meadow, grassT);

      // Blend exposed earthy loam on steeper hillsides
      const steepT = smoothstep(20, 31, sample.slopeDeg) * grassT;
      tmpCol.lerp(cSteepEarth, steepT * 0.62);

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

function createBroadleafTrunkGeometry() {
  const parts = [];
  const main = new T.CylinderGeometry(0.085, 0.145, 1.65, 9);
  main.translate(0, 0.825, 0);
  parts.push(main);

  // Subtle buttress root flare at trunk base
  for (let i = 0; i < 4; i++) {
    const ang = (i / 4) * Math.PI * 2 + 0.3;
    const root = new T.CylinderGeometry(0.045, 0.082, 0.34, 6);
    root.translate(0, 0.15, 0);
    root.rotateZ(0.45);
    root.rotateY(ang);
    root.translate(Math.cos(ang) * 0.06, -0.02, Math.sin(ang) * 0.06);
    parts.push(root);
  }

  const branches = [
    { len: 0.72, rTop: 0.032, rBot: 0.058, rx: 0.45, rz: 0.35, y: 1.25, ry: 0.4 },
    { len: 0.66, rTop: 0.028, rBot: 0.052, rx: -0.38, rz: 0.44, y: 1.32, ry: 2.5 },
    { len: 0.62, rTop: 0.026, rBot: 0.048, rx: 0.25, rz: -0.46, y: 1.28, ry: 4.4 },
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

function buildObstacleRecord(name, obj, steppable = false) {
  obj.updateMatrixWorld(true);
  const box = new T.Box3().setFromObject(obj, true);
  const center = new T.Vector3();
  const size = new T.Vector3();
  box.getCenter(center);
  box.getSize(size);
  return {
    name,
    object: obj,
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

function makeFallenLog(name, { length = 1.18, radius = 0.11, barkMat, mossMat }) {
  const group = new T.Group();
  group.name = name;

  const log = new T.Mesh(new T.CylinderGeometry(radius * 0.88, radius, length, 10), barkMat);
  log.rotation.z = Math.PI / 2;
  log.castShadow = true;
  log.receiveShadow = true;
  group.add(log);

  const stub = new T.Mesh(new T.CylinderGeometry(radius * 0.25, radius * 0.42, 0.28, 7), barkMat);
  stub.position.set(length * 0.18, radius * 0.85, 0.04);
  stub.rotation.set(0.35, 0, -0.55);
  stub.castShadow = true;
  group.add(stub);

  const mossA = new T.Mesh(new T.DodecahedronGeometry(radius * 0.72, 1), mossMat);
  mossA.position.set(-length * 0.14, radius * 0.76, 0.02);
  mossA.scale.set(1.9, 0.45, 0.9);
  mossA.receiveShadow = true;
  group.add(mossA);

  const mossB = new T.Mesh(new T.DodecahedronGeometry(radius * 0.56, 1), mossMat);
  mossB.position.set(length * 0.24, radius * 0.68, -0.02);
  mossB.scale.set(1.4, 0.4, 0.85);
  mossB.receiveShadow = true;
  group.add(mossB);

  return group;
}

export function buildForestTrail({ renderer } = {}) {
  const rng = mulberry32(202607);
  const maxAnisotropy = renderer?.capabilities?.getMaxAnisotropy?.() ?? 4;

  const root = new T.Group();
  root.name = 'env-hilly-terrain';

  const walkableMeshes = [];
  const obstacles = [];
  const decorObjects = [];

  // 1. Sky Dome & Outdoor Environment Map
  const sunDir = new T.Vector3(0.56, 0.64, 0.44).normalize();
  const skyDome = createOutdoorSkyDome({
    zenithColor: 0x6ba6db,
    horizonColor: 0xd9e8df,
    groundColor: 0x7c8d72,
    sunColor: 0xfff0cf,
    sunDir,
    radius: 58,
  });
  root.add(skyDome);
  decorObjects.push(skyDome);

  const envResult = createOutdoorEnvironmentMap(renderer, {
    skyColor: 0xcbe2f5,
    groundColor: 0x6b7c5b,
    sunColor: 0xfff0d4,
  });

  // 2. Continuous Rolling Forest Ground Mesh (vertex-colored + procedural loam/grass micro-detail)
  const groundTex = createForestGroundTextures(maxAnisotropy);
  const groundMat = new T.MeshStandardMaterial({
    map: groundTex.map,
    roughnessMap: groundTex.roughnessMap,
    bumpMap: groundTex.bumpMap,
    bumpScale: 0.012,
    vertexColors: true,
    roughness: 0.93,
    metalness: 0.0,
  });

  const groundMesh = buildForestTerrainMesh(groundMat);
  root.add(groundMesh);
  walkableMeshes.push(groundMesh);

  // 3. Shared Materials for Rocks, Bark, Moss, Bushes, Ferns, Grass
  const rockTex = createRockTextures(maxAnisotropy);
  const rockMat = new T.MeshStandardMaterial({
    map: rockTex.map,
    roughnessMap: rockTex.roughnessMap,
    bumpMap: rockTex.bumpMap,
    bumpScale: 0.015,
    color: 0x9fa19b,
    roughness: 0.88,
    metalness: 0.02,
  });

  const barkTex = createBarkTexture(maxAnisotropy);
  const barkMat = new T.MeshStandardMaterial({
    map: barkTex,
    roughness: 0.92,
    metalness: 0.0,
  });

  const mossMat = new T.MeshStandardMaterial({
    color: 0x5c8246,
    roughness: 0.92,
    metalness: 0.0,
  });

  // 4. Playable-Zone Natural Obstacles (strictly outside main trail corridor: trailDist >= 1.45m)
  const rockClusterSpecs = [
    { name: 'Obstacle_Rock_WestBend', x: -1.62, z: 1.38, r: 0.34, sat: [[0.34, -0.18, 0.16], [-0.28, 0.24, 0.13]] },
    { name: 'Obstacle_Rock_EastHollow', x: 1.56, z: -1.08, r: 0.31, sat: [[-0.31, -0.16, 0.15]] },
    { name: 'Obstacle_Rock_NorthRidge', x: 2.58, z: 1.92, r: 0.38, sat: [[-0.36, 0.22, 0.19], [0.24, -0.28, 0.14]] },
    { name: 'Obstacle_Rock_SouthSlope', x: -2.62, z: -1.58, r: 0.36, sat: [[0.34, 0.18, 0.17]] },
    { name: 'Obstacle_Rock_LowerBend', x: -2.52, z: -3.08, r: 0.29, sat: [[0.28, -0.14, 0.14]] },
    { name: 'Obstacle_Rock_EastShoulder', x: 2.12, z: 0.34, r: 0.28, sat: [[0.26, 0.18, 0.13]] },
  ];

  rockClusterSpecs.forEach((rs, idx) => {
    const cluster = new T.Group();
    cluster.name = rs.name;

    const mainGeom = createStylizedRockGeometry(900 + idx * 37, { radius: rs.r, detail: 2, squashY: 0.72 });
    const mainRock = new T.Mesh(mainGeom, rockMat);
    const groundY = sampleForestHeight(rs.x, rs.z);
    mainRock.position.set(0, rs.r * 0.42, 0);
    mainRock.rotation.y = rng() * Math.PI * 2;
    mainRock.castShadow = true;
    mainRock.receiveShadow = true;
    cluster.add(mainRock);

    rs.sat.forEach(([ox, oz, sr], sIdx) => {
      const satGeom = createStylizedRockGeometry(1200 + idx * 53 + sIdx * 11, {
        radius: sr,
        detail: 1,
        squashY: 0.68,
      });
      const satMesh = new T.Mesh(satGeom, rockMat);
      const localDy = sampleForestHeight(rs.x + ox, rs.z + oz) - groundY;
      satMesh.position.set(ox, localDy + sr * 0.38, oz);
      satMesh.rotation.y = rng() * Math.PI * 2;
      satMesh.castShadow = true;
      satMesh.receiveShadow = true;
      cluster.add(satMesh);
    });

    cluster.position.set(rs.x, groundY, rs.z);
    root.add(cluster);
    obstacles.push(buildObstacleRecord(rs.name, cluster, false));
  });

  const logSpecs = [
    { name: 'Obstacle_Log_SouthEast', x: 2.34, z: -2.28, ry: 0.58, len: 1.18, r: 0.105 },
    { name: 'Obstacle_Log_MidWest', x: -2.38, z: 0.18, ry: -0.72, len: 1.08, r: 0.098 },
  ];
  for (const ls of logSpecs) {
    const logObj = makeFallenLog(ls.name, {
      length: ls.len,
      radius: ls.r,
      barkMat,
      mossMat,
    });
    const tSample = sampleForestTerrain(ls.x, ls.z);
    logObj.position.set(ls.x, tSample.height + ls.r * 0.68, ls.z);
    logObj.rotation.y = ls.ry;
    // Gently align pitch to local ground slope along log axis
    const axX = Math.cos(ls.ry);
    const axZ = -Math.sin(ls.ry);
    const hA = sampleForestHeight(ls.x - axX * 0.45, ls.z - axZ * 0.45);
    const hB = sampleForestHeight(ls.x + axX * 0.45, ls.z + axZ * 0.45);
    logObj.rotation.z = Math.atan2(hB - hA, 0.9);
    root.add(logObj);
    obstacles.push(buildObstacleRecord(ls.name, logObj, false));
  }

  // 5. Forest Trees:
  //    - Inner clearing perimeter trees register ONLY tight trunk-base Obstacle_TreeTrunk_* colliders
  //      while their leafy canopies live in Decor_ InstancedMeshes so canopy shadows never block clicks/A*!
  //    - Outer woodland trees live purely in Decor_ InstancedMeshes.
  const broadleafTrunkGeom = createBroadleafTrunkGeometry();
  const pineTrunkGeom = createPineTrunkGeometry();
  const pineFoliageGeom = createPineFoliageGeometry();
  const broadleafLobeGeom = new T.IcosahedronGeometry(1.0, 2);

  const broadleafMat = new T.MeshStandardMaterial({
    color: 0xffffff,
    roughness: 0.86,
    metalness: 0.0,
  });
  const pineMat = new T.MeshStandardMaterial({
    color: 0xffffff,
    roughness: 0.88,
    metalness: 0.0,
  });

  const innerTreeSpecs = [
    { x: -2.75, z: 2.55, type: 'broadleaf', scale: 1.06 },
    { x: 2.85, z: 2.95, type: 'pine', scale: 1.04 },
    { x: -2.92, z: -2.65, type: 'pine', scale: 1.08 },
    { x: 2.98, z: -1.45, type: 'broadleaf', scale: 1.02 },
    { x: -1.95, z: 3.38, type: 'pine', scale: 0.96 },
    { x: 1.35, z: -3.55, type: 'broadleaf', scale: 1.05 },
    { x: 3.35, z: 0.95, type: 'pine', scale: 1.12 },
    { x: -3.45, z: -0.78, type: 'broadleaf', scale: 1.08 },
    { x: -1.35, z: 3.68, type: 'broadleaf', scale: 0.98 },
    { x: 2.48, z: -3.35, type: 'pine', scale: 1.02 },
  ];

  // Tight trunk collider mesh (lower ~1.6m cylinder) for inner trees so only the trunk blocks movement
  const trunkColliderGeom = new T.CylinderGeometry(0.11, 0.145, 1.55, 8);
  trunkColliderGeom.translate(0, 0.775, 0);

  const outerBroadleafTrees = [];
  const outerPineTrees = [];
  const allBroadleafTrees = [];
  const allPineTrees = [];

  innerTreeSpecs.forEach((ts, idx) => {
    const gy = sampleForestHeight(ts.x, ts.z) - 0.04;
    const yaw = rng() * Math.PI * 2;
    const sc = ts.scale;

    // Visual + Obstacle tight trunk
    const trunkGeom = ts.type === 'pine' ? pineTrunkGeom : broadleafTrunkGeom;
    const trunkMesh = new T.Mesh(trunkGeom, barkMat);
    trunkMesh.name = `Obstacle_TreeTrunk_${idx + 1}`;
    trunkMesh.position.set(ts.x, gy, ts.z);
    trunkMesh.rotation.y = yaw;
    trunkMesh.scale.setScalar(sc);
    trunkMesh.castShadow = true;
    trunkMesh.receiveShadow = true;
    root.add(trunkMesh);

    // Build compact trunk-base bounding box (ignoring spreading upper branches for A* / Critic)
    const trunkR = 0.145 * sc;
    const box = new T.Box3(
      new T.Vector3(ts.x - trunkR, gy, ts.z - trunkR),
      new T.Vector3(ts.x + trunkR, gy + 1.65 * sc, ts.z + trunkR),
    );
    const center = new T.Vector3();
    const size = new T.Vector3();
    box.getCenter(center);
    box.getSize(size);
    obstacles.push({
      name: trunkMesh.name,
      object: trunkMesh,
      box,
      center,
      size,
      minX: box.min.x,
      maxX: box.max.x,
      minZ: box.min.z,
      maxZ: box.max.z,
      minY: box.min.y,
      maxY: box.max.y,
      steppable: false,
    });

    const placed = { x: ts.x, y: gy, z: ts.z, yaw, scale: sc };
    if (ts.type === 'pine') allPineTrees.push(placed);
    else allBroadleafTrees.push(placed);
  });

  // Outer Woodland & Ridge Trees (6.0m – 23.5m radius, keeping trail vista open)
  for (let i = 0; i < 88; i++) {
    const angle = (i / 88) * Math.PI * 2 + (rng() - 0.5) * 0.12;
    const radius = 5.4 + Math.pow(rng(), 0.72) * 18.2;
    const tx = Math.cos(angle) * radius;
    const tz = Math.sin(angle) * radius;
    if (distanceToTrail(tx, tz) < 1.38) continue;

    const gy = sampleForestHeight(tx, tz) - 0.06;
    const sc = 1.05 + rng() * 0.58;
    const yaw = rng() * Math.PI * 2;
    const placed = { x: tx, y: gy, z: tz, yaw, scale: sc };
    if (rng() < 0.54) {
      outerPineTrees.push(placed);
      allPineTrees.push(placed);
    } else {
      outerBroadleafTrees.push(placed);
      allBroadleafTrees.push(placed);
    }
  }

  const dummy = new T.Object3D();
  const colorTmp = new T.Color();

  // Instanced outer trunks (broadleaf + pine)
  if (outerBroadleafTrees.length > 0) {
    const outerBroadTrunks = new T.InstancedMesh(broadleafTrunkGeom, barkMat, outerBroadleafTrees.length);
    outerBroadTrunks.name = 'Decor_OuterBroadleafTrunks';
    outerBroadTrunks.castShadow = true;
    outerBroadTrunks.receiveShadow = true;
    outerBroadleafTrees.forEach((tp, i) => {
      dummy.position.set(tp.x, tp.y, tp.z);
      dummy.rotation.set(0, tp.yaw, 0);
      dummy.scale.setScalar(tp.scale);
      dummy.updateMatrix();
      outerBroadTrunks.setMatrixAt(i, dummy.matrix);
    });
    outerBroadTrunks.instanceMatrix.needsUpdate = true;
    outerBroadTrunks.computeBoundingSphere();
    root.add(outerBroadTrunks);
    decorObjects.push(outerBroadTrunks);
  }

  if (outerPineTrees.length > 0) {
    const outerPineTrunks = new T.InstancedMesh(pineTrunkGeom, barkMat, outerPineTrees.length);
    outerPineTrunks.name = 'Decor_OuterPineTrunks';
    outerPineTrunks.castShadow = true;
    outerPineTrunks.receiveShadow = true;
    outerPineTrees.forEach((tp, i) => {
      dummy.position.set(tp.x, tp.y, tp.z);
      dummy.rotation.set(0, tp.yaw, 0);
      dummy.scale.setScalar(tp.scale);
      dummy.updateMatrix();
      outerPineTrunks.setMatrixAt(i, dummy.matrix);
    });
    outerPineTrunks.instanceMatrix.needsUpdate = true;
    outerPineTrunks.computeBoundingSphere();
    root.add(outerPineTrunks);
    decorObjects.push(outerPineTrunks);
  }

  // Broadleaf canopies (all broadleaf trees, non-blocking Decor_)
  const broadleafLobes = [
    [0.0, 2.08, 0.0, 0.68],
    [-0.44, 1.84, 0.22, 0.52],
    [0.42, 1.88, -0.24, 0.54],
    [0.14, 1.80, 0.44, 0.49],
    [-0.22, 1.90, -0.42, 0.50],
    [0.05, 2.42, -0.05, 0.46],
  ];
  const broadleafPalette = [
    new T.Color(0x568446),
    new T.Color(0x64924f),
    new T.Color(0x4b773e),
    new T.Color(0x739c57),
    new T.Color(0x7d924b),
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
        const rScale = rad * tp.scale * (0.9 + rng() * 0.18);
        dummy.position.set(tp.x + rx * tp.scale, tp.y + oy * tp.scale, tp.z + rz * tp.scale);
        dummy.rotation.set(rng() * 0.4, rng() * Math.PI, rng() * 0.4);
        dummy.scale.set(rScale * 1.1, rScale * 0.86, rScale * 1.06);
        dummy.updateMatrix();
        canopyInst.setMatrixAt(lobeIdx, dummy.matrix);

        colorTmp.copy(broadleafPalette[(ti + li) % broadleafPalette.length]);
        colorTmp.offsetHSL((rng() - 0.5) * 0.025, (rng() - 0.5) * 0.05, (rng() - 0.5) * 0.06);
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

  // Pine foliage cones (all conifers, non-blocking Decor_)
  const pinePalette = [
    new T.Color(0x3a613b),
    new T.Color(0x456e43),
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

  // 6. Instanced Understory Bushes, Ferns, Grass Tufts, Wildflowers, Trailside Pebbles (Decor_ only)
  const bushCoords = [];
  for (let i = 0; i < 48; i++) {
    const bx = (rng() - 0.5) * 14.5;
    const bz = (rng() - 0.5) * 14.5;
    const perp = distanceToTrail(bx, bz);
    if (perp < 1.15) continue;
    // Avoid overlapping boulders directly
    if (rockClusterSpecs.some((r) => Math.hypot(bx - r.x, bz - r.z) < 0.52)) continue;
    bushCoords.push({ x: bx, z: bz, s: 0.18 + rng() * 0.16 });
  }
  if (bushCoords.length > 0) {
    const bushGeom = new T.DodecahedronGeometry(1.0, 1);
    const bushMat = new T.MeshStandardMaterial({ color: 0xffffff, roughness: 0.9, metalness: 0.0 });
    const bushInst = new T.InstancedMesh(bushGeom, bushMat, bushCoords.length);
    bushInst.name = 'Decor_UnderstoryBushes';
    bushInst.castShadow = true;
    bushInst.receiveShadow = true;
    bushCoords.forEach((bc, idx) => {
      const gy = sampleForestHeight(bc.x, bc.z);
      dummy.position.set(bc.x, gy + bc.s * 0.42, bc.z);
      dummy.rotation.set(0, rng() * Math.PI * 2, 0);
      dummy.scale.set(bc.s * 1.24, bc.s * 0.78, bc.s * 1.1);
      dummy.updateMatrix();
      bushInst.setMatrixAt(idx, dummy.matrix);
      colorTmp.setHex(idx % 3 === 0 ? 0x4f7642 : idx % 3 === 1 ? 0x5f8849 : 0x6c924f);
      colorTmp.offsetHSL(0, 0, (rng() - 0.5) * 0.06);
      bushInst.setColorAt(idx, colorTmp);
    });
    bushInst.instanceMatrix.needsUpdate = true;
    if (bushInst.instanceColor) bushInst.instanceColor.needsUpdate = true;
    bushInst.computeBoundingSphere();
    root.add(bushInst);
    decorObjects.push(bushInst);
  }

  // Ferns along shady edges, near boulders & tree bases
  const fernCoords = [];
  for (let i = 0; i < 95; i++) {
    const fx = (rng() - 0.5) * 11.0;
    const fz = (rng() - 0.5) * 11.0;
    const perp = distanceToTrail(fx, fz);
    if (perp < 0.78 || perp > 4.8) continue;
    fernCoords.push({ x: fx, z: fz, s: 0.72 + rng() * 0.52 });
  }
  if (fernCoords.length > 0) {
    const fernGeom = createFernClusterGeometry();
    const fernMat = new T.MeshStandardMaterial({
      color: 0xffffff,
      roughness: 0.84,
      metalness: 0.0,
      side: T.DoubleSide,
    });
    const fernInst = new T.InstancedMesh(fernGeom, fernMat, fernCoords.length);
    fernInst.name = 'Decor_Ferns';
    fernInst.receiveShadow = true;
    fernCoords.forEach((fc, idx) => {
      const gy = sampleForestHeight(fc.x, fc.z);
      dummy.position.set(fc.x, gy - 0.005, fc.z);
      dummy.rotation.set((rng() - 0.5) * 0.14, rng() * Math.PI * 2, (rng() - 0.5) * 0.14);
      dummy.scale.setScalar(fc.s);
      dummy.updateMatrix();
      fernInst.setMatrixAt(idx, dummy.matrix);
      colorTmp.setHex(idx % 2 === 0 ? 0x4f7c3f : 0x628e48).offsetHSL(0, 0, (rng() - 0.5) * 0.06);
      fernInst.setColorAt(idx, colorTmp);
    });
    fernInst.instanceMatrix.needsUpdate = true;
    if (fernInst.instanceColor) fernInst.instanceColor.needsUpdate = true;
    fernInst.computeBoundingSphere();
    root.add(fernInst);
    decorObjects.push(fernInst);
  }

  // Grass tufts lining the trail verge and meadow
  const grassCoords = [];
  for (let i = 0; i < 280; i++) {
    const gx = (rng() - 0.5) * 9.8;
    const gz = (rng() - 0.5) * 9.8;
    const perp = distanceToTrail(gx, gz);
    if (perp < 0.66) continue;
    grassCoords.push({ x: gx, z: gz, s: 0.68 + rng() * 0.65 });
  }
  if (grassCoords.length > 0) {
    const grassGeom = createGrassTuftGeometry();
    const grassMat = new T.MeshStandardMaterial({
      color: 0xffffff,
      roughness: 0.86,
      metalness: 0.0,
      side: T.DoubleSide,
    });
    const grassInst = new T.InstancedMesh(grassGeom, grassMat, grassCoords.length);
    grassInst.name = 'Decor_GrassTufts';
    grassInst.receiveShadow = true;
    grassCoords.forEach((gc, idx) => {
      const gy = sampleForestHeight(gc.x, gc.z);
      dummy.position.set(gc.x, gy - 0.004, gc.z);
      dummy.rotation.set(0, rng() * Math.PI * 2, 0);
      dummy.scale.setScalar(gc.s);
      dummy.updateMatrix();
      grassInst.setMatrixAt(idx, dummy.matrix);
      colorTmp.setHex(idx % 3 === 0 ? 0x668d4a : idx % 3 === 1 ? 0x769952 : 0x597e42);
      colorTmp.offsetHSL((rng() - 0.5) * 0.02, 0, (rng() - 0.5) * 0.06);
      grassInst.setColorAt(idx, colorTmp);
    });
    grassInst.instanceMatrix.needsUpdate = true;
    if (grassInst.instanceColor) grassInst.instanceColor.needsUpdate = true;
    grassInst.computeBoundingSphere();
    root.add(grassInst);
    decorObjects.push(grassInst);
  }

  // Sparse forest wildflowers nestled in trailside grass
  const flowerCoords = [];
  for (let i = 0; i < 72; i++) {
    const fx = (rng() - 0.5) * 8.4;
    const fz = (rng() - 0.5) * 8.4;
    const perp = distanceToTrail(fx, fz);
    if (perp < 0.72 || perp > 3.6) continue;
    flowerCoords.push({ x: fx, z: fz });
  }
  if (flowerCoords.length > 0) {
    const flowerGeom = new T.DodecahedronGeometry(0.022, 0);
    const flowerMat = new T.MeshStandardMaterial({ color: 0xffffff, roughness: 0.75, metalness: 0.0 });
    const flowerInst = new T.InstancedMesh(flowerGeom, flowerMat, flowerCoords.length);
    flowerInst.name = 'Decor_Wildflowers';
    const flowerPalette = [0xf2df9b, 0xf6f3ea, 0xd4c2ec, 0xe8b594];
    flowerCoords.forEach((fc, idx) => {
      const gy = sampleForestHeight(fc.x, fc.z);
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

  // Small trailside pebbles framing the compacted path (non-blocking)
  const pebbleCoords = [];
  for (let i = 0; i < 110; i++) {
    const pz = (rng() - 0.5) * 9.5;
    const side = rng() > 0.5 ? 1 : -1;
    const px = trailCenterX(pz) + side * (0.56 + rng() * 0.42);
    pebbleCoords.push({ x: px, z: pz, s: 0.024 + rng() * 0.032 });
  }
  const pebbleGeom = new T.DodecahedronGeometry(1.0, 0);
  const pebbleMat = new T.MeshStandardMaterial({ color: 0xffffff, roughness: 0.88, metalness: 0.02 });
  const pebbleInst = new T.InstancedMesh(pebbleGeom, pebbleMat, pebbleCoords.length);
  pebbleInst.name = 'Decor_TrailPebbles';
  pebbleInst.receiveShadow = true;
  pebbleCoords.forEach((pc, idx) => {
    const gy = sampleForestHeight(pc.x, pc.z);
    dummy.position.set(pc.x, gy + pc.s * 0.25, pc.z);
    dummy.rotation.set(rng() * 0.5, rng() * Math.PI * 2, rng() * 0.5);
    dummy.scale.set(pc.s * 1.25, pc.s * 0.58, pc.s * 0.95);
    dummy.updateMatrix();
    pebbleInst.setMatrixAt(idx, dummy.matrix);
    colorTmp.setHex(idx % 2 === 0 ? 0x8c877c : 0x74766d).offsetHSL(0, 0, (rng() - 0.5) * 0.08);
    pebbleInst.setColorAt(idx, colorTmp);
  });
  pebbleInst.instanceMatrix.needsUpdate = true;
  if (pebbleInst.instanceColor) pebbleInst.instanceColor.needsUpdate = true;
  pebbleInst.computeBoundingSphere();
  root.add(pebbleInst);
  decorObjects.push(pebbleInst);

  // Dispose helper geometry not directly attached to scene
  trunkColliderGeom.dispose();

  root.updateMatrixWorld(true);

  return {
    root,
    groundMesh,
    walkableMeshes,
    obstacles,
    decorObjects,
    steppableMeshes: [],
    hasExtendedGround: true,
    playableLimit: 3.95,
    maxPlannerSlopeDeg: 26,
    terrainSampler: sampleForestTerrain,
    lighting: {
      bgColor: 0xd6e5db,
      fogColor: 0xd6e5db,
      fogNear: 14,
      fogFar: 44,
      hemiSky: 0xd7ecfb,
      hemiGround: 0x5c6b4d,
      hemiIntensity: 1.15,
      keyColor: 0xfff0d4,
      keyIntensity: 2.35,
      keyPosition: [8.5, 11.5, 6.5],
      fillColor: 0xbdd7ea,
      fillIntensity: 0.52,
      fillPosition: [-6.5, 5.8, -5.2],
      exposure: 1.04,
      shadowBounds: 5.2,
      envMap: envResult?.texture || null,
      envTarget: envResult?.target || null,
    },
  };
}
