import * as T from 'three';
import {
  mulberry32,
  createSandTextures,
  createDriftwoodTexture,
  createRockTextures,
  createStylizedRockGeometry,
  createOutdoorSkyDome,
  createOutdoorEnvironmentMap,
} from '../core/scene-kit.js';
import { makeBox3FromCollider } from '../core/colliders.js';

export const WATER_LEVEL = -0.34;

function smoothstep(edge0, edge1, x) {
  const t = Math.max(0, Math.min(1, (x - edge0) / (edge1 - edge0)));
  return t * t * (3 - 2 * t);
}

// Gently curving coastal shoreline along the seaward (-Z) side
export function shorelineZ(x) {
  return -3.38 + 0.42 * Math.sin(x * 0.34 + 0.45) - 0.14 * Math.cos(x * 0.18);
}

// Smooth winding coastal trail passing cleanly through (0,0) and skirting the coastal bluff
const TRAIL_CONTROL_POINTS = [
  [-2.65, 3.45],
  [-1.25, 2.02],
  [0.0, 0.0],
  [1.08, -1.32],
  [2.32, -1.82],
  [0.52, -2.22],
  [-1.58, -2.14],
  [-2.58, -0.78],
  [-1.98, 0.92],
];

const TRAIL_SEGMENTS = (() => {
  const curve = new T.CatmullRomCurve3(
    TRAIL_CONTROL_POINTS.map(([x, z]) => new T.Vector3(x, 0, z)),
    false,
    'catmullrom',
    0.5,
  );
  const pts = curve.getPoints(48);
  const segs = [];
  for (let i = 0; i < pts.length - 1; i++) {
    segs.push([[pts[i].x, pts[i].z], [pts[i + 1].x, pts[i + 1].z]]);
  }
  return segs;
})();

function distToSegment2D(px, pz, ax, az, bx, bz) {
  const abx = bx - ax;
  const abz = bz - az;
  const lenSq = abx * abx + abz * abz;
  const t = lenSq > 1e-8 ? Math.max(0, Math.min(1, ((px - ax) * abx + (pz - az) * abz) / lenSq)) : 0;
  return Math.hypot(px - (ax + abx * t), pz - (az + abz * t));
}

export function distanceToDuneTrail(x, z) {
  let minD = Infinity;
  for (let i = 0; i < TRAIL_SEGMENTS.length; i++) {
    const [a, b] = TRAIL_SEGMENTS[i];
    const d = distToSegment2D(x, z, a[0], a[1], b[0], b[1]);
    if (d < minD) minD = d;
  }
  return minD;
}

export function sampleDuneHeight(x, z) {
  const r = Math.hypot(x, z);
  const trailD = distanceToDuneTrail(x, z);
  const shoreZ = shorelineZ(x);
  const shoreDist = z - shoreZ;

  // Gentle origin settle factor (smooth radial Gaussian zero at (0,0) -> height === 0)
  const originFactor = 1 - Math.exp(-(r * r) / 2.45);
  const trailAtten = 0.38 + 0.62 * smoothstep(0.45, 3.15, trailD);
  const shoreFade = smoothstep(0.45, 2.45, shoreDist);
  const innerFade = 1 - smoothstep(5.4, 13.0, r) * 0.55;

  // Smooth foreshore ramp descending gently toward WATER_LEVEL at shoreDist === 0 and seabed beyond
  const beachDrop =
    WATER_LEVEL * (1 - smoothstep(0.0, 2.65, shoreDist)) -
    0.58 * (1 - smoothstep(-3.6, 0.0, shoreDist));

  // Broad rolling coastal swell (trail runs smoothly across it within 0-11 deg)
  const broadSwell =
    (0.095 * Math.sin(z * 0.38) +
      0.058 * (Math.sin(x * 0.34 + 0.32) - Math.sin(0.32)) +
      0.036 * (Math.cos(0.40 * x - 0.32 * z) - 1)) *
    originFactor *
    shoreFade *
    innerFade;

  // Wind-sculpted sandy dunes (smooth broad rolling faces 12-20 deg, challenging outer shoulders 20-23.5 deg)
  const duneCrests =
    0.24 * Math.exp(-((x - 2.78) ** 2 / 3.65 + (z - 1.42) ** 2 / 3.25)) +
    0.29 * Math.exp(-((x + 2.32) ** 2 / 3.25 + (z - 0.58) ** 2 / 2.85)) +
    0.30 * Math.exp(-((x - 0.18) ** 2 / 3.65 + (z - 3.05) ** 2 / 3.15)) +
    0.53 * Math.exp(-((x - 3.52) ** 2 / 2.45 + (z - 2.68) ** 2 / 2.35)) +
    0.39 * Math.exp(-((x + 3.48) ** 2 / 2.85 + (z - 2.35) ** 2 / 2.65)) -
    0.13 * Math.exp(-((x + 1.05) ** 2 / 2.85 + (z + 1.24) ** 2 / 2.55));

  const duneUndulation =
    0.056 * Math.sin(x * 0.52 + z * 0.38) * Math.cos(x * 0.30 - z * 0.44);

  const secondaryDunes =
    (duneCrests + duneUndulation) * trailAtten * originFactor * shoreFade * innerFade;

  // Subtle compacted-trail trough & windward dune verge lip
  const trailVerge = 0.010 * smoothstep(0.48, 1.15, trailD) * originFactor * shoreFade;

  // Encircling outer coastal dune ridges on landward flanks only (never rising in the ocean)
  const landMask = smoothstep(0.9, 3.4, shoreDist);
  const outerBlend = smoothstep(5.4, 12.8, r) * landMask;
  const outerDunes =
    1.55 +
    0.85 * Math.sin(x * 0.16 + z * 0.12) +
    0.68 * Math.cos(x * 0.13 - z * 0.19) +
    0.34 * Math.sin(x * 0.30 - z * 0.25);

  return beachDrop + broadSwell + secondaryDunes + trailVerge + outerBlend * outerDunes;
}

export function sampleDuneTerrain(x, z) {
  const eps = 0.02;
  const h = sampleDuneHeight(x, z);
  const hx = sampleDuneHeight(x + eps, z) - sampleDuneHeight(x - eps, z);
  const hz = sampleDuneHeight(x, z + eps) - sampleDuneHeight(x, z - eps);
  const dx = hx / (2 * eps);
  const dz = hz / (2 * eps);
  const invLen = 1 / Math.hypot(dx, 1, dz);
  const nx = -dx * invLen;
  const ny = invLen;
  const nz = -dz * invLen;
  const slopeRad = Math.acos(Math.max(-1, Math.min(1, ny)));
  const slopeDeg = (slopeRad * 180) / Math.PI;

  const shoreDist = z - shorelineZ(x);
  const isWater = shoreDist <= 0.18 || h <= WATER_LEVEL + 0.045;

  return {
    hit: true,
    height: h,
    normal: { x: nx, y: ny, z: nz },
    slopeRad,
    slopeDeg,
    isWater,
    walkable: !isWater && slopeDeg <= 27,
    surfaceName: isWater ? 'Ocean' : 'Ground',
  };
}

function mapGridCoord(u) {
  return 4.6 * u + 23.4 * Math.sign(u) * Math.abs(u) ** 3;
}

function buildDuneTerrainMesh(sandMat) {
  const seg = 176;
  const cols = seg + 1;
  const vertCount = cols * cols;
  const positions = new Float32Array(vertCount * 3);
  const uvs = new Float32Array(vertCount * 2);
  const colors = new Float32Array(vertCount * 3);

  const cTrailPacked = new T.Color(0xc2a476);
  const cTrailHighlight = new T.Color(0xcfb488);
  const cDrySandA = new T.Color(0xebd9b2);
  const cDrySandB = new T.Color(0xf4e7c8);
  const cDuneHollow = new T.Color(0xbaa074);
  const cVergeSand = new T.Color(0xb99d72);
  const cWetSand = new T.Color(0x887456);
  const cSeabedSand = new T.Color(0x646050);
  const tmpCol = new T.Color();

  for (let iz = 0; iz <= seg; iz++) {
    const vz = (iz / seg) * 2 - 1;
    const z = mapGridCoord(vz);
    for (let ix = 0; ix <= seg; ix++) {
      const ux = (ix / seg) * 2 - 1;
      const x = mapGridCoord(ux);
      const idx = iz * cols + ix;

      const s = sampleDuneTerrain(x, z);
      const h = s.height;
      positions[idx * 3 + 0] = x;
      positions[idx * 3 + 1] = h;
      positions[idx * 3 + 2] = z;

      uvs[idx * 2 + 0] = (x + 28) / 56;
      uvs[idx * 2 + 1] = (z + 28) / 56;

      const trailD = distanceToDuneTrail(x, z);
      const shoreDist = z - shorelineZ(x);
      const n1 = 0.5 + 0.5 * Math.sin(x * 1.22 + z * 0.88);
      const n2 = 0.5 + 0.5 * Math.cos(x * 0.54 - z * 0.72);
      const jitter = (n1 - 0.5) * 0.12;

      const vergeT = smoothstep(0.42 + jitter, 0.78 + jitter * 0.5, trailD);
      const offTrailT = smoothstep(0.68, 1.22, trailD);

      // Base packed sandy trail -> verge -> sunlit dune faces
      tmpCol.copy(cTrailPacked).lerp(cTrailHighlight, n1 * 0.45);
      tmpCol.lerp(cVergeSand, vergeT * 0.65);

      const duneTone = cDrySandA.clone().lerp(cDrySandB, n2 * 0.72 + smoothstep(0.05, 0.35, h) * 0.28);
      const hollowT = smoothstep(11, 22, s.slopeDeg) * 0.35 + (1 - smoothstep(-0.08, 0.12, h)) * 0.35;
      duneTone.lerp(cDuneHollow, Math.min(0.55, hollowT));
      tmpCol.lerp(duneTone, offTrailT);

      // Damp wet shoreline band & underwater seabed darkening
      const wetT = 1 - smoothstep(0.02, 0.78, shoreDist);
      tmpCol.lerp(cWetSand, wetT * 0.88);
      if (shoreDist < 0) {
        const deepT = smoothstep(0, -1.6, shoreDist);
        tmpCol.lerp(cSeabedSand, deepT * 0.78);
      }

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

  const ground = new T.Mesh(geom, sandMat);
  ground.name = 'Ground';
  ground.receiveShadow = true;
  ground.castShadow = false;
  return ground;
}

function buildOceanSystem() {
  // 1. Ocean Surface Plane extending seaward (-Z) with depth-tinted vertex colors & gentle swell waves
  const segX = 72;
  const segZ = 56;
  const cols = segX + 1;
  const positions = new Float32Array((segX + 1) * (segZ + 1) * 3);
  const colors = new Float32Array((segX + 1) * (segZ + 1) * 3);
  const uvs = new Float32Array((segX + 1) * (segZ + 1) * 2);

  const cShallow = new T.Color(0x63b9c2);
  const cMidSea = new T.Color(0x3a8ea6);
  const cDeepSea = new T.Color(0x215c7e);
  const tmpCol = new T.Color();

  const xMin = -54;
  const xMax = 54;
  const zNear = -2.45; // Extends slightly landward under beach sand so no gap occurs at cove bends
  const zFar = -56;

  for (let iz = 0; iz <= segZ; iz++) {
    const vz = iz / segZ;
    // Denser near shoreline, stretching cleanly out toward horizon
    const z = zNear + (zFar - zNear) * Math.pow(vz, 1.35);
    for (let ix = 0; ix <= segX; ix++) {
      const ux = ix / segX;
      const x = xMin + (xMax - xMin) * ux;
      const idx = iz * cols + ix;

      const shoreDist = shorelineZ(x) - z;
      const wave =
        shoreDist > 0
          ? 0.014 * Math.sin(z * 1.9 + x * 0.28) + 0.007 * Math.cos(x * 0.65 - z * 1.1)
          : 0;
      positions[idx * 3 + 0] = x;
      positions[idx * 3 + 1] = WATER_LEVEL + wave;
      positions[idx * 3 + 2] = z;

      uvs[idx * 2 + 0] = ux * 16;
      uvs[idx * 2 + 1] = vz * 12;

      const midT = smoothstep(0.4, 7.5, Math.max(0, shoreDist));
      const deepT = smoothstep(6.0, 26.0, Math.max(0, shoreDist));
      tmpCol.copy(cShallow).lerp(cMidSea, midT).lerp(cDeepSea, deepT);
      colors[idx * 3 + 0] = tmpCol.r;
      colors[idx * 3 + 1] = tmpCol.g;
      colors[idx * 3 + 2] = tmpCol.b;
    }
  }

  const indices = new Uint32Array(segX * segZ * 6);
  let ptr = 0;
  for (let iz = 0; iz < segZ; iz++) {
    for (let ix = 0; ix < segX; ix++) {
      const a = iz * cols + ix;
      const b = a + 1;
      const c = a + cols;
      const d = c + 1;
      indices[ptr++] = a;
      indices[ptr++] = b;
      indices[ptr++] = c;
      indices[ptr++] = b;
      indices[ptr++] = d;
      indices[ptr++] = c;
    }
  }

  const oceanGeom = new T.BufferGeometry();
  oceanGeom.setAttribute('position', new T.BufferAttribute(positions, 3));
  oceanGeom.setAttribute('uv', new T.BufferAttribute(uvs, 2));
  oceanGeom.setAttribute('color', new T.BufferAttribute(colors, 3));
  oceanGeom.setIndex(new T.BufferAttribute(indices, 1));
  oceanGeom.computeVertexNormals();

  const oceanMat = new T.MeshStandardMaterial({
    vertexColors: true,
    roughness: 0.16,
    metalness: 0.08,
    transparent: true,
    opacity: 0.88,
    envMapIntensity: 1.15,
  });
  const oceanMesh = new T.Mesh(oceanGeom, oceanMat);
  oceanMesh.name = 'Decor_OceanSurface';
  oceanMesh.receiveShadow = true;
  oceanMesh.castShadow = false;

  // 2. Sculpted Shoreline Surf Foam Ribbon following shorelineZ(x)
  const foamSegs = 96;
  const fPos = new Float32Array((foamSegs + 1) * 2 * 3);
  const fCol = new Float32Array((foamSegs + 1) * 2 * 3);
  const fIdx = new Uint16Array(foamSegs * 6);
  const cFoam = new T.Color(0xf4fafc);
  const cFoamAqua = new T.Color(0xbce4ea);

  for (let i = 0; i <= foamSegs; i++) {
    const u = i / foamSegs;
    const x = -28 + 56 * u;
    const sz = shorelineZ(x);
    const width = 0.24 + 0.09 * Math.sin(x * 1.45) + 0.05 * Math.cos(x * 3.1);

    // Landward edge slightly above water level, seaward edge dipping cleanly into surf
    fPos[i * 6 + 0] = x;
    fPos[i * 6 + 1] = WATER_LEVEL + 0.016;
    fPos[i * 6 + 2] = sz + width * 0.28;

    fPos[i * 6 + 3] = x;
    fPos[i * 6 + 4] = WATER_LEVEL + 0.008;
    fPos[i * 6 + 5] = sz - width * 0.72;

    fCol[i * 6 + 0] = cFoam.r;
    fCol[i * 6 + 1] = cFoam.g;
    fCol[i * 6 + 2] = cFoam.b;

    fCol[i * 6 + 3] = cFoamAqua.r;
    fCol[i * 6 + 4] = cFoamAqua.g;
    fCol[i * 6 + 5] = cFoamAqua.b;
  }

  let fp = 0;
  for (let i = 0; i < foamSegs; i++) {
    const a = i * 2;
    const b = a + 1;
    const c = a + 2;
    const d = a + 3;
    fIdx[fp++] = a;
    fIdx[fp++] = b;
    fIdx[fp++] = c;
    fIdx[fp++] = b;
    fIdx[fp++] = d;
    fIdx[fp++] = c;
  }

  const foamGeom = new T.BufferGeometry();
  foamGeom.setAttribute('position', new T.BufferAttribute(fPos, 3));
  foamGeom.setAttribute('color', new T.BufferAttribute(fCol, 3));
  foamGeom.setIndex(new T.BufferAttribute(fIdx, 1));
  foamGeom.computeVertexNormals();

  const foamMat = new T.MeshStandardMaterial({
    vertexColors: true,
    roughness: 0.55,
    metalness: 0.0,
    transparent: true,
    opacity: 0.70,
    depthWrite: false,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  });
  const foamMesh = new T.Mesh(foamGeom, foamMat);
  foamMesh.name = 'Decor_ShorelineFoam';

  return { oceanMesh, foamMesh };
}

function createDuneGrassGeometry() {
  const bladeCount = 6;
  const positions = [];
  const normals = [];
  const uvs = [];
  const indices = [];

  for (let b = 0; b < bladeCount; b++) {
    const angle = (b / bladeCount) * Math.PI * 2 + (b % 2) * 0.24;
    const cos = Math.cos(angle);
    const sin = Math.sin(angle);
    const radialOffset = 0.018 + (b % 2) * 0.016;
    // Slight prevailing coastal breeze lean toward +X / +Z
    const windBiasX = 0.045;
    const windBiasZ = 0.032;
    const lean = 0.09 + (b % 3) * 0.03;
    const h = 0.22 + (b % 3) * 0.048;
    const halfW = 0.015;

    const bx = cos * radialOffset;
    const bz = sin * radialOffset;
    const px = -sin * halfW;
    const pz = cos * halfW;
    const mx = bx + cos * lean * 0.42 + windBiasX * 0.45;
    const mz = bz + sin * lean * 0.42 + windBiasZ * 0.45;
    const tx = bx + cos * lean + windBiasX;
    const tz = bz + sin * lean + windBiasZ;

    const base = b * 5;
    positions.push(
      bx - px, 0, bz - pz,
      bx + px, 0, bz + pz,
      mx - px * 0.58, h * 0.56, mz - pz * 0.58,
      mx + px * 0.58, h * 0.56, mz + pz * 0.58,
      tx, h, tz,
    );
    for (let k = 0; k < 5; k++) {
      normals.push(cos * 0.22, 0.95, sin * 0.22);
    }
    uvs.push(0, 0, 1, 0, 0.15, 0.55, 0.85, 0.55, 0.5, 1);
    indices.push(
      base + 0, base + 1, base + 2,
      base + 1, base + 3, base + 2,
      base + 2, base + 3, base + 4,
    );
  }

  const geom = new T.BufferGeometry();
  geom.setAttribute('position', new T.Float32BufferAttribute(positions, 3));
  geom.setAttribute('normal', new T.Float32BufferAttribute(normals, 3));
  geom.setAttribute('uv', new T.Float32BufferAttribute(uvs, 2));
  geom.setIndex(indices);
  geom.computeVertexNormals();
  return geom;
}

function buildDriftwoodGroup(name, { length = 1.15, radius = 0.11, woodMat, seed = 101 }) {
  const rng = mulberry32(seed);
  const group = new T.Group();
  group.name = name;

  const mainTrunk = new T.Mesh(new T.CylinderGeometry(radius * 0.72, radius * 1.05, length, 10), woodMat);
  mainTrunk.rotation.z = Math.PI / 2;
  mainTrunk.castShadow = true;
  mainTrunk.receiveShadow = true;
  group.add(mainTrunk);

  // Forked bleached branch stub
  const forkA = new T.Mesh(new T.CylinderGeometry(radius * 0.24, radius * 0.54, length * 0.36, 7), woodMat);
  forkA.position.set(length * 0.22, radius * 0.58, 0.05);
  forkA.rotation.set(0.32, 0.2, -0.78);
  forkA.castShadow = true;
  forkA.receiveShadow = true;
  group.add(forkA);

  // Tapered root-knuckle end on opposite side
  const forkB = new T.Mesh(new T.CylinderGeometry(radius * 0.18, radius * 0.45, length * 0.28, 7), woodMat);
  forkB.position.set(-length * 0.34, radius * 0.36, -0.05);
  forkB.rotation.set(-0.42, -0.25, 0.88 + (rng() - 0.5) * 0.18);
  forkB.castShadow = true;
  forkB.receiveShadow = true;
  group.add(forkB);

  return group;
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

export function buildCoastalDune({ renderer } = {}) {
  const rng = mulberry32(202609);
  const maxAnisotropy = renderer?.capabilities?.getMaxAnisotropy?.() ?? 4;

  const root = new T.Group();
  root.name = 'env-sandy-beach';

  const walkableMeshes = [];
  const obstacles = [];
  const decorObjects = [];
  const waterMeshes = [];

  // 1. Coastal Sky Dome & Outdoor Environment Map
  const sunDir = new T.Vector3(0.58, 0.62, 0.46).normalize();
  const skyDome = createOutdoorSkyDome({
    zenithColor: 0x5c9ed8,
    horizonColor: 0xdcebf2,
    groundColor: 0xc2b294,
    sunColor: 0xfff3d8,
    sunDir,
    radius: 62,
  });
  root.add(skyDome);
  decorObjects.push(skyDome);

  const envResult = createOutdoorEnvironmentMap(renderer, {
    skyColor: 0xcbe4f7,
    groundColor: 0xa69474,
    sunColor: 0xfff2d6,
  });

  // 2. Continuous Coastal Sand Terrain Mesh (wind-rippled PBR + vertex color sand gradients)
  const sandTex = createSandTextures(maxAnisotropy);
  const sandMat = new T.MeshStandardMaterial({
    map: sandTex.map,
    roughnessMap: sandTex.roughnessMap,
    bumpMap: sandTex.bumpMap,
    bumpScale: 0.024,
    vertexColors: true,
    roughness: 0.90,
    metalness: 0.0,
  });

  const groundMesh = buildDuneTerrainMesh(sandMat);
  root.add(groundMesh);
  walkableMeshes.push(groundMesh);

  // 3. Separated Ocean Surface & Shoreline Surf Foam (Decor_ only, non-walkable)
  const { oceanMesh, foamMesh } = buildOceanSystem();
  root.add(oceanMesh, foamMesh);
  decorObjects.push(oceanMesh, foamMesh);
  waterMeshes.push(oceanMesh);

  // 4. Shared Coastal Materials (Sandstone/Granite Rocks, Weathered Driftwood)
  const rockTex = createRockTextures(maxAnisotropy);
  const coastalRockMat = new T.MeshStandardMaterial({
    map: rockTex.map,
    roughnessMap: rockTex.roughnessMap,
    bumpMap: rockTex.bumpMap,
    bumpScale: 0.015,
    color: 0xb5ab98,
    roughness: 0.87,
    metalness: 0.02,
  });

  const driftwoodTex = createDriftwoodTexture(maxAnisotropy);
  const driftwoodMat = new T.MeshStandardMaterial({
    map: driftwoodTex.map,
    bumpMap: driftwoodTex.bumpMap,
    bumpScale: 0.012,
    color: 0xd2c7b7,
    roughness: 0.90,
    metalness: 0.0,
  });

  // 5. Category A Obstacles: Coastal Rock Clusters (sphere colliders) & Large Driftwood (capsule colliders)
  const coastalRockSpecs = [
    { name: 'Obstacle_CoastalRock_EastDune', x: 1.36, z: 0.34, r: 0.33, sat: [[0.30, -0.14, 0.15], [-0.24, 0.18, 0.12]] },
    { name: 'Obstacle_CoastalRock_WestHollow', x: -1.14, z: -0.58, r: 0.31, sat: [[-0.28, -0.15, 0.14]] },
    { name: 'Obstacle_CoastalRock_NorthCove', x: -0.44, z: -1.66, r: 0.29, sat: [[0.26, 0.12, 0.13]] },
    { name: 'Obstacle_CoastalRock_SouthRidge', x: 0.66, z: 1.66, r: 0.34, sat: [[-0.28, 0.18, 0.15]] },
    { name: 'Obstacle_CoastalRock_FarEast', x: 2.74, z: -0.62, r: 0.36, sat: [[-0.31, -0.16, 0.16], [0.24, 0.22, 0.13]] },
  ];

  coastalRockSpecs.forEach((rs, idx) => {
    const cluster = new T.Group();
    cluster.name = rs.name;

    const groundY = sampleDuneHeight(rs.x, rs.z);
    const mainGeom = createStylizedRockGeometry(4100 + idx * 41, { radius: rs.r, detail: 2, squashY: 0.72 });
    const mainRock = new T.Mesh(mainGeom, coastalRockMat);
    const cyLocal = rs.r * 0.42;
    mainRock.position.set(0, cyLocal, 0);
    mainRock.rotation.y = rng() * Math.PI * 2;
    mainRock.castShadow = true;
    mainRock.receiveShadow = true;
    cluster.add(mainRock);

    rs.sat.forEach(([ox, oz, sr], sIdx) => {
      const satGeom = createStylizedRockGeometry(4400 + idx * 59 + sIdx * 13, {
        radius: sr,
        detail: 1,
        squashY: 0.68,
      });
      const satMesh = new T.Mesh(satGeom, coastalRockMat);
      const localDy = sampleDuneHeight(rs.x + ox, rs.z + oz) - groundY;
      satMesh.position.set(ox, localDy + sr * 0.38, oz);
      satMesh.rotation.y = rng() * Math.PI * 2;
      satMesh.castShadow = true;
      satMesh.receiveShadow = true;
      cluster.add(satMesh);
    });

    cluster.position.set(rs.x, groundY, rs.z);
    root.add(cluster);

    obstacles.push(
      makeObstacleRecord(
        rs.name,
        cluster,
        {
          type: 'sphere',
          x: rs.x,
          y: groundY + cyLocal,
          z: rs.z,
          radius: rs.r * 0.94,
        },
        false,
      ),
    );
  });

  const largeDriftwoodSpecs = [
    { name: 'Obstacle_Driftwood_NorthEast', x: 1.82, z: -0.84, ry: -0.52, len: 1.12, r: 0.105 },
    { name: 'Obstacle_Driftwood_SouthWest', x: -1.62, z: 2.06, ry: 0.64, len: 1.18, r: 0.11 },
  ];

  largeDriftwoodSpecs.forEach((ds, idx) => {
    const logObj = buildDriftwoodGroup(ds.name, {
      length: ds.len,
      radius: ds.r,
      woodMat: driftwoodMat,
      seed: 5100 + idx * 31,
    });
    const baseH = sampleDuneHeight(ds.x, ds.z);
    const cy = baseH + ds.r * 0.64;
    const axX = Math.cos(ds.ry);
    const axZ = -Math.sin(ds.ry);
    const halfLen = ds.len * 0.44;
    const hA = sampleDuneHeight(ds.x - axX * halfLen, ds.z - axZ * halfLen);
    const hB = sampleDuneHeight(ds.x + axX * halfLen, ds.z + axZ * halfLen);
    const tiltZ = Math.atan2(hB - hA, halfLen * 2);

    logObj.position.set(ds.x, cy, ds.z);
    logObj.rotation.y = ds.ry;
    logObj.rotation.z = tiltZ;
    root.add(logObj);

    obstacles.push(
      makeObstacleRecord(
        ds.name,
        logObj,
        {
          type: 'capsule',
          ax: ds.x - axX * halfLen,
          ay: hA + ds.r * 0.64,
          az: ds.z - axZ * halfLen,
          bx: ds.x + axX * halfLen,
          by: hB + ds.r * 0.64,
          bz: ds.z + axZ * halfLen,
          radius: ds.r * 1.04,
        },
        false,
      ),
    );
  });

  // 6. Category C Decor: Small Shoreline Driftwood, Coastal Dune Grass, Shrubs, Pebbles
  const smallDriftwoodSpecs = [
    { name: 'Decor_SmallDriftwood_1', x: -1.25, z: -2.88, ry: 0.32, len: 0.52, r: 0.036 },
    { name: 'Decor_SmallDriftwood_2', x: 1.48, z: -2.62, ry: -0.46, len: 0.48, r: 0.034 },
    { name: 'Decor_SmallDriftwood_3', x: -2.95, z: 0.45, ry: 1.15, len: 0.58, r: 0.040 },
    { name: 'Decor_SmallDriftwood_4', x: 2.35, z: 2.48, ry: -0.82, len: 0.55, r: 0.038 },
  ];
  smallDriftwoodSpecs.forEach((sd, idx) => {
    const stick = buildDriftwoodGroup(sd.name, {
      length: sd.len,
      radius: sd.r,
      woodMat: driftwoodMat,
      seed: 6100 + idx * 17,
    });
    const gy = sampleDuneHeight(sd.x, sd.z);
    stick.position.set(sd.x, gy + sd.r * 0.52, sd.z);
    stick.rotation.y = sd.ry;
    root.add(stick);
    decorObjects.push(stick);
  });

  const dummy = new T.Object3D();
  const colorTmp = new T.Color();

  // Coastal Marram / Dune Grass Clusters (InstancedMesh, off-trail & above foreshore)
  const grassCoords = [];
  for (let i = 0; i < 520; i++) {
    const gx = (rng() - 0.5) * 18.0;
    const gz = -2.4 + rng() * 11.4;
    const trailD = distanceToDuneTrail(gx, gz);
    const shoreDist = gz - shorelineZ(gx);
    if (trailD < 0.68 || shoreDist < 0.92) continue;
    if (coastalRockSpecs.some((r) => Math.hypot(gx - r.x, gz - r.z) < r.r + 0.16)) continue;
    grassCoords.push({ x: gx, z: gz, s: 0.72 + rng() * 0.68 });
  }
  if (grassCoords.length > 0) {
    const duneGrassGeom = createDuneGrassGeometry();
    const duneGrassMat = new T.MeshStandardMaterial({
      color: 0xffffff,
      roughness: 0.85,
      metalness: 0.0,
      side: T.DoubleSide,
    });
    const duneGrassInst = new T.InstancedMesh(duneGrassGeom, duneGrassMat, grassCoords.length);
    duneGrassInst.name = 'Decor_DuneGrass';
    duneGrassInst.castShadow = true;
    duneGrassInst.receiveShadow = true;
    const grassPalette = [0x6f874c, 0x839356, 0x979a63, 0x5d7644];
    grassCoords.forEach((gc, idx) => {
      const gy = sampleDuneHeight(gc.x, gc.z);
      dummy.position.set(gc.x, gy - 0.008, gc.z);
      dummy.rotation.set(0, rng() * Math.PI * 2, 0);
      dummy.scale.setScalar(gc.s);
      dummy.updateMatrix();
      duneGrassInst.setMatrixAt(idx, dummy.matrix);

      colorTmp.setHex(grassPalette[idx % grassPalette.length]);
      colorTmp.offsetHSL((rng() - 0.5) * 0.025, (rng() - 0.5) * 0.06, (rng() - 0.5) * 0.06);
      duneGrassInst.setColorAt(idx, colorTmp);
    });
    duneGrassInst.instanceMatrix.needsUpdate = true;
    if (duneGrassInst.instanceColor) duneGrassInst.instanceColor.needsUpdate = true;
    duneGrassInst.computeBoundingSphere();
    root.add(duneGrassInst);
    decorObjects.push(duneGrassInst);
  }

  // Low Coastal Sage / Dune Shrubs along dune ridges and flanks (multi-lobe organic clusters, Decor_ only)
  const shrubCoords = [];
  for (let i = 0; i < 64; i++) {
    const sx = (rng() - 0.5) * 16.5;
    const sz = -1.7 + rng() * 10.5;
    const trailD = distanceToDuneTrail(sx, sz);
    const shoreDist = sz - shorelineZ(sx);
    if (trailD < 1.45 || shoreDist < 1.45) continue;
    if (coastalRockSpecs.some((r) => Math.hypot(sx - r.x, sz - r.z) < r.r + 0.38)) continue;
    shrubCoords.push({ x: sx, z: sz, s: 0.13 + rng() * 0.12, yaw: rng() * Math.PI * 2 });
  }
  if (shrubCoords.length > 0) {
    const shrubGeom = createStylizedRockGeometry(7319, { radius: 1.0, detail: 1, squashY: 0.72 });
    const shrubMat = new T.MeshStandardMaterial({ color: 0xffffff, roughness: 0.92, metalness: 0.0 });
    const shrubLobes = [
      [0.0, 0.34, 0.0, 1.0],
      [-0.68, 0.24, 0.28, 0.72],
      [0.64, 0.26, -0.24, 0.68],
      [0.12, 0.22, 0.62, 0.62],
    ];
    const shrubInst = new T.InstancedMesh(shrubGeom, shrubMat, shrubCoords.length * shrubLobes.length);
    shrubInst.name = 'Decor_CoastalShrubs';
    shrubInst.castShadow = true;
    shrubInst.receiveShadow = true;
    const shrubPalette = [0x5d7149, 0x6c7f54, 0x506341, 0x7c8a5e];
    let lobeIdx = 0;
    shrubCoords.forEach((sc, idx) => {
      const cosY = Math.cos(sc.yaw);
      const sinY = Math.sin(sc.yaw);
      const baseY = sampleDuneHeight(sc.x, sc.z);
      for (let li = 0; li < shrubLobes.length; li++) {
        const [ox, oy, oz, lr] = shrubLobes[li];
        const rx = (ox * cosY - oz * sinY) * sc.s;
        const rz = (ox * sinY + oz * cosY) * sc.s;
        const gy = sampleDuneHeight(sc.x + rx, sc.z + rz);
        const rad = sc.s * lr;
        dummy.position.set(sc.x + rx, Math.min(baseY, gy) + oy * sc.s, sc.z + rz);
        dummy.rotation.set((rng() - 0.5) * 0.22, sc.yaw + li * 1.1, (rng() - 0.5) * 0.22);
        dummy.scale.set(rad * 1.18, rad * 0.82, rad * 1.05);
        dummy.updateMatrix();
        shrubInst.setMatrixAt(lobeIdx, dummy.matrix);

        colorTmp.setHex(shrubPalette[(idx + li) % shrubPalette.length]);
        colorTmp.offsetHSL((rng() - 0.5) * 0.02, 0, (rng() - 0.5) * 0.06);
        shrubInst.setColorAt(lobeIdx, colorTmp);
        lobeIdx++;
      }
    });
    shrubInst.instanceMatrix.needsUpdate = true;
    if (shrubInst.instanceColor) shrubInst.instanceColor.needsUpdate = true;
    shrubInst.computeBoundingSphere();
    root.add(shrubInst);
    decorObjects.push(shrubInst);
  }

  // Smooth Beach Pebbles & Shells along shoreline and trail borders (half-buried in sand, Decor_ only)
  const pebbleCoords = [];
  for (let i = 0; i < 150; i++) {
    let px, pz;
    if (i < 95) {
      // Along wet-to-dry shoreline transition
      px = (rng() - 0.5) * 11.0;
      pz = shorelineZ(px) + 0.12 + rng() * 0.82;
    } else {
      // Flanking trail edges outside packed central path
      const seg = TRAIL_SEGMENTS[Math.floor(rng() * TRAIL_SEGMENTS.length)];
      const t = rng();
      const side = rng() > 0.5 ? 1 : -1;
      px = seg[0][0] + (seg[1][0] - seg[0][0]) * t + side * (0.58 + rng() * 0.42);
      pz = seg[0][1] + (seg[1][1] - seg[0][1]) * t + (rng() - 0.5) * 0.22;
    }
    pebbleCoords.push({ x: px, z: pz, s: 0.015 + rng() * 0.021 });
  }
  const pebbleGeom = new T.DodecahedronGeometry(1.0, 1);
  const pebbleMat = new T.MeshStandardMaterial({ color: 0xffffff, roughness: 0.88, metalness: 0.02 });
  const pebbleInst = new T.InstancedMesh(pebbleGeom, pebbleMat, pebbleCoords.length);
  pebbleInst.name = 'Decor_CoastalPebbles';
  pebbleInst.receiveShadow = true;
  const pebblePalette = [0xa7957a, 0x8e7f69, 0xbcae93, 0x796e5f];
  pebbleCoords.forEach((pc, idx) => {
    const gy = sampleDuneHeight(pc.x, pc.z);
    dummy.position.set(pc.x, gy + pc.s * 0.06, pc.z);
    dummy.rotation.set(rng() * 0.3, rng() * Math.PI * 2, rng() * 0.3);
    dummy.scale.set(pc.s * 1.25, pc.s * 0.44, pc.s * 0.96);
    dummy.updateMatrix();
    pebbleInst.setMatrixAt(idx, dummy.matrix);
    colorTmp.setHex(pebblePalette[idx % pebblePalette.length]).offsetHSL(0, 0, (rng() - 0.5) * 0.06);
    pebbleInst.setColorAt(idx, colorTmp);
  });
  pebbleInst.instanceMatrix.needsUpdate = true;
  if (pebbleInst.instanceColor) pebbleInst.instanceColor.needsUpdate = true;
  pebbleInst.computeBoundingSphere();
  root.add(pebbleInst);
  decorObjects.push(pebbleInst);

  root.updateMatrixWorld(true);

  return {
    root,
    groundMesh,
    walkableMeshes,
    obstacles,
    decorObjects,
    waterMeshes,
    steppableMeshes: [],
    hasExtendedGround: true,
    playableLimit: 3.95,
    maxPlannerSlopeDeg: 26,
    terrainSampler: sampleDuneTerrain,
    lighting: {
      bgColor: 0xdcebf2,
      fogColor: 0xdcebf2,
      fogNear: 15,
      fogFar: 48,
      hemiSky: 0xcbe5f9,
      hemiGround: 0xb39f7c,
      hemiIntensity: 1.18,
      keyColor: 0xfff3d8,
      keyIntensity: 2.45,
      keyPosition: [9.0, 12.0, 6.5],
      fillColor: 0xb7d9ef,
      fillIntensity: 0.56,
      fillPosition: [-6.5, 5.5, -6.0],
      exposure: 1.03,
      shadowBounds: 5.2,
      envMap: envResult?.texture || null,
      envTarget: envResult?.target || null,
    },
  };
}
