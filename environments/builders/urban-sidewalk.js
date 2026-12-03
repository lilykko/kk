import * as T from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import {
  buildModernBench,
  buildStreetlight,
  createAsphaltTextures,
  createBarkTexture,
  createConcreteSidewalkTextures,
  createCurbGraniteTextures,
  createFacadeTexture,
  createOutdoorEnvironmentMap,
  createOutdoorSkyDome,
  createSoilTexture,
  createTactilePavingTextures,
  createWoodSlatTexture,
  mulberry32,
} from '../core/scene-kit.js';
import { createObbCollider, makeBox3FromCollider } from '../core/colliders.js';

const SIDEWALK_Y = 0.0;
const ROAD_Y = -0.11;
const CURB_TOP_Y = 0.018;
const CURB_BOTTOM_Y = -0.115;

const ROAD_Z_MIN = -2.65;
const ROAD_Z_MAX = -0.45;
const MAIN_RAMP_TOP_Z = 0.40;
const OPP_RAMP_TOP_Z = -3.45;

const CROSSINGS = [
  { name: 'West', xFlareL: -2.30, xFlatL: -2.22, xFlatR: -0.88, xFlareR: -0.80 },
  { name: 'East', xFlareL: 1.40, xFlatL: 1.48, xFlatR: 2.82, xFlareR: 2.90 },
];

const clamp = (v, min, max) => Math.max(min, Math.min(max, v));

function getCrossingWeight(x) {
  for (const c of CROSSINGS) {
    if (x >= c.xFlatL && x <= c.xFlatR) {
      return { weight: 1, dWeightDx: 0, crossing: c.name, isFlat: true };
    }
    if (x >= c.xFlareL && x < c.xFlatL) {
      const span = c.xFlatL - c.xFlareL;
      return {
        weight: (x - c.xFlareL) / span,
        dWeightDx: 1 / span,
        crossing: c.name,
        isFlat: false,
      };
    }
    if (x > c.xFlatR && x <= c.xFlareR) {
      const span = c.xFlareR - c.xFlatR;
      return {
        weight: (c.xFlareR - x) / span,
        dWeightDx: -1 / span,
        crossing: c.name,
        isFlat: false,
      };
    }
  }
  return { weight: 0, dWeightDx: 0, crossing: null, isFlat: false };
}

/**
 * Exact analytic terrain height, normal, slope, walkability, and surface type
 * matching 1:1 with the constructed multi-elevation streetscape geometry.
 */
export function sampleSidewalkTerrain(x, z) {
  const outOfBuildingBounds = z <= -4.10 || z >= 4.45 || Math.abs(x) >= 6.5;

  // Roadway corridor (including both zebra crosswalks)
  if (z > ROAD_Z_MIN && z < ROAD_Z_MAX) {
    const inCrosswalk = CROSSINGS.some((c) => x >= c.xFlatL && x <= c.xFlatR);
    return {
      hit: true,
      height: ROAD_Y,
      normal: { x: 0, y: 1, z: 0 },
      slopeRad: 0,
      slopeDeg: 0,
      walkable: !outOfBuildingBounds,
      surfaceName: inCrosswalk ? 'Walkable_Crosswalk' : 'Walkable_Roadway',
    };
  }

  // Main sidewalk & main curb ramps (z >= ROAD_Z_MAX)
  if (z >= ROAD_Z_MAX) {
    const cw = getCrossingWeight(x);
    if (z < MAIN_RAMP_TOP_Z && cw.weight > 0) {
      const spanZ = MAIN_RAMP_TOP_Z - ROAD_Z_MAX;
      const rampFrac = clamp((MAIN_RAMP_TOP_Z - z) / spanZ, 0, 1);
      const height = SIDEWALK_Y + (ROAD_Y - SIDEWALK_Y) * rampFrac * cw.weight;
      const dhdx = (ROAD_Y - SIDEWALK_Y) * rampFrac * cw.dWeightDx;
      const dhdz = (ROAD_Y - SIDEWALK_Y) * (-1 / spanZ) * cw.weight;
      const len = Math.hypot(-dhdx, 1, -dhdz) || 1;
      const nx = -dhdx / len;
      const ny = 1 / len;
      const nz = -dhdz / len;
      const slopeRad = Math.acos(clamp(ny, -1, 1));
      const slopeDeg = (slopeRad * 180) / Math.PI;
      return {
        hit: true,
        height,
        normal: { x: nx, y: ny, z: nz },
        slopeRad,
        slopeDeg,
        walkable: !outOfBuildingBounds && slopeDeg <= 38,
        surfaceName: `Walkable_MainRamp_${cw.crossing}`,
      };
    }

    return {
      hit: true,
      height: SIDEWALK_Y,
      normal: { x: 0, y: 1, z: 0 },
      slopeRad: 0,
      slopeDeg: 0,
      walkable: !outOfBuildingBounds,
      surfaceName: outOfBuildingBounds ? 'BuildingFootprint' : 'Walkable_MainSidewalk',
    };
  }

  // Opposite sidewalk & opposite curb ramps (z <= ROAD_Z_MIN)
  const cw = getCrossingWeight(x);
  if (z > OPP_RAMP_TOP_Z && cw.weight > 0) {
    const spanZ = ROAD_Z_MIN - OPP_RAMP_TOP_Z;
    const rampFrac = clamp((z - OPP_RAMP_TOP_Z) / spanZ, 0, 1);
    const height = SIDEWALK_Y + (ROAD_Y - SIDEWALK_Y) * rampFrac * cw.weight;
    const dhdx = (ROAD_Y - SIDEWALK_Y) * rampFrac * cw.dWeightDx;
    const dhdz = (ROAD_Y - SIDEWALK_Y) * (1 / spanZ) * cw.weight;
    const len = Math.hypot(-dhdx, 1, -dhdz) || 1;
    const nx = -dhdx / len;
    const ny = 1 / len;
    const nz = -dhdz / len;
    const slopeRad = Math.acos(clamp(ny, -1, 1));
    const slopeDeg = (slopeRad * 180) / Math.PI;
    return {
      hit: true,
      height,
      normal: { x: nx, y: ny, z: nz },
      slopeRad,
      slopeDeg,
      walkable: !outOfBuildingBounds && slopeDeg <= 38,
      surfaceName: `Walkable_OppRamp_${cw.crossing}`,
    };
  }

  return {
    hit: true,
    height: SIDEWALK_Y,
    normal: { x: 0, y: 1, z: 0 },
    slopeRad: 0,
    slopeDeg: 0,
    walkable: !outOfBuildingBounds,
    surfaceName: outOfBuildingBounds ? 'BuildingFootprint' : 'Walkable_OppSidewalk',
  };
}

function buildSidewalkGridSurfaceGeometry({
  xSegments,
  zSegments,
  heightFn,
  uvScale = 0.5,
  colorFn = null,
}) {
  const positions = [];
  const uvs = [];
  const colors = [];
  const indices = [];
  let vertCursor = 0;

  for (const [x0, x1, nxSteps] of xSegments) {
    for (const [z0, z1, nzSteps] of zSegments) {
      const base = vertCursor;
      const cols = nxSteps + 1;
      for (let iz = 0; iz <= nzSteps; iz++) {
        const tz = iz / nzSteps;
        const z = z0 + (z1 - z0) * tz;
        for (let ix = 0; ix <= nxSteps; ix++) {
          const tx = ix / nxSteps;
          const x = x0 + (x1 - x0) * tx;
          const y = heightFn(x, z);
          positions.push(x, y, z);
          uvs.push(x * uvScale, z * uvScale);
          if (colorFn) {
            const c = colorFn(x, z, y);
            colors.push(c[0], c[1], c[2]);
          } else {
            colors.push(1, 1, 1);
          }
          vertCursor++;
        }
      }
      for (let iz = 0; iz < nzSteps; iz++) {
        for (let ix = 0; ix < nxSteps; ix++) {
          const a = base + iz * cols + ix;
          const b = a + 1;
          const c = a + cols;
          const d = c + 1;
          // z increases South (+Z): winding (a, c, b), (b, c, d) yields +Y normal
          indices.push(a, c, b, b, c, d);
        }
      }
    }
  }

  const geom = new T.BufferGeometry();
  geom.setAttribute('position', new T.Float32BufferAttribute(positions, 3));
  geom.setAttribute('uv', new T.Float32BufferAttribute(uvs, 2));
  geom.setAttribute('color', new T.Float32BufferAttribute(colors, 3));
  geom.setIndex(indices);
  geom.computeVertexNormals();
  return geom;
}

function buildCurbWallGeometry(segments, zLine, curbMat) {
  const parts = [];
  const h = CURB_TOP_Y - CURB_BOTTOM_Y;
  const centerY = (CURB_TOP_Y + CURB_BOTTOM_Y) * 0.5;
  for (const [x0, x1] of segments) {
    const w = x1 - x0;
    const g = new T.BoxGeometry(w, h, 0.12);
    g.translate((x0 + x1) * 0.5, centerY, zLine);
    parts.push(g);
  }
  const merged = mergeGeometries(parts, false);
  for (const p of parts) p.dispose();
  const mesh = new T.Mesh(merged, curbMat);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  return mesh;
}

function buildTrashBin(name, { bodyMat, trimMat }) {
  const group = new T.Group();
  group.name = name;

  const plinth = new T.Mesh(new T.CylinderGeometry(0.145, 0.155, 0.04, 16), trimMat);
  plinth.position.y = 0.02;
  plinth.castShadow = true;
  plinth.receiveShadow = true;

  const barrel = new T.Mesh(new T.CylinderGeometry(0.142, 0.132, 0.48, 16), bodyMat);
  barrel.position.y = 0.28;
  barrel.castShadow = true;
  barrel.receiveShadow = true;

  const bandA = new T.Mesh(new T.CylinderGeometry(0.148, 0.148, 0.028, 16), trimMat);
  bandA.position.y = 0.16;
  const bandB = new T.Mesh(new T.CylinderGeometry(0.148, 0.148, 0.028, 16), trimMat);
  bandB.position.y = 0.42;

  const domeCap = new T.Mesh(new T.SphereGeometry(0.145, 16, 10, 0, Math.PI * 2, 0, Math.PI * 0.52), trimMat);
  domeCap.position.y = 0.52;
  domeCap.castShadow = true;

  const chute = new T.Mesh(new T.BoxGeometry(0.15, 0.07, 0.16), bodyMat);
  chute.position.y = 0.565;

  group.add(plinth, barrel, bandA, bandB, domeCap, chute);
  return group;
}

function buildTaperedCheekGeometry(widthX, zStreet, zSidewalk, yBottom, yTopStreet, yTopSidewalk) {
  const hx = widthX * 0.5;
  const zMin = Math.min(zStreet, zSidewalk);
  const zMax = Math.max(zStreet, zSidewalk);
  const yTopAtZMin = zMin === zStreet ? yTopStreet : yTopSidewalk;
  const yTopAtZMax = zMax === zStreet ? yTopStreet : yTopSidewalk;

  // 8 vertices of a clean granite wedge prism
  const vertices = new Float32Array([
    -hx, yBottom, zMin,       // 0: back-left bottom
    hx, yBottom, zMin,        // 1: back-right bottom
    hx, yTopAtZMin, zMin,     // 2: back-right top
    -hx, yTopAtZMin, zMin,    // 3: back-left top
    -hx, yBottom, zMax,       // 4: front-left bottom
    hx, yBottom, zMax,        // 5: front-right bottom
    hx, yTopAtZMax, zMax,     // 6: front-right top
    -hx, yTopAtZMax, zMax,    // 7: front-left top
  ]);
  const indices = [
    0, 2, 1, 0, 3, 2, // -Z face
    4, 5, 6, 4, 6, 7, // +Z face
    3, 7, 6, 3, 6, 2, // +Y sloped top
    0, 1, 5, 0, 5, 4, // -Y bottom
    0, 4, 7, 0, 7, 3, // -X left
    1, 2, 6, 1, 6, 5, // +X right
  ];
  const raw = new T.BufferGeometry();
  raw.setAttribute('position', new T.BufferAttribute(vertices, 3));
  raw.setIndex(indices);
  const geom = raw.toNonIndexed();
  raw.dispose();
  geom.computeVertexNormals();
  const pos = geom.getAttribute('position');
  const uvs = [];
  for (let i = 0; i < pos.count; i++) {
    uvs.push((pos.getX(i) + pos.getZ(i)) * 1.4, pos.getY(i) * 2.5);
  }
  geom.setAttribute('uv', new T.Float32BufferAttribute(uvs, 2));
  return geom;
}

function buildSignpost(name, { poleMat, signMat, accentMat }) {
  const group = new T.Group();
  group.name = name;

  const base = new T.Mesh(new T.CylinderGeometry(0.085, 0.10, 0.05, 12), poleMat);
  base.position.y = 0.025;
  base.receiveShadow = true;

  const pole = new T.Mesh(new T.CylinderGeometry(0.024, 0.028, 2.05, 10), poleMat);
  pole.position.y = 1.025;
  pole.castShadow = true;

  const plateBack = new T.Mesh(new T.BoxGeometry(0.30, 0.30, 0.018), poleMat);
  plateBack.position.set(0, 1.88, 0);
  plateBack.rotation.z = Math.PI * 0.25;
  plateBack.castShadow = true;

  const plateFront = new T.Mesh(new T.BoxGeometry(0.26, 0.26, 0.022), signMat);
  plateFront.position.set(0, 1.88, 0);
  plateFront.rotation.z = Math.PI * 0.25;

  const beacon = new T.Mesh(new T.CylinderGeometry(0.032, 0.032, 0.055, 10), accentMat);
  beacon.position.set(0, 2.12, 0);

  group.add(base, pole, plateBack, plateFront, beacon);
  return group;
}

function buildFireHydrant(name, { redMat, metalMat }) {
  const group = new T.Group();
  group.name = name;

  const flange = new T.Mesh(new T.CylinderGeometry(0.11, 0.125, 0.05, 12), redMat);
  flange.position.y = 0.025;
  flange.receiveShadow = true;

  const body = new T.Mesh(new T.CylinderGeometry(0.082, 0.09, 0.42, 12), redMat);
  body.position.y = 0.26;
  body.castShadow = true;
  body.receiveShadow = true;

  const collar = new T.Mesh(new T.CylinderGeometry(0.096, 0.096, 0.045, 12), metalMat);
  collar.position.y = 0.48;
  collar.castShadow = true;

  const dome = new T.Mesh(new T.SphereGeometry(0.085, 12, 8, 0, Math.PI * 2, 0, Math.PI * 0.5), redMat);
  dome.position.y = 0.50;
  dome.castShadow = true;

  const nut = new T.Mesh(new T.CylinderGeometry(0.022, 0.026, 0.045, 6), metalMat);
  nut.position.y = 0.59;

  const sideNozzle = new T.Mesh(new T.CylinderGeometry(0.036, 0.036, 0.24, 10), metalMat);
  sideNozzle.rotation.z = Math.PI * 0.5;
  sideNozzle.position.y = 0.36;
  sideNozzle.castShadow = true;

  const frontNozzle = new T.Mesh(new T.CylinderGeometry(0.044, 0.044, 0.12, 10), metalMat);
  frontNozzle.rotation.x = Math.PI * 0.5;
  frontNozzle.position.set(0, 0.36, 0.06);
  frontNozzle.castShadow = true;

  group.add(flange, body, collar, dome, nut, sideNozzle, frontNozzle);
  return group;
}

function buildBusStopShelter(name, { metalMat, glassMat, seatMat, signMat }) {
  const group = new T.Group();
  group.name = name;

  // Two dark steel rear pillars + rear glass backwall
  for (const sx of [-0.74, 0.74]) {
    const post = new T.Mesh(new T.BoxGeometry(0.065, 2.15, 0.065), metalMat);
    post.position.set(sx, 1.075, 0.16);
    post.castShadow = true;
    post.receiveShadow = true;
    group.add(post);

    const basePlate = new T.Mesh(new T.BoxGeometry(0.14, 0.025, 0.14), metalMat);
    basePlate.position.set(sx, 0.0125, 0.16);
    group.add(basePlate);
  }

  const backGlass = new T.Mesh(new T.BoxGeometry(1.42, 1.72, 0.024), glassMat);
  backGlass.position.set(0, 1.12, 0.16);
  group.add(backGlass);

  const roofFrame = new T.Mesh(new T.BoxGeometry(1.76, 0.07, 0.72), metalMat);
  roofFrame.position.set(0, 2.16, -0.05);
  roofFrame.castShadow = true;
  roofFrame.receiveShadow = true;
  group.add(roofFrame);

  const roofGlass = new T.Mesh(new T.BoxGeometry(1.66, 0.025, 0.62), glassMat);
  roofGlass.position.set(0, 2.20, -0.05);
  group.add(roofGlass);

  // Integrated cedar waiting bench
  const seat = new T.Mesh(new T.BoxGeometry(1.20, 0.045, 0.30), seatMat);
  seat.position.set(-0.08, 0.44, 0.02);
  seat.castShadow = true;
  seat.receiveShadow = true;
  group.add(seat);

  for (const lx of [-0.52, 0.36]) {
    const leg = new T.Mesh(new T.BoxGeometry(0.05, 0.42, 0.24), metalMat);
    leg.position.set(lx, 0.21, 0.02);
    leg.castShadow = true;
    group.add(leg);
  }

  // Transit route totem sign on right end
  const totem = new T.Mesh(new T.BoxGeometry(0.28, 1.98, 0.08), metalMat);
  totem.position.set(0.76, 0.99, -0.02);
  totem.castShadow = true;
  group.add(totem);

  const mapPanel = new T.Mesh(new T.BoxGeometry(0.22, 0.46, 0.09), signMat);
  mapPanel.position.set(0.76, 1.54, -0.02);
  group.add(mapPanel);

  return group;
}

function buildStreetTreeTrunk(name, { barkMat, ironMat, soilMat }) {
  const group = new T.Group();
  group.name = name;

  // Flush cast-iron tree pit grate (visual + slight 3mm edge)
  const grate = new T.Mesh(new T.BoxGeometry(0.74, 0.012, 0.74), ironMat);
  grate.position.y = 0.002;
  grate.receiveShadow = true;

  const soil = new T.Mesh(new T.CylinderGeometry(0.20, 0.22, 0.016, 12), soilMat);
  soil.position.y = 0.006;
  soil.receiveShadow = true;

  // Protective urban tree guard ring around lower trunk
  const guardRing = new T.Mesh(new T.CylinderGeometry(0.17, 0.18, 0.28, 12, 1, true), ironMat);
  guardRing.position.y = 0.14;
  guardRing.castShadow = true;

  // Tapered main trunk + fork limbs
  const trunk = new T.Mesh(new T.CylinderGeometry(0.072, 0.112, 1.72, 10), barkMat);
  trunk.position.y = 0.86;
  trunk.castShadow = true;
  trunk.receiveShadow = true;

  const limbA = new T.Mesh(new T.CylinderGeometry(0.032, 0.056, 0.68, 8), barkMat);
  limbA.position.set(0.12, 1.62, 0.06);
  limbA.rotation.set(0.22, 0, -0.44);
  limbA.castShadow = true;

  const limbB = new T.Mesh(new T.CylinderGeometry(0.030, 0.052, 0.64, 8), barkMat);
  limbB.position.set(-0.11, 1.66, -0.07);
  limbB.rotation.set(-0.26, 0, 0.42);
  limbB.castShadow = true;

  group.add(grate, soil, guardRing, trunk, limbA, limbB);
  return group;
}

export function buildUrbanSidewalk({ renderer } = {}) {
  const rng = mulberry32(202612);
  const maxAnisotropy = renderer?.capabilities?.getMaxAnisotropy?.() ?? 4;

  const root = new T.Group();
  root.name = 'env-urban-sidewalk';

  const walkableMeshes = [];
  const obstacles = [];
  const decorObjects = [];

  // 1. Sky Dome & Crisp Daylight Urban Environment Map
  const sunDir = new T.Vector3(0.45, 0.72, 0.52).normalize();
  const skyDome = createOutdoorSkyDome({
    zenithColor: 0x6ea6dc,
    horizonColor: 0xdce8f2,
    groundColor: 0xadb4bb,
    sunColor: 0xfff5dc,
    sunDir,
    radius: 62,
  });
  root.add(skyDome);
  decorObjects.push(skyDome);

  const envResult = createOutdoorEnvironmentMap(renderer, {
    skyColor: 0xcde3f5,
    groundColor: 0x878b90,
    sunColor: 0xfff3de,
  });

  // 2. Shared Urban Textures & Materials
  const concreteTex = createConcreteSidewalkTextures(maxAnisotropy);
  const curbTex = createCurbGraniteTextures(maxAnisotropy);
  const tactileTex = createTactilePavingTextures(maxAnisotropy);
  const asphaltTex = createAsphaltTextures(maxAnisotropy);
  asphaltTex.repeat.set(9, 2.5);
  const woodTex = createWoodSlatTexture(maxAnisotropy);
  const barkTex = createBarkTexture(maxAnisotropy);
  const soilTex = createSoilTexture(maxAnisotropy);

  const sidewalkMat = new T.MeshStandardMaterial({
    map: concreteTex.map,
    roughnessMap: concreteTex.roughnessMap,
    bumpMap: concreteTex.bumpMap,
    bumpScale: 0.005,
    vertexColors: true,
    roughness: 0.86,
    metalness: 0.02,
  });

  const roadMat = new T.MeshStandardMaterial({
    map: asphaltTex,
    color: 0x687079,
    roughness: 0.88,
    metalness: 0.04,
  });

  const curbMat = new T.MeshStandardMaterial({
    map: curbTex.map,
    bumpMap: curbTex.bumpMap,
    bumpScale: 0.008,
    color: 0xb2b7bd,
    roughness: 0.76,
    metalness: 0.05,
  });

  const tactileMat = new T.MeshStandardMaterial({
    map: tactileTex.map,
    bumpMap: tactileTex.bumpMap,
    bumpScale: 0.009,
    color: 0xffffff,
    roughness: 0.72,
    metalness: 0.02,
    polygonOffset: true,
    polygonOffsetFactor: -2,
    polygonOffsetUnits: -2,
  });

  const tactileRibMat = new T.MeshStandardMaterial({
    color: 0xe3b11a,
    roughness: 0.68,
    metalness: 0.02,
    polygonOffset: true,
    polygonOffsetFactor: -2,
    polygonOffsetUnits: -2,
  });

  const darkMetalMat = new T.MeshStandardMaterial({
    color: 0x353b42,
    roughness: 0.42,
    metalness: 0.72,
  });

  const steelPoleMat = new T.MeshStandardMaterial({
    color: 0x454e57,
    roughness: 0.36,
    metalness: 0.76,
  });

  const lampLensMat = new T.MeshStandardMaterial({
    color: 0xfff8e6,
    emissive: 0xffe4ad,
    emissiveIntensity: 0.65,
    roughness: 0.22,
  });

  const cedarMat = new T.MeshStandardMaterial({
    map: woodTex,
    roughness: 0.78,
    metalness: 0.02,
  });

  const barkMat = new T.MeshStandardMaterial({
    map: barkTex,
    roughness: 0.9,
    metalness: 0.0,
  });

  const soilMat = new T.MeshStandardMaterial({
    map: soilTex,
    roughness: 0.96,
    metalness: 0.0,
  });

  const binGreenMat = new T.MeshStandardMaterial({
    color: 0x2f5a4a,
    roughness: 0.56,
    metalness: 0.22,
  });

  const signBlueMat = new T.MeshStandardMaterial({
    color: 0x1d5fa7,
    roughness: 0.42,
    metalness: 0.15,
  });

  const beaconAmberMat = new T.MeshStandardMaterial({
    color: 0xf59e0b,
    emissive: 0xd97706,
    emissiveIntensity: 0.35,
    roughness: 0.35,
  });

  const hydrantRedMat = new T.MeshStandardMaterial({
    color: 0xc4362c,
    roughness: 0.44,
    metalness: 0.25,
  });

  const glassMat = new T.MeshStandardMaterial({
    color: 0xbcd4e6,
    transparent: true,
    opacity: 0.42,
    roughness: 0.14,
    metalness: 0.18,
  });

  // 3. Walkable Multi-Elevation Streetscape Geometry
  const xSegsSidewalk = [
    [-26, -4.5, 4],
    [-4.5, -2.30, 4],
    [-2.30, -2.22, 2], // West cheek transition under granite cheek
    [-2.22, -0.88, 4], // West flat ramp (1.34m wide)
    [-0.88, -0.80, 2], // West cheek transition
    [-0.80, 1.40, 4],  // Center raised sidewalk
    [1.40, 1.48, 2],   // East cheek transition
    [1.48, 2.82, 4],   // East flat ramp (1.34m wide)
    [2.82, 2.90, 2],   // East cheek transition
    [2.90, 4.5, 4],
    [4.5, 26, 4],
  ];

  const rampTintColor = (x, z, y) => {
    // Subtle clean architectural concrete tint distinguishing ramps from sidewalk slabs
    if (y < -0.002) {
      const t = clamp(-y / 0.11, 0, 1);
      const shade = 0.96 - t * 0.06;
      return [shade, shade * 0.99, shade * 0.96];
    }
    return [1.0, 1.0, 1.0];
  };

  // 3A. Main Sidewalk + Recessed West/East Curb Ramps
  const mainSidewalkGeom = buildSidewalkGridSurfaceGeometry({
    xSegments: xSegsSidewalk,
    zSegments: [
      [ROAD_Z_MAX, MAIN_RAMP_TOP_Z, 8],
      [MAIN_RAMP_TOP_Z, 5.2, 4],
    ],
    heightFn: (x, z) => sampleSidewalkTerrain(x, z).height,
    uvScale: 0.5,
    colorFn: rampTintColor,
  });
  const mainSidewalkMesh = new T.Mesh(mainSidewalkGeom, sidewalkMat);
  mainSidewalkMesh.name = 'Walkable_MainSidewalk';
  mainSidewalkMesh.receiveShadow = true;
  root.add(mainSidewalkMesh);
  walkableMeshes.push(mainSidewalkMesh);

  // 3B. Opposite Sidewalk + Recessed West/East Curb Ramps
  const oppSidewalkGeom = buildSidewalkGridSurfaceGeometry({
    xSegments: xSegsSidewalk,
    zSegments: [
      [-5.2, OPP_RAMP_TOP_Z, 4],
      [OPP_RAMP_TOP_Z, ROAD_Z_MIN, 8],
    ],
    heightFn: (x, z) => sampleSidewalkTerrain(x, z).height,
    uvScale: 0.5,
    colorFn: rampTintColor,
  });
  const oppSidewalkMesh = new T.Mesh(oppSidewalkGeom, sidewalkMat);
  oppSidewalkMesh.name = 'Walkable_OppSidewalk';
  oppSidewalkMesh.receiveShadow = true;
  root.add(oppSidewalkMesh);
  walkableMeshes.push(oppSidewalkMesh);

  // 3C. Roadway Asphalt Surface (continuous road at Y = -0.110 m)
  const roadGeom = new T.PlaneGeometry(52, ROAD_Z_MAX - ROAD_Z_MIN);
  roadGeom.rotateX(-Math.PI / 2);
  roadGeom.translate(0, ROAD_Y, (ROAD_Z_MIN + ROAD_Z_MAX) * 0.5);
  const roadMesh = new T.Mesh(roadGeom, roadMat);
  roadMesh.name = 'Walkable_Roadway';
  roadMesh.receiveShadow = true;
  root.add(roadMesh);
  walkableMeshes.push(roadMesh);

  // 4. Road Markings, Crosswalks, Gutters & Tactile Paving (Decor_, non-interfering)
  const markingGroup = new T.Group();
  markingGroup.name = 'Decor_RoadMarkings';

  const markingMat = new T.MeshStandardMaterial({
    color: 0xeff2f5,
    roughness: 0.78,
    metalness: 0.0,
    polygonOffset: true,
    polygonOffsetFactor: -2,
    polygonOffsetUnits: -2,
  });
  const yellowLineMat = new T.MeshStandardMaterial({
    color: 0xe3b324,
    roughness: 0.78,
    metalness: 0.0,
    polygonOffset: true,
    polygonOffsetFactor: -2,
    polygonOffsetUnits: -2,
  });

  const whiteParts = [];
  // Two Zebra Crosswalks aligned directly with West & East curb ramps
  for (const c of CROSSINGS) {
    const cx = (c.xFlatL + c.xFlatR) * 0.5;
    const width = c.xFlatR - c.xFlatL;
    const stripeCount = 4;
    const stripeW = 0.18;
    const gap = (width - stripeCount * stripeW) / (stripeCount - 1);
    const cz = (ROAD_Z_MIN + ROAD_Z_MAX) * 0.5;
    const stripeLen = ROAD_Z_MAX - ROAD_Z_MIN - 0.18;
    for (let i = 0; i < stripeCount; i++) {
      const sx = c.xFlatL + stripeW * 0.5 + i * (stripeW + gap);
      const sg = new T.PlaneGeometry(stripeW, stripeLen);
      sg.rotateX(-Math.PI / 2);
      sg.translate(sx, ROAD_Y + 0.0008, cz);
      whiteParts.push(sg);
    }

    // Stop bars framing each crosswalk
    for (const barX of [c.xFlatL - 0.42, c.xFlatR + 0.42]) {
      const sb = new T.PlaneGeometry(0.11, 0.92);
      sb.rotateX(-Math.PI / 2);
      sb.translate(barX, ROAD_Y + 0.0008, barX < cx ? -1.00 : -2.10);
      whiteParts.push(sb);
    }
  }

  // Concrete storm gutter strips along both curbs
  const gutterMat = new T.MeshStandardMaterial({
    color: 0x878d93,
    roughness: 0.85,
    metalness: 0.02,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  });
  const gutterParts = [];
  for (const gz of [ROAD_Z_MAX - 0.09, ROAD_Z_MIN + 0.09]) {
    const gg = new T.PlaneGeometry(52, 0.16);
    gg.rotateX(-Math.PI / 2);
    gg.translate(0, ROAD_Y + 0.0004, gz);
    gutterParts.push(gg);
  }
  const gutterMesh = new T.Mesh(mergeGeometries(gutterParts, false), gutterMat);
  for (const g of gutterParts) g.dispose();
  gutterMesh.receiveShadow = true;
  markingGroup.add(gutterMesh);

  // White crosswalk stripes merged
  const whiteMarks = new T.Mesh(mergeGeometries(whiteParts, false), markingMat);
  for (const p of whiteParts) p.dispose();
  whiteMarks.receiveShadow = true;
  markingGroup.add(whiteMarks);

  // Dashed center lane markings outside crosswalks
  const yellowParts = [];
  const laneZ = (ROAD_Z_MIN + ROAD_Z_MAX) * 0.5;
  for (let dx = -22; dx <= 22; dx += 1.55) {
    const insideCrossing = CROSSINGS.some((c) => dx > c.xFlatL - 0.7 && dx < c.xFlatR + 0.7);
    if (insideCrossing) continue;
    const dg = new T.PlaneGeometry(0.76, 0.08);
    dg.rotateX(-Math.PI / 2);
    dg.translate(dx, ROAD_Y + 0.0008, laneZ);
    yellowParts.push(dg);
  }
  const laneDashes = new T.Mesh(mergeGeometries(yellowParts, false), yellowLineMat);
  for (const p of yellowParts) p.dispose();
  laneDashes.receiveShadow = true;
  markingGroup.add(laneDashes);

  root.add(markingGroup);
  decorObjects.push(markingGroup);

  // 4B. Safety-Yellow Tactile Warning Pads + Instanced Raised Blisters at Ramp Thresholds
  const tactileGroup = new T.Group();
  tactileGroup.name = 'Decor_TactilePaving';

  const padParts = [];
  const blisterCoords = [];
  const ribParts = [];

  for (const c of CROSSINGS) {
    const padW = c.xFlatR - c.xFlatL - 0.06;
    const cx = (c.xFlatL + c.xFlatR) * 0.5;

    // Main sidewalk sloped tactile warning pad near street mouth
    const mainPad = buildSidewalkGridSurfaceGeometry({
      xSegments: [[cx - padW * 0.5, cx + padW * 0.5, 2]],
      zSegments: [[-0.41, -0.15, 3]],
      heightFn: (px, pz) => sampleSidewalkTerrain(px, pz).height + 0.0016,
      uvScale: 2.0,
    });
    padParts.push(mainPad);

    // Opposite sidewalk sloped tactile warning pad near street mouth
    const oppPad = buildSidewalkGridSurfaceGeometry({
      xSegments: [[cx - padW * 0.5, cx + padW * 0.5, 2]],
      zSegments: [[-2.95, -2.69, 3]],
      heightFn: (px, pz) => sampleSidewalkTerrain(px, pz).height + 0.0016,
      uvScale: 2.0,
    });
    padParts.push(oppPad);

    // 3D micro blisters across both warning pads
    for (const [zStart, zEnd] of [[-0.38, -0.18], [-2.92, -2.72]]) {
      for (let bz = zStart; bz <= zEnd + 0.001; bz += 0.065) {
        for (let bx = cx - padW * 0.45; bx <= cx + padW * 0.45 + 0.001; bx += 0.065) {
          blisterCoords.push({ x: bx, y: sampleSidewalkTerrain(bx, bz).height + 0.0025, z: bz });
        }
      }
    }

    // Flat top landing directional tactile guide strip at ramp entry
    const mainGuide = new T.PlaneGeometry(padW, 0.16);
    mainGuide.rotateX(-Math.PI / 2);
    mainGuide.translate(cx, SIDEWALK_Y + 0.0012, MAIN_RAMP_TOP_Z + 0.11);
    ribParts.push(mainGuide);

    const oppGuide = new T.PlaneGeometry(padW, 0.16);
    oppGuide.rotateX(-Math.PI / 2);
    oppGuide.translate(cx, SIDEWALK_Y + 0.0012, OPP_RAMP_TOP_Z - 0.11);
    ribParts.push(oppGuide);
  }

  const mergedPads = mergeGeometries(padParts, false);
  for (const g of padParts) g.dispose();
  const padMesh = new T.Mesh(mergedPads, tactileMat);
  padMesh.receiveShadow = true;
  tactileGroup.add(padMesh);

  const mergedRibs = mergeGeometries(ribParts, false);
  for (const g of ribParts) g.dispose();
  const ribMesh = new T.Mesh(mergedRibs, tactileRibMat);
  ribMesh.receiveShadow = true;
  tactileGroup.add(ribMesh);

  const blisterGeom = new T.CylinderGeometry(0.011, 0.013, 0.0032, 8);
  const blisterInst = new T.InstancedMesh(blisterGeom, tactileRibMat, blisterCoords.length);
  blisterInst.name = 'Decor_TactileDomes';
  const dummy = new T.Object3D();
  blisterCoords.forEach((b, idx) => {
    dummy.position.set(b.x, b.y, b.z);
    dummy.rotation.set(0, 0, 0);
    dummy.scale.set(1, 1, 1);
    dummy.updateMatrix();
    blisterInst.setMatrixAt(idx, dummy.matrix);
  });
  blisterInst.instanceMatrix.needsUpdate = true;
  blisterInst.computeBoundingSphere();
  tactileGroup.add(blisterInst);

  root.add(tactileGroup);
  decorObjects.push(tactileGroup);

  // 5. Physical Raised Granite Curbs (Obstacle_Curb_*) + Ramp Cheek Curbs + Outer Extensions (Decor_)
  const curbSpecs = [
    { name: 'Obstacle_Curb_Main_West', x0: -4.40, x1: -2.26, z: ROAD_Z_MAX },
    { name: 'Obstacle_Curb_Main_Center', x0: -0.84, x1: 1.44, z: ROAD_Z_MAX },
    { name: 'Obstacle_Curb_Main_East', x0: 2.86, x1: 4.40, z: ROAD_Z_MAX },
    { name: 'Obstacle_Curb_Opp_West', x0: -4.40, x1: -2.26, z: ROAD_Z_MIN },
    { name: 'Obstacle_Curb_Opp_Center', x0: -0.84, x1: 1.44, z: ROAD_Z_MIN },
    { name: 'Obstacle_Curb_Opp_East', x0: 2.86, x1: 4.40, z: ROAD_Z_MIN },
  ];

  for (const cs of curbSpecs) {
    const cx = (cs.x0 + cs.x1) * 0.5;
    const width = cs.x1 - cs.x0;
    const mesh = buildCurbWallGeometry([[cs.x0, cs.x1]], cs.z, curbMat);
    mesh.name = cs.name;
    root.add(mesh);

    const collider = createObbCollider(
      cx,
      (CURB_TOP_Y + CURB_BOTTOM_Y) * 0.5,
      cs.z,
      width * 0.5,
      (CURB_TOP_Y - CURB_BOTTOM_Y) * 0.5,
      0.06,
      0,
    );
    const box = makeBox3FromCollider(collider);
    const center = new T.Vector3();
    const size = new T.Vector3();
    box.getCenter(center);
    box.getSize(size);
    obstacles.push({
      name: cs.name,
      object: mesh,
      box,
      center,
      size,
      minX: box.min.x,
      maxX: box.max.x,
      minZ: box.min.z,
      maxZ: box.max.z,
      minY: box.min.y,
      maxY: box.max.y,
      collider,
      steppable: false,
    });
  }

  // Returned granite curb cheeks framing each recessed curb ramp chute, tapering cleanly into the sidewalk
  const cheekSpecs = [
    { name: 'Obstacle_Curb_Main_Cheek_WL', x: -2.26, zStreet: ROAD_Z_MAX, zSidewalk: MAIN_RAMP_TOP_Z - 0.02 },
    { name: 'Obstacle_Curb_Main_Cheek_WR', x: -0.84, zStreet: ROAD_Z_MAX, zSidewalk: MAIN_RAMP_TOP_Z - 0.02 },
    { name: 'Obstacle_Curb_Main_Cheek_EL', x: 1.44, zStreet: ROAD_Z_MAX, zSidewalk: MAIN_RAMP_TOP_Z - 0.02 },
    { name: 'Obstacle_Curb_Main_Cheek_ER', x: 2.86, zStreet: ROAD_Z_MAX, zSidewalk: MAIN_RAMP_TOP_Z - 0.02 },
    { name: 'Obstacle_Curb_Opp_Cheek_WL', x: -2.26, zStreet: ROAD_Z_MIN, zSidewalk: OPP_RAMP_TOP_Z + 0.02 },
    { name: 'Obstacle_Curb_Opp_Cheek_WR', x: -0.84, zStreet: ROAD_Z_MIN, zSidewalk: OPP_RAMP_TOP_Z + 0.02 },
    { name: 'Obstacle_Curb_Opp_Cheek_EL', x: 1.44, zStreet: ROAD_Z_MIN, zSidewalk: OPP_RAMP_TOP_Z + 0.02 },
    { name: 'Obstacle_Curb_Opp_Cheek_ER', x: 2.86, zStreet: ROAD_Z_MIN, zSidewalk: OPP_RAMP_TOP_Z + 0.02 },
  ];
  const cheekH = CURB_TOP_Y - CURB_BOTTOM_Y;
  const cheekCenterY = (CURB_TOP_Y + CURB_BOTTOM_Y) * 0.5;
  for (const ck of cheekSpecs) {
    const cz = (ck.zStreet + ck.zSidewalk) * 0.5;
    const lenZ = Math.abs(ck.zSidewalk - ck.zStreet);
    const cheekGeom = buildTaperedCheekGeometry(
      0.095,
      ck.zStreet,
      ck.zSidewalk,
      CURB_BOTTOM_Y,
      CURB_TOP_Y,
      SIDEWALK_Y + 0.004,
    );
    const mesh = new T.Mesh(cheekGeom, curbMat);
    mesh.name = ck.name;
    mesh.position.set(ck.x, 0, 0);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    root.add(mesh);

    const collider = createObbCollider(ck.x, cheekCenterY, cz, 0.05, cheekH * 0.5, lenZ * 0.5, 0);
    const box = makeBox3FromCollider(collider);
    const center = new T.Vector3();
    const size = new T.Vector3();
    box.getCenter(center);
    box.getSize(size);
    obstacles.push({
      name: ck.name,
      object: mesh,
      box,
      center,
      size,
      minX: box.min.x,
      maxX: box.max.x,
      minZ: box.min.z,
      maxZ: box.max.z,
      minY: box.min.y,
      maxY: box.max.y,
      collider,
      steppable: false,
    });
  }

  // Outer street curbs continuing past playable area
  const outerCurbGroup = new T.Group();
  outerCurbGroup.name = 'Decor_OuterCurbs';
  outerCurbGroup.add(buildCurbWallGeometry([[-26, -4.40], [4.40, 26]], ROAD_Z_MAX, curbMat));
  outerCurbGroup.add(buildCurbWallGeometry([[-26, -4.40], [4.40, 26]], ROAD_Z_MIN, curbMat));
  root.add(outerCurbGroup);
  decorObjects.push(outerCurbGroup);

  // Helper to push tight cylindrical / OBB obstacle records
  const registerCylinderObstacle = (name, obj, x, z, radius, minY, maxY) => {
    const collider = { type: 'cylinder', x, z, radius, minY, maxY };
    const box = makeBox3FromCollider(collider);
    const center = new T.Vector3();
    const size = new T.Vector3();
    box.getCenter(center);
    box.getSize(size);
    obstacles.push({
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
      collider,
      steppable: false,
    });
  };

  const registerObbObstacle = (name, obj, x, y, z, hx, hy, hz, ry = 0) => {
    const collider = createObbCollider(x, y, z, hx, hy, hz, ry);
    const box = makeBox3FromCollider(collider);
    const center = new T.Vector3();
    const size = new T.Vector3();
    box.getCenter(center);
    box.getSize(size);
    obstacles.push({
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
      collider,
      steppable: false,
    });
  };

  // 6. Sidewalk Street Furniture & Physical Obstacles (Obstacle_*)
  // 6A. Urban Benches
  const benchSpecs = [
    { name: 'Obstacle_Bench_Main_W', x: -2.95, z: 0.92, ry: 0, length: 1.18 },
    { name: 'Obstacle_Bench_Main_E', x: 1.55, z: 2.25, ry: 0, length: 1.18 },
    { name: 'Obstacle_Bench_Opp_C', x: 0.30, z: -3.66, ry: Math.PI, length: 1.14 },
  ];
  for (const bs of benchSpecs) {
    const bench = buildModernBench({
      name: bs.name,
      length: bs.length,
      seatMat: cedarMat,
      metalMat: darkMetalMat,
    });
    bench.position.set(bs.x, SIDEWALK_Y, bs.z);
    bench.rotation.y = bs.ry;
    root.add(bench);
    registerObbObstacle(bs.name, bench, bs.x, SIDEWALK_Y + 0.38, bs.z, bs.length * 0.5 + 0.02, 0.38, 0.24, bs.ry);
  }

  // 6B. Street Trees in Cast-Iron Tree Pits (trunks = Obstacle_, canopies = Decor_ InstancedMesh)
  const treeSpecs = [
    { name: 'Obstacle_Tree_Main_W', x: -0.48, z: 1.95, scale: 0.96 },
    { name: 'Obstacle_Tree_Main_E', x: 3.42, z: 0.85, scale: 1.02 },
    { name: 'Obstacle_Tree_Opp_W', x: -3.20, z: -3.32, scale: 0.94 },
    { name: 'Obstacle_Tree_Opp_E', x: 3.40, z: -3.32, scale: 0.98 },
  ];
  for (const ts of treeSpecs) {
    const treeTrunk = buildStreetTreeTrunk(ts.name, {
      barkMat,
      ironMat: darkMetalMat,
      soilMat,
    });
    treeTrunk.position.set(ts.x, SIDEWALK_Y, ts.z);
    treeTrunk.scale.setScalar(ts.scale);
    root.add(treeTrunk);
    registerCylinderObstacle(ts.name, treeTrunk, ts.x, ts.z, 0.17 * ts.scale, SIDEWALK_Y, SIDEWALK_Y + 1.9 * ts.scale);
  }

  // Distant boulevard trees beyond playable bounds (Decor_)
  const decorTreeCoords = [
    { x: -6.8, z: 1.25, scale: 1.15 },
    { x: -11.5, z: 1.25, scale: 1.22 },
    { x: 6.8, z: 1.25, scale: 1.18 },
    { x: 11.5, z: 1.25, scale: 1.24 },
    { x: -6.8, z: -3.35, scale: 1.12 },
    { x: -11.5, z: -3.35, scale: 1.20 },
    { x: 6.8, z: -3.35, scale: 1.16 },
    { x: 11.5, z: -3.35, scale: 1.22 },
  ];
  for (let i = 0; i < decorTreeCoords.length; i++) {
    const dt = decorTreeCoords[i];
    const trunk = buildStreetTreeTrunk(`Decor_BoulevardTree_${i + 1}`, {
      barkMat,
      ironMat: darkMetalMat,
      soilMat,
    });
    trunk.position.set(dt.x, SIDEWALK_Y, dt.z);
    trunk.scale.setScalar(dt.scale);
    root.add(trunk);
    decorObjects.push(trunk);
  }

  const allTrees = [...treeSpecs, ...decorTreeCoords];
  const lobeOffsets = [
    [0.0, 2.02, 0.0, 0.56],
    [-0.36, 1.84, 0.18, 0.43],
    [0.34, 1.88, -0.20, 0.44],
    [0.10, 1.82, 0.36, 0.41],
    [-0.16, 1.90, -0.34, 0.42],
    [0.02, 2.30, -0.02, 0.39],
  ];
  const canopyGeom = new T.IcosahedronGeometry(1.0, 2);
  const canopyMat = new T.MeshStandardMaterial({
    color: 0xffffff,
    roughness: 0.84,
    metalness: 0.0,
  });
  const canopyInst = new T.InstancedMesh(canopyGeom, canopyMat, allTrees.length * lobeOffsets.length);
  canopyInst.name = 'Decor_TreeCanopies';
  canopyInst.castShadow = true;
  canopyInst.receiveShadow = true;

  const leafPalette = [
    new T.Color(0x5b8952),
    new T.Color(0x6b9a5c),
    new T.Color(0x507d4b),
    new T.Color(0x78a263),
  ];
  const tmpColor = new T.Color();
  let cIdx = 0;
  allTrees.forEach((tp, ti) => {
    const yaw = rng() * Math.PI * 2;
    const cosY = Math.cos(yaw);
    const sinY = Math.sin(yaw);
    for (let li = 0; li < lobeOffsets.length; li++) {
      const [ox, oy, oz, rad] = lobeOffsets[li];
      const rx = ox * cosY - oz * sinY;
      const rz = ox * sinY + oz * cosY;
      const rScale = rad * tp.scale * (0.93 + rng() * 0.14);
      dummy.position.set(tp.x + rx * tp.scale, SIDEWALK_Y + oy * tp.scale, tp.z + rz * tp.scale);
      dummy.rotation.set(rng() * 0.35, rng() * Math.PI, rng() * 0.35);
      dummy.scale.set(rScale * 1.06, rScale * 0.86, rScale * 1.04);
      dummy.updateMatrix();
      canopyInst.setMatrixAt(cIdx, dummy.matrix);

      tmpColor.copy(leafPalette[(ti + li) % leafPalette.length]);
      tmpColor.offsetHSL((rng() - 0.5) * 0.02, (rng() - 0.5) * 0.04, (rng() - 0.5) * 0.05);
      canopyInst.setColorAt(cIdx, tmpColor);
      cIdx++;
    }
  });
  canopyInst.instanceMatrix.needsUpdate = true;
  if (canopyInst.instanceColor) canopyInst.instanceColor.needsUpdate = true;
  canopyInst.computeBoundingSphere();
  root.add(canopyInst);
  decorObjects.push(canopyInst);

  // 6C. Trash Bins, Crossing Signposts, Fire Hydrant, Curb Bollards, Bus Shelter & Streetlights
  const binSpecs = [
    { name: 'Obstacle_TrashBin_E', x: 0.82, z: -0.16 },
    { name: 'Obstacle_TrashBin_W', x: -2.72, z: -0.14 },
  ];
  for (const bs of binSpecs) {
    const bin = buildTrashBin(bs.name, { bodyMat: binGreenMat, trimMat: darkMetalMat });
    bin.position.set(bs.x, SIDEWALK_Y, bs.z);
    root.add(bin);
    registerCylinderObstacle(bs.name, bin, bs.x, bs.z, 0.16, SIDEWALK_Y, SIDEWALK_Y + 0.65);
  }

  const signSpecs = [
    { name: 'Obstacle_Signpost_W', x: -0.56, z: -0.18 },
    { name: 'Obstacle_Signpost_E', x: 1.24, z: -0.18 },
  ];
  for (const ss of signSpecs) {
    const sign = buildSignpost(ss.name, {
      poleMat: steelPoleMat,
      signMat: signBlueMat,
      accentMat: beaconAmberMat,
    });
    sign.position.set(ss.x, SIDEWALK_Y, ss.z);
    root.add(sign);
    registerCylinderObstacle(ss.name, sign, ss.x, ss.z, 0.09, SIDEWALK_Y, SIDEWALK_Y + 2.15);
  }

  const hydrant = buildFireHydrant('Obstacle_Hydrant_W', {
    redMat: hydrantRedMat,
    metalMat: steelPoleMat,
  });
  hydrant.position.set(-3.45, SIDEWALK_Y, -0.16);
  root.add(hydrant);
  registerCylinderObstacle('Obstacle_Hydrant_W', hydrant, -3.45, -0.16, 0.135, SIDEWALK_Y, SIDEWALK_Y + 0.62);

  // Pair of sidewalk safety bollards near East crossing edge
  const bollardSpecs = [
    { name: 'Obstacle_Bollard_E1', x: 3.22, z: -0.16 },
    { name: 'Obstacle_Bollard_E2', x: 3.22, z: -2.90 },
  ];
  for (const bs of bollardSpecs) {
    const bollardGroup = new T.Group();
    bollardGroup.name = bs.name;
    const shaft = new T.Mesh(new T.CylinderGeometry(0.056, 0.064, 0.68, 12), steelPoleMat);
    shaft.position.y = 0.34;
    shaft.castShadow = true;
    shaft.receiveShadow = true;
    const ring = new T.Mesh(new T.CylinderGeometry(0.06, 0.06, 0.05, 12), tactileRibMat);
    ring.position.y = 0.57;
    bollardGroup.add(shaft, ring);
    bollardGroup.position.set(bs.x, SIDEWALK_Y, bs.z);
    root.add(bollardGroup);
    registerCylinderObstacle(bs.name, bollardGroup, bs.x, bs.z, 0.075, SIDEWALK_Y, SIDEWALK_Y + 0.70);
  }

  // Modern Urban Bus Stop Shelter along rear Main Sidewalk
  const busStop = buildBusStopShelter('Obstacle_BusStop_Main', {
    metalMat: darkMetalMat,
    glassMat,
    seatMat: cedarMat,
    signMat: signBlueMat,
  });
  busStop.position.set(-0.45, SIDEWALK_Y, 3.45);
  root.add(busStop);
  registerObbObstacle('Obstacle_BusStop_Main', busStop, -0.45, SIDEWALK_Y + 1.05, 3.45, 0.90, 1.05, 0.34, 0);

  // In-bounds Streetlights (Obstacle_) + Outer Streetlights (Decor_)
  const playableLights = [
    { name: 'Obstacle_Streetlight_Main_W', x: -3.62, z: 2.65, ry: 0 },
    { name: 'Obstacle_Streetlight_Opp_E', x: 3.62, z: -3.72, ry: Math.PI },
  ];
  for (const ls of playableLights) {
    const light = buildStreetlight({
      name: ls.name,
      height: 3.25,
      poleMat: steelPoleMat,
      lensMat: lampLensMat,
    });
    light.position.set(ls.x, SIDEWALK_Y, ls.z);
    light.rotation.y = ls.ry;
    root.add(light);
    registerCylinderObstacle(ls.name, light, ls.x, ls.z, 0.13, SIDEWALK_Y, SIDEWALK_Y + 3.25);
  }

  const decorLights = [
    { x: -7.8, z: -0.18, ry: -Math.PI * 0.5 },
    { x: 7.8, z: -0.18, ry: -Math.PI * 0.5 },
    { x: -7.8, z: -2.92, ry: Math.PI * 0.5 },
    { x: 7.8, z: -2.92, ry: Math.PI * 0.5 },
    { x: -14.5, z: -0.18, ry: -Math.PI * 0.5 },
    { x: 14.5, z: -0.18, ry: -Math.PI * 0.5 },
  ];
  decorLights.forEach((ls, idx) => {
    const light = buildStreetlight({
      name: `Decor_OuterStreetlight_${idx + 1}`,
      height: 3.3,
      poleMat: steelPoleMat,
      lensMat: lampLensMat,
    });
    light.position.set(ls.x, SIDEWALK_Y, ls.z);
    light.rotation.y = ls.ry;
    root.add(light);
    decorObjects.push(light);
  });

  // 7. Urban Storefront Buildings & City Corridor Backdrop (Decor_)
  const cityGroup = new T.Group();
  cityGroup.name = 'Decor_CityStreetscape';

  const facadeWarm = createFacadeTexture({ base: '#ddd5c7', windowTint: '#5b7285', frame: '#b4ab9d' }, maxAnisotropy);
  const facadeBrick = createFacadeTexture({ base: '#c9a998', windowTint: '#536779', frame: '#a38d80' }, maxAnisotropy);
  const facadeCool = createFacadeTexture({ base: '#cfd6dc', windowTint: '#4f6579', frame: '#98a3ad' }, maxAnisotropy);
  const roofMat = new T.MeshStandardMaterial({ color: 0xa2a8ae, roughness: 0.88, metalness: 0.04 });
  const awningMats = [
    new T.MeshStandardMaterial({ color: 0x2c5c4f, roughness: 0.72 }),
    new T.MeshStandardMaterial({ color: 0x9b4638, roughness: 0.72 }),
    new T.MeshStandardMaterial({ color: 0x38587a, roughness: 0.72 }),
  ];
  const facadeMats = [
    new T.MeshStandardMaterial({ map: facadeWarm, roughness: 0.78, metalness: 0.05 }),
    new T.MeshStandardMaterial({ map: facadeBrick, roughness: 0.82, metalness: 0.04 }),
    new T.MeshStandardMaterial({ map: facadeCool, roughness: 0.72, metalness: 0.08 }),
  ];
  const plinthMat = new T.MeshStandardMaterial({ color: 0x767c83, roughness: 0.82, metalness: 0.05 });

  // Ground-floor storefront strip + upper-story city facades framing both sides of the boulevard
  const northBuildings = [
    { x: -13.0, z: -6.22, w: 6.4, d: 4.2, h: 9.2, style: 2, awning: 2 },
    { x: -6.6, z: -6.22, w: 6.0, d: 4.2, h: 7.6, style: 1, awning: 1 },
    { x: -0.2, z: -6.22, w: 6.2, d: 4.2, h: 10.6, style: 0, awning: 0 },
    { x: 6.4, z: -6.22, w: 6.2, d: 4.2, h: 8.4, style: 2, awning: 2 },
    { x: 13.0, z: -6.22, w: 6.4, d: 4.2, h: 11.2, style: 1, awning: 0 },
  ];
  const southBuildings = [
    { x: -11.5, z: 6.75, w: 7.2, d: 4.4, h: 8.8, style: 1 },
    { x: -3.5, z: 6.75, w: 7.4, d: 4.4, h: 10.2, style: 2 },
    { x: 4.8, z: 6.75, w: 7.2, d: 4.4, h: 8.2, style: 0 },
    { x: 12.6, z: 6.75, w: 6.8, d: 4.4, h: 9.6, style: 1 },
  ];

  const addBuildingBlock = (b, faceDirZ) => {
    const grp = new T.Group();
    const fMat = facadeMats[b.style % facadeMats.length];

    // Base plinth
    const plinth = new T.Mesh(new T.BoxGeometry(b.w + 0.12, 0.42, b.d + 0.12), plinthMat);
    plinth.position.set(b.x, 0.21, b.z);
    plinth.receiveShadow = true;
    grp.add(plinth);

    // Main building volume
    const body = new T.Mesh(new T.BoxGeometry(b.w, b.h, b.d), fMat);
    body.position.set(b.x, b.h * 0.5, b.z);
    body.castShadow = true;
    body.receiveShadow = true;
    grp.add(body);

    // Cornice ledge
    const cornice = new T.Mesh(new T.BoxGeometry(b.w + 0.22, 0.24, b.d + 0.22), roofMat);
    cornice.position.set(b.x, b.h + 0.10, b.z);
    grp.add(cornice);

    // Shopfront ground-floor display window & awning facing the street
    const frontZ = b.z + faceDirZ * (b.d * 0.5 + 0.03);
    const shopWindow = new T.Mesh(new T.BoxGeometry(b.w * 0.68, 1.48, 0.06), glassMat);
    shopWindow.position.set(b.x, 1.18, frontZ);
    grp.add(shopWindow);

    if (typeof b.awning === 'number') {
      const awning = new T.Mesh(
        new T.BoxGeometry(b.w * 0.72, 0.14, 0.58),
        awningMats[b.awning % awningMats.length],
      );
      awning.position.set(b.x, 2.26, frontZ + faceDirZ * 0.28);
      awning.rotation.x = faceDirZ * 0.24;
      awning.castShadow = true;
      grp.add(awning);
    }

    cityGroup.add(grp);
  };

  for (const b of northBuildings) addBuildingBlock(b, 1);
  for (const b of southBuildings) addBuildingBlock(b, -1);

  // Far avenue horizon blocks closing East/West street vistas
  for (const sx of [-24, 24]) {
    const endBlock = new T.Mesh(new T.BoxGeometry(4.8, 12.5, 22), facadeMats[sx < 0 ? 0 : 2]);
    endBlock.position.set(sx, 6.25, -1.5);
    cityGroup.add(endBlock);
  }

  root.add(cityGroup);
  decorObjects.push(cityGroup);

  // Extended distant ground skirt beyond sidewalks
  const horizonMat = new T.MeshStandardMaterial({ color: 0xbac2c9, roughness: 0.96, metalness: 0.0 });
  const horizonBase = new T.Mesh(new T.PlaneGeometry(110, 110), horizonMat);
  horizonBase.name = 'Decor_HorizonPlane';
  horizonBase.rotation.x = -Math.PI / 2;
  horizonBase.position.y = -0.14;
  root.add(horizonBase);
  decorObjects.push(horizonBase);

  return {
    root,
    groundMesh: mainSidewalkMesh,
    walkableMeshes,
    obstacles,
    decorObjects,
    hasExtendedGround: true,
    playableLimit: 3.95,
    terrainSampler: sampleSidewalkTerrain,
    maxPlannerSlopeDeg: 38,
    lighting: {
      bgColor: 0xd8e6f2,
      fogColor: 0xdce8f2,
      fogNear: 16,
      fogFar: 50,
      hemiSky: 0xdfeeff,
      hemiGround: 0x898c90,
      hemiIntensity: 1.25,
      keyColor: 0xfff4df,
      keyIntensity: 2.25,
      keyPosition: [4.5, 8.2, 5.4],
      shadowBounds: 4.8,
      fillColor: 0xc5dcf2,
      fillIntensity: 0.56,
      fillPosition: [-6.0, 5.0, -4.5],
      exposure: 1.06,
      envMap: envResult?.texture || null,
      envTarget: envResult?.target || null,
    },
  };
}
