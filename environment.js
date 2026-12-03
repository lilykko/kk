import * as T from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { buildUrbanTestPlaza } from './environments/builders/urban-plaza.js';
import { buildForestTrail } from './environments/builders/forest-trail.js';
import { buildNaturalObstacleCourse } from './environments/builders/obstacle-course.js';
import { buildCoastalDune } from './environments/builders/coastal-dune.js';
import { buildUrbanSidewalk } from './environments/builders/urban-sidewalk.js';
import {
  pointToObstacleDistance2D,
  pushOutOfObstacle2D,
} from './environments/core/colliders.js';

export const ENVIRONMENTS = [
  {
    id: 'flat-ground',
    file: 'flat-ground.glb',
    en: 'Urban Test Plaza',
    zh: '城市测试广场',
    modeEn: 'Standard Mode',
    modeZh: '标准模式',
    bgColor: 0xd8e5f1,
    fogNear: 15,
    fogFar: 46,
    showGrid: true,
    playableLimit: 3.95,
    icon: 'flat',
  },
  {
    id: 'hilly-terrain',
    file: 'hilly-terrain.glb',
    en: 'Forest Trail',
    zh: '森林步道',
    modeEn: 'Slope Adaptation',
    modeZh: '坡度自适应',
    bgColor: 0xd6e5db,
    fogNear: 14,
    fogFar: 44,
    showGrid: false,
    playableLimit: 3.95,
    icon: 'hill',
  },
  {
    id: 'obstacle-park',
    file: 'obstacle-park.glb',
    en: 'Natural Obstacle Course',
    zh: '自然障碍场地',
    modeEn: 'Obstacle Avoidance',
    modeZh: '避障规划',
    bgColor: 0xd9e6dc,
    fogNear: 14,
    fogFar: 44,
    showGrid: false,
    playableLimit: 3.95,
    icon: 'park',
  },
  {
    id: 'sandy-beach',
    file: 'sandy-beach.glb',
    en: 'Coastal Dune',
    zh: '海岸沙丘',
    modeEn: 'Soft Terrain Mode',
    modeZh: '松软地形模式',
    bgColor: 0xdcebf2,
    fogNear: 15,
    fogFar: 48,
    showGrid: false,
    playableLimit: 3.95,
    icon: 'beach',
  },
  {
    id: 'urban-sidewalk',
    file: 'urban-sidewalk.glb',
    en: 'Urban Sidewalk',
    zh: '城市人行道',
    modeEn: 'Step Adaptation',
    modeZh: '台阶适应模式',
    bgColor: 0xd8e6f2,
    fogNear: 16,
    fogFar: 50,
    showGrid: false,
    playableLimit: 3.95,
    icon: 'sidewalk',
  },
];

const envLoader = new GLTFLoader();
let manifestCache = null;

export async function loadEnvironmentManifest() {
  if (manifestCache) return manifestCache;
  try {
    const manifestUrl = new URL('./environment-manifest.json', import.meta.url).href;
    const res = await fetch(manifestUrl);
    const contentType = res.headers?.get?.('content-type') || '';
    if (res.ok && !contentType.includes('text/html')) {
      const text = await res.text();
      if (!/^\s*</.test(text)) {
        manifestCache = JSON.parse(text);
        return manifestCache;
      }
    }
  } catch (err) {
    console.warn('Could not load environment-manifest.json, using defaults:', err);
  }
  return null;
}

function isHtmlPayload(buffer) {
  if (!buffer || buffer.byteLength === 0) return false;
  const headBytes = new Uint8Array(buffer, 0, Math.min(32, buffer.byteLength));
  const head = new TextDecoder().decode(headBytes).trimStart().toLowerCase();
  return head.startsWith('<!doctype') || head.startsWith('<html') || head.startsWith('<');
}

function isValidGltfOrGlb(buffer) {
  if (!buffer || buffer.byteLength < 12) return false;
  const view = new DataView(buffer);
  // 'glTF' binary magic: 0x46546C67 (little-endian)
  if (view.getUint32(0, true) === 0x46546c67) return true;
  const headBytes = new Uint8Array(buffer, 0, Math.min(32, buffer.byteLength));
  const head = new TextDecoder().decode(headBytes).trimStart();
  return head.startsWith('{');
}

async function fetchValidatedGltfBuffer(url, retries = 2) {
  const resolvedUrl = new URL(url, import.meta.url).href;
  let lastError = null;
  for (let attempt = 0; attempt <= retries; attempt++) {
    try {
      const res = await fetch(resolvedUrl, { cache: attempt > 0 ? 'no-store' : 'default' });
      if (!res.ok) {
        if ((res.status === 502 || res.status === 503 || res.status === 504) && attempt < retries) {
          await new Promise((r) => setTimeout(r, 250 * (attempt + 1)));
          continue;
        }
        throw new Error(`HTTP ${res.status} fetching ${url}`);
      }
      const buffer = await res.arrayBuffer();
      if (isHtmlPayload(buffer)) {
        if (attempt < retries) {
          await new Promise((r) => setTimeout(r, 250 * (attempt + 1)));
          continue;
        }
        throw new Error(`Received HTML instead of glTF asset for ${url}`);
      }
      if (!isValidGltfOrGlb(buffer)) {
        throw new Error(`Invalid glTF/GLB header for ${url}`);
      }
      return { buffer, resolvedUrl };
    } catch (err) {
      lastError = err;
    }
  }
  throw lastError || new Error(`Failed to fetch ${url}`);
}

async function loadGltfAsync(url) {
  const { buffer, resolvedUrl } = await fetchValidatedGltfBuffer(url);
  const resourcePath = resolvedUrl.slice(0, resolvedUrl.lastIndexOf('/') + 1);
  return new Promise((resolve, reject) => {
    envLoader.parse(buffer, resourcePath, resolve, reject);
  });
}

async function loadEnvironmentAsset(file) {
  // Support both nested ./environments/environments/<file> and ./environments/<file>
  // using relative paths compatible with GitHub Pages subpaths.
  const candidates = [
    `./environments/environments/${file}`,
    `./environments/${file}`,
  ];
  let lastError = null;
  for (const url of candidates) {
    try {
      const gltf = await loadGltfAsync(url);
      return { gltf, url };
    } catch (err) {
      lastError = err;
    }
  }
  throw lastError || new Error(`Failed to load environment asset: ${file}`);
}

const ENVIRONMENT_BUILDERS = {
  'flat-ground': buildUrbanTestPlaza,
  'hilly-terrain': buildForestTrail,
  'obstacle-park': buildNaturalObstacleCourse,
  'sandy-beach': buildCoastalDune,
  'urban-sidewalk': buildUrbanSidewalk,
};

export function disposeObjectTree(root) {
  if (!root) return;
  const disposedGeoms = new Set();
  const disposedMats = new Set();
  const disposedTex = new Set();
  const texKeys = [
    'map',
    'normalMap',
    'roughnessMap',
    'metalnessMap',
    'aoMap',
    'emissiveMap',
    'bumpMap',
    'alphaMap',
    'envMap',
  ];

  root.traverse((obj) => {
    if (obj.geometry && !disposedGeoms.has(obj.geometry)) {
      disposedGeoms.add(obj.geometry);
      obj.geometry.dispose();
    }
    if (obj.isInstancedMesh && typeof obj.dispose === 'function') {
      obj.dispose();
    }
    if (obj.material) {
      const materials = Array.isArray(obj.material) ? obj.material : [obj.material];
      for (const mat of materials) {
        if (!mat || disposedMats.has(mat)) continue;
        disposedMats.add(mat);
        for (const key of texKeys) {
          const tex = mat[key];
          if (tex && !disposedTex.has(tex) && typeof tex.dispose === 'function') {
            disposedTex.add(tex);
            tex.dispose();
          }
        }
        mat.dispose();
      }
    }
  });
}

const UP = new T.Vector3(0, 1, 0);
const DOWN = new T.Vector3(0, -1, 0);
const MAX_WALKABLE_SLOPE_DEG = 38;
const ROBOT_CLEARANCE = 0.19;

function pointToBoxDistance2D(x, z, obs) {
  return pointToObstacleDistance2D(x, z, obs);
}

function pushOutOfBox2D(x, z, obs, margin) {
  return pushOutOfObstacle2D(x, z, obs, margin);
}

export class EnvironmentManager {
  constructor(scene) {
    this.scene = scene;
    this.currentMeta = ENVIRONMENTS[0];
    this.root = null;
    this.groundMesh = null;
    this.walkableMeshes = [];
    this.obstacles = [];
    this.decorObjects = [];
    this.waterMeshes = [];
    this.steppableMeshes = [];
    this.lightingConfig = null;
    this.activeEnvMap = null;
    this.activeEnvTarget = null;
    this.hasExtendedGround = false;
    this.playableLimit = ENVIRONMENTS[0].playableLimit ?? 1.35;
    this.terrainSampler = null;
    this.maxPlannerSlopeDeg = MAX_WALKABLE_SLOPE_DEG;
    this.loadToken = 0;

    this._ray = new T.Raycaster();
    this._origin = new T.Vector3();
    this._normal = new T.Vector3();
    this._normalMatrix = new T.Matrix3();
  }

  async load(envId, { renderer = null } = {}) {
    const meta = ENVIRONMENTS.find((e) => e.id === envId) || ENVIRONMENTS[0];
    const token = ++this.loadToken;

    await loadEnvironmentManifest();

    const builder = ENVIRONMENT_BUILDERS[meta.id];
    if (builder) {
      try {
        const built = await Promise.resolve(builder({ meta, renderer }));
        if (token !== this.loadToken) {
          if (built?.root) disposeObjectTree(built.root);
          if (built?.lighting?.envTarget) built.lighting.envTarget.dispose();
          else if (built?.lighting?.envMap) built.lighting.envMap.dispose();
          return null;
        }

        this.clearCurrent();

        const group = built.root;
        const walkableMeshes = Array.isArray(built.walkableMeshes) && built.walkableMeshes.length
          ? built.walkableMeshes
          : built.groundMesh
            ? [built.groundMesh]
            : [];
        const groundMesh = built.groundMesh || walkableMeshes[0] || null;
        const obstacles = built.obstacles || [];
        const decorObjects = built.decorObjects || [];
        const waterMeshes = built.waterMeshes || [];
        const steppableMeshes = built.steppableMeshes || [];
        const lighting = built.lighting || null;

        this.root = group;
        this.currentMeta = meta;
        this.groundMesh = groundMesh;
        this.walkableMeshes = walkableMeshes;
        this.obstacles = obstacles;
        this.decorObjects = decorObjects;
        this.waterMeshes = waterMeshes;
        this.steppableMeshes = steppableMeshes;
        this.lightingConfig = lighting;
        this.activeEnvMap = lighting?.envMap || null;
        this.activeEnvTarget = lighting?.envTarget || null;
        this.hasExtendedGround = !!built.hasExtendedGround;
        this.playableLimit = built.playableLimit ?? meta.playableLimit ?? 1.35;
        this.terrainSampler = typeof built.terrainSampler === 'function' ? built.terrainSampler : null;
        this.maxPlannerSlopeDeg = built.maxPlannerSlopeDeg ?? MAX_WALKABLE_SLOPE_DEG;

        this.scene.add(group);
        group.updateMatrixWorld(true);
        const bgHex = lighting?.bgColor ?? meta.bgColor;
        const fogHex = lighting?.fogColor ?? bgHex;
        const fogNear = lighting?.fogNear ?? meta.fogNear;
        const fogFar = lighting?.fogFar ?? meta.fogFar;
        this.scene.background = new T.Color(bgHex);
        this.scene.fog = new T.Fog(fogHex, fogNear, fogFar);

        return {
          meta,
          url: `procedural:${meta.id}`,
          groundMesh,
          walkableMeshes,
          obstacles,
          decorObjects,
          hasExtendedGround: this.hasExtendedGround,
          playableLimit: this.playableLimit,
          lighting,
        };
      } catch (err) {
        console.warn(`Procedural builder failed for "${meta.id}", falling back to GLB:`, err);
      }
    }

    const { gltf, url } = await loadEnvironmentAsset(meta.file);

    if (token !== this.loadToken) {
      disposeObjectTree(gltf.scene);
      return null;
    }

    this.clearCurrent();

    const group = gltf.scene;
    group.name = `env-${meta.id}`;
    group.updateMatrixWorld(true);

    let groundMesh = null;
    const walkableMeshes = [];
    const obstacles = [];
    const decorObjects = [];
    const steppableMeshes = [];

    group.traverse((obj) => {
      if (obj.isMesh) {
        obj.receiveShadow = true;
        if (obj.material) {
          obj.material.needsUpdate = true;
        }
      }
      const name = obj.name || '';
      if (name === 'Ground' || name.startsWith('Walkable_')) {
        if (!groundMesh || name === 'Ground') groundMesh = obj;
        walkableMeshes.push(obj);
      } else if (name.startsWith('Obstacle_')) {
        const box = new T.Box3().setFromObject(obj, true);
        const center = new T.Vector3();
        const size = new T.Vector3();
        box.getCenter(center);
        box.getSize(size);
        const isStepStone = name.startsWith('Obstacle_StepStone_');
        const isRaisedSlab = name === 'Obstacle_Raised_Slab';
        const steppable = isStepStone || isRaisedSlab;
        if (steppable) {
          steppableMeshes.push(obj);
        }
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
          steppable,
        });
      } else if (name.startsWith('Decor_')) {
        decorObjects.push(obj);
      }
    });

    this.root = group;
    this.currentMeta = meta;
    this.groundMesh = groundMesh;
    this.walkableMeshes = walkableMeshes;
    this.obstacles = obstacles;
    this.decorObjects = decorObjects;
    this.waterMeshes = [];
    this.steppableMeshes = steppableMeshes;
    this.lightingConfig = null;
    this.activeEnvMap = null;
    this.activeEnvTarget = null;
    this.hasExtendedGround = false;
    this.playableLimit = meta.playableLimit ?? 1.35;
    this.terrainSampler = null;
    this.maxPlannerSlopeDeg = MAX_WALKABLE_SLOPE_DEG;

    this.scene.add(group);
    this.scene.background = new T.Color(meta.bgColor);
    this.scene.fog = new T.Fog(meta.bgColor, meta.fogNear, meta.fogFar);

    return {
      meta,
      url,
      groundMesh,
      walkableMeshes,
      obstacles,
      decorObjects,
      hasExtendedGround: false,
      playableLimit: this.playableLimit,
      lighting: null,
    };
  }

  _extractNormal(hit) {
    if (hit.face && hit.object) {
      this._normalMatrix.getNormalMatrix(hit.object.matrixWorld);
      this._normal.copy(hit.face.normal).applyMatrix3(this._normalMatrix).normalize();
      if (this._normal.y < 0) this._normal.negate();
    } else {
      this._normal.copy(UP);
    }
    return this._normal;
  }

  _getRaycastTargets(includeSteppable) {
    const targets = [];
    if (this.walkableMeshes.length > 0) {
      targets.push(...this.walkableMeshes);
    } else if (this.groundMesh) {
      targets.push(this.groundMesh);
    }
    if (includeSteppable && this.steppableMeshes.length > 0) {
      for (const sm of this.steppableMeshes) {
        if (!targets.includes(sm)) targets.push(sm);
      }
    }
    return targets;
  }

  sampleTerrain(x, z, { includeSteppable = false } = {}) {
    if (this.terrainSampler) {
      const base = this.terrainSampler(x, z);
      if (includeSteppable && this.steppableMeshes.length > 0) {
        let nearStep = false;
        for (const obs of this.obstacles) {
          if (obs.steppable && pointToBoxDistance2D(x, z, obs) <= 0.04) {
            nearStep = true;
            break;
          }
        }
        if (nearStep) {
          this._origin.set(x, 6.0, z);
          this._ray.set(this._origin, DOWN);
          this._ray.far = 14.0;
          const stepHits = this._ray.intersectObjects(this.steppableMeshes, true);
          if (stepHits.length && stepHits[0].point.y > base.height) {
            const topHit = stepHits[0];
            const normal = this._extractNormal(topHit);
            const cosTheta = Math.max(-1, Math.min(1, normal.y));
            const slopeRad = Math.acos(cosTheta);
            const slopeDeg = (slopeRad * 180) / Math.PI;
            return {
              hit: true,
              height: topHit.point.y,
              normal: { x: normal.x, y: normal.y, z: normal.z },
              slopeRad,
              slopeDeg,
              walkable: slopeDeg <= MAX_WALKABLE_SLOPE_DEG,
              surfaceName: topHit.object?.name || 'Steppable',
            };
          }
        }
      }
      return base;
    }

    const targets = this._getRaycastTargets(includeSteppable);
    if (targets.length === 0) {
      return {
        hit: false,
        height: 0,
        normal: { x: 0, y: 1, z: 0 },
        slopeRad: 0,
        slopeDeg: 0,
        walkable: true,
        surfaceName: 'Plane',
      };
    }

    this._origin.set(x, 6.0, z);
    this._ray.set(this._origin, DOWN);
    this._ray.far = 14.0;
    const hits = this._ray.intersectObjects(targets, true);
    if (!hits.length) {
      return {
        hit: false,
        height: 0,
        normal: { x: 0, y: 1, z: 0 },
        slopeRad: 0,
        slopeDeg: 0,
        walkable: false,
        surfaceName: 'None',
      };
    }

    const topHit = hits[0];
    const normal = this._extractNormal(topHit);
    const cosTheta = Math.max(-1, Math.min(1, normal.y));
    const slopeRad = Math.acos(cosTheta);
    const slopeDeg = (slopeRad * 180) / Math.PI;
    const walkable = slopeDeg <= MAX_WALKABLE_SLOPE_DEG;

    return {
      hit: true,
      height: topHit.point.y,
      normal: { x: normal.x, y: normal.y, z: normal.z },
      slopeRad,
      slopeDeg,
      walkable,
      surfaceName: topHit.object?.name || 'Ground',
    };
  }

  pickGroundPoint(raycaster, { includeSteppable = true, checkObstacles = true } = {}) {
    const targets = this._getRaycastTargets(includeSteppable);
    const groundHits = targets.length > 0 ? raycaster.intersectObjects(targets, true) : [];
    const groundHit = groundHits[0] || null;
    const waterHits = this.waterMeshes.length > 0 ? raycaster.intersectObjects(this.waterMeshes, true) : [];
    const waterHit = waterHits[0] || null;

    if (checkObstacles && this.obstacles.length > 0) {
      const blockingObjects = this.getBlockingObstacles({
        allowAllSteppable: includeSteppable,
      }).map((obs) => obs.object).filter(Boolean);
      if (blockingObjects.length > 0) {
        const obsHits = raycaster.intersectObjects(blockingObjects, true);
        const obsHit = obsHits[0] || null;
        const firstSurfaceDist = Math.min(
          groundHit ? groundHit.distance : Infinity,
          waterHit ? waterHit.distance : Infinity,
        );
        if (obsHit && obsHit.distance < firstSurfaceDist - 0.005) {
          let owner = obsHit.object;
          let obstacleName = owner?.name || 'Obstacle';
          while (owner && !String(owner.name || '').startsWith('Obstacle_')) {
            owner = owner.parent;
          }
          if (owner?.name) obstacleName = owner.name;
          return {
            blocked: true,
            obstacleName,
            point: obsHit.point.clone(),
            normal: this._extractNormal(obsHit).clone(),
            objectName: obstacleName,
          };
        }
      }
    }

    if (waterHit && (!groundHit || waterHit.distance <= groundHit.distance + 0.005)) {
      return {
        blocked: false,
        water: true,
        point: waterHit.point.clone(),
        normal: UP.clone(),
        objectName: waterHit.object?.name || 'Decor_OceanSurface',
      };
    }

    if (!groundHit) return null;
    const normal = this._extractNormal(groundHit).clone();
    return {
      blocked: false,
      point: groundHit.point.clone(),
      normal,
      objectName: groundHit.object?.name || 'Ground',
    };
  }

  getNearestObstacle(x, z) {
    if (!this.obstacles.length) {
      return { obstacle: null, distance: Infinity };
    }
    let nearest = null;
    let minDist = Infinity;
    for (const obs of this.obstacles) {
      const d = pointToBoxDistance2D(x, z, obs);
      if (d < minDist) {
        minDist = d;
        nearest = obs;
      }
    }
    return { obstacle: nearest, distance: minDist };
  }

  getBlockingObstacles({
    allowSteppableName = null,
    allowAllSteppable = false,
    allowPassableOverhead = false,
  } = {}) {
    return this.obstacles.filter((obs) => {
      if (allowAllSteppable && obs.steppable) return false;
      if (allowSteppableName && obs.name === allowSteppableName) return false;
      if (allowPassableOverhead && obs.overhead && obs.passableWithCrouch) return false;
      return true;
    });
  }

  findSteppableAt(x, z) {
    for (const obs of this.obstacles) {
      if (!obs.steppable) continue;
      if (pointToBoxDistance2D(x, z, obs) <= 1e-6) {
        return obs;
      }
    }
    return null;
  }

  isSlopeTooSteep(x, z, normalHint = null) {
    if (this.terrainSampler) {
      const s = this.terrainSampler(x, z);
      return !s.hit || !s.walkable || s.slopeDeg > this.maxPlannerSlopeDeg;
    }
    if (normalHint) {
      const ny = Math.max(-1, Math.min(1, normalHint.y));
      const slopeDeg = (Math.acos(ny) * 180) / Math.PI;
      return slopeDeg > this.maxPlannerSlopeDeg;
    }
    return false;
  }

  isPointBlocked(x, z, clearance = ROBOT_CLEARANCE, options = {}) {
    const blockers = this.getBlockingObstacles(options);
    for (const obs of blockers) {
      if (pointToBoxDistance2D(x, z, obs) < clearance) {
        return obs;
      }
    }
    return null;
  }

  adjustTargetForObstacles(x, z, limit = this.playableLimit) {
    const targetStep = this.findSteppableAt(x, z);
    // Low steppable terrain features (curbs, stepping stones, plaza test steps) are walkable
    const allowSteppableName = targetStep ? targetStep.name : null;
    const allowAllSteppable =
      this.currentMeta.id === 'urban-sidewalk' ||
      this.currentMeta.id === 'obstacle-park' ||
      this.currentMeta.id === 'flat-ground';
    const blockers = this.getBlockingObstacles({
      allowSteppableName,
      allowAllSteppable,
      allowPassableOverhead: true,
    });

    let adjX = x;
    let adjZ = z;
    let adjusted = false;
    let blockedBy = null;

    for (let pass = 0; pass < 3; pass++) {
      let moved = false;
      for (const obs of blockers) {
        if (pointToBoxDistance2D(adjX, adjZ, obs) < ROBOT_CLEARANCE) {
          const out = pushOutOfBox2D(adjX, adjZ, obs, ROBOT_CLEARANCE + 0.02);
          if (out.pushed) {
            adjX = Math.max(-limit, Math.min(limit, out.x));
            adjZ = Math.max(-limit, Math.min(limit, out.z));
            adjusted = true;
            blockedBy = obs.name;
            moved = true;
          }
        }
      }
      if (!moved) break;
    }

    if (this.terrainSampler && this.isSlopeTooSteep(adjX, adjZ)) {
      let best = null;
      for (const rad of [0.18, 0.35, 0.55, 0.8, 1.1, 1.45]) {
        for (let k = 0; k < 12; k++) {
          const ang = (k / 12) * Math.PI * 2;
          const cx = Math.max(-limit, Math.min(limit, adjX + Math.cos(ang) * rad));
          const cz = Math.max(-limit, Math.min(limit, adjZ + Math.sin(ang) * rad));
          if (
            !this.isSlopeTooSteep(cx, cz) &&
            !this.isPointBlocked(cx, cz, ROBOT_CLEARANCE, {
              allowSteppableName,
              allowAllSteppable,
              allowPassableOverhead: true,
            })
          ) {
            best = { x: cx, z: cz };
            break;
          }
        }
        if (best) break;
      }
      if (best) {
        adjX = best.x;
        adjZ = best.z;
        adjusted = true;
        if (!blockedBy) blockedBy = 'SteepTerrain';
      }
    }

    return {
      x: Math.round(adjX * 100) / 100,
      z: Math.round(adjZ * 100) / 100,
      adjusted,
      blockedBy,
      allowSteppableName,
      allowAllSteppable,
    };
  }

  isSegmentClear(x1, z1, x2, z2, clearance, options) {
    const dist = Math.hypot(x2 - x1, z2 - z1);
    const steps = Math.max(8, Math.ceil(dist / 0.06));
    for (let i = 1; i <= steps; i++) {
      const t = i / steps;
      const sx = x1 + (x2 - x1) * t;
      const sz = z1 + (z2 - z1) * t;
      if (this.isPointBlocked(sx, sz, clearance, options)) {
        return false;
      }
      if (this.terrainSampler && this.isSlopeTooSteep(sx, sz)) {
        return false;
      }
    }
    return true;
  }

  isArcClear(cursor, targetPt, makeArcFn, clearance, options) {
    const arc = makeArcFn(cursor, targetPt.x, targetPt.z);
    if (!arc) return true;
    const samples = Math.max(12, Math.ceil(arc.length / 0.08));
    for (let i = 1; i <= samples; i++) {
      const pt = arc.at(i / samples);
      if (this.isPointBlocked(pt.x, pt.z, clearance, options)) {
        return false;
      }
      if (this.terrainSampler && this.isSlopeTooSteep(pt.x, pt.z)) {
        return false;
      }
    }
    return true;
  }

  planWaypoints(start, targetX, targetZ, makeArcFn, limit = this.playableLimit) {
    const targetInfo = this.adjustTargetForObstacles(targetX, targetZ, limit);
    const finalX = targetInfo.x;
    const finalZ = targetInfo.z;
    const filterOpts = {
      allowSteppableName: targetInfo.allowSteppableName,
      allowAllSteppable: targetInfo.allowAllSteppable,
      allowPassableOverhead: true,
    };

    const directArc = makeArcFn(start, finalX, finalZ);
    if (!directArc) return null;

    const hitObstacles = new Set();
    if (targetInfo.blockedBy) hitObstacles.add(targetInfo.blockedBy);
    let hitSteep = false;

    // Check if direct arc collides with any blocking obstacle or steep embankment
    const checkSamples = 28;
    for (let i = 1; i <= checkSamples; i++) {
      const pt = directArc.at(i / checkSamples);
      const hit = this.isPointBlocked(pt.x, pt.z, ROBOT_CLEARANCE * 0.92, filterOpts);
      if (hit) hitObstacles.add(hit.name);
      if (this.terrainSampler && this.isSlopeTooSteep(pt.x, pt.z)) {
        hitSteep = true;
        hitObstacles.add('SteepSlope');
      }
    }

    if ((hitObstacles.size === 0 && !hitSteep) || (this.obstacles.length === 0 && !this.terrainSampler)) {
      return {
        waypoints: [{ x: finalX, z: finalZ }],
        targetX: finalX,
        targetZ: finalZ,
        adjusted: targetInfo.adjusted,
        detoured: false,
        avoidedNames: Array.from(hitObstacles),
      };
    }

    // Lightweight 2D A* grid search over [-limit, limit]
    const step = 0.1;
    const halfN = Math.round(limit / step);
    const size = halfN * 2 + 1;
    const toIdx = (v) => Math.max(0, Math.min(size - 1, Math.round(v / step) + halfN));
    const toWorld = (idx) => (idx - halfN) * step;

    // If start is right next to an obstacle (e.g. after Direct Challenge stop), step out of clearance before A*
    let planStartX = start.x;
    let planStartZ = start.z;
    let escapedStart = false;
    if (this.isPointBlocked(planStartX, planStartZ, ROBOT_CLEARANCE * 1.12, filterOpts)) {
      const blockers = this.getBlockingObstacles(filterOpts);
      for (let pass = 0; pass < 3; pass++) {
        for (const obs of blockers) {
          if (pointToBoxDistance2D(planStartX, planStartZ, obs) < ROBOT_CLEARANCE + 0.04) {
            const out = pushOutOfBox2D(planStartX, planStartZ, obs, ROBOT_CLEARANCE + 0.05);
            if (out.pushed) {
              planStartX = Math.max(-limit, Math.min(limit, out.x));
              planStartZ = Math.max(-limit, Math.min(limit, out.z));
              escapedStart = true;
            }
          }
        }
      }
    }

    const sx = toIdx(planStartX);
    const sz = toIdx(planStartZ);
    const gx = toIdx(finalX);
    const gz = toIdx(finalZ);

    const gridBlocked = new Uint8Array(size * size);
    for (let ix = 0; ix < size; ix++) {
      for (let iz = 0; iz < size; iz++) {
        if ((ix === sx && iz === sz) || (ix === gx && iz === gz)) continue;
        const wx = toWorld(ix);
        const wz = toWorld(iz);
        if (this.isPointBlocked(wx, wz, ROBOT_CLEARANCE * 1.08, filterOpts)) {
          gridBlocked[ix * size + iz] = 1;
        } else if (this.terrainSampler && this.isSlopeTooSteep(wx, wz)) {
          gridBlocked[ix * size + iz] = 1;
        }
      }
    }

    const total = size * size;
    const gScore = new Float32Array(total).fill(Infinity);
    const fScore = new Float32Array(total).fill(Infinity);
    const parent = new Int32Array(total).fill(-1);
    const closed = new Uint8Array(total);
    const open = [];

    const startKey = sx * size + sz;
    const goalKey = gx * size + gz;
    gScore[startKey] = 0;
    fScore[startKey] = Math.hypot(gx - sx, gz - sz);
    open.push(startKey);

    const dirs = [
      [1, 0, 1],
      [-1, 0, 1],
      [0, 1, 1],
      [0, -1, 1],
      [1, 1, Math.SQRT2],
      [1, -1, Math.SQRT2],
      [-1, 1, Math.SQRT2],
      [-1, -1, Math.SQRT2],
    ];

    let found = false;
    while (open.length > 0) {
      let bestPos = 0;
      for (let i = 1; i < open.length; i++) {
        if (fScore[open[i]] < fScore[open[bestPos]]) bestPos = i;
      }
      const cur = open.splice(bestPos, 1)[0];
      if (cur === goalKey) {
        found = true;
        break;
      }
      closed[cur] = 1;
      const cx = Math.floor(cur / size);
      const cz = cur % size;

      for (const [dx, dz, cost] of dirs) {
        const nx = cx + dx;
        const nz = cz + dz;
        if (nx < 0 || nx >= size || nz < 0 || nz >= size) continue;
        const nKey = nx * size + nz;
        if (closed[nKey] || gridBlocked[nKey]) continue;
        // Prevent diagonal corner cutting
        if (dx !== 0 && dz !== 0) {
          if (gridBlocked[(cx + dx) * size + cz] || gridBlocked[cx * size + (cz + dz)]) {
            continue;
          }
        }
        const tentative = gScore[cur] + cost;
        if (tentative < gScore[nKey]) {
          parent[nKey] = cur;
          gScore[nKey] = tentative;
          fScore[nKey] = tentative + Math.hypot(gx - nx, gz - nz);
          if (!open.includes(nKey)) open.push(nKey);
        }
      }
    }

    if (!found) {
      return {
        waypoints: [{ x: finalX, z: finalZ }],
        targetX: finalX,
        targetZ: finalZ,
        adjusted: targetInfo.adjusted,
        detoured: false,
        avoidedNames: Array.from(hitObstacles),
      };
    }

    // Reconstruct path and prune with line-of-sight smoothing
    const raw = [];
    let trace = goalKey;
    while (trace !== -1 && trace !== startKey) {
      const tx = Math.floor(trace / size);
      const tz = trace % size;
      raw.push({ x: toWorld(tx), z: toWorld(tz) });
      trace = parent[trace];
    }
    raw.reverse();
    if (escapedStart && Math.hypot(planStartX - start.x, planStartZ - start.z) > 0.02) {
      raw.unshift({ x: Math.round(planStartX * 100) / 100, z: Math.round(planStartZ * 100) / 100 });
    }
    if (raw.length > 0) {
      raw[raw.length - 1] = { x: finalX, z: finalZ };
    }

    const full = [{ x: start.x, z: start.z }, ...raw];
    const pruned = [];
    let anchor = 0;
    let cursor = {
      x: start.x,
      z: start.z,
      yaw: start.yaw ?? 0,
      left: start.left ?? 0,
      right: start.right ?? 0,
    };
    while (anchor < full.length - 1) {
      let furthest = anchor + 1;
      for (let j = full.length - 1; j > anchor + 1; j--) {
        if (
          this.isSegmentClear(
            full[anchor].x,
            full[anchor].z,
            full[j].x,
            full[j].z,
            ROBOT_CLEARANCE * 1.0,
            filterOpts,
          ) &&
          this.isArcClear(
            cursor,
            full[j],
            makeArcFn,
            ROBOT_CLEARANCE * 0.96,
            filterOpts,
          )
        ) {
          furthest = j;
          break;
        }
      }
      const nextWp = full[furthest];
      const arc = makeArcFn(cursor, nextWp.x, nextWp.z);
      if (arc) cursor = arc.at(1);
      pruned.push(nextWp);
      anchor = furthest;
    }

    return {
      waypoints: pruned.length ? pruned : [{ x: finalX, z: finalZ }],
      targetX: finalX,
      targetZ: finalZ,
      adjusted: targetInfo.adjusted,
      detoured: pruned.length > 1 || targetInfo.adjusted,
      avoidedNames: Array.from(hitObstacles),
    };
  }

  clearCurrent() {
    if (this.activeEnvMap && this.scene.environment === this.activeEnvMap) {
      this.scene.environment = null;
    }
    if (this.activeEnvTarget) {
      this.activeEnvTarget.dispose();
      this.activeEnvTarget = null;
      this.activeEnvMap = null;
    } else if (this.activeEnvMap) {
      this.activeEnvMap.dispose();
      this.activeEnvMap = null;
    }
    if (this.root) {
      this.scene.remove(this.root);
      disposeObjectTree(this.root);
      this.root = null;
    }
    this.groundMesh = null;
    this.walkableMeshes = [];
    this.obstacles = [];
    this.decorObjects = [];
    this.waterMeshes = [];
    this.steppableMeshes = [];
    this.lightingConfig = null;
    this.hasExtendedGround = false;
    this.terrainSampler = null;
    this.maxPlannerSlopeDeg = MAX_WALKABLE_SLOPE_DEG;
  }
}
