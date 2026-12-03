import * as T from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import {
  mulberry32,
  createPlazaPavingTextures,
  createBorderStoneTextures,
  createPlanterWallTextures,
  createAsphaltTextures,
  createWoodSlatTexture,
  createBarkTexture,
  createSoilTexture,
  createFacadeTexture,
  createOutdoorSkyDome,
  createOutdoorEnvironmentMap,
  buildPlanterBox,
  buildModernBench,
  buildStreetlight,
} from '../core/scene-kit.js';
import { createObbCollider, makeBox3FromCollider } from '../core/colliders.js';

function createMergedTreeTrunkGeometry() {
  const parts = [];

  const mainTrunk = new T.CylinderGeometry(0.068, 0.115, 1.38, 9);
  mainTrunk.translate(0, 0.69, 0);
  parts.push(mainTrunk);

  const branchSpecs = [
    { len: 0.62, rTop: 0.028, rBot: 0.052, rx: 0.42, rz: 0.34, y: 1.08, ry: 0.2 },
    { len: 0.56, rTop: 0.024, rBot: 0.048, rx: -0.36, rz: 0.42, y: 1.15, ry: 2.3 },
    { len: 0.54, rTop: 0.024, rBot: 0.046, rx: 0.22, rz: -0.45, y: 1.12, ry: 4.1 },
  ];

  for (const b of branchSpecs) {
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

export function buildUrbanTestPlaza({ renderer } = {}) {
  const rng = mulberry32(202604);
  const maxAnisotropy = renderer?.capabilities?.getMaxAnisotropy?.() ?? 4;

  const root = new T.Group();
  root.name = 'env-flat-ground';

  const walkableMeshes = [];
  const obstacles = [];
  const decorObjects = [];
  const steppableMeshes = [];

  // 1. Procedural PBR textures & materials
  const plazaTex = createPlazaPavingTextures(maxAnisotropy);
  for (const t of [plazaTex.map, plazaTex.roughnessMap, plazaTex.bumpMap]) {
    t.repeat.set(7, 7);
  }
  const plazaGroundMat = new T.MeshStandardMaterial({
    map: plazaTex.map,
    roughnessMap: plazaTex.roughnessMap,
    bumpMap: plazaTex.bumpMap,
    bumpScale: 0.008,
    roughness: 0.86,
    metalness: 0.02,
  });

  const borderTex = createBorderStoneTextures(maxAnisotropy);
  for (const t of [borderTex.map, borderTex.roughnessMap]) {
    t.repeat.set(6, 1);
  }
  const borderInlayMat = new T.MeshStandardMaterial({
    map: borderTex.map,
    roughnessMap: borderTex.roughnessMap,
    roughness: 0.78,
    metalness: 0.04,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  });

  const wallTex = createBorderStoneTextures(maxAnisotropy);
  wallTex.map.repeat.set(2, 1);
  wallTex.roughnessMap.repeat.set(2, 1);
  const planterWallTex = createPlanterWallTextures(maxAnisotropy);
  const planterWallMat = new T.MeshStandardMaterial({
    map: planterWallTex.map,
    roughnessMap: planterWallTex.roughnessMap,
    roughness: 0.86,
    metalness: 0.02,
  });
  const planterCopingMat = new T.MeshStandardMaterial({
    color: 0xb7b8b4,
    map: wallTex.map,
    roughnessMap: wallTex.roughnessMap,
    roughness: 0.72,
    metalness: 0.04,
  });
  const trimMetalMat = new T.MeshStandardMaterial({
    color: 0x3b4248,
    roughness: 0.42,
    metalness: 0.75,
  });

  const soilTex = createSoilTexture(maxAnisotropy);
  soilTex.repeat.set(2, 2);
  const soilMat = new T.MeshStandardMaterial({
    map: soilTex,
    roughness: 0.96,
    metalness: 0.0,
  });

  const woodTex = createWoodSlatTexture(maxAnisotropy);
  const seatMat = new T.MeshStandardMaterial({
    map: woodTex,
    roughness: 0.64,
    metalness: 0.02,
  });

  const poleMat = new T.MeshStandardMaterial({
    color: 0x2f373f,
    roughness: 0.36,
    metalness: 0.78,
  });
  const lensMat = new T.MeshStandardMaterial({
    color: 0xfff5dc,
    emissive: 0xffdf9e,
    emissiveIntensity: 0.75,
    roughness: 0.2,
    metalness: 0.1,
  });
  const brassBandMat = new T.MeshStandardMaterial({
    color: 0xc29e63,
    roughness: 0.32,
    metalness: 0.82,
  });

  const asphaltTex = createAsphaltTextures(maxAnisotropy);
  asphaltTex.repeat.set(28, 28);
  const streetMat = new T.MeshStandardMaterial({
    map: asphaltTex,
    roughness: 0.92,
    metalness: 0.02,
  });

  const lawnMat = new T.MeshStandardMaterial({
    color: 0x6f8d63,
    roughness: 0.92,
    metalness: 0.0,
  });

  // 2. Sky Dome & Lighting/Atmosphere Metadata
  const sunDir = new T.Vector3(0.54, 0.68, 0.44).normalize();
  const skyDome = createOutdoorSkyDome({
    zenithColor: 0x6ba6db,
    horizonColor: 0xdae7f2,
    groundColor: 0xbcc5cd,
    sunColor: 0xfff2d6,
    sunDir,
    radius: 58,
  });
  root.add(skyDome);
  decorObjects.push(skyDome);

  const envResult = createOutdoorEnvironmentMap(renderer, {
    skyColor: 0xc7e0f6,
    groundColor: 0x90897d,
    sunColor: 0xfff2db,
  });

  // 3. Walkable Plaza Ground Layer (strictly flat Y = 0, normal = (0,1,0))
  const plazaSize = 9.6;
  const plazaGround = new T.Mesh(new T.PlaneGeometry(plazaSize, plazaSize), plazaGroundMat);
  plazaGround.name = 'Ground';
  plazaGround.rotation.x = -Math.PI / 2;
  plazaGround.position.y = 0;
  plazaGround.receiveShadow = true;
  plazaGround.castShadow = false;
  root.add(plazaGround);
  walkableMeshes.push(plazaGround);

  // Subtle architectural stone border framing the unobstructed central testing zone (visual-only, flush)
  const inlayGroup = new T.Group();
  inlayGroup.name = 'Decor_PlazaInlay';
  const frameDist = 1.94;
  const bandW = 0.22;
  const bandLen = frameDist * 2 + bandW;

  const bandNSGeom = new T.PlaneGeometry(bandLen, bandW);
  const bandEWGeom = new T.PlaneGeometry(bandW, bandLen - bandW * 2);

  for (const sz of [-1, 1]) {
    const m = new T.Mesh(bandNSGeom, borderInlayMat);
    m.rotation.x = -Math.PI / 2;
    m.position.set(0, 0.0004, sz * frameDist);
    m.receiveShadow = true;
    inlayGroup.add(m);
  }
  for (const sx of [-1, 1]) {
    const m = new T.Mesh(bandEWGeom, borderInlayMat);
    m.rotation.x = -Math.PI / 2;
    m.position.set(sx * frameDist, 0.0004, 0);
    m.receiveShadow = true;
    inlayGroup.add(m);
  }

  // Outer perimeter curb trim framing the 9.6m x 9.6m plaza slab
  const curbTrimMat = new T.MeshStandardMaterial({
    color: 0x898f94,
    roughness: 0.78,
    metalness: 0.04,
  });
  const curbWidth = 0.28;
  const curbH = 0.09;
  const halfP = plazaSize * 0.5;
  const curbNS = new T.BoxGeometry(plazaSize + curbWidth * 2, curbH, curbWidth);
  const curbEW = new T.BoxGeometry(curbWidth, curbH, plazaSize);
  for (const sz of [-1, 1]) {
    const c = new T.Mesh(curbNS, curbTrimMat);
    c.position.set(0, -curbH * 0.5 - 0.001, sz * (halfP + curbWidth * 0.5));
    c.receiveShadow = true;
    inlayGroup.add(c);
  }
  for (const sx of [-1, 1]) {
    const c = new T.Mesh(curbEW, curbTrimMat);
    c.position.set(sx * (halfP + curbWidth * 0.5), -curbH * 0.5 - 0.001, 0);
    c.receiveShadow = true;
    inlayGroup.add(c);
  }
  root.add(inlayGroup);
  decorObjects.push(inlayGroup);

  // 4. Extended Outer Street, Parkways & Horizon Ground (no floating edges)
  const outerGroundGroup = new T.Group();
  outerGroundGroup.name = 'Decor_OuterSurroundings';

  const streetPlane = new T.Mesh(new T.PlaneGeometry(88, 88), streetMat);
  streetPlane.rotation.x = -Math.PI / 2;
  streetPlane.position.y = -0.09;
  streetPlane.receiveShadow = true;
  outerGroundGroup.add(streetPlane);

  // Outer green parkway strips flanking the urban street around the plaza
  const parkStripSpecs = [
    { x: 0, z: -9.8, w: 28, d: 3.4 },
    { x: 0, z: 9.8, w: 28, d: 3.4 },
    { x: -9.8, z: 0, w: 3.4, d: 16.2 },
    { x: 9.8, z: 0, w: 3.4, d: 16.2 },
  ];
  const parkCurbParts = [];
  for (const spec of parkStripSpecs) {
    const strip = new T.Mesh(new T.BoxGeometry(spec.w, 0.07, spec.d), lawnMat);
    strip.position.set(spec.x, -0.055, spec.z);
    strip.receiveShadow = true;
    outerGroundGroup.add(strip);

    const borderT = 0.18;
    const borderH = 0.078;
    const nsW = spec.w + borderT * 2;
    for (const sz of [-1, 1]) {
      const g = new T.BoxGeometry(nsW, borderH, borderT);
      g.translate(spec.x, -0.051, spec.z + sz * (spec.d * 0.5 + borderT * 0.5));
      parkCurbParts.push(g);
    }
    for (const sx of [-1, 1]) {
      const g = new T.BoxGeometry(borderT, borderH, spec.d);
      g.translate(spec.x + sx * (spec.w * 0.5 + borderT * 0.5), -0.051, spec.z);
      parkCurbParts.push(g);
    }
  }
  const parkCurbGeom = mergeGeometries(parkCurbParts, false);
  for (const g of parkCurbParts) g.dispose();
  const parkCurbs = new T.Mesh(parkCurbGeom, curbTrimMat);
  parkCurbs.receiveShadow = true;
  outerGroundGroup.add(parkCurbs);

  // Subtle dashed street lane markings on surrounding avenue
  const dashParts = [];
  const laneDist = 6.55;
  for (let d = -16; d <= 16; d += 3.2) {
    if (Math.abs(d) < 5.2) continue;
    const gN = new T.PlaneGeometry(1.4, 0.11);
    gN.rotateX(-Math.PI / 2);
    gN.translate(d, -0.087, -laneDist);
    dashParts.push(gN);

    const gS = new T.PlaneGeometry(1.4, 0.11);
    gS.rotateX(-Math.PI / 2);
    gS.translate(d, -0.087, laneDist);
    dashParts.push(gS);

    const gW = new T.PlaneGeometry(0.11, 1.4);
    gW.rotateX(-Math.PI / 2);
    gW.translate(-laneDist, -0.087, d);
    dashParts.push(gW);

    const gE = new T.PlaneGeometry(0.11, 1.4);
    gE.rotateX(-Math.PI / 2);
    gE.translate(laneDist, -0.087, d);
    dashParts.push(gE);
  }
  const dashGeom = mergeGeometries(dashParts, false);
  for (const g of dashParts) g.dispose();
  const dashMat = new T.MeshStandardMaterial({
    color: 0xd6dce0,
    roughness: 0.85,
    metalness: 0.0,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  });
  const streetDashes = new T.Mesh(dashGeom, dashMat);
  streetDashes.receiveShadow = true;
  outerGroundGroup.add(streetDashes);

  root.add(outerGroundGroup);
  decorObjects.push(outerGroundGroup);

  // 5. Perimeter Plaza Furniture & Obstacles (strictly outside [-1.85, 1.85] baseline walking zone)
  const planterSpecs = [
    { name: 'Obstacle_Planter_NW', x: -2.72, z: -2.72 },
    { name: 'Obstacle_Planter_NE', x: 2.72, z: -2.72 },
    { name: 'Obstacle_Planter_SW', x: -2.72, z: 2.72 },
    { name: 'Obstacle_Planter_SE', x: 2.72, z: 2.72 },
  ];

  for (const ps of planterSpecs) {
    const planter = buildPlanterBox({
      name: ps.name,
      width: 1.28,
      depth: 1.28,
      height: 0.42,
      wallMat: planterWallMat,
      copingMat: planterCopingMat,
      soilMat,
      trimMat: trimMetalMat,
    });
    planter.position.set(ps.x, 0, ps.z);
    root.add(planter);
    obstacles.push(buildObstacleRecord(ps.name, planter, false));
  }

  const benchSpecs = [
    { name: 'Obstacle_Bench_N1', x: -0.92, z: -3.08, ry: 0 },
    { name: 'Obstacle_Bench_N2', x: 0.92, z: -3.08, ry: 0 },
    { name: 'Obstacle_Bench_S1', x: -0.92, z: 3.08, ry: Math.PI },
    { name: 'Obstacle_Bench_S2', x: 0.92, z: 3.08, ry: Math.PI },
    { name: 'Obstacle_Bench_W1', x: -3.08, z: -0.92, ry: Math.PI / 2 },
    { name: 'Obstacle_Bench_W2', x: -3.08, z: 0.92, ry: Math.PI / 2 },
    { name: 'Obstacle_Bench_E1', x: 3.08, z: -0.92, ry: -Math.PI / 2 },
    { name: 'Obstacle_Bench_E2', x: 3.08, z: 0.92, ry: -Math.PI / 2 },
  ];

  for (const bs of benchSpecs) {
    const bench = buildModernBench({
      name: bs.name,
      length: 1.24,
      seatMat,
      metalMat: trimMetalMat,
    });
    bench.position.set(bs.x, 0, bs.z);
    bench.rotation.y = bs.ry;
    root.add(bench);
    obstacles.push(buildObstacleRecord(bs.name, bench, false));
  }

  // 6. Streetlights (Decor_ only, positioned at outer plaza corners inside bollard ring)
  const lightSpecs = [
    { name: 'Decor_Streetlight_NW', x: -4.22, z: -4.22, ry: -Math.PI * 0.25 },
    { name: 'Decor_Streetlight_NE', x: 4.22, z: -4.22, ry: -Math.PI * 0.75 },
    { name: 'Decor_Streetlight_SW', x: -4.22, z: 4.22, ry: Math.PI * 0.25 },
    { name: 'Decor_Streetlight_SE', x: 4.22, z: 4.22, ry: Math.PI * 0.75 },
  ];
  for (const ls of lightSpecs) {
    const light = buildStreetlight({
      name: ls.name,
      height: 3.2,
      poleMat,
      lensMat,
    });
    light.position.set(ls.x, 0, ls.z);
    light.rotation.y = ls.ry;
    root.add(light);
    decorObjects.push(light);
  }

  // 7. Instanced Perimeter Bollards along outer plaza apron
  const bollardPositions = [];
  const bRing = 4.55;
  for (const offset of [-3.3, -1.65, 0, 1.65, 3.3]) {
    bollardPositions.push([offset, -bRing], [offset, bRing], [-bRing, offset], [bRing, offset]);
  }
  const bollardShaftGeom = new T.CylinderGeometry(0.055, 0.062, 0.64, 12);
  bollardShaftGeom.translate(0, 0.32, 0);
  const bollardRingGeom = new T.CylinderGeometry(0.059, 0.059, 0.045, 12);
  bollardRingGeom.translate(0, 0.54, 0);

  const bollardShafts = new T.InstancedMesh(bollardShaftGeom, poleMat, bollardPositions.length);
  bollardShafts.name = 'Decor_BollardShafts';
  bollardShafts.castShadow = true;
  bollardShafts.receiveShadow = true;

  const bollardBands = new T.InstancedMesh(bollardRingGeom, brassBandMat, bollardPositions.length);
  bollardBands.name = 'Decor_BollardBands';

  const dummy = new T.Object3D();
  bollardPositions.forEach(([bx, bz], i) => {
    dummy.position.set(bx, 0, bz);
    dummy.rotation.set(0, 0, 0);
    dummy.scale.set(1, 1, 1);
    dummy.updateMatrix();
    bollardShafts.setMatrixAt(i, dummy.matrix);
    bollardBands.setMatrixAt(i, dummy.matrix);
  });
  bollardShafts.instanceMatrix.needsUpdate = true;
  bollardBands.instanceMatrix.needsUpdate = true;
  bollardShafts.computeBoundingSphere();
  bollardBands.computeBoundingSphere();
  root.add(bollardShafts, bollardBands);
  decorObjects.push(bollardShafts, bollardBands);

  // 8. Instanced Stylized Trees & Planter Shrubs (Visual-only, zero obstacle interference)
  const treePlacements = [
    // 4 Plaza Planter Trees (rooted cleanly in soil at y = 0.365)
    { x: -2.72, y: 0.365, z: -2.72, scale: 0.94 },
    { x: 2.72, y: 0.365, z: -2.72, scale: 0.98 },
    { x: -2.72, y: 0.365, z: 2.72, scale: 0.92 },
    { x: 2.72, y: 0.365, z: 2.72, scale: 0.96 },
    // 10 Outer Boulevard Parkway Trees (rooted in parkway strip at y = -0.02)
    { x: -7.5, y: -0.02, z: -9.8, scale: 1.22 },
    { x: -2.5, y: -0.02, z: -9.8, scale: 1.32 },
    { x: 2.5, y: -0.02, z: -9.8, scale: 1.18 },
    { x: 7.5, y: -0.02, z: -9.8, scale: 1.28 },
    { x: -9.8, y: -0.02, z: -4.2, scale: 1.25 },
    { x: -9.8, y: -0.02, z: 4.2, scale: 1.20 },
    { x: 9.8, y: -0.02, z: -4.2, scale: 1.30 },
    { x: 9.8, y: -0.02, z: 4.2, scale: 1.22 },
    { x: -6.5, y: -0.02, z: 9.8, scale: 1.26 },
    { x: 6.5, y: -0.02, z: 9.8, scale: 1.24 },
  ];

  const trunkGeom = createMergedTreeTrunkGeometry();
  const barkTex = createBarkTexture(maxAnisotropy);
  const barkMat = new T.MeshStandardMaterial({
    map: barkTex,
    roughness: 0.9,
    metalness: 0.0,
  });
  const trunkInst = new T.InstancedMesh(trunkGeom, barkMat, treePlacements.length);
  trunkInst.name = 'Decor_TreeTrunks';
  trunkInst.castShadow = true;
  trunkInst.receiveShadow = true;

  // Each tree gets 6 organic canopy lobes in a single InstancedMesh
  const lobeOffsets = [
    [0.0, 1.88, 0.0, 0.56],
    [-0.36, 1.68, 0.18, 0.44],
    [0.34, 1.72, -0.22, 0.45],
    [0.12, 1.66, 0.36, 0.42],
    [-0.18, 1.74, -0.34, 0.43],
    [0.04, 2.15, -0.04, 0.39],
  ];
  const canopyGeom = new T.IcosahedronGeometry(1.0, 2);
  const canopyMat = new T.MeshStandardMaterial({
    color: 0xffffff,
    roughness: 0.84,
    metalness: 0.0,
  });
  const totalLobes = treePlacements.length * lobeOffsets.length;
  const canopyInst = new T.InstancedMesh(canopyGeom, canopyMat, totalLobes);
  canopyInst.name = 'Decor_TreeCanopies';
  canopyInst.castShadow = true;
  canopyInst.receiveShadow = true;

  const leafColors = [
    new T.Color(0x5b8a53),
    new T.Color(0x6b9a5e),
    new T.Color(0x4f7d4a),
    new T.Color(0x78a364),
  ];
  const colorTmp = new T.Color();

  let lobeIdx = 0;
  treePlacements.forEach((tp, ti) => {
    const yaw = rng() * Math.PI * 2;
    const sc = tp.scale * (0.95 + rng() * 0.1);
    dummy.position.set(tp.x, tp.y, tp.z);
    dummy.rotation.set(0, yaw, 0);
    dummy.scale.set(sc, sc, sc);
    dummy.updateMatrix();
    trunkInst.setMatrixAt(ti, dummy.matrix);

    const cosY = Math.cos(yaw);
    const sinY = Math.sin(yaw);
    for (let li = 0; li < lobeOffsets.length; li++) {
      const [ox, oy, oz, rad] = lobeOffsets[li];
      const rx = ox * cosY - oz * sinY;
      const rz = ox * sinY + oz * cosY;
      const rScale = rad * sc * (0.92 + rng() * 0.16);
      dummy.position.set(tp.x + rx * sc, tp.y + oy * sc, tp.z + rz * sc);
      dummy.rotation.set(rng() * 0.4, rng() * Math.PI, rng() * 0.4);
      dummy.scale.set(rScale * 1.08, rScale * 0.86, rScale * 1.05);
      dummy.updateMatrix();
      canopyInst.setMatrixAt(lobeIdx, dummy.matrix);

      colorTmp.copy(leafColors[(ti + li) % leafColors.length]);
      colorTmp.offsetHSL((rng() - 0.5) * 0.02, (rng() - 0.5) * 0.04, (rng() - 0.5) * 0.05);
      canopyInst.setColorAt(lobeIdx, colorTmp);
      lobeIdx++;
    }
  });
  trunkInst.instanceMatrix.needsUpdate = true;
  canopyInst.instanceMatrix.needsUpdate = true;
  if (canopyInst.instanceColor) canopyInst.instanceColor.needsUpdate = true;
  trunkInst.computeBoundingSphere();
  canopyInst.computeBoundingSphere();
  root.add(trunkInst, canopyInst);
  decorObjects.push(trunkInst, canopyInst);

  // Ornamental shrubs inside planters + along parkway beds
  const shrubCoords = [];
  for (const ps of planterSpecs) {
    for (const [ox, oz] of [[-0.31, -0.29], [0.30, -0.30], [-0.29, 0.30], [0.31, 0.29]]) {
      shrubCoords.push({ x: ps.x + ox, y: 0.385, z: ps.z + oz, s: 0.16 + rng() * 0.04 });
    }
  }
  for (let i = -5; i <= 5; i++) {
    if (i === 0) continue;
    shrubCoords.push({ x: i * 1.85, y: -0.02, z: -9.1, s: 0.28 + rng() * 0.12 });
    shrubCoords.push({ x: i * 2.1, y: -0.02, z: 9.1, s: 0.26 + rng() * 0.12 });
  }
  const shrubGeom = new T.DodecahedronGeometry(1.0, 1);
  const shrubMat = new T.MeshStandardMaterial({
    color: 0xffffff,
    roughness: 0.88,
    metalness: 0.0,
  });
  const shrubInst = new T.InstancedMesh(shrubGeom, shrubMat, shrubCoords.length);
  shrubInst.name = 'Decor_PlanterShrubs';
  shrubInst.castShadow = true;
  shrubInst.receiveShadow = true;
  shrubCoords.forEach((sc, idx) => {
    dummy.position.set(sc.x, sc.y + sc.s * 0.55, sc.z);
    dummy.rotation.set(0, rng() * Math.PI * 2, 0);
    dummy.scale.set(sc.s * 1.15, sc.s * 0.82, sc.s);
    dummy.updateMatrix();
    shrubInst.setMatrixAt(idx, dummy.matrix);
    colorTmp.setHex(idx % 2 === 0 ? 0x5c854e : 0x6f9759).offsetHSL(0, 0, (rng() - 0.5) * 0.06);
    shrubInst.setColorAt(idx, colorTmp);
  });
  shrubInst.instanceMatrix.needsUpdate = true;
  if (shrubInst.instanceColor) shrubInst.instanceColor.needsUpdate = true;
  shrubInst.computeBoundingSphere();
  root.add(shrubInst);
  decorObjects.push(shrubInst);

  // 9. Cohesive Urban Skyline Backdrop (14m – 32m radius, visual-only)
  const cityGroup = new T.Group();
  cityGroup.name = 'Decor_CityBackdrop';

  const facadeA = createFacadeTexture({ base: '#ddd8ce', windowTint: '#5b7287', frame: '#b4afa4' }, maxAnisotropy);
  const facadeB = createFacadeTexture({ base: '#c9cfd6', windowTint: '#4f6477', frame: '#98a1ab' }, maxAnisotropy);
  const facadeC = createFacadeTexture({ base: '#d9ccb9', windowTint: '#627482', frame: '#b3a38e' }, maxAnisotropy);
  const roofMat = new T.MeshStandardMaterial({ color: 0xa6acb2, roughness: 0.88, metalness: 0.05 });
  const facadeMats = [
    new T.MeshStandardMaterial({ map: facadeA, roughness: 0.78, metalness: 0.06 }),
    new T.MeshStandardMaterial({ map: facadeB, roughness: 0.72, metalness: 0.08 }),
    new T.MeshStandardMaterial({ map: facadeC, roughness: 0.8, metalness: 0.04 }),
  ];

  const buildingSpecs = [
    // North block (behind robot in default camera view)
    { x: -13.5, z: -17.5, w: 7.5, d: 5.5, h: 7.4, mat: 0 },
    { x: -4.2, z: -19.5, w: 7.2, d: 5.8, h: 9.2, mat: 1 },
    { x: 5.8, z: -18.0, w: 7.8, d: 5.6, h: 6.8, mat: 2 },
    { x: 15.2, z: -16.8, w: 6.5, d: 5.4, h: 8.1, mat: 0 },
    // West block
    { x: -18.0, z: -8.5, w: 5.6, d: 7.8, h: 6.5, mat: 2 },
    { x: -18.5, z: 1.5, w: 5.8, d: 7.4, h: 8.4, mat: 1 },
    { x: -17.0, z: 11.5, w: 6.2, d: 6.8, h: 5.8, mat: 0 },
    // East block
    { x: 18.0, z: -7.5, w: 5.8, d: 7.4, h: 7.2, mat: 1 },
    { x: 18.8, z: 2.5, w: 6.0, d: 7.6, h: 6.2, mat: 2 },
    { x: 17.2, z: 12.2, w: 6.4, d: 6.5, h: 7.8, mat: 0 },
    // South block
    { x: -8.5, z: 18.8, w: 7.6, d: 5.6, h: 6.4, mat: 1 },
    { x: 1.8, z: 19.5, w: 7.4, d: 5.8, h: 8.0, mat: 0 },
    { x: 11.5, z: 18.5, w: 7.2, d: 5.6, h: 5.9, mat: 2 },
  ];

  for (const b of buildingSpecs) {
    const bGroup = new T.Group();
    bGroup.position.set(b.x, -0.09, b.z);

    // Ground-floor podium plinth
    const podium = new T.Mesh(new T.BoxGeometry(b.w + 0.4, 1.4, b.d + 0.4), curbTrimMat);
    podium.position.y = 0.7;
    podium.receiveShadow = true;

    const mainMat = facadeMats[b.mat];
    const tower = new T.Mesh(new T.BoxGeometry(b.w, b.h, b.d), mainMat);
    tower.position.y = 1.4 + b.h * 0.5;
    tower.receiveShadow = true;

    const cornice = new T.Mesh(new T.BoxGeometry(b.w + 0.25, 0.28, b.d + 0.25), roofMat);
    cornice.position.y = 1.4 + b.h + 0.14;

    const penthouse = new T.Mesh(new T.BoxGeometry(b.w * 0.45, 0.9, b.d * 0.45), roofMat);
    penthouse.position.set(b.w * 0.1, 1.4 + b.h + 0.73, -b.d * 0.1);

    bGroup.add(podium, tower, cornice, penthouse);
    cityGroup.add(bGroup);
  }
  root.add(cityGroup);
  decorObjects.push(cityGroup);

  // 10. Phase 8 Locomotion Task Fixtures (placed cleanly in outer apron bays outside [-1.45, +1.45])
  const stepGraniteMat = new T.MeshStandardMaterial({
    color: 0xbec5cc,
    map: borderTex.map,
    roughnessMap: borderTex.roughnessMap,
    roughness: 0.78,
    metalness: 0.04,
  });
  const stepRiserStripeMat = new T.MeshStandardMaterial({
    color: 0xd99b26,
    roughness: 0.55,
    metalness: 0.08,
  });
  const gantryPassMat = new T.MeshStandardMaterial({
    color: 0x1e6091,
    roughness: 0.42,
    metalness: 0.45,
  });
  const gantryPostMat = new T.MeshStandardMaterial({
    color: 0x3b444d,
    roughness: 0.38,
    metalness: 0.72,
  });
  const warnBlockMat = new T.MeshStandardMaterial({
    color: 0xb9382c,
    roughness: 0.62,
    metalness: 0.14,
  });
  const warnStripeMat = new T.MeshStandardMaterial({
    color: 0xeab308,
    roughness: 0.52,
    metalness: 0.1,
  });

  // 10A. East Bay: Feasible 3-Step Staircase (2.8 cm / 5.6 cm / 8.4 cm, cleanly between Bench E1/E2)
  const stepSpecs = [
    { name: 'Obstacle_Step_01', x: 1.86, w: 0.40, h: 0.028, d: 0.64 },
    { name: 'Obstacle_Step_02', x: 2.26, w: 0.40, h: 0.056, d: 0.64 },
    { name: 'Obstacle_Step_03', x: 2.69, w: 0.46, h: 0.084, d: 0.64 },
  ];
  for (const sp of stepSpecs) {
    const stepGroup = new T.Group();
    stepGroup.name = sp.name;
    stepGroup.position.set(sp.x, 0, 0);

    const riserBlock = new T.Mesh(new T.BoxGeometry(sp.w, sp.h, sp.d), stepGraniteMat);
    riserBlock.name = sp.name;
    riserBlock.position.set(0, sp.h * 0.5, 0);
    riserBlock.castShadow = true;
    riserBlock.receiveShadow = true;

    const edgeStrip = new T.Mesh(new T.BoxGeometry(0.022, 0.004, sp.d - 0.02), stepRiserStripeMat);
    edgeStrip.name = sp.name;
    edgeStrip.position.set(-sp.w * 0.5 + 0.016, sp.h - 0.001, 0);
    edgeStrip.receiveShadow = true;

    stepGroup.add(riserBlock, edgeStrip);
    root.add(stepGroup);
    steppableMeshes.push(stepGroup);

    const rec = buildObstacleRecord(sp.name, stepGroup, true);
    rec.collider = createObbCollider(sp.x, sp.h * 0.5, 0, sp.w * 0.5, sp.h * 0.5, sp.d * 0.5, 0);
    rec.box = makeBox3FromCollider(rec.collider);
    obstacles.push(rec);
  }

  // Side handrail curbs framing the staircase (visual + side boundary markers)
  const stairCurbGeom = new T.BoxGeometry(1.26, 0.11, 0.045);
  for (const sz of [-0.35, 0.35]) {
    const curbMesh = new T.Mesh(stairCurbGeom, planterCopingMat);
    curbMesh.name = sz < 0 ? 'Obstacle_Step_Rail_N' : 'Obstacle_Step_Rail_S';
    curbMesh.position.set(2.29, 0.055, sz);
    curbMesh.castShadow = true;
    curbMesh.receiveShadow = true;
    root.add(curbMesh);
    const rRec = buildObstacleRecord(curbMesh.name, curbMesh, false);
    rRec.collider = createObbCollider(2.29, 0.055, sz, 0.63, 0.055, 0.0225, 0);
    rRec.box = makeBox3FromCollider(rRec.collider);
    obstacles.push(rRec);
  }

  // 10B. North Bay: Passable Crouch Overhead Portal (beam bottom Y = 0.415 m < standing 0.430 m, clearable at 0.400 m)
  const buildPortalGantry = ({
    z,
    beamBottomY,
    beamHeight,
    beamName,
    postPrefix,
    beamMat,
    passableWithCrouch,
  }) => {
    const postSpanX = 0.44;
    const beamWidth = 0.98;
    const beamDepth = 0.22;
    const topY = beamBottomY + beamHeight;

    for (const [tag, sx] of [['L', -postSpanX], ['R', postSpanX]]) {
      const postGroup = new T.Group();
      postGroup.name = `${postPrefix}_${tag}`;
      postGroup.position.set(sx, 0, z);

      const foot = new T.Mesh(new T.BoxGeometry(0.11, 0.022, 0.24), trimMetalMat);
      foot.position.y = 0.011;
      foot.receiveShadow = true;

      const colMesh = new T.Mesh(new T.BoxGeometry(0.068, topY, 0.085), gantryPostMat);
      colMesh.position.y = topY * 0.5;
      colMesh.castShadow = true;
      colMesh.receiveShadow = true;

      postGroup.add(foot, colMesh);
      root.add(postGroup);

      const pRec = buildObstacleRecord(postGroup.name, postGroup, false);
      pRec.collider = createObbCollider(sx, topY * 0.5, z, 0.048, topY * 0.5, 0.055, 0);
      pRec.box = makeBox3FromCollider(pRec.collider);
      obstacles.push(pRec);
    }

    const beamGroup = new T.Group();
    beamGroup.name = beamName;
    const beamCenterY = beamBottomY + beamHeight * 0.5;
    beamGroup.position.set(0, beamCenterY, z);

    const beamCore = new T.Mesh(new T.BoxGeometry(beamWidth, beamHeight, beamDepth), beamMat);
    beamCore.castShadow = true;
    beamCore.receiveShadow = true;

    const underTrim = new T.Mesh(
      new T.BoxGeometry(beamWidth - 0.06, 0.012, beamDepth + 0.008),
      warnStripeMat,
    );
    underTrim.position.y = -beamHeight * 0.5 + 0.006;

    const topCap = new T.Mesh(
      new T.BoxGeometry(beamWidth + 0.04, 0.018, beamDepth + 0.03),
      trimMetalMat,
    );
    topCap.position.y = beamHeight * 0.5 + 0.009;

    beamGroup.add(beamCore, underTrim, topCap);
    root.add(beamGroup);

    const bRec = buildObstacleRecord(beamName, beamGroup, false);
    bRec.collider = createObbCollider(0, beamCenterY, z, beamWidth * 0.5, beamHeight * 0.5, beamDepth * 0.5, 0);
    bRec.box = makeBox3FromCollider(bRec.collider);
    bRec.overhead = true;
    bRec.clearanceY = beamBottomY;
    bRec.passableWithCrouch = passableWithCrouch;
    obstacles.push(bRec);
  };

  buildPortalGantry({
    z: -1.95,
    beamBottomY: 0.415,
    beamHeight: 0.11,
    beamName: 'Obstacle_Overhead_Beam',
    postPrefix: 'Obstacle_Portal_Post',
    beamMat: gantryPassMat,
    passableWithCrouch: true,
  });

  // 10C. West Bay: Infeasible High Vertical Step Block (h = 0.085 m > 3.2 cm max single-step & > 5.0 cm wheel radius)
  {
    const h = 0.085;
    const w = 0.52;
    const d = 0.72;
    const hx = -1.98;
    const blockGroup = new T.Group();
    blockGroup.name = 'Obstacle_Infeasible_HighStep';
    blockGroup.position.set(hx, 0, 0);

    const slab = new T.Mesh(new T.BoxGeometry(w, h, d), warnBlockMat);
    slab.position.y = h * 0.5;
    slab.castShadow = true;
    slab.receiveShadow = true;

    const lip = new T.Mesh(new T.BoxGeometry(0.035, 0.012, d + 0.004), warnStripeMat);
    lip.position.set(w * 0.5 - 0.016, h - 0.005, 0);

    blockGroup.add(slab, lip);
    root.add(blockGroup);

    const hRec = buildObstacleRecord('Obstacle_Infeasible_HighStep', blockGroup, false);
    hRec.collider = createObbCollider(hx, h * 0.5, 0, w * 0.5, h * 0.5, d * 0.5, 0);
    hRec.box = makeBox3FromCollider(hRec.collider);
    hRec.infeasibleFeature = true;
    obstacles.push(hRec);
  }

  // 10D. South Bay: Infeasible Too-Low Overhead Barrier (beam bottom Y = 0.365 m < min crouched top 0.398 m)
  buildPortalGantry({
    z: 2.05,
    beamBottomY: 0.365,
    beamHeight: 0.10,
    beamName: 'Obstacle_Overhead_TooLow',
    postPrefix: 'Obstacle_TooLow_Post',
    beamMat: warnBlockMat,
    passableWithCrouch: false,
  });

  root.updateMatrixWorld(true);

  return {
    root,
    groundMesh: plazaGround,
    walkableMeshes,
    obstacles,
    decorObjects,
    steppableMeshes,
    hasExtendedGround: true,
    playableLimit: 3.95,
    lighting: {
      bgColor: 0xd8e5f1,
      fogColor: 0xd8e5f1,
      fogNear: 15,
      fogFar: 46,
      hemiSky: 0xdceeff,
      hemiGround: 0x91887c,
      hemiIntensity: 1.15,
      keyColor: 0xfff3de,
      keyIntensity: 2.25,
      keyPosition: [7.5, 11.5, 6.2],
      fillColor: 0xc5dcf2,
      fillIntensity: 0.55,
      fillPosition: [-6.5, 5.5, -5.0],
      exposure: 1.05,
      shadowBounds: 4.8,
      envMap: envResult?.texture || null,
      envTarget: envResult?.target || null,
    },
  };
}
