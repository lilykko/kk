import * as T from 'three';

export function mulberry32(seed = 1337) {
  let a = seed >>> 0;
  return function next() {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function makeCanvas(width, height) {
  const canvas = document.createElement('canvas');
  canvas.width = width;
  canvas.height = height;
  return canvas;
}

function configureTexture(tex, { srgb = false, repeatX = 1, repeatY = 1, maxAnisotropy = 4 } = {}) {
  tex.wrapS = T.RepeatWrapping;
  tex.wrapT = T.RepeatWrapping;
  tex.repeat.set(repeatX, repeatY);
  tex.anisotropy = Math.max(1, maxAnisotropy);
  if (srgb) {
    tex.colorSpace = T.SRGBColorSpace;
  }
  tex.needsUpdate = true;
  return tex;
}

export function createPlazaPavingTextures(maxAnisotropy = 4) {
  const size = 512;
  const colorCanvas = makeCanvas(size, size);
  const roughCanvas = makeCanvas(size, size);
  const bumpCanvas = makeCanvas(size, size);

  const cCtx = colorCanvas.getContext('2d');
  const rCtx = roughCanvas.getContext('2d');
  const bCtx = bumpCanvas.getContext('2d');

  const rng = mulberry32(4207);
  const rows = 4;
  const cols = 4;
  const tileW = size / cols;
  const tileH = size / rows;
  const joint = 4;

  // Base mortar bed
  cCtx.fillStyle = '#9b968c';
  cCtx.fillRect(0, 0, size, size);
  rCtx.fillStyle = 'rgb(232,232,232)';
  rCtx.fillRect(0, 0, size, size);
  bCtx.fillStyle = 'rgb(75,75,75)';
  bCtx.fillRect(0, 0, size, size);

  const stonePalette = [
    [214, 210, 201],
    [206, 202, 193],
    [220, 216, 207],
    [200, 197, 189],
    [211, 208, 200],
  ];

  for (let row = 0; row < rows; row++) {
    const offset = row % 2 === 1 ? tileW * 0.5 : 0;
    for (let col = -1; col <= cols; col++) {
      const x = col * tileW + offset;
      const y = row * tileH;
      const base = stonePalette[Math.floor(rng() * stonePalette.length)];
      const jitter = (rng() - 0.5) * 10;
      const cr = Math.round(Math.min(245, Math.max(170, base[0] + jitter)));
      const cg = Math.round(Math.min(245, Math.max(168, base[1] + jitter)));
      const cb = Math.round(Math.min(240, Math.max(162, base[2] + jitter)));

      const rx = x + joint * 0.5;
      const ry = y + joint * 0.5;
      const rw = tileW - joint;
      const rh = tileH - joint;

      // Subtle beveled slab highlight
      cCtx.fillStyle = `rgb(${cr},${cg},${cb})`;
      cCtx.fillRect(rx, ry, rw, rh);

      // Subtle inner edge bevel on bump & color
      cCtx.strokeStyle = `rgba(255,255,250,0.22)`;
      cCtx.lineWidth = 2;
      cCtx.strokeRect(rx + 1.5, ry + 1.5, rw - 3, rh - 3);

      const roughVal = Math.round(152 + rng() * 28);
      rCtx.fillStyle = `rgb(${roughVal},${roughVal},${roughVal})`;
      rCtx.fillRect(rx, ry, rw, rh);

      const bumpVal = Math.round(188 + (rng() - 0.5) * 18);
      bCtx.fillStyle = `rgb(${bumpVal},${bumpVal},${bumpVal})`;
      bCtx.fillRect(rx, ry, rw, rh);
      bCtx.strokeStyle = 'rgb(142,142,142)';
      bCtx.lineWidth = 2;
      bCtx.strokeRect(rx + 1, ry + 1, rw - 2, rh - 2);
    }
  }

  // Fine mineral grain & micro-specks across tiles
  for (let i = 0; i < 6500; i++) {
    const px = Math.floor(rng() * size);
    const py = Math.floor(rng() * size);
    const sz = rng() < 0.8 ? 1 : 2;
    const bright = rng() > 0.5;
    cCtx.fillStyle = bright ? 'rgba(255,253,248,0.065)' : 'rgba(65,62,56,0.06)';
    cCtx.fillRect(px, py, sz, sz);
    rCtx.fillStyle = bright ? 'rgba(220,220,220,0.08)' : 'rgba(130,130,130,0.08)';
    rCtx.fillRect(px, py, sz, sz);
    bCtx.fillStyle = bright ? 'rgba(230,230,230,0.08)' : 'rgba(120,120,120,0.08)';
    bCtx.fillRect(px, py, sz, sz);
  }

  return {
    map: configureTexture(new T.CanvasTexture(colorCanvas), { srgb: true, maxAnisotropy }),
    roughnessMap: configureTexture(new T.CanvasTexture(roughCanvas), { srgb: false, maxAnisotropy }),
    bumpMap: configureTexture(new T.CanvasTexture(bumpCanvas), { srgb: false, maxAnisotropy }),
  };
}

export function createBorderStoneTextures(maxAnisotropy = 4) {
  const size = 256;
  const colorCanvas = makeCanvas(size, size);
  const roughCanvas = makeCanvas(size, size);
  const cCtx = colorCanvas.getContext('2d');
  const rCtx = roughCanvas.getContext('2d');
  const rng = mulberry32(8191);

  cCtx.fillStyle = '#737980';
  cCtx.fillRect(0, 0, size, size);
  rCtx.fillStyle = 'rgb(185,185,185)';
  rCtx.fillRect(0, 0, size, size);

  for (let i = 0; i < 3200; i++) {
    const px = Math.floor(rng() * size);
    const py = Math.floor(rng() * size);
    const s = rng() < 0.75 ? 1 : 2;
    cCtx.fillStyle = rng() > 0.5 ? 'rgba(220,226,232,0.08)' : 'rgba(35,40,45,0.09)';
    cCtx.fillRect(px, py, s, s);
    rCtx.fillStyle = rng() > 0.5 ? 'rgba(215,215,215,0.1)' : 'rgba(145,145,145,0.1)';
    rCtx.fillRect(px, py, s, s);
  }

  // Subtle joint lines
  cCtx.strokeStyle = 'rgba(42,46,50,0.35)';
  cCtx.lineWidth = 2;
  cCtx.strokeRect(1, 1, size - 2, size / 2 - 2);
  cCtx.strokeRect(1, size / 2 + 1, size - 2, size / 2 - 2);

  return {
    map: configureTexture(new T.CanvasTexture(colorCanvas), { srgb: true, maxAnisotropy }),
    roughnessMap: configureTexture(new T.CanvasTexture(roughCanvas), { srgb: false, maxAnisotropy }),
  };
}

export function createPlanterWallTextures(maxAnisotropy = 4) {
  const size = 256;
  const colorCanvas = makeCanvas(size, size);
  const roughCanvas = makeCanvas(size, size);
  const cCtx = colorCanvas.getContext('2d');
  const rCtx = roughCanvas.getContext('2d');
  const rng = mulberry32(6421);

  // Warm architectural limestone base
  cCtx.fillStyle = '#d7d1c6';
  cCtx.fillRect(0, 0, size, size);
  rCtx.fillStyle = 'rgb(205,205,205)';
  rCtx.fillRect(0, 0, size, size);

  const rows = 2;
  const cols = 3;
  const blockW = size / cols;
  const blockH = size / rows;
  const mortar = 3;

  // Mortar bed
  cCtx.fillStyle = '#aba498';
  cCtx.fillRect(0, 0, size, size);

  for (let row = 0; row < rows; row++) {
    const offset = row % 2 === 1 ? blockW * 0.5 : 0;
    for (let col = -1; col <= cols; col++) {
      const x = col * blockW + offset + mortar * 0.5;
      const y = row * blockH + mortar * 0.5;
      const w = blockW - mortar;
      const h = blockH - mortar;
      const jitter = (rng() - 0.5) * 10;
      const r = Math.round(218 + jitter);
      const g = Math.round(212 + jitter);
      const b = Math.round(201 + jitter);
      cCtx.fillStyle = `rgb(${r},${g},${b})`;
      cCtx.fillRect(x, y, w, h);

      const rough = Math.round(192 + rng() * 20);
      rCtx.fillStyle = `rgb(${rough},${rough},${rough})`;
      rCtx.fillRect(x, y, w, h);
    }
  }

  for (let i = 0; i < 2400; i++) {
    const px = Math.floor(rng() * size);
    const py = Math.floor(rng() * size);
    const s = rng() < 0.75 ? 1 : 2;
    cCtx.fillStyle = rng() > 0.5 ? 'rgba(255,252,245,0.06)' : 'rgba(80,74,64,0.06)';
    cCtx.fillRect(px, py, s, s);
  }

  return {
    map: configureTexture(new T.CanvasTexture(colorCanvas), { srgb: true, maxAnisotropy }),
    roughnessMap: configureTexture(new T.CanvasTexture(roughCanvas), { srgb: false, maxAnisotropy }),
  };
}

export function createAsphaltTextures(maxAnisotropy = 4) {
  const size = 256;
  const canvas = makeCanvas(size, size);
  const ctx = canvas.getContext('2d');
  const rng = mulberry32(2309);

  ctx.fillStyle = '#5b636b';
  ctx.fillRect(0, 0, size, size);
  for (let i = 0; i < 4200; i++) {
    const x = Math.floor(rng() * size);
    const y = Math.floor(rng() * size);
    ctx.fillStyle = rng() > 0.5 ? 'rgba(215,222,230,0.06)' : 'rgba(32,36,40,0.09)';
    ctx.fillRect(x, y, 2, 2);
  }
  return configureTexture(new T.CanvasTexture(canvas), { srgb: true, maxAnisotropy });
}

export function createWoodSlatTexture(maxAnisotropy = 4) {
  const size = 256;
  const canvas = makeCanvas(size, size);
  const ctx = canvas.getContext('2d');
  const rng = mulberry32(5513);

  ctx.fillStyle = '#a7744c';
  ctx.fillRect(0, 0, size, size);
  for (let y = 0; y < size; y += 2) {
    const shade = Math.sin(y * 0.14) * 10 + (rng() - 0.5) * 10;
    const r = Math.round(166 + shade);
    const g = Math.round(115 + shade * 0.72);
    const b = Math.round(74 + shade * 0.5);
    ctx.fillStyle = `rgb(${r},${g},${b})`;
    ctx.fillRect(0, y, size, 2);
  }
  return configureTexture(new T.CanvasTexture(canvas), { srgb: true, maxAnisotropy });
}

export function createBarkTexture(maxAnisotropy = 4) {
  const size = 128;
  const canvas = makeCanvas(size, size);
  const ctx = canvas.getContext('2d');
  const rng = mulberry32(9901);

  ctx.fillStyle = '#68594b';
  ctx.fillRect(0, 0, size, size);
  for (let x = 0; x < size; x += 3) {
    const v = (rng() - 0.5) * 22;
    ctx.fillStyle = `rgb(${Math.round(102 + v)},${Math.round(88 + v * 0.85)},${Math.round(74 + v * 0.7)})`;
    ctx.fillRect(x, 0, 2, size);
  }
  return configureTexture(new T.CanvasTexture(canvas), { srgb: true, maxAnisotropy });
}

export function createSoilTexture(maxAnisotropy = 4) {
  const size = 128;
  const canvas = makeCanvas(size, size);
  const ctx = canvas.getContext('2d');
  const rng = mulberry32(7717);

  ctx.fillStyle = '#4d3d30';
  ctx.fillRect(0, 0, size, size);
  for (let i = 0; i < 1600; i++) {
    const x = Math.floor(rng() * size);
    const y = Math.floor(rng() * size);
    ctx.fillStyle = rng() > 0.45 ? 'rgba(98,79,60,0.28)' : 'rgba(38,29,21,0.32)';
    ctx.fillRect(x, y, 2, 2);
  }
  return configureTexture(new T.CanvasTexture(canvas), { srgb: true, maxAnisotropy });
}

export function createFacadeTexture({ base = '#d8d4cb', windowTint = '#5d7488', frame = '#a9a59c' } = {}, maxAnisotropy = 4) {
  const w = 256;
  const h = 256;
  const canvas = makeCanvas(w, h);
  const ctx = canvas.getContext('2d');

  ctx.fillStyle = base;
  ctx.fillRect(0, 0, w, h);

  const cols = 4;
  const rows = 4;
  const cellW = w / cols;
  const cellH = h / rows;

  for (let r = 0; r < rows; r++) {
    // Horizontal spandrel line
    ctx.fillStyle = 'rgba(0,0,0,0.06)';
    ctx.fillRect(0, r * cellH, w, 3);
    for (let c = 0; c < cols; c++) {
      const wx = c * cellW + 10;
      const wy = r * cellH + 11;
      const ww = cellW - 20;
      const wh = cellH - 22;

      ctx.fillStyle = frame;
      ctx.fillRect(wx - 2, wy - 2, ww + 4, wh + 4);
      ctx.fillStyle = windowTint;
      ctx.fillRect(wx, wy, ww, wh);
      ctx.fillStyle = 'rgba(235,245,255,0.18)';
      ctx.fillRect(wx + 2, wy + 2, ww * 0.45, wh - 4);
    }
  }

  return configureTexture(new T.CanvasTexture(canvas), { srgb: true, maxAnisotropy });
}

export function createOutdoorSkyDome({
  zenithColor = 0x7cb1df,
  horizonColor = 0xdce8f2,
  groundColor = 0xbec7ce,
  sunColor = 0xfff3d8,
  sunDir = new T.Vector3(0.55, 0.62, 0.48).normalize(),
  radius = 58,
} = {}) {
  const geom = new T.SphereGeometry(radius, 32, 20);
  const mat = new T.ShaderMaterial({
    uniforms: {
      uZenith: { value: new T.Color(zenithColor) },
      uHorizon: { value: new T.Color(horizonColor) },
      uGround: { value: new T.Color(groundColor) },
      uSunColor: { value: new T.Color(sunColor) },
      uSunDir: { value: sunDir.clone().normalize() },
    },
    vertexShader: `
      varying vec3 vWorldDir;
      void main() {
        vec4 worldPos = modelMatrix * vec4(position, 1.0);
        vWorldDir = normalize(position);
        gl_Position = projectionMatrix * viewMatrix * worldPos;
      }
    `,
    fragmentShader: `
      uniform vec3 uZenith;
      uniform vec3 uHorizon;
      uniform vec3 uGround;
      uniform vec3 uSunColor;
      uniform vec3 uSunDir;
      varying vec3 vWorldDir;
      void main() {
        vec3 dir = normalize(vWorldDir);
        float h = dir.y;
        vec3 col = h >= 0.0
          ? mix(uHorizon, uZenith, pow(clamp(h, 0.0, 1.0), 0.58))
          : mix(uHorizon, uGround, pow(clamp(-h * 2.2, 0.0, 1.0), 0.75));
        float sunAmt = max(dot(dir, uSunDir), 0.0);
        col += uSunColor * pow(sunAmt, 14.0) * 0.24;
        col += uSunColor * pow(sunAmt, 96.0) * 0.35;
        gl_FragColor = vec4(col, 1.0);
      }
    `,
    side: T.BackSide,
    depthWrite: false,
    fog: false,
  });

  const dome = new T.Mesh(geom, mat);
  dome.name = 'Decor_SkyDome';
  dome.renderOrder = -10;
  return dome;
}

export function createOutdoorEnvironmentMap(renderer, {
  skyColor = 0xc6dff5,
  groundColor = 0x8f887d,
  sunColor = 0xfff2dc,
} = {}) {
  if (!renderer) return null;
  const pmrem = new T.PMREMGenerator(renderer);
  const envScene = new T.Scene();

  const hemi = new T.HemisphereLight(skyColor, groundColor, 1.65);
  envScene.add(hemi);

  const skyDome = new T.Mesh(
    new T.SphereGeometry(12, 16, 12),
    new T.MeshBasicMaterial({ color: skyColor, side: T.BackSide }),
  );
  envScene.add(skyDome);

  const groundDisk = new T.Mesh(
    new T.CircleGeometry(11, 20),
    new T.MeshBasicMaterial({ color: groundColor, side: T.DoubleSide }),
  );
  groundDisk.rotation.x = -Math.PI / 2;
  groundDisk.position.y = -2;
  envScene.add(groundDisk);

  const sunCard = new T.Mesh(
    new T.PlaneGeometry(5, 5),
    new T.MeshBasicMaterial({ color: sunColor, side: T.DoubleSide }),
  );
  sunCard.position.set(5, 7, 4);
  sunCard.lookAt(0, 0, 0);
  envScene.add(sunCard);

  const fillCard = new T.Mesh(
    new T.PlaneGeometry(6, 4),
    new T.MeshBasicMaterial({ color: 0xd8e8f8, side: T.DoubleSide }),
  );
  fillCard.position.set(-6, 4, -5);
  fillCard.lookAt(0, 0, 0);
  envScene.add(fillCard);

  const target = pmrem.fromScene(envScene, 0.04);

  envScene.traverse((obj) => {
    if (obj.geometry) obj.geometry.dispose();
    if (obj.material) obj.material.dispose();
  });
  pmrem.dispose();

  return {
    texture: target.texture,
    target,
  };
}

export function buildPlanterBox({
  name,
  width = 1.28,
  depth = 1.28,
  height = 0.42,
  wallMat,
  copingMat,
  soilMat,
  trimMat,
}) {
  const group = new T.Group();
  group.name = name;

  const plinthH = 0.08;
  const bodyH = height - plinthH - 0.07;

  // Base plinth
  const plinth = new T.Mesh(new T.BoxGeometry(width + 0.06, plinthH, depth + 0.06), copingMat);
  plinth.position.y = plinthH * 0.5;
  plinth.castShadow = true;
  plinth.receiveShadow = true;
  group.add(plinth);

  // Main planter walls
  const body = new T.Mesh(new T.BoxGeometry(width, bodyH, depth), wallMat);
  body.position.y = plinthH + bodyH * 0.5;
  body.castShadow = true;
  body.receiveShadow = true;
  group.add(body);

  // Stepped stone coping rim (4 separate top slabs forming recessed soil pocket)
  const rimT = 0.07;
  const rimW = 0.14;
  const topY = height - rimT * 0.5;
  const outerW = width + 0.08;
  const outerD = depth + 0.08;

  const frontBackGeom = new T.BoxGeometry(outerW, rimT, rimW);
  const leftRightGeom = new T.BoxGeometry(rimW, rimT, outerD - rimW * 2);

  const northRim = new T.Mesh(frontBackGeom, copingMat);
  northRim.position.set(0, topY, -outerD * 0.5 + rimW * 0.5);
  const southRim = new T.Mesh(frontBackGeom, copingMat);
  southRim.position.set(0, topY, outerD * 0.5 - rimW * 0.5);
  const westRim = new T.Mesh(leftRightGeom, copingMat);
  westRim.position.set(-outerW * 0.5 + rimW * 0.5, topY, 0);
  const eastRim = new T.Mesh(leftRightGeom, copingMat);
  eastRim.position.set(outerW * 0.5 - rimW * 0.5, topY, 0);

  for (const rim of [northRim, southRim, westRim, eastRim]) {
    rim.castShadow = true;
    rim.receiveShadow = true;
    group.add(rim);
  }

  // Dark soil bed inside planter
  const soil = new T.Mesh(
    new T.BoxGeometry(outerW - rimW * 1.9, 0.04, outerD - rimW * 1.9),
    soilMat,
  );
  soil.position.y = height - 0.055;
  soil.receiveShadow = true;
  group.add(soil);

  // Subtle architectural corner metal reveal strips
  if (trimMat) {
    const stripGeom = new T.BoxGeometry(0.028, bodyH, 0.028);
    const hx = width * 0.5 - 0.004;
    const hz = depth * 0.5 - 0.004;
    for (const [sx, sz] of [[-1, -1], [1, -1], [-1, 1], [1, 1]]) {
      const strip = new T.Mesh(stripGeom, trimMat);
      strip.position.set(sx * hx, plinthH + bodyH * 0.5, sz * hz);
      group.add(strip);
    }
  }

  return group;
}

export function buildModernBench({
  name,
  length = 1.24,
  seatMat,
  metalMat,
}) {
  const group = new T.Group();
  group.name = name;

  const seatH = 0.42;
  const seatD = 0.44;
  const legSpread = length * 0.36;

  // Cast aluminum leg pedestals + horizontal cross-bar
  const legColGeom = new T.BoxGeometry(0.055, seatH - 0.03, 0.055);
  const footPlateGeom = new T.BoxGeometry(0.09, 0.024, seatD + 0.02);
  const seatSupportGeom = new T.BoxGeometry(0.055, 0.04, seatD);
  const backPostGeom = new T.BoxGeometry(0.042, 0.36, 0.045);

  for (const side of [-1, 1]) {
    const lx = side * legSpread;

    const foot = new T.Mesh(footPlateGeom, metalMat);
    foot.position.set(lx, 0.012, 0);
    foot.castShadow = true;
    foot.receiveShadow = true;

    const frontLeg = new T.Mesh(legColGeom, metalMat);
    frontLeg.position.set(lx, (seatH - 0.03) * 0.5, seatD * 0.34);
    frontLeg.castShadow = true;

    const rearLeg = new T.Mesh(legColGeom, metalMat);
    rearLeg.position.set(lx, (seatH - 0.03) * 0.5, -seatD * 0.34);
    rearLeg.castShadow = true;

    const support = new T.Mesh(seatSupportGeom, metalMat);
    support.position.set(lx, seatH - 0.02, 0);
    support.castShadow = true;

    const backPost = new T.Mesh(backPostGeom, metalMat);
    backPost.position.set(lx, seatH + 0.16, -seatD * 0.43);
    backPost.rotation.x = -0.14;
    backPost.castShadow = true;

    const armRest = new T.Mesh(new T.BoxGeometry(0.042, 0.028, seatD * 0.72), metalMat);
    armRest.position.set(lx, seatH + 0.16, -0.02);
    armRest.castShadow = true;

    const armFront = new T.Mesh(new T.BoxGeometry(0.036, 0.16, 0.036), metalMat);
    armFront.position.set(lx, seatH + 0.08, seatD * 0.30);
    armFront.castShadow = true;

    group.add(foot, frontLeg, rearLeg, support, backPost, armRest, armFront);
  }

  const tieBeam = new T.Mesh(new T.BoxGeometry(legSpread * 2, 0.035, 0.04), metalMat);
  tieBeam.position.set(0, 0.16, 0);
  tieBeam.castShadow = true;
  group.add(tieBeam);

  // Slatted warm cedar seat planks (4 slats)
  const slatGeom = new T.BoxGeometry(length, 0.034, 0.09);
  for (let i = 0; i < 4; i++) {
    const slat = new T.Mesh(slatGeom, seatMat);
    const zOff = -0.155 + i * 0.104;
    slat.position.set(0, seatH + 0.017, zOff);
    slat.castShadow = true;
    slat.receiveShadow = true;
    group.add(slat);
  }

  // Backrest slats (2 planks)
  const backSlatGeom = new T.BoxGeometry(length, 0.088, 0.032);
  for (let i = 0; i < 2; i++) {
    const bSlat = new T.Mesh(backSlatGeom, seatMat);
    bSlat.position.set(0, seatH + 0.15 + i * 0.115, -seatD * 0.41 - i * 0.016);
    bSlat.rotation.x = -0.14;
    bSlat.castShadow = true;
    bSlat.receiveShadow = true;
    group.add(bSlat);
  }

  return group;
}

export function buildStreetlight({ name, height = 3.2, poleMat, lensMat }) {
  const group = new T.Group();
  group.name = name;

  const basePlinth = new T.Mesh(new T.CylinderGeometry(0.11, 0.14, 0.18, 12), poleMat);
  basePlinth.position.y = 0.09;
  basePlinth.castShadow = true;
  basePlinth.receiveShadow = true;

  const lowerCollar = new T.Mesh(new T.CylinderGeometry(0.068, 0.095, 0.36, 12), poleMat);
  lowerCollar.position.y = 0.36;
  lowerCollar.castShadow = true;

  const poleH = height - 0.54;
  const shaft = new T.Mesh(new T.CylinderGeometry(0.038, 0.056, poleH, 10), poleMat);
  shaft.position.y = 0.54 + poleH * 0.5;
  shaft.castShadow = true;

  const arm = new T.Mesh(new T.BoxGeometry(0.56, 0.052, 0.062), poleMat);
  arm.position.set(0.24, height - 0.03, 0);
  arm.castShadow = true;

  const head = new T.Mesh(new T.BoxGeometry(0.32, 0.064, 0.17), poleMat);
  head.position.set(0.46, height - 0.05, 0);
  head.castShadow = true;

  const lens = new T.Mesh(new T.BoxGeometry(0.24, 0.018, 0.12), lensMat);
  lens.position.set(0.46, height - 0.086, 0);

  group.add(basePlinth, lowerCollar, shaft, arm, head, lens);
  return group;
}

export function createForestGroundTextures(maxAnisotropy = 4) {
  const size = 512;
  const colorCanvas = makeCanvas(size, size);
  const roughCanvas = makeCanvas(size, size);
  const bumpCanvas = makeCanvas(size, size);

  const cCtx = colorCanvas.getContext('2d');
  const rCtx = roughCanvas.getContext('2d');
  const bCtx = bumpCanvas.getContext('2d');
  const rng = mulberry32(31415);

  // Neutral-bright organic base so vertex colors carry grass/dirt/moss hues accurately
  cCtx.fillStyle = '#ecebe6';
  cCtx.fillRect(0, 0, size, size);
  rCtx.fillStyle = 'rgb(228,228,228)';
  rCtx.fillRect(0, 0, size, size);
  bCtx.fillStyle = 'rgb(128,128,128)';
  bCtx.fillRect(0, 0, size, size);

  // Soft mottled organic patches (wrapped across edges for seamless tiling)
  for (let i = 0; i < 420; i++) {
    const x = rng() * size;
    const y = rng() * size;
    const r = 6 + rng() * 20;
    const bright = rng() > 0.48;
    const col = bright ? 'rgba(255,253,246,0.065)' : 'rgba(130,122,108,0.065)';
    const rCol = bright ? 'rgba(210,210,210,0.09)' : 'rgba(244,244,244,0.09)';
    const bCol = bright ? 'rgba(155,155,155,0.10)' : 'rgba(102,102,102,0.10)';
    for (const ox of [-size, 0, size]) {
      for (const oy of [-size, 0, size]) {
        const px = x + ox;
        const py = y + oy;
        if (px < -r || px > size + r || py < -r || py > size + r) continue;
        cCtx.fillStyle = col;
        cCtx.beginPath();
        cCtx.arc(px, py, r, 0, Math.PI * 2);
        cCtx.fill();

        rCtx.fillStyle = rCol;
        rCtx.beginPath();
        rCtx.arc(px, py, r, 0, Math.PI * 2);
        rCtx.fill();

        bCtx.fillStyle = bCol;
        bCtx.beginPath();
        bCtx.arc(px, py, r, 0, Math.PI * 2);
        bCtx.fill();
      }
    }
  }

  // Fine loam grit, pebble flecks & blade micro-detail
  for (let i = 0; i < 9500; i++) {
    const px = Math.floor(rng() * size);
    const py = Math.floor(rng() * size);
    const sz = rng() < 0.78 ? 1 : 2;
    const bright = rng() > 0.5;
    cCtx.fillStyle = bright ? 'rgba(255,255,250,0.08)' : 'rgba(95,88,75,0.085)';
    cCtx.fillRect(px, py, sz, sz);
    bCtx.fillStyle = bright ? 'rgba(182,182,182,0.15)' : 'rgba(84,84,84,0.15)';
    bCtx.fillRect(px, py, sz, sz);
  }

  return {
    map: configureTexture(new T.CanvasTexture(colorCanvas), { srgb: true, repeatX: 16, repeatY: 16, maxAnisotropy }),
    roughnessMap: configureTexture(new T.CanvasTexture(roughCanvas), { srgb: false, repeatX: 16, repeatY: 16, maxAnisotropy }),
    bumpMap: configureTexture(new T.CanvasTexture(bumpCanvas), { srgb: false, repeatX: 16, repeatY: 16, maxAnisotropy }),
  };
}

export function createRockTextures(maxAnisotropy = 4) {
  const size = 256;
  const colorCanvas = makeCanvas(size, size);
  const roughCanvas = makeCanvas(size, size);
  const bumpCanvas = makeCanvas(size, size);

  const cCtx = colorCanvas.getContext('2d');
  const rCtx = roughCanvas.getContext('2d');
  const bCtx = bumpCanvas.getContext('2d');
  const rng = mulberry32(8842);

  cCtx.fillStyle = '#8b8d87';
  cCtx.fillRect(0, 0, size, size);
  rCtx.fillStyle = 'rgb(222,222,222)';
  rCtx.fillRect(0, 0, size, size);
  bCtx.fillStyle = 'rgb(128,128,128)';
  bCtx.fillRect(0, 0, size, size);

  for (let i = 0; i < 160; i++) {
    const x = rng() * size;
    const y = rng() * size;
    const r = 6 + rng() * 18;
    const isMoss = rng() < 0.24;
    cCtx.fillStyle = isMoss
      ? 'rgba(95,118,74,0.22)'
      : rng() > 0.5
        ? 'rgba(176,174,166,0.16)'
        : 'rgba(82,84,80,0.18)';
    cCtx.beginPath();
    cCtx.arc(x, y, r, 0, Math.PI * 2);
    cCtx.fill();

    bCtx.fillStyle = rng() > 0.5 ? 'rgba(170,170,170,0.16)' : 'rgba(88,88,88,0.16)';
    bCtx.beginPath();
    bCtx.arc(x, y, r * 0.85, 0, Math.PI * 2);
    bCtx.fill();
  }

  for (let i = 0; i < 3600; i++) {
    const px = Math.floor(rng() * size);
    const py = Math.floor(rng() * size);
    const s = rng() < 0.7 ? 1 : 2;
    cCtx.fillStyle = rng() > 0.5 ? 'rgba(225,224,218,0.09)' : 'rgba(42,44,42,0.10)';
    cCtx.fillRect(px, py, s, s);
    bCtx.fillStyle = rng() > 0.5 ? 'rgba(192,192,192,0.14)' : 'rgba(72,72,72,0.14)';
    bCtx.fillRect(px, py, s, s);
  }

  return {
    map: configureTexture(new T.CanvasTexture(colorCanvas), { srgb: true, repeatX: 2, repeatY: 2, maxAnisotropy }),
    roughnessMap: configureTexture(new T.CanvasTexture(roughCanvas), { srgb: false, repeatX: 2, repeatY: 2, maxAnisotropy }),
    bumpMap: configureTexture(new T.CanvasTexture(bumpCanvas), { srgb: false, repeatX: 2, repeatY: 2, maxAnisotropy }),
  };
}

export function createStylizedRockGeometry(seed = 101, { radius = 0.4, detail = 2, squashY = 0.74 } = {}) {
  const rng = mulberry32(seed);
  const geom = new T.IcosahedronGeometry(radius, detail);
  const pos = geom.attributes.position;

  const p1 = rng() * Math.PI * 2;
  const p2 = rng() * Math.PI * 2;
  const p3 = rng() * Math.PI * 2;
  const sx = 0.88 + rng() * 0.28;
  const sz = 0.88 + rng() * 0.28;

  for (let i = 0; i < pos.count; i++) {
    let vx = pos.getX(i);
    let vy = pos.getY(i);
    let vz = pos.getZ(i);
    const len = Math.hypot(vx, vy, vz) || 1;
    const nx = vx / len;
    const ny = vy / len;
    const nz = vz / len;

    const ridge =
      0.16 * Math.sin(nx * 3.1 + p1) * Math.cos(nz * 2.7 + p2) +
      0.09 * Math.sin((nx + ny) * 5.2 + p3) +
      0.05 * Math.cos((nz - ny) * 6.8 + p1);
    const scale = 1.0 + ridge;

    vx *= scale * sx;
    vz *= scale * sz;
    vy *= scale * squashY;
    // Gently flatten underside so boulders sit firmly in terrain
    if (vy < -radius * squashY * 0.45) {
      vy = -radius * squashY * 0.45 + (vy + radius * squashY * 0.45) * 0.35;
    }

    pos.setXYZ(i, vx, vy, vz);
  }

  pos.needsUpdate = true;
  geom.computeVertexNormals();
  return geom;
}

export function createGrassTuftGeometry() {
  const bladeCount = 5;
  const positions = [];
  const normals = [];
  const uvs = [];
  const indices = [];

  for (let b = 0; b < bladeCount; b++) {
    const angle = (b / bladeCount) * Math.PI * 2 + (b % 2) * 0.28;
    const cos = Math.cos(angle);
    const sin = Math.sin(angle);
    const radialOffset = 0.025 + (b % 2) * 0.015;
    const lean = 0.065 + (b % 3) * 0.022;
    const h = 0.14 + (b % 3) * 0.032;
    const halfW = 0.018;

    const bx = cos * radialOffset;
    const bz = sin * radialOffset;
    const px = -sin * halfW;
    const pz = cos * halfW;
    const mx = bx + cos * lean * 0.45;
    const mz = bz + sin * lean * 0.45;
    const tx = bx + cos * lean;
    const tz = bz + sin * lean;

    const base = b * 5;
    // 0: base left, 1: base right, 2: mid left, 3: mid right, 4: tip
    positions.push(
      bx - px, 0, bz - pz,
      bx + px, 0, bz + pz,
      mx - px * 0.62, h * 0.56, mz - pz * 0.62,
      mx + px * 0.62, h * 0.56, mz + pz * 0.62,
      tx, h, tz,
    );
    for (let k = 0; k < 5; k++) {
      normals.push(cos * 0.25, 0.94, sin * 0.25);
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

export function createFernClusterGeometry() {
  const frondCount = 6;
  const positions = [];
  const normals = [];
  const uvs = [];
  const indices = [];

  for (let f = 0; f < frondCount; f++) {
    const angle = (f / frondCount) * Math.PI * 2 + (f % 2) * 0.18;
    const cos = Math.cos(angle);
    const sin = Math.sin(angle);
    const len = 0.28 + (f % 2) * 0.05;
    const archH = 0.17 + (f % 3) * 0.025;
    const maxW = 0.062;

    const px = -sin;
    const pz = cos;
    const base = f * 7;

    // 0: stem base L, 1: stem base R, 2: mid-inner L, 3: mid-inner R, 4: mid-outer L, 5: mid-outer R, 6: tip
    positions.push(
      px * 0.012, 0.01, pz * 0.012,
      -px * 0.012, 0.01, -pz * 0.012,
      cos * len * 0.35 + px * maxW * 0.85, archH * 0.72, sin * len * 0.35 + pz * maxW * 0.85,
      cos * len * 0.35 - px * maxW * 0.85, archH * 0.72, sin * len * 0.35 - pz * maxW * 0.85,
      cos * len * 0.72 + px * maxW * 0.55, archH * 0.92, sin * len * 0.72 + pz * maxW * 0.55,
      cos * len * 0.72 - px * maxW * 0.55, archH * 0.92, sin * len * 0.72 - pz * maxW * 0.55,
      cos * len, archH * 0.58, sin * len,
    );
    for (let k = 0; k < 7; k++) {
      normals.push(cos * 0.18, 0.96, sin * 0.18);
    }
    uvs.push(0, 0, 1, 0, 0, 0.35, 1, 0.35, 0.15, 0.72, 0.85, 0.72, 0.5, 1);

    indices.push(
      base + 0, base + 1, base + 2,
      base + 1, base + 3, base + 2,
      base + 2, base + 3, base + 4,
      base + 3, base + 5, base + 4,
      base + 4, base + 5, base + 6,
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

export function createSandTextures(maxAnisotropy = 4) {
  const size = 512;
  const colorCanvas = makeCanvas(size, size);
  const roughCanvas = makeCanvas(size, size);
  const bumpCanvas = makeCanvas(size, size);

  const cCtx = colorCanvas.getContext('2d');
  const rCtx = roughCanvas.getContext('2d');
  const bCtx = bumpCanvas.getContext('2d');
  const rng = mulberry32(50217);

  // Neutral-warm bright sand base so vertex colors drive dry/trail/wet shoreline hues
  cCtx.fillStyle = '#f2ede1';
  cCtx.fillRect(0, 0, size, size);
  rCtx.fillStyle = 'rgb(228,228,228)';
  rCtx.fillRect(0, 0, size, size);
  bCtx.fillStyle = 'rgb(128,128,128)';
  bCtx.fillRect(0, 0, size, size);

  // Periodic wind-blown sand ripples (seamless across 512x512 tile)
  const bImg = bCtx.getImageData(0, 0, size, size);
  const bData = bImg.data;
  const rImg = rCtx.getImageData(0, 0, size, size);
  const rData = rImg.data;
  const cImg = cCtx.getImageData(0, 0, size, size);
  const cData = cImg.data;

  const tau = Math.PI * 2;
  for (let py = 0; py < size; py++) {
    const v = py / size;
    for (let px = 0; px < size; px++) {
      const u = px / size;
      const idx = (py * size + px) * 4;
      const warp =
        0.045 * Math.sin(u * tau * 2 + v * tau * 1) +
        0.025 * Math.cos(u * tau * 3 - v * tau * 2);
      const ripple = Math.sin((v * 14 + u * 3 + warp * 8) * tau);
      const secondaryRipple = Math.sin((v * 28 - u * 2 + warp * 5) * tau) * 0.25;
      const crest = ripple * 0.78 + secondaryRipple;

      // Subtle bump crest & trough
      const bVal = Math.max(40, Math.min(220, Math.round(128 + crest * 38)));
      bData[idx] = bVal;
      bData[idx + 1] = bVal;
      bData[idx + 2] = bVal;

      // Subtle trough shading & roughness variation
      const rVal = Math.max(195, Math.min(248, Math.round(226 - crest * 12)));
      rData[idx] = rVal;
      rData[idx + 1] = rVal;
      rData[idx + 2] = rVal;

      const cDelta = Math.round(crest * 7);
      cData[idx] = Math.max(180, Math.min(255, cData[idx] + cDelta));
      cData[idx + 1] = Math.max(175, Math.min(255, cData[idx + 1] + cDelta));
      cData[idx + 2] = Math.max(165, Math.min(255, cData[idx + 2] + Math.round(cDelta * 0.85)));
    }
  }
  bCtx.putImageData(bImg, 0, 0);
  rCtx.putImageData(rImg, 0, 0);
  cCtx.putImageData(cImg, 0, 0);

  // Fine mineral quartz & dark shell speckles
  for (let i = 0; i < 11000; i++) {
    const px = Math.floor(rng() * size);
    const py = Math.floor(rng() * size);
    const sz = rng() < 0.84 ? 1 : 2;
    const bright = rng() > 0.44;
    cCtx.fillStyle = bright ? 'rgba(255,253,245,0.11)' : 'rgba(116,102,80,0.095)';
    cCtx.fillRect(px, py, sz, sz);
    bCtx.fillStyle = bright ? 'rgba(186,186,186,0.16)' : 'rgba(80,80,80,0.16)';
    bCtx.fillRect(px, py, sz, sz);
  }

  return {
    map: configureTexture(new T.CanvasTexture(colorCanvas), { srgb: true, repeatX: 18, repeatY: 18, maxAnisotropy }),
    roughnessMap: configureTexture(new T.CanvasTexture(roughCanvas), { srgb: false, repeatX: 18, repeatY: 18, maxAnisotropy }),
    bumpMap: configureTexture(new T.CanvasTexture(bumpCanvas), { srgb: false, repeatX: 18, repeatY: 18, maxAnisotropy }),
  };
}

export function createDriftwoodTexture(maxAnisotropy = 4) {
  const size = 256;
  const colorCanvas = makeCanvas(size, size);
  const bumpCanvas = makeCanvas(size, size);
  const cCtx = colorCanvas.getContext('2d');
  const bCtx = bumpCanvas.getContext('2d');
  const rng = mulberry32(4173);

  cCtx.fillStyle = '#b9ad9c';
  cCtx.fillRect(0, 0, size, size);
  bCtx.fillStyle = 'rgb(128,128,128)';
  bCtx.fillRect(0, 0, size, size);

  // Sun-bleached longitudinal grain streaks
  for (let x = 0; x < size; x += 2) {
    const v = Math.sin(x * 0.22) * 10 + (rng() - 0.5) * 20;
    const r = Math.max(110, Math.min(220, Math.round(182 + v)));
    const g = Math.max(102, Math.min(210, Math.round(170 + v * 0.94)));
    const b = Math.max(92, Math.min(198, Math.round(152 + v * 0.86)));
    cCtx.fillStyle = `rgb(${r},${g},${b})`;
    cCtx.fillRect(x, 0, 2, size);

    const bv = Math.max(60, Math.min(200, Math.round(128 + v * 1.9)));
    bCtx.fillStyle = `rgb(${bv},${bv},${bv})`;
    bCtx.fillRect(x, 0, 2, size);
  }

  // Fine weathered cracks
  for (let i = 0; i < 40; i++) {
    const cx = Math.floor(rng() * size);
    const cy = Math.floor(rng() * size);
    const len = 18 + Math.floor(rng() * 64);
    cCtx.fillStyle = 'rgba(72,62,50,0.28)';
    cCtx.fillRect(cx, cy, 1, len);
    bCtx.fillStyle = 'rgba(48,48,48,0.45)';
    bCtx.fillRect(cx, cy, 1, len);
  }

  return {
    map: configureTexture(new T.CanvasTexture(colorCanvas), { srgb: true, repeatX: 1, repeatY: 2, maxAnisotropy }),
    bumpMap: configureTexture(new T.CanvasTexture(bumpCanvas), { srgb: false, repeatX: 1, repeatY: 2, maxAnisotropy }),
  };
}

export function createConcreteSidewalkTextures(maxAnisotropy = 4) {
  const size = 512;
  const colorCanvas = makeCanvas(size, size);
  const roughCanvas = makeCanvas(size, size);
  const bumpCanvas = makeCanvas(size, size);

  const cCtx = colorCanvas.getContext('2d');
  const rCtx = roughCanvas.getContext('2d');
  const bCtx = bumpCanvas.getContext('2d');
  const rng = mulberry32(60619);

  // Neutral-warm urban poured concrete slab base with crisp expansion joints
  cCtx.fillStyle = '#9a9b99';
  cCtx.fillRect(0, 0, size, size);
  rCtx.fillStyle = 'rgb(236,236,236)';
  rCtx.fillRect(0, 0, size, size);
  bCtx.fillStyle = 'rgb(70,70,70)';
  bCtx.fillRect(0, 0, size, size);

  const grid = 2; // 2x2 large 1.0m sidewalk slabs per texture repeat (repeat = 0.5/m -> 1.0m joints)
  const cell = size / grid;
  const joint = 5;

  for (let row = 0; row < grid; row++) {
    for (let col = 0; col < grid; col++) {
      const x = col * cell + joint * 0.5;
      const y = row * cell + joint * 0.5;
      const w = cell - joint;
      const h = cell - joint;

      const shift = Math.round((rng() - 0.5) * 8);
      const r = 201 + shift;
      const g = 200 + shift;
      const b = 195 + shift;
      cCtx.fillStyle = `rgb(${r},${g},${b})`;
      cCtx.fillRect(x, y, w, h);

      // Brushed broom-finish horizontal streaks
      for (let sy = 0; sy < h; sy += 2) {
        const v = (rng() - 0.5) * 9;
        cCtx.fillStyle = v > 0 ? 'rgba(255,254,250,0.045)' : 'rgba(65,66,64,0.045)';
        cCtx.fillRect(x, y + sy, w, 1);
      }

      // Subtle inner chamfer highlight along slab perimeter
      cCtx.strokeStyle = 'rgba(245,244,240,0.22)';
      cCtx.lineWidth = 2;
      cCtx.strokeRect(x + 1.5, y + 1.5, w - 3, h - 3);

      const roughVal = Math.round(192 + rng() * 18);
      rCtx.fillStyle = `rgb(${roughVal},${roughVal},${roughVal})`;
      rCtx.fillRect(x, y, w, h);

      bCtx.fillStyle = 'rgb(168,168,168)';
      bCtx.fillRect(x, y, w, h);
      bCtx.strokeStyle = 'rgb(138,138,138)';
      bCtx.lineWidth = 2;
      bCtx.strokeRect(x + 1, y + 1, w - 2, h - 2);
    }
  }

  // Fine mineral concrete aggregate speckles
  for (let i = 0; i < 9000; i++) {
    const px = Math.floor(rng() * size);
    const py = Math.floor(rng() * size);
    const sz = rng() < 0.82 ? 1 : 2;
    const bright = rng() > 0.48;
    cCtx.fillStyle = bright ? 'rgba(255,254,248,0.07)' : 'rgba(62,64,66,0.075)';
    cCtx.fillRect(px, py, sz, sz);
    bCtx.fillStyle = bright ? 'rgba(210,210,210,0.11)' : 'rgba(105,105,105,0.11)';
    bCtx.fillRect(px, py, sz, sz);
  }

  return {
    map: configureTexture(new T.CanvasTexture(colorCanvas), { srgb: true, maxAnisotropy }),
    roughnessMap: configureTexture(new T.CanvasTexture(roughCanvas), { srgb: false, maxAnisotropy }),
    bumpMap: configureTexture(new T.CanvasTexture(bumpCanvas), { srgb: false, maxAnisotropy }),
  };
}

export function createTactilePavingTextures(maxAnisotropy = 4) {
  const size = 256;
  const colorCanvas = makeCanvas(size, size);
  const bumpCanvas = makeCanvas(size, size);
  const cCtx = colorCanvas.getContext('2d');
  const bCtx = bumpCanvas.getContext('2d');
  const rng = mulberry32(71041);

  cCtx.fillStyle = '#e2af18';
  cCtx.fillRect(0, 0, size, size);
  bCtx.fillStyle = 'rgb(104,104,104)';
  bCtx.fillRect(0, 0, size, size);

  const count = 8;
  const step = size / count;
  for (let row = 0; row < count; row++) {
    for (let col = 0; col < count; col++) {
      const cx = (col + 0.5) * step;
      const cy = (row + 0.5) * step;
      const rad = step * 0.27;

      // Subtle shadow rim around dome
      cCtx.fillStyle = 'rgba(128,88,6,0.34)';
      cCtx.beginPath();
      cCtx.arc(cx + 1, cy + 1.5, rad + 1.2, 0, Math.PI * 2);
      cCtx.fill();

      // Dome top
      cCtx.fillStyle = '#f0be28';
      cCtx.beginPath();
      cCtx.arc(cx, cy, rad, 0, Math.PI * 2);
      cCtx.fill();

      cCtx.fillStyle = 'rgba(255,244,185,0.32)';
      cCtx.beginPath();
      cCtx.arc(cx - rad * 0.22, cy - rad * 0.22, rad * 0.45, 0, Math.PI * 2);
      cCtx.fill();

      bCtx.fillStyle = 'rgb(225,225,225)';
      bCtx.beginPath();
      bCtx.arc(cx, cy, rad, 0, Math.PI * 2);
      bCtx.fill();
    }
  }

  for (let i = 0; i < 1600; i++) {
    const px = Math.floor(rng() * size);
    const py = Math.floor(rng() * size);
    cCtx.fillStyle = rng() > 0.5 ? 'rgba(255,246,200,0.06)' : 'rgba(120,86,10,0.06)';
    cCtx.fillRect(px, py, 1, 1);
  }

  return {
    map: configureTexture(new T.CanvasTexture(colorCanvas), { srgb: true, maxAnisotropy }),
    bumpMap: configureTexture(new T.CanvasTexture(bumpCanvas), { srgb: false, maxAnisotropy }),
  };
}

export function createCurbGraniteTextures(maxAnisotropy = 4) {
  const size = 256;
  const colorCanvas = makeCanvas(size, size);
  const bumpCanvas = makeCanvas(size, size);
  const cCtx = colorCanvas.getContext('2d');
  const bCtx = bumpCanvas.getContext('2d');
  const rng = mulberry32(90321);

  cCtx.fillStyle = '#8b9097';
  cCtx.fillRect(0, 0, size, size);
  bCtx.fillStyle = 'rgb(138,138,138)';
  bCtx.fillRect(0, 0, size, size);

  // Granite stone joints every 128px
  cCtx.fillStyle = 'rgba(42,46,52,0.42)';
  cCtx.fillRect(0, 0, 3, size);
  cCtx.fillRect(size / 2, 0, 3, size);
  bCtx.fillStyle = 'rgb(78,78,78)';
  bCtx.fillRect(0, 0, 3, size);
  bCtx.fillRect(size / 2, 0, 3, size);

  for (let i = 0; i < 4200; i++) {
    const px = Math.floor(rng() * size);
    const py = Math.floor(rng() * size);
    const sz = rng() < 0.78 ? 1 : 2;
    const bright = rng() > 0.45;
    cCtx.fillStyle = bright ? 'rgba(232,236,240,0.12)' : 'rgba(38,42,48,0.12)';
    cCtx.fillRect(px, py, sz, sz);
    bCtx.fillStyle = bright ? 'rgba(182,182,182,0.14)' : 'rgba(92,92,92,0.14)';
    bCtx.fillRect(px, py, sz, sz);
  }

  return {
    map: configureTexture(new T.CanvasTexture(colorCanvas), { srgb: true, maxAnisotropy }),
    bumpMap: configureTexture(new T.CanvasTexture(bumpCanvas), { srgb: false, maxAnisotropy }),
  };
}

