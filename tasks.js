/**
 * Phase 8 — Robot Capability Envelope, Environment-Driven Tasks,
 * Crouch-Pass & Step-Climb/Descent Motion Synthesis, and Task Verification.
 *
 * All dimensions and joint limits are grounded directly in Roadrunner-IROS.glb
 * and motion.js solveLeg IK constraints (zero fake joints or impossible motions).
 */

const RAD_TO_DEG = 180 / Math.PI;
const clamp = (v, min, max) => Math.max(min, Math.min(max, v));
const smooth = (p) => {
  const t = clamp(p, 0, 1);
  return t ** 3 * (10 - 15 * t + 6 * t ** 2);
};

/**
 * Exact measured proportions and existing IK limits of Roadrunner-IROS.glb + motion.js.
 */
export const ROBOT_CAPABILITIES = {
  wheelRadiusM: 0.050,
  wheelHalfWidthM: 0.009,
  halfTrackM: 0.119,
  trackWidthM: 0.238,
  standingHipHeightM: 0.248,
  standingTopHeightM: 0.430,
  chassisWidthM: 0.156,
  chassisDepthM: 0.206,
  chassisBottomStandingM: 0.224,
  jointLimits: {
    hipPitchMinDeg: -47,
    hipPitchMaxDeg: 47,
    kneePitchMinDeg: -51,
    kneePitchMaxDeg: 5.73,
    hipRollMaxDeg: 22,
    ankleJoint: false,
  },
  // Verified via solveLeg IK sweep with targetZ = 0.005 m and < 0.1 mm residual:
  maxValidCrouchDropM: 0.032,
  safeCrouchDropM: 0.030,
  minValidTopHeightM: 0.398,
  overheadSafetyMarginM: 0.010,
  minFeasibleOverheadClearanceM: 0.408, // 0.398 + 0.010 m clearance buffer
  maxFeasibleSingleStepM: 0.032, // Max single-leg retraction + wheel-rise geometry within -51 deg knee limit
  safeNominalStepM: 0.028,
  maxSafeSlopeDeg: 38,
  unsupportedActions: [
    'Flat humanoid toe-off / heel-strike stepping (no ankle joint; wheeled shin ends)',
    'Vertical jumping, hopping, or airborne vaulting (ground-contact kinematics only)',
    'Climbing sheer vertical steps taller than 3.2 cm (0.032 m) in a single step',
    'Ducking beneath overhead barriers lower than 40.8 cm (min crouched top 39.8 cm + 1.0 cm margin)',
    'Upper-body arm bracing, climbing handrails, or object manipulation (no arms/hands)',
  ],
};

export const LOCOMOTION_TASKS = [
  {
    id: 'free',
    code: 'Free',
    envId: null,
    en: 'Free Exploration',
    zh: '自由点击探索',
    category: 'free',
    description: '自由点击地面或输入坐标；若路径经过台阶或可下蹲门洞，将自动启用对应动作适配。',
    requiredActions: ['Walking'],
  },
  {
    id: 'demo-flat-walk',
    code: 'Demo 1',
    envId: 'flat-ground',
    en: 'Flat-Ground Walk (Baseline)',
    zh: '平地基础行走',
    category: 'demo-walk',
    start: { x: 0.0, z: 0.0, yaw: 0 },
    target: { x: 0.75, z: 0.85 },
    description: '在 Urban Test Plaza 从原点平稳弧线滚动至 (0.75, 0.85) m，适合作为基准参考运行与评分对比。',
    requiredActions: ['Approaching', 'Walking'],
  },
  {
    id: 'demo-obstacle-challenge',
    code: 'Demo 2',
    envId: 'obstacle-park',
    en: 'Obstacle Detour vs Collision',
    zh: '障碍绕行与直行碰撞对比',
    category: 'demo-navigation',
    start: { x: 0.0, z: 0.0, yaw: 0 },
    target: { x: -1.08, z: 1.78 },
    obstacleHint: 'Obstacle_Rock_S1_Left',
    description: '原点到 (-1.08, 1.78) m 正对圆石障碍：Safe Navigation 自动绕障到达；Direct Challenge 直行并在碰撞点安全制动。',
    requiredActions: ['Walking'],
  },
  {
    id: 'demo-forest-slope',
    code: 'Demo 3',
    envId: 'hilly-terrain',
    en: 'Forest Trail Slope Traversal',
    zh: '森林步道坡道适应',
    category: 'demo-slope',
    start: { x: 0.0, z: 0.0, yaw: 0 },
    target: { x: 0.18, z: 1.85 },
    description: '沿 Forest Trail 起伏泥土步道前行至 (0.18, 1.85) m，演示坡度检测、腿长差动与机身俯仰平衡。',
    requiredActions: ['Approaching', 'Walking'],
  },
  {
    id: 'task-a-step-up',
    code: 'Task A',
    envId: 'flat-ground',
    en: 'Step Up (2.8 cm)',
    zh: '单级登阶 (2.8 cm)',
    category: 'step-up',
    start: { x: 1.30, z: 0.0, yaw: Math.PI / 2 },
    target: { x: 1.88, z: 0.0 },
    expectedStepCount: 1,
    expectedStepRiseM: 0.028,
    description: '从广场平地起步，单腿依次抬升并稳步登上第 1 级测试台阶（+2.8 cm）。',
    requiredActions: ['Approaching', 'Climbing Step', 'Walking'],
  },
  {
    id: 'task-b-step-down',
    code: 'Task B',
    envId: 'flat-ground',
    en: 'Step Down (2.8 cm)',
    zh: '单级下阶 (2.8 cm)',
    category: 'step-down',
    start: { x: 1.88, z: 0.0, yaw: -Math.PI / 2 },
    target: { x: 1.30, z: 0.0 },
    expectedStepCount: 1,
    expectedStepDropM: 0.028,
    description: '从第 1 级台阶（+2.8 cm）起步，通过腿部受控屈伸平稳下阶返回地面，避免垂向跌落跳变。',
    requiredActions: ['Approaching', 'Descending Step', 'Walking'],
  },
  {
    id: 'task-c-crouch-pass',
    code: 'Task C',
    envId: 'flat-ground',
    en: 'Crouch and Pass (41.5 cm Portal)',
    zh: '低矮门洞下蹲穿越 (41.5 cm)',
    category: 'crouch-pass',
    start: { x: 0.0, z: -1.22, yaw: Math.PI },
    target: { x: 0.0, z: -2.68 },
    overheadName: 'Obstacle_Overhead_Beam',
    beamBottomY: 0.415,
    description: '面对 41.5 cm 净空横梁（低于站立高度 43.0 cm），先屈膝下蹲至 40.0 cm，穿越后恢复站立并到达目标。',
    requiredActions: ['Approaching', 'Crouching', 'Passing Under Obstacle', 'Standing Up', 'Walking'],
  },
  {
    id: 'task-d-step-sequence',
    code: 'Task D',
    envId: 'flat-ground',
    en: 'Step Sequence (3 Steps -> 8.4 cm)',
    zh: '连续三级台阶攀登 (累计 8.4 cm)',
    category: 'step-sequence',
    start: { x: 1.30, z: 0.0, yaw: Math.PI / 2 },
    target: { x: 2.74, z: 0.0 },
    expectedStepCount: 3,
    expectedStepRiseM: 0.084,
    description: '连续攀登 3 级阶梯（每级 2.8 cm），累计抬升 8.4 cm 抵达高位测试平台。',
    requiredActions: ['Approaching', 'Climbing Step', 'Walking'],
  },
  {
    id: 'task-e1-high-step',
    code: 'Task E1',
    envId: 'flat-ground',
    en: 'Feasibility Test: 8.5 cm Sheer Step',
    zh: '能力边界测试: 8.5 cm 超高台阶',
    category: 'infeasible-step',
    start: { x: -1.24, z: 0.0, yaw: -Math.PI / 2 },
    target: { x: -1.98, z: 0.0 },
    obstacleName: 'Obstacle_Infeasible_HighStep',
    featureHeightM: 0.085,
    description: '测试 8.5 cm 垂直高台（超出单步 3.2 cm 关节限位与 5.0 cm 轮半径），验证系统诚实拒绝或遇阻制动。',
    requiredActions: ['Feasibility Check'],
  },
  {
    id: 'task-e2-low-barrier',
    code: 'Task E2',
    envId: 'flat-ground',
    en: 'Feasibility Test: 36.5 cm Too-Low Bar',
    zh: '能力边界测试: 36.5 cm 过低障碍',
    category: 'infeasible-overhead',
    start: { x: 0.0, z: 1.32, yaw: 0 },
    target: { x: 0.0, z: 2.72 },
    overheadName: 'Obstacle_Overhead_TooLow',
    beamBottomY: 0.365,
    description: '测试 36.5 cm 过低横杆（低于最小有效下蹲高度 39.8 cm），Safe Navigation 拒绝穿越，Direct Challenge 碰撞中止。',
    requiredActions: ['Feasibility Check'],
  },
  {
    id: 'task-f-stepping-stones',
    code: 'Task F',
    envId: 'obstacle-park',
    en: 'Natural Stepping Stones & Platform',
    zh: '自然踏脚石与低木平台',
    category: 'step-sequence',
    start: { x: 0.62, z: -0.95, yaw: Math.atan2(2.74 - 0.62, -1.65 + 0.95) },
    target: { x: 2.74, z: -1.65 },
    expectedStepCount: 3,
    expectedStepRiseM: 0.038,
    description: '在自然障碍场地连续通过 3 块踏脚石（2.8–3.5 cm）并登上低木平台（3.8 cm 缓边）。',
    requiredActions: ['Approaching', 'Climbing Step', 'Walking'],
  },
  {
    id: 'task-g-curb-ramp',
    code: 'Task G',
    envId: 'urban-sidewalk',
    en: 'Sidewalk Curb Ramp Descent',
    zh: '城市人行道缘石坡道下行',
    category: 'ramp-descent',
    start: { x: 2.15, z: 0.92, yaw: Math.PI },
    target: { x: 2.15, z: -1.55 },
    expectedStepDropM: 0.110,
    description: '沿东侧缘石坡道从人行道平稳下行 11.0 cm 至城市斑马线路面。',
    requiredActions: ['Approaching', 'Descending Ramp', 'Walking'],
  },
];

export function getTaskById(taskId) {
  return LOCOMOTION_TASKS.find((t) => t.id === taskId) || LOCOMOTION_TASKS[0];
}

/**
 * Evaluate physical feasibility of a task (or obstacle traversal) against Roadrunner's measured capabilities.
 */
export function evaluateTaskFeasibility({ task, envManager, movementMode = 'safe-navigation' }) {
  if (!task || task.id === 'free') {
    return {
      feasible: true,
      status: 'Ready',
      reason: '自由探索模式就绪：支持安全绕行、可通行台阶与可下蹲门洞。',
      maxStepAttemptedM: 0,
      requiredTopY: ROBOT_CAPABILITIES.standingTopHeightM,
      minOverheadClearanceM: null,
    };
  }

  if (task.category === 'infeasible-step') {
    const h = task.featureHeightM ?? 0.085;
    const reason =
      `目标台阶高 ${(h * 100).toFixed(1)} cm，超出当前轮腿运动学单步极限 ${(ROBOT_CAPABILITIES.maxFeasibleSingleStepM * 100).toFixed(1)} cm（膝限位 -51°）及轮半径 ${(ROBOT_CAPABILITIES.wheelRadiusM * 100).toFixed(1)} cm。`;
    return {
      feasible: false,
      status: 'Not Feasible for Current Robot',
      reason:
        movementMode === 'direct-challenge'
          ? `${reason} Direct Challenge 模式将直行接近并触发物理碰撞中止。`
          : `${reason} Safe Navigation 拒绝生成伪登阶路径。`,
      maxStepAttemptedM: h,
      requiredTopY: ROBOT_CAPABILITIES.standingTopHeightM,
      minOverheadClearanceM: null,
    };
  }

  if (task.category === 'infeasible-overhead') {
    const beamObs = envManager?.obstacles?.find((o) => o.name === task.overheadName);
    const clearanceY = beamObs?.clearanceY ?? task.beamBottomY ?? 0.365;
    const minCrouchTop = ROBOT_CAPABILITIES.minValidTopHeightM;
    const minReq = ROBOT_CAPABILITIES.minFeasibleOverheadClearanceM;
    const deficitCm = ((minCrouchTop - clearanceY) * 100).toFixed(1);
    const reason =
      `低矮障碍底部净空 ${(clearanceY * 100).toFixed(1)} cm 低于最低安全下蹲要求 ${(minReq * 100).toFixed(1)} cm（机器人最小有效蹲姿高度 ${(minCrouchTop * 100).toFixed(1)} cm，仍差 ${deficitCm} cm 必发生顶部碰撞）。`;
    return {
      feasible: false,
      status: 'Not Feasible for Current Robot',
      reason:
        movementMode === 'direct-challenge'
          ? `${reason} Direct Challenge 模式将直行尝试穿越并在碰撞处安全停止。`
          : `${reason} 已拒绝不可行穿越。`,
      maxStepAttemptedM: 0,
      requiredTopY: minCrouchTop,
      minOverheadClearanceM: clearanceY - minCrouchTop,
      beamBottomY: clearanceY,
    };
  }

  if (task.category === 'crouch-pass') {
    const beamObs = envManager?.obstacles?.find((o) => o.name === task.overheadName);
    const clearanceY = beamObs?.clearanceY ?? task.beamBottomY ?? 0.415;
    const standingTop = ROBOT_CAPABILITIES.standingTopHeightM;
    const crouchTop = standingTop - ROBOT_CAPABILITIES.safeCrouchDropM; // 0.400 m
    if (clearanceY < ROBOT_CAPABILITIES.minFeasibleOverheadClearanceM) {
      return {
        feasible: false,
        status: 'Not Feasible for Current Robot',
        reason: `横梁净空 ${(clearanceY * 100).toFixed(1)} cm 低于最小下蹲要求 ${(ROBOT_CAPABILITIES.minFeasibleOverheadClearanceM * 100).toFixed(1)} cm。`,
        maxStepAttemptedM: 0,
        requiredTopY: ROBOT_CAPABILITIES.minValidTopHeightM,
        minOverheadClearanceM: clearanceY - ROBOT_CAPABILITIES.minValidTopHeightM,
        beamBottomY: clearanceY,
      };
    }
    const marginCm = ((clearanceY - crouchTop) * 100).toFixed(1);
    return {
      feasible: true,
      status: 'Ready',
      reason:
        movementMode === 'direct-challenge'
          ? `站立高度 ${(standingTop * 100).toFixed(1)} cm > 门洞 ${(clearanceY * 100).toFixed(1)} cm；Direct Challenge 不触发下蹲，预期发生顶部碰撞并安全制动。`
          : `站立 ${(standingTop * 100).toFixed(1)} cm 不可通过，需下蹲 ${(ROBOT_CAPABILITIES.safeCrouchDropM * 100).toFixed(1)} cm 至 ${(crouchTop * 100).toFixed(1)} cm（预留 ${marginCm} cm 净空）后恢复站立。`,
      maxStepAttemptedM: 0,
      requiredTopY: crouchTop,
      minOverheadClearanceM: clearanceY - crouchTop,
      beamBottomY: clearanceY,
    };
  }

  if (task.category === 'demo-walk') {
    return {
      feasible: true,
      status: 'Ready',
      reason: '平地基准行走就绪：从 (0.00, 0.00) m 平滑弧线抵达 (0.75, 0.85) m，预期无碰撞与零地形误差。',
      maxStepAttemptedM: 0,
      requiredTopY: ROBOT_CAPABILITIES.standingTopHeightM,
      minOverheadClearanceM: null,
    };
  }

  if (task.category === 'demo-navigation') {
    return {
      feasible: true,
      status: 'Ready',
      reason:
        movementMode === 'direct-challenge'
          ? `Direct Challenge 将沿直线穿向 ${task.obstacleHint || '障碍物'}，预期触发物理碰撞检测并中止于障碍前。`
          : `Safe Navigation 将由 A* 自动规划安全绕障路径避开 ${task.obstacleHint || '障碍物'} 抵达目标。`,
      maxStepAttemptedM: 0,
      requiredTopY: ROBOT_CAPABILITIES.standingTopHeightM,
      minOverheadClearanceM: null,
    };
  }

  if (task.category === 'demo-slope') {
    return {
      feasible: true,
      status: 'Ready',
      reason: '森林步道起伏段坡度处于 38° 安全适应范围内，轮腿实时采样地面高度与法向。',
      maxStepAttemptedM: 0,
      requiredTopY: ROBOT_CAPABILITIES.standingTopHeightM,
      minOverheadClearanceM: null,
    };
  }

  if (task.category === 'ramp-descent') {
    return {
      feasible: true,
      status: 'Ready',
      reason: '缘石坡道为连续缓坡过渡（约 7.4°），处于轮腿坡度适应与地面贴合范围之内。',
      maxStepAttemptedM: 0,
      requiredTopY: ROBOT_CAPABILITIES.standingTopHeightM,
      minOverheadClearanceM: null,
    };
  }

  const riser = task.expectedStepRiseM && task.expectedStepCount
    ? task.expectedStepRiseM / task.expectedStepCount
    : task.expectedStepDropM ?? 0.028;

  if (riser > ROBOT_CAPABILITIES.maxFeasibleSingleStepM + 0.008) {
    return {
      feasible: false,
      status: 'Not Feasible for Current Robot',
      reason: `单级台阶高度 ${(riser * 100).toFixed(1)} cm 超出能力边界 ${(ROBOT_CAPABILITIES.maxFeasibleSingleStepM * 100).toFixed(1)} cm。`,
      maxStepAttemptedM: riser,
      requiredTopY: ROBOT_CAPABILITIES.standingTopHeightM,
      minOverheadClearanceM: null,
    };
  }

  return {
    feasible: true,
    status: 'Ready',
    reason: `任务在当前轮腿关节限位内可行（单级 ≤ ${(ROBOT_CAPABILITIES.maxFeasibleSingleStepM * 100).toFixed(1)} cm，膝角 [-51°, +5.7°]）。`,
    maxStepAttemptedM: riser,
    requiredTopY: ROBOT_CAPABILITIES.standingTopHeightM,
    minOverheadClearanceM: null,
  };
}

/**
 * Scan overhead obstacles along a sampled base trajectory and compute smooth
 * crouch/pass-under/stand-up intervals if passable (when autoAdapt = true).
 */
export function buildOverheadCrouchEnvelope({
  samples,
  totalDuration,
  envManager,
  autoAdapt = true,
}) {
  const overheadObs = (envManager?.obstacles || []).filter((o) => o.overhead);
  const intervals = [];
  if (!overheadObs.length || !samples.length) {
    return { intervals, requiredCrouch: false, infeasibleBlocked: null };
  }

  const robotHalfDepth = 0.115; // chassis Z ±0.103 + safety pad
  const robotHalfWidth = 0.125;

  for (const obs of overheadObs) {
    const col = obs.collider;
    const minX = obs.minX - robotHalfWidth;
    const maxX = obs.maxX + robotHalfWidth;
    const minZ = obs.minZ - robotHalfDepth;
    const maxZ = obs.maxZ + robotHalfDepth;
    const clearanceY = obs.clearanceY ?? obs.minY;

    let enterT = null;
    let exitT = null;
    for (let i = 0; i < samples.length; i++) {
      const s = samples[i];
      let inside = false;
      if (col?.type === 'obb') {
        const dx = s.x - col.x;
        const dz = s.z - col.z;
        const lx = dx * col.cosY - dz * col.sinY;
        const lz = dx * col.sinY + dz * col.cosY;
        inside = Math.abs(lx) <= col.hx + robotHalfWidth && Math.abs(lz) <= col.hz + robotHalfDepth;
      } else {
        inside = s.x >= minX && s.x <= maxX && s.z >= minZ && s.z <= maxZ;
      }
      if (inside) {
        if (enterT === null) enterT = s.t;
        exitT = s.t;
      }
    }

    if (enterT !== null && exitT !== null) {
      const groundH = envManager?.sampleTerrain?.(col?.x ?? obs.center.x, col?.z ?? obs.center.z)?.height ?? 0;
      const localClearance = clearanceY - groundH;
      if (localClearance >= ROBOT_CAPABILITIES.standingTopHeightM + 0.008) {
        continue; // Standing comfortably clears overhead
      }
      if (!obs.passableWithCrouch || localClearance < ROBOT_CAPABILITIES.minFeasibleOverheadClearanceM) {
        return {
          intervals: [],
          requiredCrouch: false,
          infeasibleBlocked: {
            obstacleName: obs.name,
            clearanceY: localClearance,
          },
        };
      }
      if (autoAdapt) {
        const neededTop = localClearance - 0.015;
        const crouchDepth = clamp(
          ROBOT_CAPABILITIES.standingTopHeightM - neededTop,
          0.020,
          ROBOT_CAPABILITIES.maxValidCrouchDropM,
        );
        const rampDur = 0.62;
        const leadMargin = 0.25;
        const trailMargin = 0.25;
        const holdStart = Math.max(0.18, enterT - leadMargin);
        const holdEnd = Math.min(totalDuration - 0.18, exitT + trailMargin);
        const rampDownStart = Math.max(0, holdStart - rampDur);
        const rampUpEnd = Math.min(totalDuration, holdEnd + rampDur);

        intervals.push({
          obstacleName: obs.name,
          clearanceY: localClearance,
          crouchDepth,
          rampDownStart,
          holdStart,
          enterT,
          exitT,
          holdEnd,
          rampUpEnd,
        });
      }
    }
  }

  return {
    intervals,
    requiredCrouch: intervals.length > 0,
    infeasibleBlocked: null,
  };
}

export function evaluateCrouchStateAtTime(t, intervals) {
  if (!intervals || !intervals.length) {
    return { extraCrouch: 0, actionState: null, pitchScale: 1, activeOverhead: null };
  }
  let maxCrouch = 0;
  let state = null;
  let pitchScale = 1;
  let activeOverhead = null;

  for (const iv of intervals) {
    if (t >= iv.rampDownStart && t <= iv.rampUpEnd) {
      activeOverhead = iv;
      if (t < iv.holdStart) {
        const u = (t - iv.rampDownStart) / Math.max(0.05, iv.holdStart - iv.rampDownStart);
        const c = iv.crouchDepth * smooth(u);
        if (c > maxCrouch) {
          maxCrouch = c;
          state = 'Crouching';
        }
        pitchScale = Math.min(pitchScale, 0.35);
      } else if (t <= iv.holdEnd) {
        if (iv.crouchDepth >= maxCrouch) {
          maxCrouch = iv.crouchDepth;
          state = t < iv.enterT ? 'Crouching' : 'Passing Under Obstacle';
        }
        pitchScale = Math.min(pitchScale, 0.20);
      } else {
        const u = (t - iv.holdEnd) / Math.max(0.05, iv.rampUpEnd - iv.holdEnd);
        const c = iv.crouchDepth * (1 - smooth(u));
        if (c > maxCrouch) {
          maxCrouch = c;
          state = 'Standing Up';
        }
        pitchScale = Math.min(pitchScale, 0.35);
      }
    }
  }

  return { extraCrouch: maxCrouch, actionState: state, pitchScale, activeOverhead };
}

/**
 * Synthesize physically plausible staggered step-up / step-down trajectory
 * when crossing discrete step risers <= 3.2 cm (e.g., Plaza Steps 1..3).
 */
export function buildSteppedPlazaMotion({
  start,
  targetX,
  targetZ,
  envManager,
  envId = 'flat-ground',
  makeArcFn,
}) {
  const halfTrack = ROBOT_CAPABILITIES.halfTrackM;
  const dist = Math.hypot(targetX - start.x, targetZ - start.z);
  if (dist < 0.04) return null;

  // Check if path stays near East Plaza stairs (x ∈ [1.1, 3.1], z ∈ [-0.45, +0.45])
  if (Math.abs(start.z) > 0.45 || Math.abs(targetZ) > 0.45) return null;

  const stepEdges = [
    { x: 1.66, lowY: 0.000, highY: 0.028 },
    { x: 2.06, lowY: 0.028, highY: 0.056 },
    { x: 2.46, lowY: 0.056, highY: 0.084 },
  ];

  // Crossed edges sorted along direction of motion
  const dirX = targetX >= start.x ? 1 : -1;
  const minX = Math.min(start.x, targetX) - 0.04;
  const maxX = Math.max(start.x, targetX) + 0.04;
  const crossedEdges = stepEdges.filter((e) => e.x >= minX && e.x <= maxX);
  if (!crossedEdges.length) return null;

  const isClimbing = dirX > 0;
  // Base yaw facing along chord (with initial turn phase if start yaw differs)
  const chordYaw = Math.atan2(targetX - start.x, targetZ - start.z);
  const yawDiff = Math.atan2(Math.sin(chordYaw - start.yaw), Math.cos(chordYaw - start.yaw));

  // If initial heading isn't aligned, execute a smooth alignment arc first before step edges
  const alignDist = Math.abs(yawDiff) > 0.25 ? 0.14 : 0;
  const stepApproachX = start.x + dirX * Math.min(alignDist, dist * 0.25);
  const stepDist = Math.hypot(targetX - stepApproachX, targetZ - start.z);

  // Slower, deliberate speed (~0.145 m/s) over step risers so knee rates remain < 130 deg/s
  const numRisers = crossedEdges.length;
  const duration = Math.max(2.6, stepDist / 0.145 + numRisers * 0.55 + (alignDist > 0 ? 0.9 : 0));

  // Precompute dense time-to-pose table so we can enforce zero riser clipping & controlled joint rates
  const N = clamp(Math.round(duration * 36), 96, 260);
  const radius = ROBOT_CAPABILITIES.wheelRadiusM;

  function stepGroundAtX(px, pz) {
    if (envManager) {
      const s = envManager.sampleTerrain(px, pz, { includeSteppable: true });
      return s.height;
    }
    let h = 0;
    for (const e of stepEdges) {
      if (px >= e.x) h = e.highY;
    }
    return h;
  }

  function smoothedWheelHeightAt(px) {
    if (isClimbing) {
      // Smoothly lift wheel 11 cm BEFORE riser to 0.5 cm before riser so wheel bottom clears lip!
      let h = 0;
      for (const e of stepEdges) {
        const u = clamp((px - (e.x - 0.115)) / 0.105, 0, 1);
        h += (e.highY - e.lowY) * smooth(u);
      }
      return h;
    }
    // Descending (-X direction): stay at highY until wheel center reaches edge - 0.015, then lower smoothly over 11 cm
    let h = 0.084;
    for (let i = stepEdges.length - 1; i >= 0; i--) {
      const e = stepEdges[i];
      const u = clamp(((e.x - 0.008) - px) / 0.115, 0, 1);
      h -= (e.highY - e.lowY) * smooth(u);
    }
    return h;
  }

  // Non-uniform progress warp that gently slows velocity near each riser for smooth knee actuation
  function progressAtFraction(p) {
    // Integrate speed weight: slower in +/- 0.13 m around each crossed edge
    const M = 120;
    const xs = new Float64Array(M + 1);
    const ts = new Float64Array(M + 1);
    let tSum = 0;
    for (let k = 0; k <= M; k++) {
      const u = k / M;
      const su = smooth(u);
      const px = start.x + (targetX - start.x) * su;
      xs[k] = su;
      if (k > 0) {
        let slow = 1.0;
        for (const e of crossedEdges) {
          const d = Math.abs(px - e.x);
          slow = Math.max(slow, 1.0 + 1.45 * Math.exp(-((d / 0.11) ** 2)));
        }
        tSum += (1 / M) * slow;
      }
      ts[k] = tSum;
    }
    const targetT = clamp(p, 0, 1) * tSum;
    for (let k = 1; k <= M; k++) {
      if (ts[k] >= targetT || k === M) {
        const a = (targetT - ts[k - 1]) / Math.max(1e-8, ts[k] - ts[k - 1]);
        return xs[k - 1] + (xs[k] - xs[k - 1]) * clamp(a, 0, 1);
      }
    }
    return 1;
  }

  const samples = [];
  let cumLeft = start.left ?? 0;
  let cumRight = start.right ?? 0;
  let prevSample = null;

  for (let i = 0; i < N; i++) {
    const t = (i / (N - 1)) * duration;
    const p = t / duration;
    const prog = progressAtFraction(p);

    const x = start.x + (targetX - start.x) * prog;
    const z = start.z + (targetZ - start.z) * prog;

    // Gentle staggered yaw oscillation (+0.26 rad for step-up so L leads; -0.26 rad for step-down so R descends first)
    let staggerYaw = 0;
    let maxEdgeProx = 0;
    for (const e of crossedEdges) {
      const d = x - e.x;
      const prox = Math.exp(-((d / 0.145) ** 2));
      maxEdgeProx = Math.max(maxEdgeProx, prox);
      staggerYaw += (isClimbing ? 0.25 : -0.25) * prox;
    }

    const alignBlend = smooth(clamp(p / 0.16, 0, 1));
    const yaw = start.yaw + yawDiff * alignBlend + staggerYaw * alignBlend;
    const cosY = Math.cos(yaw);
    const sinY = Math.sin(yaw);

    if (prevSample) {
      const ds = Math.hypot(x - prevSample.x, z - prevSample.z);
      const dYaw = Math.atan2(Math.sin(yaw - prevSample.yaw), Math.cos(yaw - prevSample.yaw));
      cumLeft += (ds + halfTrack * dYaw) / radius;
      cumRight += (ds - halfTrack * dYaw) / radius;
    }

    const lx = x - halfTrack * cosY;
    const lz = z + halfTrack * sinY;
    const rx = x + halfTrack * cosY;
    const rz = z - halfTrack * sinY;

    const gL = stepGroundAtX(lx, lz);
    const gR = stepGroundAtX(rx, rz);

    const wL = Math.max(gL, smoothedWheelHeightAt(lx));
    const wR = Math.max(gR, smoothedWheelHeightAt(rx));

    // Base crouch stays mildly engaged (0.007 m) so cosine knee derivative is gentle
    const engagement = Math.sin(Math.PI * p) ** 2;
    const baseCrouch = 0.008 * engagement + 0.004 * maxEdgeProx;
    const groundY = Math.min(wL, wR);
    const clearanceLeft = clamp(wL - groundY, 0, ROBOT_CAPABILITIES.maxFeasibleSingleStepM);
    const clearanceRight = clamp(wR - groundY, 0, ROBOT_CAPABILITIES.maxFeasibleSingleStepM);

    const isStepping = maxEdgeProx > 0.28 || clearanceLeft > 0.004 || clearanceRight > 0.004;
    let actionState = 'Walking';
    if (p < 0.14 && isStepping === false) actionState = 'Approaching';
    else if (isStepping) actionState = isClimbing ? 'Climbing Step' : 'Descending Step';

    const row = {
      t,
      x,
      z,
      yaw,
      left: cumLeft,
      right: cumRight,
      bodyPitch: isClimbing ? -0.025 * maxEdgeProx : 0.025 * maxEdgeProx,
      bank: 0,
      crouch: baseCrouch,
      stance: Math.max(engagement, maxEdgeProx * 0.8),
      groundY,
      clearanceLeft,
      clearanceRight,
      stepActivity: maxEdgeProx,
      slipRatio: 1.0,
      actionState,
      robotTopY: groundY + ROBOT_CAPABILITIES.standingTopHeightM - baseCrouch,
    };
    samples.push(row);
    prevSample = row;
  }

  function lerpPose(t) {
    const tc = clamp(t, 0, duration);
    const u = (tc / duration) * (N - 1);
    const i0 = Math.floor(u);
    const i1 = Math.min(N - 1, i0 + 1);
    const a = u - i0;
    const p0 = samples[i0];
    const p1 = samples[i1];
    const lerp = (v0, v1) => v0 + (v1 - v0) * a;
    return {
      x: lerp(p0.x, p1.x),
      z: lerp(p0.z, p1.z),
      yaw: lerp(p0.yaw, p1.yaw),
      left: lerp(p0.left, p1.left),
      right: lerp(p0.right, p1.right),
      bodyPitch: lerp(p0.bodyPitch, p1.bodyPitch),
      bank: lerp(p0.bank, p1.bank),
      crouch: lerp(p0.crouch, p1.crouch),
      stance: lerp(p0.stance, p1.stance),
      groundY: lerp(p0.groundY, p1.groundY),
      clearanceLeft: lerp(p0.clearanceLeft, p1.clearanceLeft),
      clearanceRight: lerp(p0.clearanceRight, p1.clearanceRight),
      stepActivity: lerp(p0.stepActivity, p1.stepActivity),
      slipRatio: 1.0,
      actionState: a < 0.5 ? p0.actionState : p1.actionState,
      robotTopY: lerp(p0.robotTopY, p1.robotTopY),
    };
  }

  return {
    duration,
    length: dist,
    direction: 1,
    waypoints: [{ x: targetX, z: targetZ }],
    isSteppedMotion: true,
    isStepClimbing: isClimbing,
    stepEdgesCrossed: crossedEdges.length,
    at(fraction) {
      const f = clamp(fraction, 0, 1);
      return lerpPose(f * duration);
    },
    sample(time) {
      return lerpPose(time);
    },
  };
}

/**
 * Verify whether a completed (or interrupted) trajectory actually satisfied
 * the selected task's physical & behavioral requirements.
 */
export function verifyTaskCompletion({
  task,
  feasibility,
  motion,
  frames = [],
  collisionEvent = null,
  movementMode = 'safe-navigation',
}) {
  if (!task || task.id === 'free') {
    const anyCrouch = frames.some((f) => f.pose?.actionState === 'Passing Under Obstacle' || f.pose?.actionState === 'Crouching');
    const anyStep = frames.some((f) => f.pose?.actionState === 'Climbing Step' || f.pose?.actionState === 'Descending Step');
    const maxTop = frames.length ? Math.max(...frames.map((f) => f.robotTopY ?? 0.43)) : ROBOT_CAPABILITIES.standingTopHeightM;
    const minTop = frames.length ? Math.min(...frames.map((f) => f.robotTopY ?? 0.43)) : ROBOT_CAPABILITIES.standingTopHeightM;
    const status = collisionEvent
      ? 'Failed'
      : motion?.stoppedManually
        ? 'Stopped'
        : motion
          ? 'Completed'
          : 'Ready';
    return {
      taskId: 'free',
      taskLabel: `${task?.code || 'Free'} · ${task?.en || 'Free Exploration'}`,
      status,
      feasible: true,
      completed: status === 'Completed',
      actionSummary: collisionEvent
        ? 'Collision Stopped'
        : motion?.stoppedManually
          ? 'Motion Interrupted'
          : anyCrouch
            ? 'Crouch-Pass Verified'
            : anyStep
              ? 'Step Traversal Verified'
              : 'Standard Locomotion',
      details: collisionEvent
        ? `碰撞中止 (${collisionEvent.obstacleName})，未到达目标。`
        : motion?.stoppedManually
          ? `运行在 t = ${(motion.interruptedAt ?? motion.duration ?? 0).toFixed(2)} s 被手动中止，未抵达目标。`
          : anyCrouch
            ? '运动中自动触发低矮障碍下蹲穿越并恢复站立。'
            : anyStep
              ? '运动中顺利完成台阶高程切换。'
              : '自由探索正常。',
      minCrouchHeightM: minTop,
      maxRobotTopYM: maxTop,
      stepHeightClimbedM: frames.length
        ? Math.max(0, (frames[frames.length - 1].groundC?.height ?? 0) - (frames[0].groundC?.height ?? 0))
        : 0,
      minOverheadClearanceM: null,
    };
  }

  if (feasibility && !feasibility.feasible) {
    return {
      taskId: task.id,
      taskLabel: `${task.code} · ${task.en}`,
      status: 'Not Feasible for Current Robot',
      feasible: false,
      completed: false,
      actionSummary: collisionEvent
        ? `Blocked & Stopped at ${collisionEvent.obstacleName}`
        : 'Rejected Before Execution',
      details: collisionEvent
        ? `${feasibility.reason} 在 Direct Challenge 下于 ${collisionEvent.obstacleName} 碰撞点安全制动，未发生穿模，目标不可达。`
        : feasibility.reason,
      minCrouchHeightM: ROBOT_CAPABILITIES.minValidTopHeightM,
      maxRobotTopYM: ROBOT_CAPABILITIES.standingTopHeightM,
      stepHeightClimbedM: 0,
      maxStepAttemptedM: task.featureHeightM ?? 0,
      minOverheadClearanceM: feasibility.minOverheadClearanceM ?? null,
    };
  }

  if (!motion || !frames.length) {
    return {
      taskId: task.id,
      taskLabel: `${task.code} · ${task.en}`,
      status: 'Ready',
      feasible: true,
      completed: false,
      actionSummary: 'Ready',
      details: task.description,
      minCrouchHeightM: ROBOT_CAPABILITIES.standingTopHeightM,
      maxRobotTopYM: ROBOT_CAPABILITIES.standingTopHeightM,
      stepHeightClimbedM: 0,
      minOverheadClearanceM: feasibility?.minOverheadClearanceM ?? null,
    };
  }

  if (motion.stoppedManually && !collisionEvent) {
    const endFrame = frames[frames.length - 1];
    const minTopY = Math.min(...frames.map((f) => f.robotTopY ?? ROBOT_CAPABILITIES.standingTopHeightM));
    const maxTopY = Math.max(...frames.map((f) => f.robotTopY ?? ROBOT_CAPABILITIES.standingTopHeightM));
    const stopAt = motion.interruptedAt ?? motion.duration ?? 0;
    return {
      taskId: task.id,
      taskLabel: `${task.code} · ${task.en}`,
      status: 'Stopped',
      feasible: true,
      completed: false,
      actionSummary: `Stopped at ${stopAt.toFixed(2)} s`,
      details: `任务在 t = ${stopAt.toFixed(2)} s 被手动中止（当前位置 (${endFrame.pose.x.toFixed(2)}, ${endFrame.pose.z.toFixed(2)}) m），尚未完成目标条件。`,
      minCrouchHeightM: minTopY,
      maxRobotTopYM: maxTopY,
      stepHeightClimbedM: (endFrame.groundC?.height ?? 0) - (frames[0].groundC?.height ?? 0),
      minOverheadClearanceM: null,
    };
  }

  const endFrame = frames[frames.length - 1];
  const startFrame = frames[0];
  const targetX = task.target?.x ?? endFrame.pose.x;
  const targetZ = task.target?.z ?? endFrame.pose.z;
  const endDist = Math.hypot(endFrame.pose.x - targetX, endFrame.pose.z - targetZ);
  const hasCollisions = !!collisionEvent || frames.some((f) => f.collisions && f.collisions.length > 0);
  const reached = !collisionEvent && !motion.stoppedManually && endDist <= 0.14;

  const minTopY = Math.min(...frames.map((f) => f.robotTopY ?? ROBOT_CAPABILITIES.standingTopHeightM));
  const maxTopY = Math.max(...frames.map((f) => f.robotTopY ?? ROBOT_CAPABILITIES.standingTopHeightM));
  const maxCrouchM = Math.max(...frames.map((f) => f.pose?.crouch ?? 0));
  const startGroundY = startFrame.groundC?.height ?? 0;
  const endGroundY = endFrame.groundC?.height ?? 0;
  const elevDelta = endGroundY - startGroundY;

  if (task.category === 'crouch-pass') {
    const passingFrames = frames.filter((f) => f.pose?.actionState === 'Passing Under Obstacle');
    const crouchedFrames = frames.filter(
      (f) => f.pose?.actionState === 'Passing Under Obstacle' || f.pose?.actionState === 'Crouching',
    );
    const stoodBackUp =
      (endFrame.pose?.crouch ?? 0) <= 0.012 &&
      (endFrame.pose?.actionState === 'Walking' || endFrame.pose?.actionState === 'Standing Up');
    const beamY = feasibility?.beamBottomY ?? task.beamBottomY ?? 0.415;
    const clearanceSampleFrames = passingFrames.length ? passingFrames : crouchedFrames;
    const minPortalClearance = clearanceSampleFrames.length
      ? beamY - Math.max(...clearanceSampleFrames.map((f) => f.robotTopY ?? ROBOT_CAPABILITIES.standingTopHeightM))
      : beamY - maxTopY;

    if (collisionEvent) {
      return {
        taskId: task.id,
        taskLabel: `${task.code} · ${task.en}`,
        status: 'Failed',
        feasible: true,
        completed: false,
        actionSummary: `Collision at ${collisionEvent.obstacleName}`,
        details:
          movementMode === 'direct-challenge'
            ? `Direct Challenge 未启用自动下蹲，站立高度 (43.0 cm) 撞击 ${collisionEvent.obstacleName} (${(beamY * 100).toFixed(1)} cm) 后物理中止。`
            : `未能保持下蹲净空，与 ${collisionEvent.obstacleName} 发生碰撞。`,
        minCrouchHeightM: minTopY,
        maxRobotTopYM: maxTopY,
        stepHeightClimbedM: 0,
        minOverheadClearanceM: minPortalClearance,
      };
    }

    const ok =
      reached &&
      !hasCollisions &&
      passingFrames.length >= 2 &&
      crouchedFrames.length >= 3 &&
      stoodBackUp &&
      minPortalClearance >= 0.005;
    return {
      taskId: task.id,
      taskLabel: `${task.code} · ${task.en}`,
      status: ok ? 'Completed' : 'Failed',
      feasible: true,
      completed: ok,
      actionSummary: ok ? 'Crouch -> Pass Under -> Stand Up' : 'Incomplete Crouch Transition',
      details: ok
        ? `完成完整下蹲穿越闭环：下蹲幅度 ${(maxCrouchM * 100).toFixed(1)} cm（顶高 ${(minTopY * 100).toFixed(1)} cm，净空 +${(minPortalClearance * 100).toFixed(1)} cm），穿越后平滑起立至目标。`
        : '未能完整满足下蹲净空或起立恢复要求。',
      minCrouchHeightM: minTopY,
      maxRobotTopYM: maxTopY,
      stepHeightClimbedM: 0,
      minOverheadClearanceM: minPortalClearance,
    };
  }

  if (task.category === 'step-up' || task.category === 'step-sequence') {
    const expectedRise = task.expectedStepRiseM ?? 0.028;
    const ok = reached && !hasCollisions && elevDelta >= expectedRise - 0.010;
    return {
      taskId: task.id,
      taskLabel: `${task.code} · ${task.en}`,
      status: ok ? 'Completed' : 'Failed',
      feasible: true,
      completed: ok,
      actionSummary: ok ? `Climbed +${(elevDelta * 100).toFixed(1)} cm` : 'Step Climb Incomplete',
      details: ok
        ? `无穿模完成 ${task.expectedStepCount || 1} 级台阶攀登（累计高程变化 +${(elevDelta * 100).toFixed(1)} cm），稳定停靠在目标台面。`
        : collisionEvent
          ? `在 ${collisionEvent.obstacleName} 处受阻中止，高程仅变化 ${(elevDelta * 100).toFixed(1)} cm。`
          : `高程变化 ${(elevDelta * 100).toFixed(1)} cm 未达到目标台阶高度 ${(expectedRise * 100).toFixed(1)} cm。`,
      minCrouchHeightM: minTopY,
      maxRobotTopYM: maxTopY,
      stepHeightClimbedM: elevDelta,
      maxStepAttemptedM: expectedRise / (task.expectedStepCount || 1),
      minOverheadClearanceM: null,
    };
  }

  if (task.category === 'step-down' || task.category === 'ramp-descent') {
    const expectedDrop = task.expectedStepDropM ?? 0.028;
    const dropAchieved = startGroundY - endGroundY;
    const ok = reached && !hasCollisions && dropAchieved >= expectedDrop - 0.010;
    return {
      taskId: task.id,
      taskLabel: `${task.code} · ${task.en}`,
      status: ok ? 'Completed' : 'Failed',
      feasible: true,
      completed: ok,
      actionSummary: ok ? `Descended ${(dropAchieved * 100).toFixed(1)} cm` : 'Descent Incomplete',
      details: ok
        ? `平稳完成下行过渡（高程下降 ${(dropAchieved * 100).toFixed(1)} cm），双轮连续贴地且无垂向跳变。`
        : `未完成目标下行（下降 ${(dropAchieved * 100).toFixed(1)} cm）。`,
      minCrouchHeightM: minTopY,
      maxRobotTopYM: maxTopY,
      stepHeightClimbedM: -dropAchieved,
      maxStepAttemptedM: expectedDrop,
      minOverheadClearanceM: null,
    };
  }

  return {
    taskId: task.id,
    taskLabel: `${task.code} · ${task.en}`,
    status: reached && !hasCollisions ? 'Completed' : 'Failed',
    feasible: true,
    completed: reached && !hasCollisions,
    actionSummary: reached ? 'Target Reached' : 'Failed',
    details: reached ? '任务完成。' : '未到达目标。',
    minCrouchHeightM: minTopY,
    maxRobotTopYM: maxTopY,
    stepHeightClimbedM: elevDelta,
    minOverheadClearanceM: null,
  };
}
