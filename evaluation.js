import { inspectFrameState } from './critic.js';
import { ROBOT_CAPABILITIES } from './tasks.js';

export const EVAL_WEIGHTS = {
  smoothness: 0.20,
  jointQuality: 0.15,
  groundContact: 0.20,
  stability: 0.20,
  terrainAdaptability: 0.15,
  pathEfficiency: 0.10,
};

export const EVAL_CATEGORIES = [
  { key: 'smoothness', en: 'Motion Smoothness', zh: '运动平滑度', weightPct: 20 },
  { key: 'jointQuality', en: 'Joint Motion Quality', zh: '关节运动质量', weightPct: 15 },
  { key: 'groundContact', en: 'Ground Contact Quality', zh: '轮地接触质量', weightPct: 20 },
  { key: 'stability', en: 'Stability (Heuristic)', zh: '稳定性（启发式）', weightPct: 20 },
  { key: 'terrainAdaptability', en: 'Terrain Adaptability', zh: '地形适应能力', weightPct: 15 },
  { key: 'pathEfficiency', en: 'Path Efficiency', zh: '路径效率', weightPct: 10 },
];

export const JOINT_MODEL_LIMITS = {
  hipPitchMinDeg: -47,
  hipPitchMaxDeg: 47,
  kneePitchMinDeg: -51,
  kneePitchMaxDeg: 6,
  hipRollWarnDeg: 22,
  jointRateWarnDegPerSec: 160,
};

const RAD_TO_DEG = 180 / Math.PI;
const WHEEL_RADIUS = 0.05;

function clamp(v, min, max) {
  return Math.max(min, Math.min(max, v));
}

function getRobotJointNodes(robot) {
  return {
    rollL: robot.getObjectByName('L_Hip_roll'),
    hipL: robot.getObjectByName('L_Hip_pitch'),
    kneeL: robot.getObjectByName('L_Knee_pitch'),
    wheelL: robot.getObjectByName('L_Wheel_spin'),
    rollR: robot.getObjectByName('R_Hip_roll'),
    hipR: robot.getObjectByName('R_Hip_pitch'),
    kneeR: robot.getObjectByName('R_Knee_pitch'),
    wheelR: robot.getObjectByName('R_Wheel_spin'),
  };
}

export function statusFromEvalScore(score, hasCritical = false) {
  if (hasCritical) {
    return { key: 'critical', en: 'Critical Issues Detected', zh: '检测到严重问题' };
  }
  if (score >= 90) return { key: 'excellent', en: 'Excellent', zh: '优秀' };
  if (score >= 75) return { key: 'good', en: 'Good', zh: '良好' };
  if (score >= 60) return { key: 'fair', en: 'Fair', zh: '一般' };
  return { key: 'poor', en: 'Poor', zh: '较差' };
}

function makeWarningListMerger() {
  const list = [];
  const sevRank = { Critical: 4, High: 3, Medium: 2, Low: 1 };

  function add(candidate) {
    const existing = list.find(
      (item) =>
        item.code === candidate.code &&
        item.bodyPart === candidate.bodyPart &&
        Math.abs((item.endTime ?? item.time ?? 0) - (candidate.time ?? 0)) <= 0.4,
    );
    if (existing) {
      existing.endTime = Math.max(existing.endTime ?? existing.time ?? 0, candidate.time ?? 0);
      if ((candidate.magnitude ?? 0) > (existing.magnitude ?? 0)) {
        existing.magnitude = candidate.magnitude;
        existing.peakTime = candidate.time;
        existing.position = candidate.position || existing.position;
        existing.description = candidate.description;
      }
      if ((sevRank[candidate.severity] || 0) > (sevRank[existing.severity] || 0)) {
        existing.severity = candidate.severity;
      }
      return;
    }
    list.push({
      id: `warn-${list.length + 1}`,
      code: candidate.code,
      title: candidate.title,
      severity: candidate.severity,
      category: candidate.category,
      relatedMetric: candidate.relatedMetric,
      markerKind: candidate.markerKind || 'ground-anomaly',
      time: candidate.time ?? null,
      peakTime: candidate.time ?? null,
      endTime: candidate.time ?? null,
      bodyPart: candidate.bodyPart || 'Robot',
      targetName: candidate.targetName || null,
      position: candidate.position || null,
      magnitude: candidate.magnitude ?? 0,
      description: candidate.description,
      recommendation: candidate.recommendation,
    });
  }

  return { list, add };
}

/**
 * Evaluate the simulated robot motion using captured telemetry and kinematic/terrain inspection.
 */
export function evaluateMotionRun({
  motion,
  recordedFrames = [],
  robot,
  posture,
  poseRig,
  envManager,
  envId,
  envMeta,
  movementMode = 'safe-navigation',
  collisionEvent = null,
  task = null,
  taskResult = null,
}) {
  if (!motion || !robot || !posture || !poseRig) return null;

  const savedRobotPos = robot.position.clone();
  const savedRobotRotY = robot.rotation.y;
  const joints = getRobotJointNodes(robot);

  const effectiveCollision =
    collisionEvent ||
    motion.collisionEvent ||
    (movementMode === 'direct-challenge' ? motion.plannedCollision || null : null);

  const stoppedManually = !!motion.stoppedManually;
  const duration = stoppedManually
    ? Math.max(0.05, motion.interruptedAt ?? motion.duration ?? 0.05)
    : Math.max(0.05, motion.duration || 0.05);
  const hasRecordedCoverage =
    Array.isArray(recordedFrames) &&
    recordedFrames.length >= 10 &&
    recordedFrames[recordedFrames.length - 1].time >= duration * 0.75;

  const sampleCount = clamp(Math.round(duration * 22), 36, 96);
  const dt = duration / Math.max(1, sampleCount - 1);
  const frames = [];

  try {
    const includeSteppable =
      envId === 'urban-sidewalk' || envId === 'obstacle-park' || envId === 'flat-ground';
    for (let i = 0; i < sampleCount; i++) {
      const t = (i / (sampleCount - 1)) * duration;
      const p = motion.sample(t);
      const terrain = envManager
        ? envManager.sampleTerrain(p.x, p.z, { includeSteppable })
        : { height: 0 };
      const bodyY = typeof p.groundY === 'number' ? p.groundY : terrain.height;
      robot.position.set(p.x, bodyY, p.z);
      robot.rotation.y = p.yaw;
      poseRig(posture, p);
      frames.push(
        inspectFrameState({
          pose: p,
          time: t,
          robot,
          posture,
          joints,
          envManager,
          envId,
        }),
      );
    }
  } finally {
    robot.position.copy(savedRobotPos);
    robot.rotation.y = savedRobotRotY;
    robot.updateMatrixWorld(true);
  }

  const telemetrySourceLabel = hasRecordedCoverage
    ? `Playback Telemetry (${recordedFrames.length} recorded) + Trajectory Kinematics (${frames.length} frames)`
    : `Deterministic Trajectory Kinematics (${frames.length} frames)`;

  const warnings = makeWarningListMerger();
  const expectedSandSink = envId === 'sandy-beach' ? 0.007 : 0;

  // Derived kinematics arrays
  const speeds = [];
  const accels = [];
  const jointRates = [];
  const terrainOffsets = [];
  const bodyTiltList = [];
  const hipLList = [];
  const hipRList = [];
  const kneeLList = [];
  const kneeRList = [];
  const rollList = [];
  const slipDeltas = [];
  const clearanceValues = [];
  const symDeltas = [];

  let actualTraveledM = 0;
  let maxSpeedMps = 0;
  let maxAccelMps2 = 0;
  let maxSpeedDeltaMps = 0;
  let maxJointRate = 0;
  let maxJointJumpDeg = 0;
  let maxOrientationRate = 0;
  let maxPenetrationM = 0;
  let maxFloatGapM = 0;
  let maxObstaclePenM = 0;
  let minObstacleDistM = Infinity;
  let maxSlopeDeg = 0;
  let slopeSum = 0;
  let minGroundY = Infinity;
  let maxGroundY = -Infinity;
  let unwalkableFrames = 0;
  let contactFramesValid = 0;
  let obstacleCollisionHits = 0;
  let maxSagittalCm = 0;
  let maxLateralCm = 0;
  let maxLateralSwayShiftM = 0;
  let maxTiltDeg = 0;
  let minTiltTransitionRate = 0;
  let jointLimitViolationCount = 0;
  let heuristicJointWarnCount = 0;
  let minTopY = Infinity;
  let maxTopY = -Infinity;
  let maxCrouchM = 0;

  let smoothnessPenalty = 0;
  let jointPenalty = 0;
  let groundPenalty = 0;
  let stabilityPenalty = 0;
  let terrainPenalty = 0;

  let prevSpeed = 0;
  let prevFrame = null;

  for (let i = 0; i < frames.length; i++) {
    const f = frames[i];
    const slope = f.groundC.slopeDeg || 0;
    slopeSum += slope;
    if (slope > maxSlopeDeg) maxSlopeDeg = slope;
    if (f.groundC.height < minGroundY) minGroundY = f.groundC.height;
    if (f.groundC.height > maxGroundY) maxGroundY = f.groundC.height;
    if (!f.groundC.walkable) unwalkableFrames += 1;
    if (f.minObstacleClearance < minObstacleDistM) minObstacleDistM = f.minObstacleClearance;
    const fTopY = f.robotTopY ?? (ROBOT_CAPABILITIES.standingTopHeightM - (f.pose?.crouch || 0));
    if (fTopY < minTopY) minTopY = fTopY;
    if (fTopY > maxTopY) maxTopY = fTopY;
    if ((f.pose?.crouch || 0) > maxCrouchM) maxCrouchM = f.pose.crouch;

    terrainOffsets.push((f.pose.groundY ?? f.groundC.height) - f.groundC.height);
    bodyTiltList.push(f.bodyTiltDeg);
    if (f.bodyTiltDeg > maxTiltDeg) maxTiltDeg = f.bodyTiltDeg;
    hipLList.push(f.hipPitchL);
    hipRList.push(f.hipPitchR);
    kneeLList.push(f.kneePitchL);
    kneeRList.push(f.kneePitchR);
    rollList.push(Math.abs(f.hipRollL), Math.abs(f.hipRollR));

    const sagittalCm = Math.abs(f.comSagittalOffset * 100);
    const lateralCm = Math.abs(f.comLateralOffset * 100);
    if (sagittalCm > maxSagittalCm) maxSagittalCm = sagittalCm;
    if (lateralCm > maxLateralCm) maxLateralCm = lateralCm;

    const lateralShiftM = Math.abs(0.15 * (f.pose.bank || 0));
    if (lateralShiftM > maxLateralSwayShiftM) maxLateralSwayShiftM = lateralShiftM;

    symDeltas.push(Math.abs(f.kneePitchL - f.kneePitchR));

    // Ground Contact
    const stepAllowance = (f.pose.stepActivity || 0) * 0.05;
    let frameContactOk = true;
    for (const [side, clr, wPos, gSample] of [
      ['Left Wheel', f.clearanceL, f.wheelL, f.groundL],
      ['Right Wheel', f.clearanceR, f.wheelR, f.groundR],
    ]) {
      clearanceValues.push(clr);
      const pen = -(clr + expectedSandSink);
      if (pen > maxPenetrationM) maxPenetrationM = pen;
      if (pen > 0.012) {
        frameContactOk = false;
        const isCritical = pen > 0.032;
        groundPenalty += isCritical ? 18 : 7;
        warnings.add({
          code: 'wheel-penetration',
          title: `${side === 'Left Wheel' ? '左轮' : '右轮'}陷入地面`,
          severity: isCritical ? 'Critical' : 'Medium',
          category: 'Ground Contact Quality',
          relatedMetric: 'Wheel-Ground Penetration Peak',
          markerKind: 'ground-anomaly',
          time: f.time,
          bodyPart: side,
          position: { x: wPos.x, y: gSample.height, z: wPos.z },
          magnitude: pen,
          description: `${side === 'Left Wheel' ? '左' : '右'}轮底面低于本地采样地面 ${(pen * 100).toFixed(1)} cm。`,
          recommendation: '增大对应侧腿长补偿或降低坡度过渡速度，使轮面贴合局部地形高度。',
        });
      }

      const gap = clr - stepAllowance;
      if (gap > maxFloatGapM) maxFloatGapM = gap;
      if (gap > 0.022) {
        frameContactOk = false;
        const isHigh = gap > 0.045;
        groundPenalty += isHigh ? 10 : 4;
        warnings.add({
          code: 'wheel-floating',
          title: `${side === 'Left Wheel' ? '左轮' : '右轮'}悬空脱离地面`,
          severity: isHigh ? 'High' : 'Medium',
          category: 'Ground Contact Quality',
          relatedMetric: 'Wheel Hover / Float Gap Peak',
          markerKind: 'ground-anomaly',
          time: f.time,
          bodyPart: side,
          position: { x: wPos.x, y: wPos.y, z: wPos.z },
          magnitude: gap,
          description: `${side === 'Left Wheel' ? '左' : '右'}轮高于下方地面 ${(gap * 100).toFixed(1)} cm，存在悬空失真。`,
          recommendation: '增强下坡/凹陷处的腿部伸展补偿并延长地形高度平滑窗口。',
        });
      }
    }
    if (frameContactOk) contactFramesValid += 1;

    // Terrain clipping (Torso / Knees)
    if (f.torso.bottomY < f.groundC.height + 0.03) {
      groundPenalty += 22;
      warnings.add({
        code: 'torso-ground-clip',
        title: '机身底部触地/穿模',
        severity: 'Critical',
        category: 'Ground Contact Quality',
        relatedMetric: 'Ground Contact Consistency',
        markerKind: 'collision',
        time: f.time,
        bodyPart: 'Torso',
        position: { x: f.torso.x, y: f.groundC.height, z: f.torso.z },
        magnitude: f.groundC.height + 0.03 - f.torso.bottomY,
        description: '机身下沿逼近或穿透地面高度，地形起伏或下蹲幅度超过净空裕度。',
        recommendation: '抬高基准机身高度并减少剧烈下蹲补偿量。',
      });
    }
    for (const [label, kClr, wPos] of [
      ['Left Leg', f.kneeClearanceL, f.wheelL],
      ['Right Leg', f.kneeClearanceR, f.wheelR],
    ]) {
      if (kClr < 0) {
        groundPenalty += 12;
        warnings.add({
          code: 'leg-ground-clip',
          title: `${label === 'Left Leg' ? '左腿' : '右腿'}膝关节擦地`,
          severity: 'High',
          category: 'Ground Contact Quality',
          relatedMetric: 'Ground Contact Consistency',
          markerKind: 'ground-anomaly',
          time: f.time,
          bodyPart: label,
          position: { x: wPos.x, y: f.groundC.height + 0.02, z: wPos.z },
          magnitude: -kClr,
          description: '膝关节几何边界低于当前采样地面高度。',
          recommendation: '增大膝关节弯曲抬升幅度并降低下坡俯仰压缩。',
        });
      }
    }

    // Obstacle collisions
    for (const col of f.collisions) {
      obstacleCollisionHits += 1;
      if (col.penetration > maxObstaclePenM) maxObstaclePenM = col.penetration;
      const isCrit = col.penetration > 0.022 || col.bodyPart === 'Torso';
      warnings.add({
        code: 'obstacle-collision',
        title: `${col.bodyPart} 与障碍物发生碰撞`,
        severity: isCrit ? 'Critical' : 'High',
        category: 'Collision and Safety',
        relatedMetric: 'Obstacle Penetration',
        markerKind: 'collision',
        time: f.time,
        bodyPart: col.bodyPart,
        targetName: col.obstacleName,
        position: col.position,
        magnitude: col.penetration,
        description: `${col.bodyPart} 与 ${col.obstacleName} 发生 ${(col.penetration * 100).toFixed(1)} cm 几何穿插。`,
        recommendation: `在 Safe Navigation 中增大安全净距，使路径绕开 ${col.obstacleName}。`,
      });
    }

    // Joint Quality checks (Distinguish Model Rig Limit vs Heuristic Warning)
    for (const [label, hipDeg, kneeDeg, rollDeg] of [
      ['Left Leg', f.hipPitchL, f.kneePitchL, f.hipRollL],
      ['Right Leg', f.hipPitchR, f.kneePitchR, f.hipRollR],
    ]) {
      if (
        hipDeg <= JOINT_MODEL_LIMITS.hipPitchMinDeg + 0.35 ||
        hipDeg >= JOINT_MODEL_LIMITS.hipPitchMaxDeg - 0.35 ||
        kneeDeg <= JOINT_MODEL_LIMITS.kneePitchMinDeg + 0.35 ||
        kneeDeg >= JOINT_MODEL_LIMITS.kneePitchMaxDeg - 0.35
      ) {
        jointLimitViolationCount += 1;
        jointPenalty += 5;
        warnings.add({
          code: 'joint-saturation',
          title: `${label === 'Left Leg' ? '左腿' : '右腿'}触及运动学限位`,
          severity: 'Medium',
          category: 'Joint Motion Quality',
          relatedMetric: 'Knee / Hip Pitch ROM',
          markerKind: 'instability',
          time: f.time,
          bodyPart: label,
          position: { x: f.pose.x, y: f.torso.y - 0.08, z: f.pose.z },
          magnitude: Math.max(Math.abs(hipDeg), Math.abs(kneeDeg)),
          description: `实测关节角（髋 ${hipDeg.toFixed(1)}° / 膝 ${kneeDeg.toFixed(1)}°）接近或触及原型运动学模型行程上限。`,
          recommendation: '降低地形左右高度差补偿增益或减小机身俯仰角度。',
        });
      }
      if (Math.abs(rollDeg) > JOINT_MODEL_LIMITS.hipRollWarnDeg) {
        heuristicJointWarnCount += 1;
        jointPenalty += 5;
        warnings.add({
          code: 'hip-roll-excess',
          title: `${label === 'Left Leg' ? '左髋' : '右髋'}侧摆偏大（启发式告警）`,
          severity: 'Medium',
          category: 'Joint Motion Quality',
          relatedMetric: 'Hip Roll Peak',
          markerKind: 'instability',
          time: f.time,
          bodyPart: label,
          position: { x: f.pose.x, y: f.torso.y - 0.05, z: f.pose.z },
          magnitude: Math.abs(rollDeg),
          description: `髋侧摆达到 ${rollDeg.toFixed(1)}°，超出启发式稳定参考值 (${JOINT_MODEL_LIMITS.hipRollWarnDeg}°)。`,
          recommendation: '降低弯道侧倾系数并放宽转弯半径。',
        });
      }
    }

    // Continuity, Smoothness & Joint Velocities
    if (prevFrame) {
      const stepDist = Math.hypot(
        f.pose.x - prevFrame.pose.x,
        (f.pose.groundY || 0) - (prevFrame.pose.groundY || 0),
        f.pose.z - prevFrame.pose.z,
      );
      actualTraveledM += Math.hypot(f.pose.x - prevFrame.pose.x, f.pose.z - prevFrame.pose.z);

      const speed = stepDist / dt;
      const speedDelta = Math.abs(speed - prevSpeed);
      const accel = speedDelta / dt;
      speeds.push(speed);
      accels.push(accel);
      if (speed > maxSpeedMps) maxSpeedMps = speed;
      if (speedDelta > maxSpeedDeltaMps) maxSpeedDeltaMps = speedDelta;
      if (accel > maxAccelMps2) maxAccelMps2 = accel;

      const yawRate =
        (Math.abs(Math.atan2(Math.sin(f.pose.yaw - prevFrame.pose.yaw), Math.cos(f.pose.yaw - prevFrame.pose.yaw))) /
          dt) *
        RAD_TO_DEG;
      const pitchRate = Math.abs(f.bodyPitchDeg - prevFrame.bodyPitchDeg) / dt;
      const bankRate = Math.abs(f.bankDeg - prevFrame.bankDeg) / dt;
      const oriRate = Math.max(yawRate, pitchRate, bankRate);
      if (oriRate > maxOrientationRate) maxOrientationRate = oriRate;
      const tiltRate = Math.max(pitchRate, bankRate);
      if (tiltRate > minTiltTransitionRate) minTiltTransitionRate = tiltRate;

      if (stepDist > Math.max(0.14, 0.95 * dt) || speed > 1.15) {
        smoothnessPenalty += 24;
        warnings.add({
          code: 'position-jump',
          title: '轨迹出现位移跳变',
          severity: 'Critical',
          category: 'Motion Smoothness',
          relatedMetric: 'Velocity Variation',
          markerKind: 'instability',
          time: f.time,
          bodyPart: 'Torso',
          position: { x: f.pose.x, y: f.groundC.height + 0.12, z: f.pose.z },
          magnitude: speed,
          description: `相邻帧瞬时线速度达 ${speed.toFixed(2)} m/s，超出连续滚动预期范围。`,
          recommendation: '在多航点衔接处平滑过渡并限制单步距离。',
        });
      }

      if (pitchRate > 95 || bankRate > 95 || yawRate > 150) {
        stabilityPenalty += 7;
        smoothnessPenalty += 6;
        warnings.add({
          code: 'orientation-snap',
          title: '机身姿态角变化偏快',
          severity: 'Medium',
          category: 'Stability',
          relatedMetric: 'Body Orientation Rate Peak',
          markerKind: 'instability',
          time: f.time,
          bodyPart: 'Torso',
          position: { x: f.torso.x, y: f.torso.y, z: f.torso.z },
          magnitude: oriRate,
          description: `机身角速度峰值约 ${oriRate.toFixed(0)}°/s，存在急剧姿态切换。`,
          recommendation: '增大地形法向与航向平滑窗口，减缓转弯或坡面切换速率。',
        });
      }

      const jStep = Math.max(
        Math.abs(f.hipPitchL - prevFrame.hipPitchL),
        Math.abs(f.hipPitchR - prevFrame.hipPitchR),
        Math.abs(f.kneePitchL - prevFrame.kneePitchL),
        Math.abs(f.kneePitchR - prevFrame.kneePitchR),
      );
      if (jStep > maxJointJumpDeg) maxJointJumpDeg = jStep;
      const jRate = jStep / dt;
      jointRates.push(jRate);
      if (jRate > maxJointRate) maxJointRate = jRate;
      if (jRate > JOINT_MODEL_LIMITS.jointRateWarnDegPerSec) {
        heuristicJointWarnCount += 1;
        jointPenalty += 6;
        smoothnessPenalty += 5;
        warnings.add({
          code: 'joint-velocity-spike',
          title: '腿部关节角速度突变（启发式告警）',
          severity: 'Medium',
          category: 'Joint Motion Quality',
          relatedMetric: 'Joint Angle Discontinuity',
          markerKind: 'instability',
          time: f.time,
          bodyPart: 'Left Leg',
          position: { x: f.pose.x, y: f.torso.y - 0.08, z: f.pose.z },
          magnitude: jRate,
          description: `腿部关节瞬时角速度达到 ${jRate.toFixed(0)}°/s（单帧变化 ${jStep.toFixed(1)}°）。`,
          recommendation: '平滑上下坡道/台阶阶段的腿长过渡曲线。',
        });
      }

      // Wheel slip estimate
      const dSpinAvg = ((f.pose.left - prevFrame.pose.left) + (f.pose.right - prevFrame.pose.right)) * 0.5;
      const wheelArc = Math.abs(dSpinAvg * WHEEL_RADIUS);
      const groundStep = Math.hypot(f.pose.x - prevFrame.pose.x, f.pose.z - prevFrame.pose.z);
      if (groundStep > 0.004) {
        const slipDiff = Math.abs(wheelArc - groundStep) / groundStep;
        slipDeltas.push(slipDiff);
        if (envId !== 'sandy-beach' && slipDiff > 0.28) {
          groundPenalty += 3;
          warnings.add({
            code: 'wheel-slip',
            title: '车轮滚转与位移存在偏差',
            severity: 'Low',
            category: 'Ground Contact Quality',
            relatedMetric: 'Wheel Slip Deviation',
            markerKind: 'ground-anomaly',
            time: f.time,
            bodyPart: 'Left Wheel',
            position: { x: f.pose.x, y: f.groundC.height + 0.02, z: f.pose.z },
            magnitude: slipDiff,
            description: `车轮滚转弧长与地面实际位移偏差 ${(slipDiff * 100).toFixed(0)}%。`,
            recommendation: '校核车轮转动积分与局部坡面投影弧长。',
          });
        }
      }

      prevSpeed = speed;
    }

    // Stability Heuristic checks
    if (f.bodyTiltDeg > 17 || sagittalCm > 8.5) {
      const highTilt = f.bodyTiltDeg > 23;
      stabilityPenalty += highTilt ? 12 : 5;
      warnings.add({
        code: 'stability-tilt',
        title: '机身倾角接近稳定参考边界（启发式）',
        severity: highTilt ? 'High' : 'Medium',
        category: 'Stability',
        relatedMetric: 'Body Tilt Peak',
        markerKind: 'instability',
        time: f.time,
        bodyPart: 'Torso',
        position: { x: f.torso.x, y: f.torso.y, z: f.torso.z },
        magnitude: f.bodyTiltDeg,
        description: `近似质心前向投影偏移 ${sagittalCm.toFixed(1)} cm，机身倾角 ${f.bodyTiltDeg.toFixed(1)}°。`,
        recommendation: '降低行进速度与弯道侧倾增益，缩小机身姿态偏移。',
      });
    }

    // Terrain Adaptability checks
    if (!f.groundC.walkable) {
      terrainPenalty += 10;
      warnings.add({
        code: 'steep-unwalkable',
        title: '轨迹进入高坡度或不可行走区域',
        severity: 'High',
        category: 'Terrain Adaptability',
        relatedMetric: 'Unwalkable / Steep Frame Count',
        markerKind: 'terrain-transition',
        time: f.time,
        bodyPart: 'Torso',
        position: { x: f.pose.x, y: f.groundC.height + 0.05, z: f.pose.z },
        magnitude: slope,
        description: `局部地形坡度 ${slope.toFixed(1)}° 或区域属性不可通行。`,
        recommendation: '选择坡道、步道或缓坡路径，避免穿越陡坎或边界区域。',
      });
    } else if (envId === 'hilly-terrain' && slope > 16 && maxSpeedMps > 0.36) {
      terrainPenalty += 4;
      warnings.add({
        code: 'hill-overspeed',
        title: '山地陡坡段速度偏快',
        severity: 'Low',
        category: 'Terrain Adaptability',
        relatedMetric: 'Terrain Transition Smoothness',
        markerKind: 'terrain-transition',
        time: f.time,
        bodyPart: 'Torso',
        position: { x: f.pose.x, y: f.groundC.height + 0.05, z: f.pose.z },
        magnitude: maxSpeedMps,
        description: `在 ${slope.toFixed(1)}° 山地斜坡行进速率达 ${maxSpeedMps.toFixed(2)} m/s。`,
        recommendation: '适当降低斜坡目标速度以保持腿部跟随平滑。',
      });
    } else if (envId === 'sandy-beach' && Math.abs(f.bankDeg) > 10) {
      terrainPenalty += 5;
      warnings.add({
        code: 'sand-bank-large',
        title: '沙丘弯道侧倾幅度较大',
        severity: 'Medium',
        category: 'Terrain Adaptability',
        relatedMetric: 'Terrain Transition Smoothness',
        markerKind: 'terrain-transition',
        time: f.time,
        bodyPart: 'Torso',
        position: { x: f.torso.x, y: f.torso.y, z: f.torso.z },
        magnitude: Math.abs(f.bankDeg),
        description: `松软沙面仿真下机身侧倾达 ${Math.abs(f.bankDeg).toFixed(1)}°（简化视觉滑移模型）。`,
        recommendation: '减小沙地转弯侧倾并增大转弯半径。',
      });
    }

    prevFrame = f;
  }

  // Statistical aggregates
  const avgSpeed = speeds.length ? speeds.reduce((a, b) => a + b, 0) / speeds.length : 0;
  const speedStdDev = speeds.length
    ? Math.sqrt(speeds.reduce((acc, v) => acc + (v - avgSpeed) ** 2, 0) / speeds.length)
    : 0;
  const accelRms = accels.length
    ? Math.sqrt(accels.reduce((acc, v) => acc + v ** 2, 0) / accels.length)
    : 0;
  const vertRmsCm = terrainOffsets.length
    ? Math.sqrt(terrainOffsets.reduce((acc, v) => acc + (v * 100) ** 2, 0) / terrainOffsets.length)
    : 0;
  const avgSlipPct = slipDeltas.length
    ? (slipDeltas.reduce((a, b) => a + b, 0) / slipDeltas.length) * 100
    : 0;
  const avgSymDeltaDeg = symDeltas.length
    ? symDeltas.reduce((a, b) => a + b, 0) / symDeltas.length
    : 0;
  const avgSlopeDeg = slopeSum / Math.max(1, frames.length);
  const elevSpanM = Number.isFinite(maxGroundY) && Number.isFinite(minGroundY) ? Math.max(0, maxGroundY - minGroundY) : 0;
  const startGroundY = frames[0].groundC?.height ?? 0;
  const endGroundY = frames[frames.length - 1].groundC?.height ?? 0;
  const netElevDeltaM = endGroundY - startGroundY;
  const contactConsistencyPct = (contactFramesValid / Math.max(1, frames.length)) * 100;

  // Path efficiency
  const startPose = frames[0].pose;
  const endPose = frames[frames.length - 1].pose;
  const targetX = typeof motion.targetX === 'number' ? motion.targetX : endPose.x;
  const targetZ = typeof motion.targetZ === 'number' ? motion.targetZ : endPose.z;
  const directDistanceM = Math.hypot(targetX - startPose.x, targetZ - startPose.z);
  const plannedPathLengthM = typeof motion.length === 'number' ? motion.length : actualTraveledM;
  const remainingTargetDistM = Math.hypot(targetX - endPose.x, targetZ - endPose.z);
  const targetReached = !effectiveCollision && !stoppedManually && remainingTargetDistM <= 0.16;
  const pathEfficiencyPct =
    targetReached && actualTraveledM > 0.01
      ? clamp((directDistanceM / actualTraveledM) * 100, 0, 100)
      : null;
  const detourOverheadM = targetReached ? Math.max(0, actualTraveledM - directDistanceM) : null;

  // Smoothness extra variation check
  if (accelRms > 0.85) smoothnessPenalty += Math.min(18, (accelRms - 0.85) * 12);
  if (maxSpeedDeltaMps > 0.25) smoothnessPenalty += 6;

  // Path efficiency penalty
  let pathPenalty = 0;
  if (!targetReached) {
    pathPenalty = 55;
  } else if (pathEfficiencyPct !== null && pathEfficiencyPct < 85 && !motion.detoured) {
    pathPenalty = Math.min(25, (85 - pathEfficiencyPct) * 0.7);
  } else if (pathEfficiencyPct !== null && pathEfficiencyPct < 60 && motion.detoured) {
    pathPenalty = Math.min(18, (60 - pathEfficiencyPct) * 0.5);
  }

  // Stability penalty refinement for lateral sway & elevation changes
  if (maxTiltDeg > 12) stabilityPenalty += Math.min(10, (maxTiltDeg - 12) * 0.7);

  // Collision & Safety outcome classification (5 distinct categories per spec)
  let collisionOutcome = {
    code: 'prevented',
    label: 'Collision Successfully Prevented · 成功避免碰撞',
    severity: 'None',
    explanation: motion.detoured
      ? `Safe Navigation 规划路线成功绕行 ${motion.avoidedNames?.join(', ') || '障碍物'}，全程最小障碍净距 ${Number.isFinite(minObstacleDistM) ? (minObstacleDistM * 100).toFixed(1) + ' cm' : '充足'}。`
      : `当前轨迹全程无碰撞风险${Number.isFinite(minObstacleDistM) ? `，最小障碍净距 ${(minObstacleDistM * 100).toFixed(1)} cm` : ''}。`,
    stoppedCorrectly: true,
  };

  if (effectiveCollision) {
    const colTime = clamp(effectiveCollision.contactTime ?? effectiveCollision.stopTime ?? duration, 0, duration);
    const colPen = effectiveCollision.penetration ?? 0;
    const isIntentionalMode = movementMode === 'direct-challenge';
    const hasHardPen = colPen > 0.022 || maxObstaclePenM > 0.022;

    if (hasHardPen) {
      collisionOutcome = {
        code: 'collision-with-penetration',
        label: 'Collision with Penetration · 发生穿透碰撞',
        severity: 'Critical',
        explanation: `${effectiveCollision.bodyPart} 与 ${effectiveCollision.obstacleName} 发生 ${(Math.max(colPen, maxObstaclePenM) * 100).toFixed(1)} cm 穿插，目标未到达。`,
        stoppedCorrectly: false,
      };
    } else {
      collisionOutcome = {
        code: 'detected-and-stopped',
        label: isIntentionalMode
          ? 'Collision Detected & Stopped (Direct Challenge Test) · 碰撞检测并安全中止（直接挑战测试）'
          : 'Collision Detected & Stopped · 碰撞检测并中止',
        severity: 'Critical',
        explanation: isIntentionalMode
          ? `Direct Challenge 直行测试在 t = ${colTime.toFixed(2)} s 检测到 ${effectiveCollision.obstacleName}（${effectiveCollision.bodyPart}），机器人已在穿透前安全制动并取消剩余航程（目标未到达）。`
          : `在 t = ${colTime.toFixed(2)} s 检测到与 ${effectiveCollision.obstacleName} 接触并触发中止，剩余航程已取消。`,
        stoppedCorrectly: true,
      };
    }

    warnings.add({
      code: 'direct-challenge-collision',
      title: `${isIntentionalMode ? '直接挑战碰撞中止' : '轨迹碰撞中止'} · ${effectiveCollision.obstacleName}`,
      severity: 'Critical',
      category: 'Collision and Safety',
      relatedMetric: 'Collision Event & Target Completion',
      markerKind: 'collision',
      time: colTime,
      bodyPart: effectiveCollision.bodyPart || 'Torso',
      targetName: effectiveCollision.obstacleName,
      position: effectiveCollision.collisionPoint || { x: endPose.x, y: frames[frames.length - 1].groundC.height + 0.1, z: endPose.z },
      magnitude: Math.max(colPen, 0.01),
      description: isIntentionalMode
        ? `在 Direct Challenge 模式下沿直线前往 (${targetX.toFixed(2)}, ${targetZ.toFixed(2)}) m 时，${effectiveCollision.bodyPart} 于 t = ${colTime.toFixed(2)} s 遇 ${effectiveCollision.obstacleName} 阻挡并原地停止（预期演示碰撞行为，目标未到达）。`
        : `${effectiveCollision.bodyPart} 与 ${effectiveCollision.obstacleName} 发生碰撞，未能抵达目标。`,
      recommendation: `切换至 Safe Navigation 模式由 A* 自动绕障，或把目标坐标设定在 ${effectiveCollision.obstacleName} 之前。`,
    });
  } else if (stoppedManually) {
    collisionOutcome = {
      code: 'motion-interrupted',
      label: 'Motion Interrupted · 运行已手动中止',
      severity: 'High',
      explanation: `运动于 t = ${duration.toFixed(2)} s 被手动停止，距离目标尚差 ${(remainingTargetDistM * 100).toFixed(1)} cm（未完成运行）。`,
      stoppedCorrectly: true,
    };
    warnings.add({
      code: 'motion-interrupted',
      title: '运动在中途被手动中止（未完成）',
      severity: 'High',
      category: 'Collision and Safety',
      relatedMetric: 'Path Efficiency Ratio',
      markerKind: 'instability',
      time: duration,
      bodyPart: 'Torso',
      position: { x: endPose.x, y: endGroundY + 0.08, z: endPose.z },
      magnitude: remainingTargetDistM,
      description: `用户在 t = ${duration.toFixed(2)} s 手动中止运行，机器人停在 (${endPose.x.toFixed(2)}, ${endPose.z.toFixed(2)}) m，未抵达目标 (${targetX.toFixed(2)}, ${targetZ.toFixed(2)}) m。`,
      recommendation: '点击「重播」可查看已记录的片段，或复位/重新生成轨迹以完成完整航程。',
    });
  } else if (obstacleCollisionHits > 0) {
    collisionOutcome = {
      code: 'collision-with-penetration',
      label: 'Collision with Penetration · 发生穿透碰撞',
      severity: 'Critical',
      explanation: `运动序列中检测到 ${obstacleCollisionHits} 帧障碍包络穿透，最大穿透 ${(maxObstaclePenM * 100).toFixed(1)} cm。`,
      stoppedCorrectly: false,
    };
  } else if (unwalkableFrames > 0) {
    collisionOutcome = {
      code: 'invalid-terrain-transition',
      label: 'Invalid Terrain Transition · 地形过渡异常',
      severity: 'High',
      explanation: `路径共有 ${unwalkableFrames} 帧经过不可通行或超限陡坡区域。`,
      stoppedCorrectly: true,
    };
  } else if (remainingTargetDistM > 0.16) {
    collisionOutcome = {
      code: 'failed-target-reachability',
      label: 'Failed Target Reachability · 未完整到达目标',
      severity: 'High',
      explanation: `终点距离目标仍有 ${(remainingTargetDistM * 100).toFixed(1)} cm 偏差。`,
      stoppedCorrectly: true,
    };
  }

  // Compute weighted Category & Overall Scores
  const categoryScores = {
    smoothness: Math.round(clamp(100 - smoothnessPenalty, 0, 100)),
    jointQuality: Math.round(clamp(100 - jointPenalty, 0, 100)),
    groundContact: Math.round(clamp(100 - groundPenalty, 0, 100)),
    stability: Math.round(clamp(100 - stabilityPenalty, 0, 100)),
    terrainAdaptability: Math.round(clamp(100 - terrainPenalty, 0, 100)),
    pathEfficiency: Math.round(clamp(100 - pathPenalty, 0, 100)),
  };

  const rawWeighted =
    categoryScores.smoothness * EVAL_WEIGHTS.smoothness +
    categoryScores.jointQuality * EVAL_WEIGHTS.jointQuality +
    categoryScores.groundContact * EVAL_WEIGHTS.groundContact +
    categoryScores.stability * EVAL_WEIGHTS.stability +
    categoryScores.terrainAdaptability * EVAL_WEIGHTS.terrainAdaptability +
    categoryScores.pathEfficiency * EVAL_WEIGHTS.pathEfficiency;

  const sevOrder = { Critical: 4, High: 3, Medium: 2, Low: 1 };
  const sortedWarnings = [...warnings.list].sort(
    (a, b) => (sevOrder[b.severity] || 0) - (sevOrder[a.severity] || 0) || (a.peakTime ?? 0) - (b.peakTime ?? 0),
  );

  const hasCritical = sortedWarnings.some((w) => w.severity === 'Critical') || collisionOutcome.severity === 'Critical';
  const hasHigh = sortedWarnings.some((w) => w.severity === 'High');

  // Ensure severe penetration, collision, or incomplete interruption cannot hide behind an inflated score
  let overallScore = Math.round(rawWeighted);
  if (hasCritical && maxPenetrationM > 0.032) {
    overallScore = Math.min(overallScore, 48);
  } else if (hasCritical && effectiveCollision) {
    overallScore = Math.min(overallScore, 58);
  } else if (stoppedManually) {
    overallScore = Math.min(overallScore, 68);
  } else if (hasHigh) {
    overallScore = Math.min(overallScore, 74);
  }

  const status = statusFromEvalScore(overallScore, hasCritical);

  // Build detailed structured metrics array (each has name, value, category, severity, explanation, dataSource, measurementType)
  const hipMin = Math.min(...hipLList, ...hipRList);
  const hipMax = Math.max(...hipLList, ...hipRList);
  const kneeMin = Math.min(...kneeLList, ...kneeRList);
  const kneeMax = Math.max(...kneeLList, ...kneeRList);
  const rollPeak = Math.max(...rollList, 0);

  const metrics = [
    // A. Motion Smoothness
    {
      id: 'velocity_variation',
      name: 'Velocity Variation (Std / Peak Δv)',
      nameZh: '速度波动',
      value: Number(speedStdDev.toFixed(3)),
      displayValue: `${speedStdDev.toFixed(3)} m/s (Δmax ${maxSpeedDeltaMps.toFixed(2)})`,
      unit: 'm/s',
      category: 'Motion Smoothness',
      severity: maxSpeedDeltaMps > 0.35 ? 'High' : maxSpeedDeltaMps > 0.2 ? 'Medium' : 'Low',
      explanation: '沿采样运动序列统计的中心速度标准差与相邻帧最大速度变化。',
      dataSource: telemetrySourceLabel,
      measurementType: 'Measured',
    },
    {
      id: 'accel_variation',
      name: 'Acceleration RMS / Peak',
      nameZh: '加速度变化',
      value: Number(accelRms.toFixed(3)),
      displayValue: `${accelRms.toFixed(2)} / ${maxAccelMps2.toFixed(2)}`,
      unit: 'm/s²',
      category: 'Motion Smoothness',
      severity: accelRms > 1.2 ? 'High' : accelRms > 0.85 ? 'Medium' : 'Low',
      explanation: '由采样位移时间导数计算的线加速度均方根与峰值。',
      dataSource: 'Frame Position Time-Derivative',
      measurementType: 'Measured',
    },
    {
      id: 'joint_discontinuity',
      name: 'Joint Angle Discontinuity Peak',
      nameZh: '关节角突变峰值',
      value: Number(maxJointRate.toFixed(1)),
      displayValue: `${maxJointRate.toFixed(1)} °/s (Δ${maxJointJumpDeg.toFixed(1)}°)`,
      unit: '°/s',
      category: 'Motion Smoothness',
      severity: maxJointRate > 200 ? 'High' : maxJointRate > JOINT_MODEL_LIMITS.jointRateWarnDegPerSec ? 'Medium' : 'Low',
      explanation: '左右髋俯仰与膝俯仰角在相邻帧间的最大瞬时变化速率。',
      dataSource: 'Robot Rig Nodes (L/R Hip_pitch, Knee_pitch)',
      measurementType: 'Measured',
    },
    {
      id: 'vertical_oscillation',
      name: 'Vertical Body Offset RMS',
      nameZh: '机身垂向跟踪偏差 RMS',
      value: Number(vertRmsCm.toFixed(2)),
      displayValue: `${vertRmsCm.toFixed(2)}`,
      unit: 'cm',
      category: 'Motion Smoothness',
      severity: vertRmsCm > 2.5 ? 'High' : vertRmsCm > 1.2 ? 'Medium' : 'Low',
      explanation: '机身支撑高度相对局部地形高度平滑曲线的均方根偏差。',
      dataSource: 'Pose groundY vs Terrain Sampler',
      measurementType: 'Measured',
    },

    // B. Joint Motion Quality
    {
      id: 'hip_pitch_rom',
      name: 'Hip Pitch Range (L/R)',
      nameZh: '髋俯仰行程范围',
      value: Number((hipMax - hipMin).toFixed(1)),
      displayValue: `${hipMin.toFixed(1)}° .. ${hipMax.toFixed(1)}°`,
      unit: 'deg',
      category: 'Joint Motion Quality',
      severity:
        hipMin <= JOINT_MODEL_LIMITS.hipPitchMinDeg + 0.35 || hipMax >= JOINT_MODEL_LIMITS.hipPitchMaxDeg - 0.35
          ? 'Medium'
          : 'Low',
      explanation: `模型内置运动学限位为 [${JOINT_MODEL_LIMITS.hipPitchMinDeg}°, +${JOINT_MODEL_LIMITS.hipPitchMaxDeg}°]。`,
      dataSource: 'L_Hip_pitch & R_Hip_pitch',
      measurementType: 'Measured',
    },
    {
      id: 'knee_pitch_rom',
      name: 'Knee Pitch Range (L/R)',
      nameZh: '膝俯仰行程范围',
      value: Number((kneeMax - kneeMin).toFixed(1)),
      displayValue: `${kneeMin.toFixed(1)}° .. ${kneeMax.toFixed(1)}°`,
      unit: 'deg',
      category: 'Joint Motion Quality',
      severity:
        kneeMin <= JOINT_MODEL_LIMITS.kneePitchMinDeg + 0.35 || kneeMax >= JOINT_MODEL_LIMITS.kneePitchMaxDeg - 0.35
          ? 'Medium'
          : 'Low',
      explanation: `模型内置运动学限位为 [${JOINT_MODEL_LIMITS.kneePitchMinDeg}°, +${JOINT_MODEL_LIMITS.kneePitchMaxDeg}°]。`,
      dataSource: 'L_Knee_pitch & R_Knee_pitch',
      measurementType: 'Measured',
    },
    {
      id: 'hip_roll_peak',
      name: 'Hip Roll Peak (Heuristic Limit 22°)',
      nameZh: '髋侧摆峰值',
      value: Number(rollPeak.toFixed(1)),
      displayValue: `${rollPeak.toFixed(1)}°`,
      unit: 'deg',
      category: 'Joint Motion Quality',
      severity: rollPeak > JOINT_MODEL_LIMITS.hipRollWarnDeg ? 'Medium' : 'Low',
      explanation: '弯道侧倾与姿态保持过程中髋滚转角的峰值（基于启发式参考范围）。',
      dataSource: 'L_Hip_roll & R_Hip_roll',
      measurementType: 'Measured',
    },
    {
      id: 'ankle_motion',
      name: 'Ankle Joint Motion',
      nameZh: '踝关节运动',
      value: null,
      displayValue: 'Unavailable (No Ankle Joint)',
      unit: 'N/A',
      category: 'Joint Motion Quality',
      severity: 'Low',
      explanation: 'Roadrunner 为双轮足式机器人，小腿末端直接连接驱动轮（L/R_Wheel_spin），模型无踝关节自由度。',
      dataSource: 'Roadrunner-IROS.glb Rig Structure',
      measurementType: 'Unavailable',
    },
    {
      id: 'joint_symmetry',
      name: 'L/R Knee Coordination Delta (Mean)',
      nameZh: '左右膝关节协同差值均值',
      value: Number(avgSymDeltaDeg.toFixed(1)),
      displayValue: `${avgSymDeltaDeg.toFixed(1)}°`,
      unit: 'deg',
      category: 'Joint Motion Quality',
      severity: avgSymDeltaDeg > 14 ? 'Medium' : 'Low',
      explanation: '左右膝关节平均差动角，反映横坡补偿与弯道差动程度。',
      dataSource: 'L_Knee_pitch vs R_Knee_pitch',
      measurementType: 'Estimated',
    },

    // C. Ground Contact Quality
    {
      id: 'wheel_penetration',
      name: 'Wheel-Ground Penetration Peak',
      nameZh: '轮面穿地深度峰值',
      value: Number((maxPenetrationM * 100).toFixed(2)),
      displayValue: `${(maxPenetrationM * 100).toFixed(2)}`,
      unit: 'cm',
      category: 'Ground Contact Quality',
      severity: maxPenetrationM > 0.032 ? 'Critical' : maxPenetrationM > 0.012 ? 'Medium' : 'Low',
      explanation: '轮底面相对于左右轮接触点下方真实地形高度的最大下陷深度（已扣除沙地视觉下沉设计值）。',
      dataSource: 'Wheel World Pos vs Local Terrain Sampler',
      measurementType: 'Measured',
    },
    {
      id: 'wheel_float_gap',
      name: 'Wheel Hover / Float Gap Peak',
      nameZh: '轮面悬空高度峰值',
      value: Number((maxFloatGapM * 100).toFixed(2)),
      displayValue: `${(maxFloatGapM * 100).toFixed(2)}`,
      unit: 'cm',
      category: 'Ground Contact Quality',
      severity: maxFloatGapM > 0.045 ? 'High' : maxFloatGapM > 0.022 ? 'Medium' : 'Low',
      explanation: '扣除踏步抬升补偿后，轮底面高于局部采样地形的最大悬空间隙。',
      dataSource: 'Wheel World Pos vs Local Terrain Sampler',
      measurementType: 'Measured',
    },
    {
      id: 'ground_contact_consistency',
      name: 'Contact Consistency Rate (Heuristic)',
      nameZh: '有效贴地帧比例',
      value: Number(contactConsistencyPct.toFixed(1)),
      displayValue: `${contactConsistencyPct.toFixed(1)}%`,
      unit: '%',
      category: 'Ground Contact Quality',
      severity: contactConsistencyPct < 75 ? 'High' : contactConsistencyPct < 92 ? 'Medium' : 'Low',
      explanation: '基于轮底高度与局部地形高差判断双轮均处于 [-1.2, +2.2] cm 贴合区间的帧比例（非力传感器实测接触力）。',
      dataSource: 'Heuristic Wheel-Height Contact Proxy',
      measurementType: 'Estimated',
    },
    {
      id: 'wheel_slip_est',
      name: 'Mean Wheel Slip Ratio Delta',
      nameZh: '车轮滚转/位移偏差均值',
      value: Number(avgSlipPct.toFixed(1)),
      displayValue: `${avgSlipPct.toFixed(1)}%`,
      unit: '%',
      category: 'Ground Contact Quality',
      severity: envId !== 'sandy-beach' && avgSlipPct > 25 ? 'Medium' : 'Low',
      explanation: envId === 'sandy-beach'
        ? '沙丘模式刻意配置 1.18 视觉轮转滑移比例以模拟松软沙面滑转效果。'
        : '车轮转角弧长与机身水平位移的相对偏差估算值。',
      dataSource: 'Wheel Spin Angle vs Ground Arc Delta',
      measurementType: 'Estimated',
    },

    // D. Stability
    {
      id: 'heuristic_stability_score',
      name: 'Heuristic Stability Score',
      nameZh: '启发式稳定性评分',
      value: categoryScores.stability,
      displayValue: `${categoryScores.stability}/100`,
      unit: 'pts',
      category: 'Stability (Heuristic)',
      severity: categoryScores.stability < 60 ? 'High' : categoryScores.stability < 80 ? 'Medium' : 'Low',
      explanation: '原型几何与运动学模型无真实质量分布/转动惯量/动力学支持多边形；此分数仅根据倾角、姿态角速率与投影偏移进行启发式估计。',
      dataSource: 'Body Tilt + Orientation Rate + Geometric Offset Proxy',
      measurementType: 'Estimated',
    },
    {
      id: 'body_tilt_peak',
      name: 'Body Tilt Angle Peak',
      nameZh: '机身总倾角峰值',
      value: Number(maxTiltDeg.toFixed(1)),
      displayValue: `${maxTiltDeg.toFixed(1)}°`,
      unit: 'deg',
      category: 'Stability (Heuristic)',
      severity: maxTiltDeg > 23 ? 'High' : maxTiltDeg > 17 ? 'Medium' : 'Low',
      explanation: '机身姿态节点上轴相对世界竖直方向的夹角峰值。',
      dataSource: 'Posture World Quaternion',
      measurementType: 'Measured',
    },
    {
      id: 'orientation_rate_peak',
      name: 'Body Orientation Rate Peak',
      nameZh: '机身姿态角速率峰值',
      value: Number(maxOrientationRate.toFixed(1)),
      displayValue: `${maxOrientationRate.toFixed(1)} °/s`,
      unit: '°/s',
      category: 'Stability (Heuristic)',
      severity: maxOrientationRate > 140 ? 'High' : maxOrientationRate > 95 ? 'Medium' : 'Low',
      explanation: '俯仰、侧倾与航向三轴姿态变化率的峰值。',
      dataSource: 'Pose Yaw / Pitch / Bank Time-Derivative',
      measurementType: 'Measured',
    },
    {
      id: 'com_projection_proxy',
      name: 'Geometric Offset Proxy (Sagittal / Lateral)',
      nameZh: '几何中心投影偏移（近似）',
      value: Number(maxSagittalCm.toFixed(1)),
      displayValue: `${maxSagittalCm.toFixed(1)} / ${maxLateralCm.toFixed(1)} cm`,
      unit: 'cm',
      category: 'Stability (Heuristic)',
      severity: maxSagittalCm > 8.5 ? 'Medium' : 'Low',
      explanation: '机身中心几何点相对双轮轴线中点的前后与侧向投影偏移（非真实质心动力学投影）。',
      dataSource: 'Torso Geometric Center vs Wheel Midpoint',
      measurementType: 'Estimated',
    },

    // E. Terrain Adaptability
    {
      id: 'terrain_slope',
      name: 'Terrain Slope (Max / Avg)',
      nameZh: '地形坡度（峰值/均值）',
      value: Number(maxSlopeDeg.toFixed(1)),
      displayValue: `${maxSlopeDeg.toFixed(1)}° / ${avgSlopeDeg.toFixed(1)}°`,
      unit: 'deg',
      category: 'Terrain Adaptability',
      severity: maxSlopeDeg > 38 ? 'High' : 'Low',
      explanation: '轨迹覆盖地面采样点的局部法向坡角峰值与均值。',
      dataSource: 'Environment Terrain Sampler',
      measurementType: 'Measured',
    },
    {
      id: 'elevation_span',
      name: 'Elevation Delta Traversed',
      nameZh: '跨越地形高程差',
      value: Number((elevSpanM * 100).toFixed(1)),
      displayValue: `${(elevSpanM * 100).toFixed(1)} cm (${minGroundY.toFixed(3)}..${maxGroundY.toFixed(3)} m)`,
      unit: 'cm',
      category: 'Terrain Adaptability',
      severity: 'Low',
      explanation: '轨迹沿途经历的最低地面高度到最高地面高度差值。',
      dataSource: 'Environment Terrain Sampler',
      measurementType: 'Measured',
    },
    {
      id: 'unwalkable_frames',
      name: 'Steep / Unwalkable Frame Count',
      nameZh: '不可通行/陡坡帧数',
      value: unwalkableFrames,
      displayValue: `${unwalkableFrames} / ${frames.length}`,
      unit: 'frames',
      category: 'Terrain Adaptability',
      severity: unwalkableFrames > 0 ? 'High' : 'Low',
      explanation: '处于超过 38° 坡度上限或非可行走区域（如建筑红线/水域）的采样帧数。',
      dataSource: 'Terrain Walkability Check',
      measurementType: 'Measured',
    },

    // F. Collision & Safety
    {
      id: 'collision_count',
      name: 'Collision Event Count',
      nameZh: '碰撞检测次数',
      value: effectiveCollision ? Math.max(1, obstacleCollisionHits) : obstacleCollisionHits,
      displayValue: `${effectiveCollision ? Math.max(1, obstacleCollisionHits) : obstacleCollisionHits}`,
      unit: 'events',
      category: 'Collision and Safety',
      severity: effectiveCollision || obstacleCollisionHits > 0 ? 'Critical' : 'Low',
      explanation: collisionOutcome.explanation,
      dataSource: 'Swept 3D Collider Check & Frame Proxies',
      measurementType: 'Measured',
    },
    {
      id: 'min_obstacle_clearance',
      name: 'Minimum Obstacle Clearance',
      nameZh: '最小障碍物净距',
      value: Number.isFinite(minObstacleDistM) ? Number((minObstacleDistM * 100).toFixed(1)) : null,
      displayValue: Number.isFinite(minObstacleDistM) ? `${(minObstacleDistM * 100).toFixed(1)} cm` : 'No obstacles near path',
      unit: 'cm',
      category: 'Collision and Safety',
      severity: Number.isFinite(minObstacleDistM) && minObstacleDistM < 0.01 ? 'High' : 'Low',
      explanation: '机身、双腿与双轮近似包络到场景中所有 Obstacle_* 碰撞体的最小表面距离。',
      dataSource: '3D Collider Distance Query',
      measurementType: 'Measured',
    },

    // G. Path Efficiency
    {
      id: 'path_efficiency',
      name: 'Path Efficiency Ratio',
      nameZh: '路径效率比（直线/实际里程）',
      value: pathEfficiencyPct !== null ? Number(pathEfficiencyPct.toFixed(1)) : null,
      displayValue: pathEfficiencyPct !== null
        ? `${pathEfficiencyPct.toFixed(1)}%`
        : stoppedManually
          ? 'N/A (Motion interrupted)'
          : 'N/A (Target not reached)',
      unit: '%',
      category: 'Path Efficiency',
      severity: !targetReached ? (stoppedManually ? 'High' : 'Critical') : pathEfficiencyPct < 60 ? 'Medium' : 'Low',
      explanation: targetReached
        ? '起终点直线距离与实际行进弧长之比；绕行障碍或弯道调头会降低效率比。'
        : stoppedManually
          ? '运动在中途被手动中止，路径效率不可按完整达标轨迹统计。'
          : '机器人因碰撞中止未能抵达目标，路径效率不可与完整达标轨迹直接比较。',
      dataSource: 'Start/Target Coords & Integrated Path Length',
      measurementType: 'Measured',
    },
    {
      id: 'path_distances',
      name: 'Distance (Actual / Planned / Direct)',
      nameZh: '里程统计（实际/规划/直线）',
      value: Number(actualTraveledM.toFixed(2)),
      displayValue: `${actualTraveledM.toFixed(2)} / ${plannedPathLengthM.toFixed(2)} / ${directDistanceM.toFixed(2)} m`,
      unit: 'm',
      category: 'Path Efficiency',
      severity: 'Low',
      explanation: `运动总耗时 ${duration.toFixed(2)} s${detourOverheadM !== null ? `，绕行附加里程 +${detourOverheadM.toFixed(2)} m` : ''}。`,
      dataSource: 'Motion Planner & Trajectory Integrator',
      measurementType: 'Measured',
    },
    // H. Environment Task & Pose Envelope
    {
      id: 'robot_top_height_range',
      name: 'Robot Body Top Height Envelope',
      nameZh: '机身顶面高度范围',
      value: Number(((Number.isFinite(minTopY) ? minTopY : 0.43) * 100).toFixed(1)),
      displayValue: `${((Number.isFinite(minTopY) ? minTopY : 0.43) * 100).toFixed(1)} .. ${((Number.isFinite(maxTopY) ? maxTopY : 0.43) * 100).toFixed(1)} cm`,
      unit: 'cm',
      category: 'Terrain Adaptability',
      severity: 'Low',
      explanation: '全程相对于支撑轮底面的机身顶面绝对高度范围（站立基准 43.0 cm，最小有效下蹲 39.8 cm）。',
      dataSource: 'Posture Crown World Height',
      measurementType: 'Measured',
    },
    {
      id: 'crouch_depth_peak',
      name: 'Crouch Depth Peak',
      nameZh: '下蹲压缩深度峰值',
      value: Number((maxCrouchM * 100).toFixed(1)),
      displayValue: `${(maxCrouchM * 100).toFixed(1)} cm`,
      unit: 'cm',
      category: 'Joint Motion Quality',
      severity: maxCrouchM > ROBOT_CAPABILITIES.maxValidCrouchDropM + 0.002 ? 'High' : 'Low',
      explanation: `当前机械结构最大有效下蹲压缩为 ${(ROBOT_CAPABILITIES.maxValidCrouchDropM * 100).toFixed(1)} cm（膝限位 -51°）。`,
      dataSource: 'IK Posture Crouch Profile',
      measurementType: 'Measured',
    },
    {
      id: 'step_elevation_delta',
      name: 'Net Elevation Change (Start -> End)',
      nameZh: '起止高程净变化',
      value: Number((netElevDeltaM * 100).toFixed(1)),
      displayValue: `${netElevDeltaM >= 0 ? '+' : ''}${(netElevDeltaM * 100).toFixed(1)} cm`,
      unit: 'cm',
      category: 'Terrain Adaptability',
      severity: 'Low',
      explanation: '机器人起止位置支撑地形高度净变化量（登阶为正、下阶/下坡为负）。',
      dataSource: 'Start vs End Terrain Height',
      measurementType: 'Measured',
    },
    ...(task && task.id !== 'free' && taskResult
      ? [
          {
            id: 'task_outcome',
            name: `Task Outcome (${task.code})`,
            nameZh: '环境任务判定状态',
            value: taskResult.completed ? 1 : 0,
            displayValue: `${taskResult.status} · ${taskResult.actionSummary}`,
            unit: '',
            category: 'Collision and Safety',
            severity: taskResult.completed ? 'Low' : taskResult.feasible ? 'High' : 'Critical',
            explanation: taskResult.details || task.description,
            dataSource: 'Environment Task Verifier',
            measurementType: 'Measured',
          },
        ]
      : []),
  ];

  // Build Timeline Markers matching Section 11 semantics
  const timelineMarkers = [];
  for (const w of sortedWarnings) {
    if (w.peakTime === null || w.peakTime === undefined) continue;
    let markerColor = 'ground-anomaly';
    if (w.markerKind === 'collision' || w.severity === 'Critical') markerColor = 'collision';
    else if (w.markerKind === 'instability' || w.severity === 'High') markerColor = 'instability';
    else if (w.markerKind === 'terrain-transition') markerColor = 'terrain-transition';
    else if (w.severity === 'Medium') markerColor = 'ground-anomaly';
    else markerColor = 'terrain-transition';

    timelineMarkers.push({
      id: w.id,
      warningId: w.id,
      kind: markerColor,
      severity: w.severity,
      time: w.peakTime,
      label: `[${w.severity}] ${w.title} (${w.peakTime.toFixed(2)} s)`,
      position: w.position,
      bodyPart: w.bodyPart,
    });
  }

  // Add subtle terrain transition marker when traversing notable ramps/slopes without warnings
  if (elevSpanM > 0.045 || maxSlopeDeg > 6.5) {
    let peakSlopeFrame = frames[0];
    for (const f of frames) {
      if ((f.groundC?.slopeDeg || 0) > (peakSlopeFrame.groundC?.slopeDeg || 0)) {
        peakSlopeFrame = f;
      }
    }
    if ((peakSlopeFrame.groundC?.slopeDeg || 0) > 6.5) {
      timelineMarkers.push({
        id: 'marker-terrain-peak',
        warningId: null,
        kind: 'terrain-transition',
        severity: 'Info',
        time: peakSlopeFrame.time,
        label: `Terrain Transition · 最大局部坡度 ${peakSlopeFrame.groundC.slopeDeg.toFixed(1)}° (${peakSlopeFrame.time.toFixed(2)} s)`,
        position: { x: peakSlopeFrame.pose.x, y: peakSlopeFrame.groundC.height + 0.04, z: peakSlopeFrame.pose.z },
        bodyPart: 'Torso',
      });
    }
  }

  // Add green target completion marker when target reached cleanly
  if (targetReached) {
    timelineMarkers.push({
      id: 'marker-target-success',
      warningId: null,
      kind: 'target-completion',
      severity: 'Success',
      time: duration,
      label: `Target Reached · 成功到达目标 (${duration.toFixed(2)} s)`,
      position: { x: endPose.x, y: frames[frames.length - 1].groundC.height + 0.04, z: endPose.z },
      bodyPart: 'Torso',
    });
  }

  const scoreFormula =
    'Weighted Simulation Score = 20% Smoothness + 15% Joint Quality + 20% Ground Contact + 20% Heuristic Stability + 15% Terrain Adaptability + 10% Path Efficiency' +
    (hasCritical ? ' (Critical cap applied)' : hasHigh ? ' (High-warning cap applied)' : '');

  const limitations = [
    '模型限位与边界基于运动学关节近似，Roadrunner-IROS.glb 不含真实质量矩阵、转动惯量、关节力矩或摩擦系数。',
    'Stability 评分为启发式指标（依据倾角、姿态变化率与几何偏移估算），并非真实动力学支撑多边形或 ZMP 平衡验证。',
    envId === 'sandy-beach'
      ? 'Coastal Dune 采用简化视觉下沉 (0.7 cm) 与滑移比例，非真实颗粒沙土散体力学仿真。'
      : '本系统属于仿真层运动学与几何评估，不代表真实物理硬件实验认证结论。',
    'Roadrunner 轮足结构无独立踝关节（Ankle），相关指标已诚实标注为不可测量 (Unavailable)。',
  ];

  const report = {
    envId,
    envName: envMeta?.en || envId,
    envLabel: envMeta ? `${envMeta.en} · ${envMeta.zh}` : envId,
    movementMode,
    movementModeLabel: movementMode === 'direct-challenge' ? 'Direct Challenge · 直接挑战' : 'Safe Navigation · 安全绕行',
    telemetrySourceLabel,
    recordedFrameCount: recordedFrames.length,
    evaluatedFrameCount: frames.length,
    duration,
    startPos: { x: Number(startPose.x.toFixed(2)), z: Number(startPose.z.toFixed(2)) },
    targetPos: { x: Number(targetX.toFixed(2)), z: Number(targetZ.toFixed(2)) },
    endPos: { x: Number(endPose.x.toFixed(2)), z: Number(endPose.z.toFixed(2)) },
    targetReached,
    stoppedManually,
    outcomeLabel: effectiveCollision
      ? 'Collision Blocked'
      : stoppedManually
        ? 'Stopped'
        : targetReached
          ? 'Completed'
          : 'Failed',
    detoured: !!motion.detoured,
    avoidedNames: motion.avoidedNames || [],
    overallScore,
    status,
    hasCritical,
    hasHigh,
    scoreFormula,
    categoryScores,
    collisionOutcome,
    collisionEvent: effectiveCollision,
    warnings: sortedWarnings,
    timelineMarkers,
    metrics,
    stats: {
      duration,
      sampleCount: frames.length,
      maxSpeedMps,
      speedStdDev,
      accelRms,
      maxAccelMps2,
      maxJointRate,
      maxPenetrationM,
      maxFloatGapM,
      maxObstaclePenM,
      minObstacleDistM,
      contactConsistencyPct,
      maxTiltDeg,
      maxOrientationRate,
      maxSlopeDeg,
      avgSlopeDeg,
      elevSpanM,
      netElevDeltaM,
      minTopYM: Number.isFinite(minTopY) ? minTopY : ROBOT_CAPABILITIES.standingTopHeightM,
      maxTopYM: Number.isFinite(maxTopY) ? maxTopY : ROBOT_CAPABILITIES.standingTopHeightM,
      maxCrouchM,
      unwalkableFrames,
      jointLimitViolationCount,
      heuristicJointWarnCount,
      directDistanceM,
      plannedPathLengthM,
      actualTraveledM,
      pathEfficiencyPct,
      detourOverheadM,
      collisionCount: effectiveCollision ? Math.max(1, obstacleCollisionHits) : obstacleCollisionHits,
    },
    task:
      task && task.id !== 'free'
        ? {
            id: task.id,
            code: task.code,
            label: `${task.code} · ${task.en}`,
            status: taskResult?.status || 'Evaluated',
            completed: !!taskResult?.completed,
            feasible: taskResult?.feasible !== false,
            actionSummary: taskResult?.actionSummary || '',
            details: taskResult?.details || '',
          }
        : null,
    limitations,
  };

  report.aiPayload = buildStructuredAiPayload(report);
  return report;
}

export function buildStructuredAiPayload(report) {
  return {
    evaluationType: 'simulation_heuristic_evaluation',
    environment: report.envLabel,
    envId: report.envId,
    navigationMode: report.movementModeLabel,
    environmentTask: report.task || null,
    targetCompletion: {
      reached: report.targetReached,
      start: report.startPos,
      target: report.targetPos,
      end: report.endPos,
      durationSec: Number(report.duration.toFixed(2)),
      detoured: report.detoured,
      avoidedObstacles: report.avoidedNames,
    },
    overallScore: report.overallScore,
    status: `${report.status.en} (${report.status.zh})`,
    categoryScores: report.categoryScores,
    collisionSummary: {
      outcome: report.collisionOutcome.label,
      severity: report.collisionOutcome.severity,
      collisionCount: report.stats.collisionCount,
      minObstacleClearanceCm: Number.isFinite(report.stats.minObstacleDistM)
        ? Number((report.stats.minObstacleDistM * 100).toFixed(1))
        : null,
      collisionEvent: report.collisionEvent
        ? {
            obstacle: report.collisionEvent.obstacleName,
            bodyPart: report.collisionEvent.bodyPart,
            stopTimeSec: Number((report.collisionEvent.stopTime ?? 0).toFixed(2)),
            penetrationCm: Number(((report.collisionEvent.penetration ?? 0) * 100).toFixed(2)),
          }
        : null,
    },
    terrainInfo: {
      maxSlopeDeg: Number(report.stats.maxSlopeDeg.toFixed(1)),
      avgSlopeDeg: Number(report.stats.avgSlopeDeg.toFixed(1)),
      elevationSpanCm: Number((report.stats.elevSpanM * 100).toFixed(1)),
      netElevationDeltaCm: Number((report.stats.netElevDeltaM * 100).toFixed(1)),
      minTopHeightCm: Number((report.stats.minTopYM * 100).toFixed(1)),
      maxCrouchCm: Number((report.stats.maxCrouchM * 100).toFixed(1)),
      unwalkableFrames: report.stats.unwalkableFrames,
    },
    metricsSummary: report.metrics.map((m) => ({
      name: m.name,
      category: m.category,
      value: m.displayValue,
      unit: m.unit,
      severity: m.severity,
      measurementType: m.measurementType,
    })),
    warnings: report.warnings.slice(0, 8).map((w) => ({
      title: w.title,
      severity: w.severity,
      category: w.category,
      relatedMetric: w.relatedMetric,
      timeSec: w.peakTime !== null ? Number(w.peakTime.toFixed(2)) : null,
      bodyPart: w.bodyPart,
      description: w.description,
    })),
    limitations: report.limitations,
  };
}

/**
 * Deterministic offline Rule-Based Analysis fallback matching Phase 7 Section 5 structure.
 */
export function generateRuleBasedAnalysis(report) {
  const s = report.stats;
  const isChallenge = report.movementMode === 'direct-challenge';

  // A. Motion Summary
  let summary = `在「${report.envLabel}」环境及 ${report.movementModeLabel} 模式下，机器人耗时 ${report.duration.toFixed(2)} s，仿真综合评分 ${report.overallScore}/100（${report.status.en} · ${report.status.zh}）。`;
  if (report.task) {
    summary += ` 任务「${report.task.label}」判定为 ${report.task.status}（${report.task.actionSummary}）。`;
  }
  if (report.collisionEvent) {
    summary += `运动途中在 t = ${(report.collisionEvent.contactTime ?? report.collisionEvent.stopTime ?? 0).toFixed(2)} s 被 ${report.collisionEvent.obstacleName}（${report.collisionEvent.bodyPart}）阻挡并触发安全制动，目标未能到达${isChallenge ? '（符合 Direct Challenge 直行遇障测试预期）' : ''}。`;
  } else if (report.stoppedManually) {
    summary += `运动于 t = ${report.duration.toFixed(2)} s 被手动中止，机器人停在 (${report.endPos.x.toFixed(2)}, ${report.endPos.z.toFixed(2)}) m，未能抵达目标。`;
  } else if (!report.targetReached) {
    summary += `运行结束但未完整抵达目标 (${report.targetPos.x.toFixed(2)}, ${report.targetPos.z.toFixed(2)}) m，轮地贴合一致率 ${s.contactConsistencyPct.toFixed(1)}%。`;
  } else {
    summary += `成功抵达目标 (${report.targetPos.x.toFixed(2)}, ${report.targetPos.z.toFixed(2)}) m，轮地贴合一致率 ${s.contactConsistencyPct.toFixed(1)}%，最大局部地形坡度 ${s.maxSlopeDeg.toFixed(1)}°。`;
  }

  // B. Main Problems (up to 3 most important)
  const mainProblems = report.warnings.slice(0, 3).map((w) => ({
    name: w.title,
    severity: w.severity,
    evidence: `${w.peakTime !== null ? `t = ${w.peakTime.toFixed(2)} s` : '全段'} · ${w.bodyPart} · 指标: ${w.relatedMetric}`,
    explanation: w.description,
  }));

  if (mainProblems.length === 0) {
    mainProblems.push({
      name: '未检测到显著物理异常',
      severity: 'Low',
      evidence: `穿地峰值 ${(s.maxPenetrationM * 100).toFixed(2)} cm · 悬空峰值 ${(s.maxFloatGapM * 100).toFixed(2)} cm · 最大倾角 ${s.maxTiltDeg.toFixed(1)}°`,
      explanation: '轮地接触、关节行程边界与碰撞避让均在当前仿真原型阈值内保持稳定。',
    });
  }

  // C. Possible Causes (strictly hypothesis-framed based on telemetry)
  const possibleCauses = [];
  const warningCodes = new Set(report.warnings.map((w) => w.code));

  if (warningCodes.has('direct-challenge-collision') || warningCodes.has('obstacle-collision')) {
    possibleCauses.push(
      `可能原因 (Possible cause)：当前采用 ${isChallenge ? 'Direct Challenge 直行模式（关闭了 A* 绕障规划）' : '过近的安全净距'}，导致直行弧线与 ${report.collisionEvent?.obstacleName || '场景障碍物'} 包络相交。`,
    );
  }
  if (warningCodes.has('wheel-penetration') || warningCodes.has('wheel-floating')) {
    possibleCauses.push(
      `可能影响因素 (Likely contributing factor)：地形坡度/高程突变（高差 ${(s.elevSpanM * 100).toFixed(1)} cm，最大坡度 ${s.maxSlopeDeg.toFixed(1)}°）下左右腿长差动响应滞后或腿端离地补偿不足（注意：模型无踝关节补偿自由度）。`,
    );
  }
  if (warningCodes.has('joint-saturation') || warningCodes.has('joint-velocity-spike')) {
    possibleCauses.push(
      '可能原因 (Possible cause)：膝俯仰角逼近 [-51°, +6°] 行程边界或跨步/转向衔接段角速度变化偏快（最高 ' +
        `${s.maxJointRate.toFixed(0)}°/s），限制了腿部进一步伸缩吸振余量。`,
    );
  }
  if (warningCodes.has('stability-tilt') || warningCodes.has('orientation-snap')) {
    possibleCauses.push(
      `可能影响因素 (Likely contributing factor)：弯道侧倾增益与加速俯仰叠加（机身倾角峰值 ${s.maxTiltDeg.toFixed(1)}°），使几何中心投影逼近双轮支撑线边缘。`,
    );
  }
  if (warningCodes.has('steep-unwalkable')) {
    possibleCauses.push(
      `可能原因 (Possible cause)：轨迹经过局部坡度 ${s.maxSlopeDeg.toFixed(1)}° 的陡坡区域，超出规划器建议坡度阈值 (38°)。`,
    );
  }
  if (possibleCauses.length === 0) {
    possibleCauses.push(
      report.detoured
        ? `安全绕行路线长度 ${s.actualTraveledM.toFixed(2)} m（直线 ${s.directDistanceM.toFixed(2)} m），绕行附加里程主要源于安全避开 ${report.avoidedNames.join(', ') || '障碍物'}。`
        : `现有速度曲线与 ${report.envName} 地形匹配度良好；速度标准差 ${s.speedStdDev.toFixed(3)} m/s，未见急剧扰动。`,
    );
  }

  // D. Actionable Improvement Suggestions connected to detected issues
  const suggestions = [];
  const seen = new Set();
  for (const w of report.warnings) {
    if (w.recommendation && !seen.has(w.recommendation)) {
      seen.add(w.recommendation);
      suggestions.push(`[${w.severity}] ${w.recommendation}`);
    }
    if (suggestions.length >= 4) break;
  }
  if (suggestions.length === 0) {
    if (report.envId === 'flat-ground') {
      suggestions.push('当前平地基准表现优异，可切换至 Forest Trail、Natural Obstacle Course 或 Urban Sidewalk 测试复杂地形适应性。');
    } else if (report.envId === 'urban-sidewalk') {
      suggestions.push('坡道与人行道过渡平稳；尝试使用 Direct Challenge 测试路缘石或街道设施前的碰撞安全制动行为。');
    } else {
      suggestions.push('当前参数与路径规划表现良好，可将本次结果加入对比运行，与 Direct Challenge 或不同环境路线做横向对比。');
    }
  }

  return {
    source: 'rule-based',
    sourceLabel: 'Rule-Based Analysis (Offline Local) · 本地规则分析',
    summary,
    mainProblems,
    possibleCauses,
    suggestions,
    limitations: report.limitations,
  };
}

/**
 * Request structured AI Motion Evaluation analysis from backend /api/critic (only called on explicit user request).
 * Falls back cleanly to Rule-Based Analysis if no API key is configured or request fails.
 */
export async function requestAiEvaluationAnalysis(report) {
  const fallback = generateRuleBasedAnalysis(report);
  try {
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), 11000);
    const res = await fetch('./api/critic', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(report.aiPayload),
      signal: controller.signal,
    });
    clearTimeout(timer);

    if (res.ok) {
      const data = await res.json();
      if (data?.available && data?.analysis) {
        const a = data.analysis;
        return {
          source: 'ai-generated',
          sourceLabel: `AI-Generated Analysis · Gemini (${data.model || 'gemini-4-hydrogen'})`,
          summary: a.summary || fallback.summary,
          mainProblems:
            Array.isArray(a.mainProblems) && a.mainProblems.length > 0
              ? a.mainProblems.slice(0, 3)
              : fallback.mainProblems,
          possibleCauses:
            Array.isArray(a.possibleCauses) && a.possibleCauses.length > 0
              ? a.possibleCauses
              : fallback.possibleCauses,
          suggestions:
            Array.isArray(a.suggestions) && a.suggestions.length > 0
              ? a.suggestions
              : Array.isArray(a.recommendations) && a.recommendations.length > 0
                ? a.recommendations
                : fallback.suggestions,
          limitations:
            Array.isArray(a.uncertainties) && a.uncertainties.length > 0
              ? a.uncertainties
              : report.limitations,
        };
      }
      return {
        ...fallback,
        notice: data?.reason === 'no_api_key'
          ? '未配置服务端 GEMINI_API_KEY，已使用本地规则分析（所有评估指标仍为真实仿真计算）。'
          : '外部 AI 服务暂不可用，已自动回退为本地规则分析。',
      };
    }
  } catch {
    // Graceful offline / static fallback
  }

  return {
    ...fallback,
    notice: '当前处于离线或无 AI 接口环境，已使用本地规则分析。',
  };
}

/**
 * Compare two recorded evaluation runs side by side with strict task-condition comparability checks.
 */
export function compareMotionRuns(runA, runB) {
  if (!runA || !runB) return null;

  const sameEnv = runA.envId === runB.envId;
  const sameTask = (runA.taskId || 'free') === (runB.taskId || 'free');
  const sameMode = runA.movementMode === runB.movementMode;
  const bothReached = runA.targetReached === runB.targetReached;
  const targetDeltaM = Math.hypot((runA.targetPos?.x || 0) - (runB.targetPos?.x || 0), (runA.targetPos?.z || 0) - (runB.targetPos?.z || 0));
  const sameTargetBand = targetDeltaM <= 0.25;

  const caveats = [];
  if (!sameTask) {
    caveats.push(`测试任务不同（${runA.taskLabel || runA.taskId || 'Free'} vs ${runB.taskLabel || runB.taskId || 'Free'}）：不同任务的动作约束与目标条件不同，对比仅作参照。`);
  }
  if (!sameEnv) {
    caveats.push(`环境不同（${runA.envName} vs ${runB.envName}）：不同地形复杂度下，高分平地运行不能直接视为优于高难度障碍或斜坡测试。`);
  }
  if (!sameMode) {
    caveats.push(`导航模式不同（${runA.movementMode} vs ${runB.movementMode}）：Direct Challenge 可能为故意测试碰撞中止，不能仅凭达标率判定优劣。`);
  }
  if (!bothReached) {
    caveats.push('目标完成状态不一致（一侧到达目标、另一侧中止/失败），路径效率与总分对比仅作条件参考。');
  } else if (!sameTargetBand && sameEnv) {
    caveats.push(`两次运行的目标坐标不同（(${runA.targetPos?.x?.toFixed(2) ?? '0.00'}, ${runA.targetPos?.z?.toFixed(2) ?? '0.00'}) vs (${runB.targetPos?.x?.toFixed(2) ?? '0.00'}, ${runB.targetPos?.z?.toFixed(2) ?? '0.00'}) m），耗时与里程差异反映航程不同。`);
  }

  const rows = [
    {
      key: 'overallScore',
      label: 'Overall Score · 综合评分',
      valA: runA.overallScore,
      valB: runB.overallScore,
      textA: `${runA.overallScore}/100`,
      textB: `${runB.overallScore}/100`,
      higherIsBetter: true,
      unit: 'pts',
    },
    ...EVAL_CATEGORIES.map((c) => ({
      key: c.key,
      label: `${c.en} · ${c.zh}`,
      valA: runA.categoryScores[c.key] ?? 0,
      valB: runB.categoryScores[c.key] ?? 0,
      textA: `${runA.categoryScores[c.key] ?? 0}/100`,
      textB: `${runB.categoryScores[c.key] ?? 0}/100`,
      higherIsBetter: true,
      unit: 'pts',
    })),
    {
      key: 'collisionCount',
      label: 'Collision Count · 碰撞次数',
      valA: runA.collisionCount,
      valB: runB.collisionCount,
      textA: String(runA.collisionCount),
      textB: String(runB.collisionCount),
      higherIsBetter: false,
      unit: 'events',
    },
    {
      key: 'duration',
      label: 'Movement Duration · 耗时',
      valA: runA.duration,
      valB: runB.duration,
      textA: `${runA.duration.toFixed(2)} s`,
      textB: `${runB.duration.toFixed(2)} s`,
      higherIsBetter: false,
      unit: 's',
      informational: !sameTargetBand || !bothReached,
    },
    {
      key: 'pathEfficiencyPct',
      label: 'Path Efficiency · 路径效率',
      valA: runA.pathEfficiencyPct,
      valB: runB.pathEfficiencyPct,
      textA: runA.pathEfficiencyPct !== null ? `${runA.pathEfficiencyPct.toFixed(1)}%` : 'N/A (未达标)',
      textB: runB.pathEfficiencyPct !== null ? `${runB.pathEfficiencyPct.toFixed(1)}%` : 'N/A (未达标)',
      higherIsBetter: true,
      unit: '%',
      informational: !bothReached,
    },
  ];

  const improved = [];
  const regressed = [];
  const differences = [];

  for (const r of rows) {
    if (r.valA === null || r.valB === null) {
      r.deltaText = '不可直接对比';
      r.trend = 'neutral';
      continue;
    }
    const diff = r.valB - r.valA; // Run B relative to Run A
    const absDiff = Math.abs(diff);
    const sign = diff > 0 ? '+' : '';
    const formatted = r.unit === 'pts' || r.unit === 'events' ? `${sign}${Math.round(diff)}` : `${sign}${diff.toFixed(2)} ${r.unit}`;
    r.deltaText = absDiff < 0.01 ? '0 (持平)' : formatted;

    if (r.informational || absDiff < 0.01) {
      r.trend = 'neutral';
    } else {
      const better = r.higherIsBetter ? diff > 0 : diff < 0;
      r.trend = better ? 'improved' : 'regressed';
      if (r.key !== 'overallScore') {
        if (better) improved.push(`${r.label} (${formatted})`);
        else regressed.push(`${r.label} (${formatted})`);
      }
    }

    if (absDiff >= 0.01) {
      const weight = r.unit === 'pts' ? absDiff : r.unit === 'events' ? absDiff * 20 : absDiff * 4;
      differences.push({ label: r.label, deltaText: formatted, weight, trend: r.trend });
    }
  }

  differences.sort((a, b) => b.weight - a.weight);

  let winnerLabel = '平局 / 指标接近';
  if (!sameEnv || !sameTask || !sameMode) {
    winnerLabel = `测试条件不同（环境/任务/模式不一致，不可直接按总分判定优劣）；分差 Run B vs Run A: ${runB.overallScore - runA.overallScore >= 0 ? '+' : ''}${runB.overallScore - runA.overallScore} 分`;
  } else if (runB.targetReached !== runA.targetReached) {
    winnerLabel = runB.targetReached
      ? `${runB.label} 表现更优（成功抵达目标，Run A 未完成/中止）`
      : `${runA.label} 表现更优（成功抵达目标，Run B 未完成/中止）`;
  } else if (Math.abs(runB.overallScore - runA.overallScore) >= 2) {
    winnerLabel =
      runB.overallScore > runA.overallScore
        ? `${runB.label} 表现更优（+${runB.overallScore - runA.overallScore} 分）`
        : `${runA.label} 表现更优（+${runA.overallScore - runB.overallScore} 分）`;
  }

  return {
    runA,
    runB,
    comparable: sameEnv && sameTask && sameMode && bothReached,
    caveats,
    winnerLabel,
    rows,
    improved,
    regressed,
    topDifferences: differences.slice(0, 4),
  };
}
