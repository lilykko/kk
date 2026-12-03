import * as T from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

import { makeArc, makeEnvironmentMotion, makeRig } from './motion.js';
import { ENVIRONMENTS, EnvironmentManager } from './environment.js';
import {
  checkSweptCollisionWindow,
  detectFirstTrajectoryCollision,
  inspectFrameState,
} from './critic.js';
import {
  EVAL_CATEGORIES,
  compareMotionRuns,
  evaluateMotionRun,
  generateRuleBasedAnalysis,
  requestAiEvaluationAnalysis,
} from './evaluation.js';
import { pointToObstacleDistance2D } from './environments/core/colliders.js';
import {
  ROBOT_CAPABILITIES,
  LOCOMOTION_TASKS,
  getTaskById,
  evaluateTaskFeasibility,
  verifyTaskCompletion,
} from './tasks.js';

const $ = (id) => document.getElementById(id);
const host = $('scene'), status = $('status');
const DEFAULT_LIMIT = 1.35;
const getPlayableLimit = () => envManager?.playableLimit ?? DEFAULT_LIMIT;
const zero = () => ({x:0,z:0,yaw:0,left:0,right:0});
const clamp = (v,a,b) => Math.min(b, Math.max(a,v));
const angle = (v) => Math.atan2(Math.sin(v),Math.cos(v));
const deg = (v) => (v*180/Math.PI).toFixed(0)+'°';
const position = (x,z) => '('+x.toFixed(2)+', '+z.toFixed(2)+') m';

const SEVERITY_COLORS = {
  Critical: 0xdc2626,
  High: 0xea580c,
  Medium: 0xca8a04,
  Moderate: 0xca8a04,
  Low: 0x125ac5,
};

let scene,camera,renderer,controls,robot,posture,poseRig,marker,route,cancelledRoute,collisionMarker;
let basePlane,gridHelper,originRing,envManager,obstacleVisuals,waypointGroup;
let hemiLight,keyLight,fillLight,isSoftwareGl=false;
let issueVisualGroup, partHighlightMesh = null;
let clickFeedbackRing = null, clickFeedbackTimer = 0, statusResetTimer = 0, rejectFeedbackUntil = 0;
let pose=zero(), motion=null, playing=false, elapsed=0, previous=0, frame=0;
let switchingEnv = false;
let movementMode = 'safe-navigation';
let runState = 'loading';
let isReplaying = false;
let motionAttemptCounter = 0;
let activeCollisionEvent = null;
let currentReport = null, currentAnalysis = null, selectedIssueId = null, analyzing = false;
let liveMonitorEnabled = false, lastLiveCheckAt = 0;
let recordedTelemetryFrames = [], lastTelemetryRecordAt = -1;
let evalHistory = [], runCounter = 0, activeHistoryRunId = null;
let selectedRunAId = '', selectedRunBId = '';
let activeTaskId = 'free', activeFeasibility = null, activeTaskResult = null;
let lastMotionTaskId = 'free';

const DIRECT_TASK_CATEGORIES = new Set([
  'step-up',
  'step-down',
  'step-sequence',
  'crouch-pass',
  'ramp-descent',
  'infeasible-step',
  'infeasible-overhead',
]);

function setRunStatus(nextState, label){
  runState = nextState || 'ready';
  if (status && typeof label === 'string') {
    status.textContent = label;
  }
  const badge = $('status-badge');
  if (badge) {
    badge.className = `badge state-${runState}`;
  }
}

function syncRunControlButtons(){
  const playBtn = $('play');
  const stopBtn = $('stop-run');
  const timeInput = $('time');
  const evalBtn = $('analyze-motion');
  const runTaskBtn = $('run-task');

  const canPlayOrScrub = !!motion && !(motion.cancelled && (motion.duration ?? 0) <= 0.02);
  if (playBtn) {
    playBtn.disabled = !canPlayOrScrub;
    if (!canPlayOrScrub) {
      playBtn.textContent = '播放';
      playBtn.title = '请先运行任务或点击地面设定目标';
    } else if (playing) {
      playBtn.textContent = '暂停';
      playBtn.title = '暂停当前播放';
    } else if (runState === 'paused' || (elapsed > 0.01 && elapsed < motion.duration - 0.005 && !motion.stoppedManually && !motion.cancelled)) {
      playBtn.textContent = '继续';
      playBtn.title = '从当前暂停时间继续运行';
    } else if (elapsed >= motion.duration - 0.005 || motion.stoppedManually || motion.cancelled) {
      playBtn.textContent = '重播';
      playBtn.title = '按原始条件重播已记录的运动轨迹';
    } else {
      playBtn.textContent = '播放';
      playBtn.title = '播放当前轨迹';
    }
  }

  const canStop = !!motion && !motion.stoppedManually && !motion.cancelled && (playing || runState === 'paused');
  if (stopBtn) {
    stopBtn.disabled = !canStop;
    stopBtn.title = canStop ? '手动中止当前未完成的运动尝试' : '仅在运行或暂停中可手动中止';
  }

  if (timeInput) {
    timeInput.disabled = !canPlayOrScrub;
  }

  if (evalBtn) {
    evalBtn.disabled = !motion || analyzing;
    evalBtn.title = !motion
      ? '请先生成或运行一段运动后再评估'
      : motion.evaluatedRunId
        ? '当前运动已评估，点击可定位查看评估结果'
        : '对当前运行进行运动学与安全评估';
  }

  if (runTaskBtn) {
    const disabled = !robot || switchingEnv || activeTaskId === 'free';
    runTaskBtn.disabled = disabled;
    runTaskBtn.title = activeTaskId === 'free'
      ? '自由探索模式下请直接点击地面或输入坐标并点击「生成并播放」'
      : '复位到该预设场景起点并执行任务';
  }
}

function clearActiveMotionState({ keepRobotPose = true } = {}){
  stop();
  isReplaying = false;
  motion = null;
  elapsed = 0;
  recordedTelemetryFrames = [];
  lastTelemetryRecordAt = -1;
  activeTaskResult = null;
  clearCollisionState({ keepRobotPose });
  if (route) route.visible = false;
  if (cancelledRoute) cancelledRoute.visible = false;
  if (marker) marker.visible = false;
  clearWaypoints();
  resetCriticPanel();
  syncRunControlButtons();
}

const floor=new T.Plane(new T.Vector3(0,1,0),0);
const ray=new T.Raycaster();
const UP_VEC=new T.Vector3(0,1,0);
const TMP_NORMAL=new T.Vector3();

function thumbSvg(kind){
  switch(kind){
    case 'flat':
      return '<svg class="env-thumb" viewBox="0 0 34 24" aria-hidden="true"><rect width="34" height="24" fill="#dce5eb"/><path d="M0 16h34v8H0z" fill="#b9c6d1"/><path d="M4 18h26M8 21h18" stroke="#7f93a3" stroke-width="1"/></svg>';
    case 'hill':
      return '<svg class="env-thumb" viewBox="0 0 34 24" aria-hidden="true"><rect width="34" height="24" fill="#d9e4df"/><path d="M0 18Q8 10 17 15t17-4v13H0z" fill="#6d9170"/><path d="M0 20Q10 15 20 18t14-3v9H0z" fill="#527455"/></svg>';
    case 'park':
      return '<svg class="env-thumb" viewBox="0 0 34 24" aria-hidden="true"><rect width="34" height="24" fill="#dce7df"/><rect y="16" width="34" height="8" fill="#719c6b"/><rect x="6" y="13" width="6" height="4" fill="#909aa3"/><rect x="14" y="12" width="6" height="5" fill="#7a848d"/><rect x="23" y="10" width="6" height="7" fill="#9d6d48"/></svg>';
    case 'beach':
      return '<svg class="env-thumb" viewBox="0 0 34 24" aria-hidden="true"><rect width="34" height="24" fill="#dce9ef"/><path d="M0 15q8-3 17 0t17 0v9H0z" fill="#dfc99a"/><circle cx="26" cy="14" r="3" fill="#8b8378"/></svg>';
    case 'sidewalk':
      return '<svg class="env-thumb" viewBox="0 0 34 24" aria-hidden="true"><rect width="34" height="24" fill="#dfe4e8"/><rect y="16" width="34" height="8" fill="#b4bcc2"/><rect x="2" y="13" width="5" height="5" fill="#7e8891"/><rect x="27" y="13" width="5" height="5" fill="#7e8891"/><rect x="12" y="14" width="10" height="3" fill="#8f9aa3"/></svg>';
    default:
      return '';
  }
}

function buildEnvironmentSelector(){
  const list = $('env-list');
  if (!list) return;
  list.innerHTML = '';
  for (const env of ENVIRONMENTS) {
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = 'env-btn' + (env.id === 'flat-ground' ? ' active' : '');
    btn.dataset.envId = env.id;
    btn.setAttribute('role', 'radio');
    btn.setAttribute('aria-checked', env.id === 'flat-ground' ? 'true' : 'false');
    btn.innerHTML = `${thumbSvg(env.icon)}<span class="env-text"><span class="env-name">${env.en}</span><span class="env-sub">${env.zh} · ${env.modeZh}</span></span>`;
    btn.addEventListener('click', () => selectEnvironment(env.id));
    list.appendChild(btn);
  }
}

function setSelectorActive(envId, disabled){
  const list = $('env-list');
  if (!list) return;
  for (const btn of list.querySelectorAll('.env-btn')) {
    const active = btn.dataset.envId === envId;
    btn.classList.toggle('active', active);
    btn.setAttribute('aria-checked', active ? 'true' : 'false');
    btn.disabled = !!disabled;
  }
}

function clearObstacleVisuals(){
  if (!obstacleVisuals) return;
  while (obstacleVisuals.children.length) {
    const child = obstacleVisuals.children[0];
    obstacleVisuals.remove(child);
    if (child.geometry) child.geometry.dispose();
    if (child.material) child.material.dispose();
  }
}

function rebuildObstacleVisuals(){
  clearObstacleVisuals();
  if (!envManager || !envManager.obstacles.length) return;
  for (const obs of envManager.obstacles) {
    const col = obs.collider;
    let baseGeom = null;
    let pos = obs.center.clone();
    let rotY = 0;
    let quat = null;

    if (col?.type === 'cylinder') {
      const h = Math.max(0.08, col.maxY - col.minY);
      baseGeom = new T.CylinderGeometry(col.radius + 0.01, col.radius + 0.01, h, 14);
      pos.set(col.x, (col.minY + col.maxY) * 0.5, col.z);
    } else if (col?.type === 'sphere') {
      baseGeom = new T.SphereGeometry(col.radius + 0.01, 12, 8);
      pos.set(col.x, col.y, col.z);
    } else if (col?.type === 'capsule') {
      const a = new T.Vector3(col.ax, col.ay, col.az);
      const b = new T.Vector3(col.bx, col.by, col.bz);
      const dir = b.clone().sub(a);
      const len = Math.max(0.04, dir.length());
      baseGeom = new T.CapsuleGeometry(col.radius + 0.01, len, 4, 10);
      pos.copy(a).add(b).multiplyScalar(0.5);
      quat = new T.Quaternion().setFromUnitVectors(UP_VEC, dir.normalize());
    } else if (col?.type === 'obb') {
      baseGeom = new T.BoxGeometry(col.hx * 2 + 0.02, Math.max(0.04, col.hy * 2 + 0.02), col.hz * 2 + 0.02);
      pos.set(col.x, col.y, col.z);
      rotY = col.ry || 0;
    } else {
      baseGeom = new T.BoxGeometry(
        Math.max(0.04, obs.size.x + 0.02),
        Math.max(0.04, obs.size.y + 0.02),
        Math.max(0.04, obs.size.z + 0.02),
      );
    }

    const edges = new T.EdgesGeometry(baseGeom);
    baseGeom.dispose();
    const mat = new T.LineBasicMaterial({
      color: obs.steppable ? 0x2563eb : 0xd97706,
      transparent: true,
      opacity: 0.25,
      depthWrite: false,
    });
    const wire = new T.LineSegments(edges, mat);
    wire.position.copy(pos);
    if (quat) wire.quaternion.copy(quat);
    else if (rotY) wire.rotation.y = rotY;
    wire.userData.obstacleName = obs.name;
    wire.userData.steppable = obs.steppable;
    wire.visible = false;
    obstacleVisuals.add(wire);
  }
}

function updateObstacleVisuals(robotX, robotZ){
  if (!obstacleVisuals) return;
  const avoided = new Set(motion?.avoidedNames || []);
  const activeWarnings = currentReport?.warnings || currentReport?.issues || [];
  const selectedIssue = activeWarnings.find((it) => it.id === selectedIssueId) || null;
  const collidedName = activeCollisionEvent?.obstacleName || motion?.collisionEvent?.obstacleName || null;
  for (const wire of obstacleVisuals.children) {
    const name = wire.userData.obstacleName;
    const obs = envManager?.obstacles.find((o) => o.name === name);
    if (!obs) continue;
    const dist = pointToObstacleDistance2D(robotX, robotZ, obs);
    const isAvoided = avoided.has(name);
    const isIssueTarget = selectedIssue?.targetName === name;
    const isCollided = collidedName === name;
    const isNear = dist < 0.48;
    wire.visible = isCollided || isIssueTarget || isAvoided || isNear;
    if (isCollided) {
      wire.material.color.setHex(0xdc2626);
      wire.material.opacity = 1.0;
    } else if (isIssueTarget) {
      wire.material.color.setHex(SEVERITY_COLORS[selectedIssue.severity] ?? 0xdc2626);
      wire.material.opacity = 1.0;
    } else if (isAvoided) {
      wire.material.color.setHex(0xdc2626);
      wire.material.opacity = 0.9;
    } else if (isNear) {
      wire.material.color.setHex(obs.steppable ? 0x125ac5 : 0xd97706);
      wire.material.opacity = 0.72;
    }
  }
}

function setTargetMarkerColor(hex){
  if (!marker) return;
  for (const child of marker.children) {
    if (child.material?.color) child.material.color.setHex(hex);
  }
}

function renderCollisionEventBanner(event){
  const box = $('collision-event-box');
  if (!box) return;
  box.innerHTML = '';
  if (!event) {
    box.hidden = true;
    return;
  }
  box.hidden = false;
  const title = document.createElement('strong');
  title.textContent = 'Collision Detected · 碰撞中止';
  const lines = [
    `Mode: ${event.mode}`,
    `Obstacle: ${event.obstacleName} (${event.bodyPart})`,
    `Target: (${event.target.x.toFixed(2)}, ${event.target.z.toFixed(2)}) m`,
    `Stop Pos: (${event.stopPosition.x.toFixed(2)}, ${event.stopPosition.z.toFixed(2)}) m`,
    `Contact: (${event.collisionPoint.x.toFixed(2)}, ${event.collisionPoint.y.toFixed(2)}, ${event.collisionPoint.z.toFixed(2)}) m`,
    `Status: Target not reached · 剩余轨迹已取消`,
  ];
  box.appendChild(title);
  for (const text of lines) {
    const row = document.createElement('div');
    row.textContent = text;
    box.appendChild(row);
  }
  const actions = document.createElement('div');
  actions.className = 'recovery-actions';
  if (movementMode === 'direct-challenge') {
    const safeBtn = document.createElement('button');
    safeBtn.type = 'button';
    safeBtn.textContent = '切换 Safe Navigation 重试';
    safeBtn.addEventListener('click', () => {
      const retryTaskId = activeTaskId !== 'free' ? activeTaskId : null;
      const retryTarget = event.target ? { x: event.target.x, z: event.target.z } : null;
      const retryStart = motion?.startPos ? { ...motion.startPos } : null;
      setMovementMode('safe-navigation');
      if (retryTaskId) {
        runSelectedTask(retryTaskId);
      } else if (retryTarget) {
        if (retryStart) {
          pose = { x: retryStart.x, z: retryStart.z, yaw: 0, left: 0, right: 0 };
        }
        plan(retryTarget.x, retryTarget.z);
      }
    });
    actions.appendChild(safeBtn);
  }
  const resetBtn = document.createElement('button');
  resetBtn.type = 'button';
  resetBtn.textContent = '复位原点并重新选点';
  resetBtn.addEventListener('click', () => reset({ keepTask: activeTaskId !== 'free' }));
  actions.appendChild(resetBtn);
  box.appendChild(actions);
}

function clearCollisionState({ keepRobotPose = true } = {}){
  activeCollisionEvent = null;
  if (collisionMarker) collisionMarker.visible = false;
  if (cancelledRoute) cancelledRoute.visible = false;
  setTargetMarkerColor(0x175fc6);
  renderCollisionEventBanner(null);
  if (keepRobotPose) {
    updateObstacleVisuals(pose.x, pose.z);
  }
}

function setMovementMode(nextMode){
  const targetMode = nextMode === 'direct-challenge' ? 'direct-challenge' : 'safe-navigation';
  const changed = movementMode !== targetMode;
  movementMode = targetMode;
  const isChallenge = movementMode === 'direct-challenge';
  for (const btn of document.querySelectorAll('.nav-mode-btn')) {
    const active = btn.dataset.navMode === movementMode;
    btn.classList.toggle('active', active);
    btn.setAttribute('aria-checked', active ? 'true' : 'false');
  }
  if ($('nav-mode-hint')) {
    $('nav-mode-hint').textContent = isChallenge
      ? 'Direct Challenge：直行前往目标，不自动绕障，碰撞时立即中止。'
      : 'Safe Navigation：自动规划绕障路线前往目标。';
    $('nav-mode-hint').classList.toggle('challenge', isChallenge);
  }
  if ($('nav-mode-val')) {
    $('nav-mode-val').textContent = isChallenge ? 'Direct Challenge' : 'Safe Navigation';
  }
  const meta = envManager?.currentMeta || ENVIRONMENTS[0];
  if ($('hud-mode')) {
    $('hud-mode').textContent = isChallenge ? `${meta.modeZh} · 直接挑战` : meta.modeZh;
    $('hud-mode').classList.toggle('challenge', isChallenge);
  }
  if (changed && motion) {
    clearActiveMotionState({ keepRobotPose: true });
    if (activeTaskId !== 'free') {
      const task = getTaskById(activeTaskId);
      activeFeasibility = evaluateTaskFeasibility({ task, envManager, movementMode });
    }
    const modeTitle = isChallenge ? 'Direct Challenge' : 'Safe Navigation';
    const nextStateKey = activeFeasibility && !activeFeasibility.feasible && !isChallenge ? 'infeasible' : 'ready';
    update(pose, 0, 0, `已切换至 ${modeTitle}，请运行或重新选点`, nextStateKey);
    return;
  }
  if (renderer && scene && camera) render();
  if (activeTaskId !== 'free') {
    const task = getTaskById(activeTaskId);
    activeFeasibility = evaluateTaskFeasibility({ task, envManager, movementMode });
    if (!motion || motion.taskId !== activeTaskId) {
      activeTaskResult = null;
      renderTaskPanel(pose);
    }
  }
  syncRunControlButtons();
}

function buildTaskSelector(){
  const sel = $('task-select');
  if (!sel) return;
  sel.innerHTML = '';
  for (const t of LOCOMOTION_TASKS) {
    const opt = document.createElement('option');
    opt.value = t.id;
    opt.textContent = `${t.code} · ${t.en} (${t.zh})`;
    sel.appendChild(opt);
  }
  sel.value = activeTaskId;
}

function renderTaskPanel(p = pose){
  const task = getTaskById(activeTaskId);
  const pill = $('task-status');
  const actionEl = $('task-action');
  const detailEl = $('task-detail');
  if (!pill || !detailEl) return;

  const crouchVal = p?.crouch || 0;
  const topCm = ((ROBOT_CAPABILITIES.standingTopHeightM - crouchVal) * 100).toFixed(1);
  const liveAction = activeCollisionEvent
    ? 'Blocked / Stopped'
    : p?.actionState || (playing ? 'Walking' : motion && elapsed >= motion.duration ? 'Standing' : 'Standing');
  if (actionEl) actionEl.textContent = `${liveAction} · ${topCm} cm`;

  if (activeTaskResult) {
    const st = activeTaskResult.status;
    pill.textContent = st;
    pill.className =
      st === 'Completed'
        ? 'task-pill completed'
        : st === 'Not Feasible for Current Robot'
          ? 'task-pill infeasible'
          : st === 'Stopped'
            ? 'task-pill stopped'
            : st === 'Failed'
              ? 'task-pill failed'
              : 'task-pill ready';
    detailEl.textContent = activeTaskResult.details || task.description;
    return;
  }

  if (playing && motion && activeTaskId !== 'free') {
    pill.textContent = 'Executing';
    pill.className = 'task-pill active';
    detailEl.textContent = `${task.code}: ${task.description}`;
    return;
  }

  if (activeFeasibility && !activeFeasibility.feasible) {
    pill.textContent = 'Not Feasible for Current Robot';
    pill.className = 'task-pill infeasible';
    detailEl.textContent = activeFeasibility.reason;
    return;
  }

  pill.textContent = activeFeasibility?.status || 'Ready';
  pill.className = 'task-pill ready';
  detailEl.textContent = activeFeasibility?.reason || task.description;
}

function computeTaskVerification(){
  const task = getTaskById(lastMotionTaskId || activeTaskId);
  const feas = activeFeasibility || evaluateTaskFeasibility({ task, envManager, movementMode });
  if (!motion || !robot || !posture || !poseRig) {
    return verifyTaskCompletion({
      task,
      feasibility: feas,
      motion: null,
      frames: [],
      collisionEvent: activeCollisionEvent,
      movementMode,
    });
  }

  const savedPos = robot.position.clone();
  const savedRot = robot.rotation.y;
  const envId = envManager?.currentMeta?.id || 'flat-ground';
  const includeSteppable =
    envId === 'urban-sidewalk' || envId === 'obstacle-park' || envId === 'flat-ground';
  const joints = {
    rollL: robot.getObjectByName('L_Hip_roll'),
    hipL: robot.getObjectByName('L_Hip_pitch'),
    kneeL: robot.getObjectByName('L_Knee_pitch'),
    wheelL: robot.getObjectByName('L_Wheel_spin'),
    rollR: robot.getObjectByName('R_Hip_roll'),
    hipR: robot.getObjectByName('R_Hip_pitch'),
    kneeR: robot.getObjectByName('R_Knee_pitch'),
    wheelR: robot.getObjectByName('R_Wheel_spin'),
  };
  const dur = Math.max(0.02, motion.duration || 0.02);
  const count = clamp(Math.round(dur * 16), 20, 64);
  const frames = [];
  try {
    for (let i = 0; i < count; i++) {
      const t = (i / (count - 1)) * dur;
      const p = motion.sample(t);
      const terrain = envManager
        ? envManager.sampleTerrain(p.x, p.z, { includeSteppable })
        : { height: 0 };
      const bodyY = typeof p.groundY === 'number' ? p.groundY : terrain.height;
      robot.position.set(p.x, bodyY, p.z);
      robot.rotation.y = p.yaw;
      poseRig(posture, p);
      frames.push(inspectFrameState({ pose: p, time: t, robot, posture, joints, envManager, envId }));
    }
  } finally {
    robot.position.copy(savedPos);
    robot.rotation.y = savedRot;
    robot.updateMatrixWorld(true);
  }

  return verifyTaskCompletion({
    task,
    feasibility: feas,
    motion,
    frames,
    collisionEvent: activeCollisionEvent || motion.collisionEvent || null,
    movementMode,
  });
}

function clearWaypoints(){
  if (!waypointGroup) return;
  while (waypointGroup.children.length) {
    const c = waypointGroup.children[0];
    waypointGroup.remove(c);
    if (c.geometry) c.geometry.dispose();
    if (c.material) c.material.dispose();
  }
}

function clearPartHighlight(){
  if (partHighlightMesh) {
    if (partHighlightMesh.parent) partHighlightMesh.parent.remove(partHighlightMesh);
    if (partHighlightMesh.geometry) partHighlightMesh.geometry.dispose();
    if (partHighlightMesh.material) partHighlightMesh.material.dispose();
    partHighlightMesh = null;
  }
}

function clearIssueVisuals(){
  selectedIssueId = null;
  clearPartHighlight();
  if (issueVisualGroup) {
    while (issueVisualGroup.children.length) {
      const c = issueVisualGroup.children[0];
      issueVisualGroup.remove(c);
      if (c.geometry) c.geometry.dispose();
      if (c.material) c.material.dispose();
    }
    issueVisualGroup.visible = false;
  }
  if ($('clear-issue')) $('clear-issue').hidden = true;
  for (const el of document.querySelectorAll('.issue-card.active, .t-marker.active')) {
    el.classList.remove('active');
  }
}

function highlightRobotBodyPart(bodyPart, colorHex){
  clearPartHighlight();
  if (!robot || !bodyPart) return;
  let targetNode = null;
  let boxSize = [0.16, 0.21, 0.21];
  let offset = [0, 0.08, 0];

  if (bodyPart === 'Left Wheel') {
    targetNode = robot.getObjectByName('L_Wheel_spin');
    boxSize = [0.05, 0.115, 0.115];
    offset = [0, 0, 0];
  } else if (bodyPart === 'Right Wheel') {
    targetNode = robot.getObjectByName('R_Wheel_spin');
    boxSize = [0.05, 0.115, 0.115];
    offset = [0, 0, 0];
  } else if (bodyPart === 'Left Leg') {
    targetNode = robot.getObjectByName('L_Knee_pitch');
    boxSize = [0.075, 0.14, 0.075];
    offset = [0, -0.02, 0];
  } else if (bodyPart === 'Right Leg') {
    targetNode = robot.getObjectByName('R_Knee_pitch');
    boxSize = [0.075, 0.14, 0.075];
    offset = [0, -0.02, 0];
  } else {
    targetNode = posture;
    boxSize = [0.17, 0.22, 0.22];
    offset = [0, 0.08, 0];
  }

  if (!targetNode) return;
  const geom = new T.BoxGeometry(boxSize[0], boxSize[1], boxSize[2]);
  const edges = new T.EdgesGeometry(geom);
  geom.dispose();
  partHighlightMesh = new T.LineSegments(
    edges,
    new T.LineBasicMaterial({ color: colorHex, depthTest: false, transparent: true, opacity: 0.95 }),
  );
  partHighlightMesh.position.set(offset[0], offset[1], offset[2]);
  partHighlightMesh.renderOrder = 20;
  targetNode.add(partHighlightMesh);
}

function showTimelineHighlight(markerItem){
  if (!markerItem) return;
  clearIssueVisuals();
  selectedIssueId = markerItem.id;
  if ($('clear-issue')) $('clear-issue').hidden = false;

  if (motion && !activeHistoryRunId && typeof markerItem.time === 'number') {
    stop();
    isReplaying = false;
    elapsed = clamp(markerItem.time, 0, motion.duration);
    sample(elapsed);
    syncRunControlButtons();
  }

  const kindColors = {
    collision: 0xdc2626,
    instability: 0xea580c,
    'ground-anomaly': 0xca8a04,
    'terrain-transition': 0x125ac5,
    'target-completion': 0x16a34a,
  };
  const colorHex = kindColors[markerItem.kind] ?? SEVERITY_COLORS[markerItem.severity] ?? 0x125ac5;
  highlightRobotBodyPart(markerItem.bodyPart || 'Torso', colorHex);

  if (issueVisualGroup && markerItem.position) {
    const ring = new T.Mesh(
      new T.RingGeometry(0.055, 0.074, 32),
      new T.MeshBasicMaterial({ color: colorHex, side: T.DoubleSide, depthWrite: false }),
    );
    ring.rotation.x = -Math.PI / 2;
    ring.position.set(markerItem.position.x, markerItem.position.y + 0.008, markerItem.position.z);

    const stem = new T.Line(
      new T.BufferGeometry().setFromPoints([
        new T.Vector3(markerItem.position.x, markerItem.position.y + 0.008, markerItem.position.z),
        new T.Vector3(markerItem.position.x, markerItem.position.y + 0.24, markerItem.position.z),
      ]),
      new T.LineBasicMaterial({ color: colorHex }),
    );
    const tip = new T.Mesh(
      new T.SphereGeometry(0.018, 12, 10),
      new T.MeshBasicMaterial({ color: colorHex }),
    );
    tip.position.set(markerItem.position.x, markerItem.position.y + 0.24, markerItem.position.z);
    issueVisualGroup.add(ring, stem, tip);
    issueVisualGroup.visible = true;
  }

  for (const el of document.querySelectorAll(`[data-issue-id="${markerItem.id}"]`)) {
    el.classList.add('active');
    if (el.classList.contains('issue-card')) {
      el.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
    }
  }
  updateObstacleVisuals(pose.x, pose.z);
  render();
}

function selectIssue(issue){
  if (!issue) return;
  showTimelineHighlight({
    id: issue.id,
    kind: issue.markerKind || 'ground-anomaly',
    severity: issue.severity,
    time: issue.peakTime ?? issue.time,
    position: issue.position,
    bodyPart: issue.bodyPart,
  });
}

function setActiveEvalTab(tabName){
  const next = tabName === 'history' || tabName === 'compare' ? tabName : 'evaluation';
  for (const btn of document.querySelectorAll('.eval-tab')) {
    const isMatch = btn.dataset.evalTab === next;
    btn.classList.toggle('active', isMatch);
    btn.setAttribute('aria-selected', isMatch ? 'true' : 'false');
  }
  if ($('eval-pane-evaluation')) $('eval-pane-evaluation').hidden = next !== 'evaluation';
  if ($('eval-pane-history')) $('eval-pane-history').hidden = next !== 'history';
  if ($('eval-pane-compare')) $('eval-pane-compare').hidden = next !== 'compare';
}

function resetCriticPanel(){
  currentReport = null;
  currentAnalysis = null;
  activeHistoryRunId = null;
  clearIssueVisuals();
  if ($('timeline-markers')) $('timeline-markers').innerHTML = '';
  if ($('critic-score')) $('critic-score').textContent = '—';
  if ($('critic-status')) {
    $('critic-status').textContent = '等待评估运动序列';
    $('critic-status').className = 'status-tag';
  }
  if ($('critic-meta')) $('critic-meta').textContent = '请先执行一段运动并点击「Evaluate Motion · 评估运动」';
  if ($('critic-env')) $('critic-env').textContent = envManager?.currentMeta ? `${envManager.currentMeta.en} · ${envManager.currentMeta.zh}` : '—';
  if ($('critic-duration')) $('critic-duration').textContent = '—';
  if ($('critic-issue-count')) $('critic-issue-count').textContent = '—';
  if ($('eval-telemetry-source')) $('eval-telemetry-source').textContent = '本地运动学与启发式仿真评估';
  if ($('eval-safety-box')) {
    $('eval-safety-box').hidden = true;
    $('eval-safety-box').innerHTML = '';
  }
  if ($('eval-critical-banner')) {
    $('eval-critical-banner').hidden = true;
    $('eval-critical-banner').innerHTML = '';
  }
  if ($('critic-categories')) $('critic-categories').innerHTML = '<p class="critic-empty">尚未运行运动评估。</p>';
  if ($('critic-issues')) $('critic-issues').innerHTML = '<p class="critic-empty">暂无检测报告。</p>';
  if ($('eval-metrics-count')) $('eval-metrics-count').textContent = '0';
  if ($('eval-metrics-table')) $('eval-metrics-table').innerHTML = '<p class="critic-empty">尚未生成指标明细。</p>';
  if ($('request-ai-btn')) {
    $('request-ai-btn').disabled = true;
    $('request-ai-btn').textContent = 'Request AI Analysis · AI 分析';
  }
  if ($('critic-source')) {
    $('critic-source').textContent = '未生成 · 支持离线本地规则分析';
    $('critic-source').className = 'source-meta-line';
  }
  if ($('critic-ai')) {
    $('critic-ai').innerHTML = '<p class="critic-empty">点击「Evaluate Motion」先在本地计算全部数值指标与规则分析；如需外部模型深层解析，可点击「Request AI Analysis」。</p>';
  }
}

function renderTimelineMarkers(report){
  const hostEl = $('timeline-markers');
  if (!hostEl) return;
  hostEl.innerHTML = '';
  const markers = report?.timelineMarkers || [];
  if (!report || !markers.length || !report.duration) return;
  const dur = report.duration;
  const warningMap = new Map((report.warnings || []).map((w) => [w.id, w]));
  for (const m of markers) {
    const pct = clamp((m.time / dur) * 100, 0, 100);
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = `t-marker kind-${m.kind}`;
    btn.dataset.issueId = m.warningId || m.id;
    btn.style.left = `${pct.toFixed(2)}%`;
    btn.title = m.label;
    btn.setAttribute('aria-label', m.label);
    btn.addEventListener('click', (e) => {
      e.stopPropagation();
      const matched = m.warningId ? warningMap.get(m.warningId) : null;
      if (matched) selectIssue(matched);
      else showTimelineHighlight(m);
    });
    hostEl.appendChild(btn);
  }
}

function renderAnalysisPanel(analysis){
  const srcBadge = $('critic-source');
  const aiHost = $('critic-ai');
  if (!srcBadge || !aiHost) return;
  if (!analysis) {
    srcBadge.textContent = '分析生成中…';
    srcBadge.className = 'source-meta-line';
    aiHost.innerHTML = '<p class="critic-empty">正在生成解释与建议…</p>';
    return;
  }

  srcBadge.textContent = analysis.sourceLabel;
  srcBadge.className = analysis.source === 'ai-generated' ? 'source-meta-line ai' : 'source-meta-line';
  aiHost.innerHTML = '';

  if (analysis.notice) {
    const noticeEl = document.createElement('div');
    noticeEl.className = 'ai-notice';
    noticeEl.textContent = analysis.notice;
    aiHost.appendChild(noticeEl);
  }

  const addTextBlock = (title, text) => {
    const blk = document.createElement('div');
    blk.className = 'ai-block';
    const h = document.createElement('h4');
    h.textContent = title;
    const p = document.createElement('p');
    p.textContent = text;
    blk.append(h, p);
    aiHost.appendChild(blk);
  };

  const addListBlock = (title, items) => {
    const blk = document.createElement('div');
    blk.className = 'ai-block';
    const h = document.createElement('h4');
    h.textContent = title;
    const ul = document.createElement('ul');
    for (const line of items || []) {
      const li = document.createElement('li');
      li.textContent = line;
      ul.appendChild(li);
    }
    blk.append(h, ul);
    aiHost.appendChild(blk);
  };

  addTextBlock('A. 运动总结 / Motion Summary', analysis.summary);

  const probBlk = document.createElement('div');
  probBlk.className = 'ai-block';
  const probH = document.createElement('h4');
  probH.textContent = 'B. 主要问题 / Main Problems';
  probBlk.appendChild(probH);
  for (const item of analysis.mainProblems || []) {
    const box = document.createElement('div');
    box.className = 'ai-problem-item';
    const head = document.createElement('div');
    head.className = 'ai-problem-head';
    const nameEl = document.createElement('span');
    nameEl.textContent = item.name;
    const sevEl = document.createElement('span');
    sevEl.className = `sev-pill sev-${item.severity || 'Low'}`;
    sevEl.textContent = item.severity || 'Low';
    head.append(nameEl, sevEl);
    const evEl = document.createElement('div');
    evEl.className = 'ai-problem-ev';
    evEl.textContent = item.evidence || '';
    const exEl = document.createElement('p');
    exEl.textContent = item.explanation || '';
    box.append(head, evEl, exEl);
    probBlk.appendChild(box);
  }
  aiHost.appendChild(probBlk);

  addListBlock('C. 可能原因假说 / Possible Causes (Hypothesis)', analysis.possibleCauses);
  addListBlock('D. 改进建议 / Improvement Suggestions', analysis.suggestions);
  addListBlock('E. 模型局限与未知项 / Limitations & Uncertainties', analysis.limitations);
}

function renderMetricsTable(report){
  const countEl = $('eval-metrics-count');
  const wrap = $('eval-metrics-table');
  if (!wrap) return;
  const list = report?.metrics || [];
  if (countEl) countEl.textContent = String(list.length);
  wrap.innerHTML = '';
  if (!list.length) {
    wrap.innerHTML = '<p class="critic-empty">暂无指标明细。</p>';
    return;
  }

  const table = document.createElement('table');
  table.className = 'metrics-table';
  table.innerHTML = '<thead><tr><th>指标 Metric</th><th>分类 Category</th><th>数值 Value</th><th>类型 Type</th><th>等级</th><th>来源与说明 Source &amp; Notes</th></tr></thead>';
  const tbody = document.createElement('tbody');

  for (const m of list) {
    const tr = document.createElement('tr');
    const nameTd = document.createElement('td');
    nameTd.innerHTML = `<strong>${m.name}</strong><div class="critic-sub">${m.nameZh || ''}</div>`;
    const catTd = document.createElement('td');
    catTd.textContent = m.category;
    const valTd = document.createElement('td');
    valTd.className = 'num';
    valTd.textContent = m.displayValue + (m.unit && !String(m.displayValue).includes(m.unit) && m.unit !== 'N/A' ? ` ${m.unit}` : '');
    const typeTd = document.createElement('td');
    typeTd.innerHTML = `<span class="mtype-tag ${m.measurementType}">${m.measurementType}</span>`;
    const sevTd = document.createElement('td');
    sevTd.innerHTML = `<span class="sev-pill sev-${m.severity}">${m.severity}</span>`;
    const noteTd = document.createElement('td');
    noteTd.innerHTML = `<div>${m.explanation}</div><div class="critic-sub">Source: ${m.dataSource}</div>`;
    tr.append(nameTd, catTd, valTd, typeTd, sevTd, noteTd);
    tbody.appendChild(tr);
  }

  table.appendChild(tbody);
  wrap.appendChild(table);
}

function renderEvaluationReport(report, analysis){
  if (!report) return;
  $('critic-score').textContent = String(report.overallScore);
  const tag = $('critic-status');
  tag.textContent = `${report.status.en} · ${report.status.zh}`;
  tag.className = `status-tag ${report.status.key}`;

  const targetNote = report.collisionEvent
    ? '未抵达目标（碰撞中止）'
    : report.stoppedManually
      ? '未抵达目标（运行被手动中止）'
      : report.targetReached
        ? '已成功抵达目标'
        : '未完整抵达目标';
  const histEntry = evalHistory.find((r) => r.id === activeHistoryRunId);
  const runPrefix = histEntry
    ? `${histEntry.label}${motion && motion.evaluatedRunId === histEntry.id ? ' · 当前尝试' : ' · 历史快照'}`
    : '当前评估';
  $('critic-meta').textContent = report.hasCritical
    ? `${runPrefix} · 检测到严重违规（总分已受上限约束）· ${targetNote}`
    : report.stoppedManually
      ? `${runPrefix} · 序列中途停止（总分受未完成上限约束）· ${targetNote}`
      : report.hasHigh
        ? `${runPrefix} · 存在高优先级偏差 · ${targetNote}`
        : `${runPrefix} · 本地仿真评估完成 · ${targetNote}`;

  if ($('eval-formula')) $('eval-formula').textContent = report.scoreFormula;
  $('critic-env').textContent = `${report.envLabel} · ${report.movementMode === 'direct-challenge' ? 'Direct Challenge' : 'Safe Navigation'}${report.task ? ` · ${report.task.code}` : ''}`;
  $('critic-duration').textContent = `${report.duration.toFixed(2)} s (${report.evaluatedFrameCount} 帧)`;
  $('critic-issue-count').textContent = `${report.warnings.length} 项`;
  if ($('eval-telemetry-source')) $('eval-telemetry-source').textContent = report.telemetrySourceLabel;

  const safetyBox = $('eval-safety-box');
  if (safetyBox && report.collisionOutcome) {
    safetyBox.hidden = false;
    safetyBox.className = `eval-safety-box ${report.collisionOutcome.severity === 'Critical' ? 'critical' : report.collisionOutcome.severity === 'High' ? 'warn' : 'safe'}`;
    safetyBox.innerHTML = '';
    const strong = document.createElement('strong');
    strong.textContent = `Collision & Safety Outcome: ${report.collisionOutcome.label}`;
    const desc = document.createElement('div');
    desc.textContent = report.collisionOutcome.explanation;
    safetyBox.append(strong, desc);
  }

  const critBanner = $('eval-critical-banner');
  if (critBanner) {
    const severe = report.warnings.filter((w) => w.severity === 'Critical' || w.severity === 'High');
    if (severe.length > 0) {
      critBanner.hidden = false;
      critBanner.innerHTML = '';
      const h = document.createElement('strong');
      h.textContent = `严重/高风险告警提示 (${severe.length} 项)：严重碰撞或穿模不会被加权高分掩盖`;
      const d = document.createElement('div');
      d.textContent = severe.slice(0, 3).map((w) => `[${w.severity}] ${w.title}`).join(' · ');
      critBanner.append(h, d);
    } else {
      critBanner.hidden = true;
      critBanner.innerHTML = '';
    }
  }

  const catHost = $('critic-categories');
  catHost.innerHTML = '';
  for (const cat of EVAL_CATEGORIES) {
    const val = report.categoryScores[cat.key] ?? 0;
    const item = document.createElement('div');
    item.className = 'cat-item';
    const row = document.createElement('div');
    row.className = 'cat-row';
    const nameEl = document.createElement('span');
    nameEl.innerHTML = `${cat.en} · ${cat.zh} <span class="cat-weight">(${cat.weightPct}%)</span>`;
    const valEl = document.createElement('strong');
    valEl.textContent = `${val}/100`;
    row.append(nameEl, valEl);

    const bar = document.createElement('div');
    bar.className = 'cat-bar';
    const fill = document.createElement('div');
    fill.className = 'cat-fill' + (val < 60 ? ' low' : val < 75 ? ' mid' : '');
    fill.style.width = `${val}%`;
    bar.appendChild(fill);

    item.append(row, bar);
    catHost.appendChild(item);
  }

  const issueHost = $('critic-issues');
  issueHost.innerHTML = '';
  if (report.warnings.length === 0) {
    const ok = document.createElement('p');
    ok.className = 'critic-empty';
    ok.textContent = '未检测到地面穿透、悬空、障碍碰撞或显著连续性异常。';
    issueHost.appendChild(ok);
  } else {
    for (const w of report.warnings) {
      const card = document.createElement('button');
      card.type = 'button';
      card.className = 'issue-card';
      card.dataset.issueId = w.id;

      const top = document.createElement('div');
      top.className = 'issue-top';
      const titleEl = document.createElement('span');
      titleEl.className = 'issue-title';
      titleEl.textContent = w.title;
      const sevEl = document.createElement('span');
      sevEl.className = `sev-pill sev-${w.severity}`;
      sevEl.textContent = w.severity;
      top.append(titleEl, sevEl);

      const metaEl = document.createElement('div');
      metaEl.className = 'issue-meta';
      const timeRange = w.peakTime !== null && w.peakTime !== undefined
        ? (Math.abs((w.endTime ?? w.peakTime) - w.time) > 0.05
            ? `${w.time.toFixed(2)}–${w.endTime.toFixed(2)} s`
            : `${w.peakTime.toFixed(2)} s`)
        : '全段';
      metaEl.textContent = `时间: ${timeRange} · 部位: ${w.bodyPart} · 关联: ${w.relatedMetric}${w.targetName ? ` · 对象: ${w.targetName}` : ''}`;

      const descEl = document.createElement('div');
      descEl.className = 'issue-desc';
      descEl.textContent = w.description;

      const fixEl = document.createElement('div');
      fixEl.className = 'issue-fix';
      fixEl.textContent = `建议: ${w.recommendation}`;

      card.append(top, metaEl, descEl, fixEl);
      card.addEventListener('click', () => selectIssue(w));
      issueHost.appendChild(card);
    }
  }

  renderTimelineMarkers(report);
  renderMetricsTable(report);
  renderAnalysisPanel(analysis);
  if ($('request-ai-btn')) {
    $('request-ai-btn').disabled = !report;
  }
}

function renderRunHistoryAndSelectors(){
  if ($('eval-history-count')) $('eval-history-count').textContent = String(evalHistory.length);
  if ($('clear-history-btn')) $('clear-history-btn').disabled = evalHistory.length === 0;

  const listEl = $('eval-history-list');
  if (listEl) {
    listEl.innerHTML = '';
    if (evalHistory.length === 0) {
      listEl.innerHTML = '<p class="critic-empty">暂无历史运行记录。完成运动评估后会自动存入此处。</p>';
    } else {
      for (const item of evalHistory) {
        const card = document.createElement('div');
        card.className = 'history-card';

        const main = document.createElement('div');
        main.className = 'history-main';
        const title = document.createElement('div');
        title.className = 'history-title';
        const nameSpan = document.createElement('span');
        nameSpan.textContent = `${item.label} · ${item.envLabel} · ${item.taskLabel || 'Free Exploration'} (${item.movementMode === 'direct-challenge' ? 'Direct Challenge' : 'Safe Navigation'})`;
        const badge = document.createElement('span');
        badge.className = `status-tag ${item.status.key}`;
        badge.textContent = `${item.overallScore}/100 · ${item.status.en}`;
        title.append(nameSpan, badge);

        const meta = document.createElement('div');
        meta.className = 'history-meta';
        meta.textContent =
          `${item.timestamp} | 结果: ${item.outcomeLabel || (item.targetReached ? 'Completed' : 'Stopped/Failed')} | ` +
          `目标 (${item.targetPos.x.toFixed(2)}, ${item.targetPos.z.toFixed(2)}) m | ` +
          `碰撞 ${item.collisionCount} | 耗时 ${item.duration.toFixed(2)} s | 告警 ${item.majorWarnings.length}`;
        main.append(title, meta);

        const actions = document.createElement('div');
        actions.className = 'history-actions';
        const inspectBtn = document.createElement('button');
        inspectBtn.type = 'button';
        inspectBtn.textContent = 'Inspect · 查看';
        inspectBtn.addEventListener('click', () => {
          currentReport = item.report;
          currentAnalysis = item.analysis;
          activeHistoryRunId = item.id;
          clearIssueVisuals();
          renderEvaluationReport(item.report, item.analysis);
          setActiveEvalTab('evaluation');
        });

        const setABtn = document.createElement('button');
        setABtn.type = 'button';
        setABtn.textContent = selectedRunAId === item.id ? 'Run A ✓' : 'Set Run A';
        setABtn.addEventListener('click', () => {
          selectedRunAId = item.id;
          renderRunHistoryAndSelectors();
          setActiveEvalTab('compare');
          renderRunComparison();
        });

        const setBBtn = document.createElement('button');
        setBBtn.type = 'button';
        setBBtn.textContent = selectedRunBId === item.id ? 'Run B ✓' : 'Set Run B';
        setBBtn.addEventListener('click', () => {
          selectedRunBId = item.id;
          renderRunHistoryAndSelectors();
          setActiveEvalTab('compare');
          renderRunComparison();
        });

        actions.append(inspectBtn, setABtn, setBBtn);
        card.append(main, actions);
        listEl.appendChild(card);
      }
    }
  }

  const selA = $('compare-run-a');
  const selB = $('compare-run-b');
  const cmpBtn = $('run-compare-btn');
  if (selA && selB) {
    selA.innerHTML = '';
    selB.innerHTML = '';
    if (evalHistory.length === 0) {
      selA.innerHTML = '<option value="">请先记录至少两次评估</option>';
      selB.innerHTML = '<option value="">请先记录至少两次评估</option>';
    } else {
      for (const item of evalHistory) {
        const text = `${item.label}: ${item.envName} · ${item.taskCode || 'Free'} · ${item.movementMode === 'direct-challenge' ? 'Direct' : 'Safe'} · ${item.overallScore}/100 (${item.outcomeLabel || (item.targetReached ? 'Completed' : 'Stopped')})`;
        const optA = document.createElement('option');
        optA.value = item.id;
        optA.textContent = text;
        selA.appendChild(optA);
        const optB = document.createElement('option');
        optB.value = item.id;
        optB.textContent = text;
        selB.appendChild(optB);
      }
      if (!evalHistory.some((r) => r.id === selectedRunAId)) {
        selectedRunAId = evalHistory.length >= 2 ? evalHistory[1].id : evalHistory[0].id;
      }
      if (!evalHistory.some((r) => r.id === selectedRunBId)) {
        selectedRunBId = evalHistory[0].id;
      }
      selA.value = selectedRunAId;
      selB.value = selectedRunBId;
    }
    if (cmpBtn) cmpBtn.disabled = evalHistory.length < 2;
  }
}

function renderRunComparison(){
  const cavEl = $('compare-caveats');
  const resEl = $('compare-result');
  if (!resEl || !cavEl) return;

  if (evalHistory.length < 2) {
    cavEl.hidden = true;
    resEl.innerHTML = '<p class="critic-empty">至少完成两次运动评估后才可进行对比分析。</p>';
    return;
  }

  const runA = evalHistory.find((r) => r.id === ($('compare-run-a')?.value || selectedRunAId));
  const runB = evalHistory.find((r) => r.id === ($('compare-run-b')?.value || selectedRunBId));
  if (!runA || !runB) return;
  if (runA.id === runB.id) {
    cavEl.hidden = false;
    cavEl.innerHTML = '<strong>请选择两段不同的运行记录进行对比（当前 Run A 与 Run B 相同）。</strong>';
    resEl.innerHTML = '';
    return;
  }

  const cmp = compareMotionRuns(runA, runB);
  if (!cmp) return;

  if (cmp.caveats.length > 0) {
    cavEl.hidden = false;
    cavEl.innerHTML = '<strong>可比性提示 / Comparability Caveats</strong>';
    const ul = document.createElement('ul');
    for (const c of cmp.caveats) {
      const li = document.createElement('li');
      li.textContent = c;
      ul.appendChild(li);
    }
    cavEl.appendChild(ul);
  } else {
    cavEl.hidden = true;
    cavEl.innerHTML = '';
  }

  resEl.innerHTML = '';

  const metaGrid = document.createElement('div');
  metaGrid.className = 'compare-meta-grid';
  for (const [roleLabel, r] of [['Run A (基准)', runA], ['Run B (对照)', runB]]) {
    const card = document.createElement('div');
    card.className = 'compare-meta-card';
    const h = document.createElement('h4');
    h.textContent = `${roleLabel} · ${r.label}`;
    card.appendChild(h);
    const lines = [
      `Env: ${r.envLabel}`,
      `Task: ${r.taskLabel || 'Free · Free Exploration'}`,
      `Mode: ${r.movementMode === 'direct-challenge' ? 'Direct Challenge' : 'Safe Navigation'}`,
      `Target: (${r.targetPos.x.toFixed(2)}, ${r.targetPos.z.toFixed(2)}) m | Outcome: ${r.outcomeLabel || (r.targetReached ? 'Completed' : 'Stopped')}`,
    ];
    for (const ln of lines) {
      const d = document.createElement('div');
      d.textContent = ln;
      card.appendChild(d);
    }
    metaGrid.appendChild(card);
  }
  resEl.appendChild(metaGrid);

  const verdict = document.createElement('div');
  verdict.className = 'compare-verdict';
  verdict.innerHTML = `<strong>对比结论 / Verdict：</strong>${cmp.winnerLabel}`;
  resEl.appendChild(verdict);

  const summaryGrid = document.createElement('div');
  summaryGrid.className = 'compare-summary-grid';
  const boxImp = document.createElement('div');
  boxImp.className = 'compare-box';
  boxImp.innerHTML = `<h4>Run B 相对 Run A 改善项 (${cmp.improved.length})</h4>` +
    (cmp.improved.length ? `<ul>${cmp.improved.map((s) => `<li>${s}</li>`).join('')}</ul>` : '<p class="critic-empty">无显著提升项</p>');
  const boxReg = document.createElement('div');
  boxReg.className = 'compare-box';
  boxReg.innerHTML = `<h4>Run B 相对 Run A 退化项 (${cmp.regressed.length})</h4>` +
    (cmp.regressed.length ? `<ul>${cmp.regressed.map((s) => `<li>${s}</li>`).join('')}</ul>` : '<p class="critic-empty">无显著退化项</p>');
  summaryGrid.append(boxImp, boxReg);
  resEl.appendChild(summaryGrid);

  const table = document.createElement('table');
  table.className = 'compare-table';
  table.innerHTML = `<thead><tr><th>评估维度</th><th>${runA.label} (${runA.envName})</th><th>${runB.label} (${runB.envName})</th><th>变化 (B - A)</th></tr></thead>`;
  const tbody = document.createElement('tbody');
  for (const r of cmp.rows) {
    const tr = document.createElement('tr');
    const tdLabel = document.createElement('td');
    tdLabel.textContent = r.label;
    const tdA = document.createElement('td');
    tdA.textContent = r.textA;
    const tdB = document.createElement('td');
    tdB.textContent = r.textB;
    const tdDelta = document.createElement('td');
    tdDelta.className = `trend-${r.trend}`;
    tdDelta.textContent = r.deltaText;
    tr.append(tdLabel, tdA, tdB, tdDelta);
    tbody.appendChild(tr);
  }
  table.appendChild(tbody);
  resEl.appendChild(table);
}

function recordEvaluationRun(report, analysis){
  runCounter += 1;
  const now = new Date();
  const timestamp = now.toTimeString().slice(0, 8);
  const taskMeta = getTaskById(report.task?.id || motion?.taskId || 'free');
  const item = {
    id: `run-${runCounter}`,
    label: `Run #${runCounter}`,
    timestamp,
    taskId: taskMeta.id || 'free',
    taskCode: taskMeta.code || 'Free',
    taskLabel: `${taskMeta.code} · ${taskMeta.en}`,
    envId: report.envId,
    envName: report.envName,
    envLabel: report.envLabel,
    movementMode: report.movementMode,
    movementModeLabel: report.movementModeLabel,
    startPos: report.startPos,
    targetPos: report.targetPos,
    targetReached: report.targetReached,
    stoppedManually: !!report.stoppedManually,
    outcomeLabel: report.outcomeLabel || (report.targetReached ? 'Completed' : 'Stopped/Failed'),
    overallScore: report.overallScore,
    status: report.status,
    categoryScores: report.categoryScores,
    collisionCount: report.stats.collisionCount,
    duration: report.duration,
    plannedPathLengthM: report.stats.plannedPathLengthM,
    actualTraveledM: report.stats.actualTraveledM,
    pathEfficiencyPct: report.stats.pathEfficiencyPct,
    majorWarnings: report.warnings.filter((w) => w.severity === 'Critical' || w.severity === 'High').map((w) => w.title),
    report,
    analysis,
  };
  evalHistory.unshift(item);
  if (evalHistory.length > 24) evalHistory.length = 24;
  if (evalHistory.length >= 2) {
    selectedRunBId = evalHistory[0].id;
    selectedRunAId = evalHistory[1].id;
  } else {
    selectedRunAId = item.id;
    selectedRunBId = item.id;
  }
  activeHistoryRunId = item.id;
  renderRunHistoryAndSelectors();
  return item;
}

function analyzeCurrentMotion(){
  if (!motion || !robot || !posture || !poseRig || analyzing) return;

  if (motion.evaluatedRunId) {
    const existing = evalHistory.find((r) => r.id === motion.evaluatedRunId);
    if (existing) {
      currentReport = existing.report;
      currentAnalysis = existing.analysis;
      activeHistoryRunId = existing.id;
      clearIssueVisuals();
      renderEvaluationReport(existing.report, existing.analysis);
      setActiveEvalTab('evaluation');
      render();
      return;
    }
  }

  analyzing = true;
  syncRunControlButtons();
  const btn = $('analyze-motion');
  if (btn) {
    btn.textContent = 'Evaluating… · 正在评估…';
  }
  clearIssueVisuals();

  try {
    const meta = envManager?.currentMeta || ENVIRONMENTS[0];
    const taskObj = getTaskById(motion.taskId || activeTaskId);
    const verified = activeTaskResult || computeTaskVerification();
    activeTaskResult = verified;
    renderTaskPanel(pose);

    const report = evaluateMotionRun({
      motion,
      recordedFrames: recordedTelemetryFrames,
      robot,
      posture,
      poseRig,
      envManager,
      envId: meta.id,
      envMeta: meta,
      movementMode: motion.movementMode || movementMode,
      collisionEvent: activeCollisionEvent || motion.collisionEvent || null,
      task: taskObj,
      taskResult: verified,
    });
    if (!report) return;
    const analysis = generateRuleBasedAnalysis(report);
    currentReport = report;
    currentAnalysis = analysis;
    const recorded = recordEvaluationRun(report, analysis);
    motion.evaluatedRunId = recorded.id;
    renderEvaluationReport(report, analysis);
    setActiveEvalTab('evaluation');
  } finally {
    analyzing = false;
    if (btn) {
      btn.textContent = 'Evaluate Motion · 评估运动';
    }
    syncRunControlButtons();
    render();
  }
}

async function handleRequestAiAnalysis(){
  if (!currentReport || analyzing) return;
  const targetReport = currentReport;
  const targetRunId = activeHistoryRunId;
  const aiBtn = $('request-ai-btn');
  analyzing = true;
  if (aiBtn) {
    aiBtn.disabled = true;
    aiBtn.textContent = 'Requesting AI… · 请求中…';
  }
  renderAnalysisPanel(null);

  try {
    const aiAnalysis = await requestAiEvaluationAnalysis(targetReport);
    const histItem = evalHistory.find((r) => r.id === targetRunId);
    if (histItem) histItem.analysis = aiAnalysis;
    if (currentReport === targetReport) {
      currentAnalysis = aiAnalysis;
      renderAnalysisPanel(aiAnalysis);
    }
  } finally {
    analyzing = false;
    if (aiBtn) {
      aiBtn.disabled = !currentReport;
      aiBtn.textContent = 'Request AI Analysis · AI 分析';
    }
  }
}

function runLiveCheck(p, time){
  if (!liveMonitorEnabled || !robot || !posture) return;
  const now = performance.now();
  if (now - lastLiveCheckAt < 160) return;
  lastLiveCheckAt = now;

  const envId = envManager?.currentMeta?.id || 'flat-ground';
  const joints = {
    rollL: robot.getObjectByName('L_Hip_roll'),
    hipL: robot.getObjectByName('L_Hip_pitch'),
    kneeL: robot.getObjectByName('L_Knee_pitch'),
    wheelL: robot.getObjectByName('L_Wheel_spin'),
    rollR: robot.getObjectByName('R_Hip_roll'),
    hipR: robot.getObjectByName('R_Hip_pitch'),
    kneeR: robot.getObjectByName('R_Knee_pitch'),
    wheelR: robot.getObjectByName('R_Wheel_spin'),
  };
  const snap = inspectFrameState({
    pose: p,
    time,
    robot,
    posture,
    joints,
    envManager,
    envId,
  });

  const pill = $('live-status');
  if (!pill) return;
  const expectedSink = envId === 'sandy-beach' ? 0.007 : 0;
  const pen = Math.max(-(snap.clearanceL + expectedSink), -(snap.clearanceR + expectedSink));
  const stepAllowance = (p.stepActivity || 0) * 0.05;
  const gap = Math.max(snap.clearanceL - stepAllowance, snap.clearanceR - stepAllowance);

  if (snap.collisions.length > 0) {
    pill.textContent = `实时监测: ${snap.collisions[0].obstacleName} 碰撞风险`;
    pill.className = 'live-pill warn';
  } else if (pen > 0.015) {
    pill.textContent = `实时监测: 轮面穿模 ${(pen * 100).toFixed(1)} cm`;
    pill.className = 'live-pill warn';
  } else if (gap > 0.025) {
    pill.textContent = `实时监测: 轮面悬空 ${(gap * 100).toFixed(1)} cm`;
    pill.className = 'live-pill warn';
  } else if (!snap.groundC.walkable) {
    pill.textContent = `实时监测: 陡坡 ${snap.groundC.slopeDeg.toFixed(0)}°`;
    pill.className = 'live-pill warn';
  } else {
    pill.textContent = `实时监测: 正常 (${snap.groundC.slopeDeg.toFixed(1)}°)`;
    pill.className = 'live-pill';
  }
}

function applyEnvironmentLighting(loadedEnv){
  if (!hemiLight || !keyLight || !fillLight || !renderer || !scene) return;
  const l = loadedEnv?.lighting;
  if (l) {
    hemiLight.color.setHex(l.hemiSky ?? 0xdceeff);
    hemiLight.groundColor.setHex(l.hemiGround ?? 0x8f877b);
    hemiLight.intensity = l.hemiIntensity ?? 1.15;

    keyLight.color.setHex(l.keyColor ?? 0xfff3de);
    keyLight.intensity = l.keyIntensity ?? 2.25;
    if (l.keyPosition) keyLight.position.set(l.keyPosition[0], l.keyPosition[1], l.keyPosition[2]);
    keyLight.castShadow = !isSoftwareGl;
    const sb = l.shadowBounds ?? 4.4;
    keyLight.shadow.camera.left = -sb;
    keyLight.shadow.camera.right = sb;
    keyLight.shadow.camera.top = sb;
    keyLight.shadow.camera.bottom = -sb;
    keyLight.shadow.camera.near = 1;
    keyLight.shadow.camera.far = 30;
    keyLight.shadow.bias = -0.00025;
    keyLight.shadow.normalBias = 0.005;
    keyLight.shadow.radius = 2.5;
    keyLight.shadow.camera.updateProjectionMatrix();

    fillLight.color.setHex(l.fillColor ?? 0xc5dcf2);
    fillLight.intensity = l.fillIntensity ?? 0.55;
    if (l.fillPosition) fillLight.position.set(l.fillPosition[0], l.fillPosition[1], l.fillPosition[2]);

    scene.environment = l.envMap || null;
    renderer.toneMappingExposure = l.exposure ?? 1.05;
  } else {
    hemiLight.color.setHex(0xf7faff);
    hemiLight.groundColor.setHex(0x7d8696);
    hemiLight.intensity = 2.35;

    keyLight.color.setHex(0xfff5e7);
    keyLight.intensity = 2.0;
    keyLight.position.set(2, 4, 1);
    keyLight.castShadow = false;

    fillLight.intensity = 0;
    scene.environment = null;
    renderer.toneMappingExposure = 1.0;
  }
}

function showClickFeedback(point, accepted = true, reasonText = '') {
  if (clickFeedbackRing && point) {
    clickFeedbackRing.position.set(point.x, (point.y ?? 0) + 0.009, point.z);
    clickFeedbackRing.material.color.setHex(accepted ? 0x125ac5 : 0xdc2626);
    clickFeedbackRing.material.opacity = 0.92;
    clickFeedbackRing.scale.set(1, 1, 1);
    clickFeedbackRing.visible = true;
    clearTimeout(clickFeedbackTimer);
    clickFeedbackTimer = setTimeout(() => {
      if (clickFeedbackRing) {
        clickFeedbackRing.visible = false;
        render();
      }
    }, accepted ? 550 : 950);
    render();
  }
  if (!accepted && reasonText) {
    const restoreState = runState;
    const restoreText = motion
      ? (motion.cancelled ? '碰撞中止 · 目标不可达' : motion.stoppedManually ? '已手动中止' : elapsed >= motion.duration ? '已到达目标' : playing ? '正在滚动' : '已暂停')
      : '已就绪';
    setRunStatus('failed', reasonText);
    rejectFeedbackUntil = performance.now() + 2400;
    clearTimeout(statusResetTimer);
    statusResetTimer = setTimeout(() => {
      rejectFeedbackUntil = 0;
      if (!playing && status.textContent === reasonText) {
        setRunStatus(restoreState === 'failed' ? 'ready' : restoreState, restoreText);
      }
    }, 2400);
  } else if (accepted) {
    rejectFeedbackUntil = 0;
  }
}

function applyEnvironmentViewportState(loaded){
  if (!loaded?.meta) return;
  const { meta, hasExtendedGround } = loaded;
  const limit = loaded.playableLimit ?? meta.playableLimit ?? DEFAULT_LIMIT;
  if ($('x')) {
    $('x').min = (-limit).toFixed(2);
    $('x').max = limit.toFixed(2);
    if (Number.isFinite($('x').valueAsNumber)) {
      $('x').value = clamp($('x').valueAsNumber, -limit, limit).toFixed(2);
    }
  }
  if ($('z')) {
    $('z').min = (-limit).toFixed(2);
    $('z').max = limit.toFixed(2);
    if (Number.isFinite($('z').valueAsNumber)) {
      $('z').value = clamp($('z').valueAsNumber, -limit, limit).toFixed(2);
    }
  }
  if (controls) {
    controls.maxDistance = hasExtendedGround ? 7.2 : 5.2;
  }
  if (basePlane) basePlane.visible = meta.id === 'flat-ground' && !hasExtendedGround;
  if (gridHelper) {
    gridHelper.visible = !!meta.showGrid;
    const mats = Array.isArray(gridHelper.material) ? gridHelper.material : [gridHelper.material];
    const nextTransparent = !!hasExtendedGround;
    const nextOpacity = hasExtendedGround ? 0.24 : 1.0;
    for (const m of mats) {
      if (!m) continue;
      if (m.transparent !== nextTransparent) {
        m.transparent = nextTransparent;
        m.needsUpdate = true;
      }
      m.opacity = nextOpacity;
      m.depthWrite = !hasExtendedGround;
    }
  }
  if (originRing) originRing.visible = meta.id === 'flat-ground';
  applyEnvironmentLighting(loaded);
}

async function selectEnvironment(envId, { keepTask = false } = {}){
  if (!envManager || switchingEnv) return;
  if (envManager.currentMeta && envManager.currentMeta.id === envId && envManager.root) return;
  switchingEnv = true;
  setSelectorActive(envId, true);
  stop();
  const prevStatus = status.textContent;
  const prevRunState = runState;
  setRunStatus('running', '切换环境中');
  try {
    const loaded = await envManager.load(envId, { renderer });
    if (!loaded) return;
    applyEnvironmentViewportState(loaded);
    rebuildObstacleVisuals();
    if (robot) reset({ keepTask });
    else render();
  } catch (err) {
    console.error('Environment switch failed:', err);
    setRunStatus(prevRunState === 'running' ? 'failed' : prevRunState, prevStatus || '环境加载失败');
  } finally {
    switchingEnv = false;
    setSelectorActive(envManager.currentMeta.id, false);
    syncRunControlButtons();
  }
}

function render(){renderer.render(scene,camera);}
function setView(){
  camera.position.set(.98,1.035,1.34);
  controls.target.set(.02,.145,.17);
  controls.update();
  render();
}
function resize(){
  const w=host.clientWidth,h=host.clientHeight;
  if(!w || !h) return;
  camera.aspect=w/h; camera.fov=camera.aspect<1.12 ? 54 : 43;
  camera.updateProjectionMatrix();
  renderer.setSize(w,h);
  render();
}
function update(p,time,length,label,stateOverride=null){
  pose=p;
  const meta = envManager?.currentMeta || ENVIRONMENTS[0];
  const envId = meta.id;
  const includeSteppable =
    envId === 'urban-sidewalk' || envId === 'obstacle-park' || envId === 'flat-ground';
  const terrain = envManager ? envManager.sampleTerrain(p.x, p.z, { includeSteppable }) : { height: 0, slopeDeg: 0, walkable: true };
  const bodyY = typeof p.groundY === 'number' ? p.groundY : terrain.height;
  robot.position.set(p.x, bodyY, p.z);
  robot.rotation.y=p.yaw;
  const joints = poseRig(posture,p);

  const nearest = envManager ? envManager.getNearestObstacle(p.x, p.z) : { obstacle: null, distance: Infinity };
  updateObstacleVisuals(p.x, p.z);

  const crouchM = p.crouch || 0;
  const topHeightCm = ((ROBOT_CAPABILITIES.standingTopHeightM - crouchM) * 100).toFixed(1);
  const liveActionState = activeCollisionEvent
    ? 'Blocked / Stopped'
    : p.actionState || (playing ? 'Walking' : 'Standing');

  $('env-name').textContent = `${meta.en} · ${meta.zh}`;
  if ($('nav-mode-val')) {
    $('nav-mode-val').textContent = movementMode === 'direct-challenge' ? 'Direct Challenge' : 'Safe Navigation';
  }
  if ($('action-state')) $('action-state').textContent = liveActionState;
  if ($('robot-top-y')) $('robot-top-y').textContent = `${topHeightCm} cm`;

  const modeLabel = activeCollisionEvent
    ? `${meta.modeZh} (碰撞中止)`
    : motion?.detoured && (envId === 'obstacle-park' || envId === 'hilly-terrain' || envId === 'flat-ground' || envId === 'sandy-beach' || envId === 'urban-sidewalk')
      ? `${meta.modeZh} (已绕行)`
      : `${meta.modeEn} · ${meta.modeZh}`;
  $('adapt-mode').textContent = modeLabel;
  $('ground-height').textContent = bodyY.toFixed(3) + ' m';
  $('local-slope').textContent = terrain.slopeDeg.toFixed(1) + '°';
  $('nearest-obstacle').textContent = Number.isFinite(nearest.distance)
    ? nearest.distance.toFixed(2) + ' m'
    : '无障碍';

  if ($('hud-mode')) {
    const isChallenge = movementMode === 'direct-challenge';
    $('hud-mode').textContent = isChallenge ? `${meta.modeZh} · 直接挑战` : `${meta.modeZh}`;
    $('hud-mode').classList.toggle('challenge', isChallenge);
  }
  if ($('hud-slope-val')) $('hud-slope-val').textContent = terrain.slopeDeg.toFixed(1) + '°';
  if ($('slope-bar')) {
    const tiltDeg = clamp(terrain.slopeDeg, 0, 35);
    const radTilt = (tiltDeg * Math.PI) / 180;
    const dx = Math.cos(radTilt) * 7;
    const dy = Math.sin(radTilt) * 7;
    $('slope-bar').setAttribute('x1', (9 - dx).toFixed(2));
    $('slope-bar').setAttribute('y1', (6 + dy).toFixed(2));
    $('slope-bar').setAttribute('x2', (9 + dx).toFixed(2));
    $('slope-bar').setAttribute('y2', (6 - dy).toFixed(2));
  }

  $('knees').textContent = deg(joints.kneeLeft)+' / '+deg(joints.kneeRight);
  $('bank').textContent = deg(joints.bank);
  $('pos').textContent=position(p.x,p.z);
  $('yaw').textContent=deg(angle(p.yaw));
  $('wheels').textContent=deg(p.left)+' / '+deg(p.right);
  const contactText = activeCollisionEvent
    ? `碰撞中止 · ${activeCollisionEvent.obstacleName}`
    : !terrain.walkable
      ? '坡度较大 · 注意稳定'
      : envId === 'sandy-beach'
        ? '松软沙面 · 减载稳态'
        : p.stepActivity > 0.15
          ? '台阶抬腿适应中'
          : crouchM >= 0.018
            ? '下蹲低姿通过中'
            : '双轮贴地 · 视觉';
  $('contact').textContent=contactText;
  renderTaskPanel(p);
  $('time').value=length ? clamp(time/length, 0, 1) : 0;
  $('clock').textContent=motion?.cancelled && length <= 0.02
    ? '0.00 / 0.00 s (碰撞中止)'
    : motion?.stoppedManually
      ? `${time.toFixed(2)} / ${length.toFixed(2)} s (已中止)`
      : time.toFixed(2)+' / '+length.toFixed(2)+' s';
  if (performance.now() >= rejectFeedbackUntil) {
    const derivedState = stateOverride || (
      activeCollisionEvent || motion?.cancelled
        ? 'collision'
        : motion?.stoppedManually
          ? 'stopped'
          : playing
            ? 'running'
            : activeTaskResult?.status === 'Not Feasible for Current Robot'
              ? 'infeasible'
              : activeTaskResult?.status === 'Failed'
                ? 'failed'
                : length > 0 && time >= length - 0.002
                  ? 'completed'
                  : motion
                    ? 'paused'
                    : 'ready'
    );
    setRunStatus(derivedState, label);
  }
  syncRunControlButtons();
  if (playing && !isReplaying) {
    if (recordedTelemetryFrames.length === 0 || Math.abs(time - lastTelemetryRecordAt) >= 0.035) {
      lastTelemetryRecordAt = time;
      recordedTelemetryFrames.push({
        time,
        x: p.x,
        z: p.z,
        groundY: bodyY,
        yaw: p.yaw,
        slopeDeg: terrain.slopeDeg,
        walkable: terrain.walkable,
      });
    }
    runLiveCheck(p, time);
  } else if (playing && isReplaying) {
    runLiveCheck(p, time);
  }
  render();
}
function updateRouteLineRange(lineObj, targetMotion, tStart, tEnd, includeSteppable, yOffset = 0.012){
  if (!lineObj || !targetMotion) return;
  const vertices = lineObj.geometry.getAttribute('position');
  const fullDur = targetMotion.intendedDuration ?? targetMotion.duration ?? 0;
  const sampleFn = targetMotion.fullSample || targetMotion.sample;
  const span = Math.max(0, tEnd - tStart);
  for (let i = 0; i < vertices.count; i++) {
    const t = tStart + (span * i) / (vertices.count - 1);
    const point = fullDur > 1e-6 ? sampleFn(clamp(t, 0, fullDur)) : sampleFn(0);
    const s = envManager ? envManager.sampleTerrain(point.x, point.z, { includeSteppable }) : { height: 0 };
    vertices.setXYZ(i, point.x, s.height + yOffset, point.z);
  }
  vertices.needsUpdate = true;
  lineObj.computeLineDistances();
}

function cancelMotionAtCollision(collision){
  if (!motion || !collision) return;
  const envId = envManager?.currentMeta?.id || 'flat-ground';
  const includeSteppable =
    envId === 'urban-sidewalk' || envId === 'obstacle-park' || envId === 'flat-ground';
  const intendedDur = motion.intendedDuration ?? motion.duration;
  const fullSample = motion.fullSample || motion.sample;
  const fullAt = motion.fullAt || motion.at;
  const stopTime = clamp(collision.stopTime, 0, intendedDur);
  const stopPose = collision.stopPose || fullSample(stopTime);

  activeCollisionEvent = {
    status: 'Collision Detected',
    mode: 'Direct Challenge',
    obstacleName: collision.obstacleName,
    bodyPart: collision.bodyPart,
    collisionPoint: { ...collision.collisionPoint },
    target: { x: motion.targetX ?? 0, z: motion.targetZ ?? 0 },
    stopPosition: {
      x: stopPose.x,
      y: typeof stopPose.groundY === 'number'
        ? stopPose.groundY
        : (envManager ? envManager.sampleTerrain(stopPose.x, stopPose.z, { includeSteppable }).height : 0),
      z: stopPose.z,
    },
    contactTime: collision.contactTime,
    stopTime,
    penetration: collision.penetration,
    targetReached: false,
    reason: `${collision.bodyPart} collided with ${collision.obstacleName}; remaining trajectory cancelled`,
  };

  motion.intendedDuration = intendedDur;
  motion.fullSample = fullSample;
  motion.fullAt = fullAt;
  motion.duration = stopTime;
  motion.cancelled = true;
  motion.targetReached = false;
  motion.collisionEvent = activeCollisionEvent;
  motion.sample = (t) => fullSample(clamp(t, 0, stopTime));
  motion.at = (f) => fullAt(clamp(f, 0, intendedDur > 1e-6 ? stopTime / intendedDur : 0));

  stop();
  elapsed = stopTime;

  if (route) {
    if (stopTime > 0.005) {
      route.visible = true;
      route.material.color.setHex(0xd97706);
      updateRouteLineRange(route, motion, 0, stopTime, includeSteppable, 0.012);
    } else {
      route.visible = false;
    }
  }
  if (cancelledRoute) {
    cancelledRoute.visible = true;
    updateRouteLineRange(cancelledRoute, motion, stopTime, intendedDur, includeSteppable, 0.014);
  }
  setTargetMarkerColor(0xdc2626);
  if (collisionMarker) {
    const colGround = envManager
      ? envManager.sampleTerrain(collision.collisionPoint.x, collision.collisionPoint.z, { includeSteppable }).height
      : 0;
    collisionMarker.position.set(collision.collisionPoint.x, Math.max(colGround + 0.01, collision.collisionPoint.y - 0.04), collision.collisionPoint.z);
    collisionMarker.visible = true;
  }

  renderCollisionEventBanner(activeCollisionEvent);
  motion.evaluatedRunId = null;
  resetCriticPanel();
  rejectFeedbackUntil = 0;
  activeTaskResult = computeTaskVerification();
  update(motion.sample(stopTime), stopTime, stopTime, '碰撞中止 · 目标不可达', 'collision');
}

function stopCurrentRun(){
  if (!motion || motion.stoppedManually || motion.cancelled) return;
  if (!playing && runState !== 'paused') return;
  const stopTime = clamp(elapsed, 0, motion.duration);
  const envId = envManager?.currentMeta?.id || 'flat-ground';
  const includeSteppable =
    envId === 'urban-sidewalk' || envId === 'obstacle-park' || envId === 'flat-ground';
  const intendedDur = motion.intendedDuration ?? motion.duration;
  const fullSample = motion.fullSample || motion.sample;
  const fullAt = motion.fullAt || motion.at;

  stop();
  isReplaying = false;
  motion.intendedDuration = intendedDur;
  motion.fullSample = fullSample;
  motion.fullAt = fullAt;
  motion.stoppedManually = true;
  motion.interruptedAt = stopTime;
  motion.targetReached = false;
  motion.evaluatedRunId = null;
  motion.duration = Math.max(0.02, stopTime);
  motion.sample = (t) => fullSample(clamp(t, 0, motion.duration));
  motion.at = (f) => fullAt(clamp(f, 0, intendedDur > 1e-6 ? motion.duration / intendedDur : 0));
  elapsed = motion.duration;

  if (route) {
    if (stopTime > 0.02) {
      route.visible = true;
      route.material.color.setHex(0xd97706);
      updateRouteLineRange(route, motion, 0, motion.duration, includeSteppable, 0.012);
    } else {
      route.visible = false;
    }
  }
  if (cancelledRoute && intendedDur - stopTime > 0.05) {
    cancelledRoute.visible = true;
    updateRouteLineRange(cancelledRoute, motion, stopTime, intendedDur, includeSteppable, 0.014);
  }

  resetCriticPanel();
  activeTaskResult = computeTaskVerification();
  update(motion.sample(motion.duration), motion.duration, motion.duration, '已手动中止 · 未到达目标', 'stopped');
}

function sample(t){
  if(!motion) return;
  const {duration, direction} = motion;
  const atEnd = t >= duration - 0.002;
  let stateKey = 'ready';
  let label = '已就绪';
  if (atEnd) {
    if (motion.cancelled) {
      stateKey = 'collision';
      label = '碰撞中止 · 目标不可达';
    } else if (motion.stoppedManually) {
      stateKey = 'stopped';
      label = '已手动中止 · 未到达目标';
    } else if (activeTaskResult && activeTaskResult.status === 'Failed') {
      stateKey = 'failed';
      label = '任务失败 · 未满足条件';
    } else {
      stateKey = 'completed';
      label = isReplaying ? '重播完成' : '已到达目标';
    }
  } else if (!playing) {
    stateKey = 'paused';
    label = '已暂停';
  } else {
    stateKey = 'running';
    label = isReplaying
      ? '正在重播记录轨迹'
      : motion.detoured
        ? '正在避障绕行'
        : direction < 0
          ? '正在倒车入弯'
          : '正在运行';
  }
  update(motion.sample(t), t, duration, label, stateKey);
}
function tick(now){
  frame=0;
  if(!playing)return;
  const prevElapsed = elapsed;
  const dt = previous ? Math.min(.08,(now-previous)/1000) : 0;
  previous = now;
  const nextElapsed = Math.min(motion.duration, prevElapsed + dt);

  if (movementMode === 'direct-challenge' && motion && !motion.cancelled && !motion.stoppedManually && !isReplaying && dt > 0) {
    const envId = envManager?.currentMeta?.id || 'flat-ground';
    const hit = checkSweptCollisionWindow({
      motion,
      fromTime: prevElapsed,
      toTime: nextElapsed,
      robot,
      posture,
      poseRig,
      envManager,
      envId,
    });
    if (hit) {
      cancelMotionAtCollision(hit);
      return;
    }
  }

  elapsed = nextElapsed;
  if (elapsed >= motion.duration) {
    playing = false;
    if (!activeTaskResult) {
      activeTaskResult = computeTaskVerification();
    }
    sample(elapsed);
    isReplaying = false;
    syncRunControlButtons();
    return;
  }
  sample(elapsed);
  if (playing) frame = requestAnimationFrame(tick);
}
function stop(){
  playing=false;previous=0;
  if(frame)cancelAnimationFrame(frame);
  frame=0;
}
function play(){
  if(!motion||playing)return;
  if (motion.cancelled && motion.duration <= 0.02) return;
  if (elapsed >= motion.duration - 0.005 || motion.stoppedManually || motion.cancelled) {
    elapsed = 0;
    isReplaying = true;
  } else if (elapsed > 0.01) {
    // Resuming a paused in-progress run preserves telemetry recording
    isReplaying = false;
  } else {
    isReplaying = false;
  }
  playing=true;previous=0;sample(elapsed);frame=requestAnimationFrame(tick);
}
async function runSelectedTask(taskId = activeTaskId){
  if (!robot || !envManager) return;
  const task = getTaskById(taskId);
  activeTaskId = task.id;
  if ($('task-select')) $('task-select').value = task.id;
  activeTaskResult = null;

  if (task.id === 'free') {
    activeFeasibility = evaluateTaskFeasibility({ task, envManager, movementMode });
    renderTaskPanel(pose);
    syncRunControlButtons();
    return;
  }

  if (task.envId && envManager.currentMeta?.id !== task.envId) {
    await selectEnvironment(task.envId, { keepTask: true });
  }

  const envId = envManager.currentMeta?.id || 'flat-ground';
  const includeSteppable =
    envId === 'urban-sidewalk' || envId === 'obstacle-park' || envId === 'flat-ground';
  const startTerrain = envManager.sampleTerrain(task.start.x, task.start.z, { includeSteppable });
  const startPose = {
    x: task.start.x,
    z: task.start.z,
    yaw: task.start.yaw ?? 0,
    left: 0,
    right: 0,
    groundY: startTerrain.height,
  };

  clearActiveMotionState({ keepRobotPose: false });
  activeFeasibility = evaluateTaskFeasibility({ task, envManager, movementMode });
  update(startPose, 0, 0, `${task.code} 就绪`, activeFeasibility.feasible ? 'ready' : 'infeasible');

  if (!activeFeasibility.feasible && movementMode === 'safe-navigation') {
    const tgtTerrain = envManager.sampleTerrain(task.target.x, task.target.z, { includeSteppable });
    marker.visible = true;
    marker.position.set(task.target.x, tgtTerrain.height + 0.006, task.target.z);
    setTargetMarkerColor(0xdc2626);
    $('x').value = task.target.x.toFixed(2);
    $('z').value = task.target.z.toFixed(2);
    activeTaskResult = verifyTaskCompletion({
      task,
      feasibility: activeFeasibility,
      motion: null,
      frames: [],
      collisionEvent: null,
      movementMode,
    });
    renderTaskPanel(startPose);
    showClickFeedback({ x: task.target.x, y: tgtTerrain.height, z: task.target.z }, false, `${task.code}: 超出当前能力极限`);
    setRunStatus('infeasible', `${task.code} · 不可行（超出能力边界）`);
    syncRunControlButtons();
    return;
  }

  plan(task.target.x, task.target.z, { fromTask: task, feasibility: activeFeasibility });
}

function plan(x, z, options = {}){
  if(!robot)return;
  if (!Number.isFinite(x) || !Number.isFinite(z)) return;
  const limit = getPlayableLimit();
  x=clamp(x,-limit,limit); z=clamp(z,-limit,limit);
  const envId = envManager?.currentMeta?.id || 'flat-ground';
  const isChallenge = movementMode === 'direct-challenge';
  const fromTask = options.fromTask || null;
  if (!fromTask) {
    activeTaskResult = null;
    if (activeTaskId !== 'free') {
      activeTaskId = 'free';
      if ($('task-select')) $('task-select').value = 'free';
      activeFeasibility = evaluateTaskFeasibility({ task: getTaskById('free'), envManager, movementMode });
    }
  }
  if (isChallenge && envManager?.terrainSampler) {
    const tSample = envManager.terrainSampler(x, z);
    if (tSample?.isWater) {
      showClickFeedback({ x, y: tSample.height ?? 0, z }, false, '无效目标：水域及海岸线不可行走');
      return;
    }
  }
  const forceDirectTask = !!(fromTask && DIRECT_TASK_CATEGORIES.has(fromTask.category));
  const planned = isChallenge || forceDirectTask
    ? { waypoints: [{ x, z }], targetX: x, targetZ: z, adjusted: false, detoured: false, avoidedNames: [] }
    : (envManager && (envManager.obstacles.length > 0 || envManager.terrainSampler)
      ? envManager.planWaypoints(pose, x, z, makeArc, limit)
      : { waypoints: [{ x, z }], targetX: x, targetZ: z, adjusted: false, detoured: false, avoidedNames: [] });
  if (!planned || Math.hypot(planned.targetX - pose.x, planned.targetZ - pose.z) < 0.005) {
    showClickFeedback({ x, y: pose.groundY ?? 0, z }, false, '无效目标：机器人已在目标位置附近');
    return;
  }
  const tx = planned.targetX;
  const tz = planned.targetZ;
  $('x').value=tx.toFixed(2); $('z').value=tz.toFixed(2);
  const next = makeEnvironmentMotion(pose, planned.waypoints, envManager, envId, {
    autoCrouch: !isChallenge,
  });
  if (!next) {
    showClickFeedback({ x: tx, y: pose.groundY ?? 0, z: tz }, false, '目标不可达：无法规划路径');
    return;
  }
  const meta = envManager?.currentMeta || ENVIRONMENTS[0];
  const taskMeta = getTaskById(fromTask ? fromTask.id : 'free');
  next.runSeqId = ++motionAttemptCounter;
  next.detoured = planned.detoured;
  next.adjusted = planned.adjusted;
  next.avoidedNames = planned.avoidedNames;
  next.movementMode = movementMode;
  next.envId = envId;
  next.envLabel = `${meta.en} · ${meta.zh}`;
  next.taskId = taskMeta.id;
  next.taskLabel = `${taskMeta.code} · ${taskMeta.en}`;
  lastMotionTaskId = next.taskId;
  next.startPos = { x: pose.x, z: pose.z };
  next.targetX = tx;
  next.targetZ = tz;
  next.evaluatedRunId = null;
  next.stoppedManually = false;
  next.interruptedAt = null;
  if (isChallenge) {
    const preHit = detectFirstTrajectoryCollision({
      motion: next,
      robot,
      posture,
      poseRig,
      envManager,
      envId,
    });
    if (preHit) {
      next.plannedCollision = {
        ...preHit,
        target: { x: tx, z: tz },
      };
    }
  }

  stop();
  isReplaying = false;
  clearCollisionState({ keepRobotPose: false });
  activeTaskResult = null;
  motion = next;
  recordedTelemetryFrames = [];
  lastTelemetryRecordAt = -1;
  resetCriticPanel();

  const includeSteppable =
    envId === 'urban-sidewalk' || envId === 'obstacle-park' || envId === 'flat-ground';
  const targetSample = envManager ? envManager.sampleTerrain(tx, tz, { includeSteppable }) : { height: 0, normal: { x: 0, y: 1, z: 0 } };
  marker.visible = route.visible = true;
  marker.position.set(tx, targetSample.height + .006, tz);
  TMP_NORMAL.set(targetSample.normal.x, targetSample.normal.y, targetSample.normal.z).normalize();
  marker.quaternion.setFromUnitVectors(UP_VEC, TMP_NORMAL);
  setTargetMarkerColor(0x175fc6);

  route.material.color.setHex(planned.detoured ? 0x0e7a56 : isChallenge ? 0xd97706 : 0x125ac5);
  updateRouteLineRange(route, next, 0, next.duration, includeSteppable, 0.012);

  clearWaypoints();
  if (planned.waypoints.length > 1) {
    for (let i = 0; i < planned.waypoints.length - 1; i++) {
      const wp = planned.waypoints[i];
      const ws = envManager ? envManager.sampleTerrain(wp.x, wp.z, { includeSteppable }) : { height: 0 };
      const dot = new T.Mesh(
        new T.SphereGeometry(.016, 12, 10),
        new T.MeshBasicMaterial({ color: 0x0e7a56 })
      );
      dot.position.set(wp.x, ws.height + .018, wp.z);
      waypointGroup.add(dot);
    }
  }

  if (isChallenge && next.plannedCollision && next.plannedCollision.stopTime <= 0.02) {
    showClickFeedback({ x: tx, y: targetSample.height, z: tz }, false, '碰撞中止：前方障碍阻挡');
    cancelMotionAtCollision(next.plannedCollision);
    return;
  }

  showClickFeedback({ x: tx, y: targetSample.height, z: tz }, true);
  elapsed=0;
  syncRunControlButtons();
  play();
}
function reset({ keepTask = false } = {}){
  if(!robot)return;
  rejectFeedbackUntil = 0;
  stop();
  isReplaying = false;
  motion=null;elapsed=0;
  recordedTelemetryFrames = [];
  lastTelemetryRecordAt = -1;
  activeTaskResult = null;
  if (!keepTask) {
    activeTaskId = 'free';
    lastMotionTaskId = 'free';
    if ($('task-select')) $('task-select').value = 'free';
    activeFeasibility = evaluateTaskFeasibility({ task: getTaskById('free'), envManager, movementMode });
    $('x').value='0.45';$('z').value='0.65';
  } else {
    const task = getTaskById(activeTaskId);
    activeFeasibility = evaluateTaskFeasibility({ task, envManager, movementMode });
    if (task.target) {
      $('x').value = task.target.x.toFixed(2);
      $('z').value = task.target.z.toFixed(2);
    }
  }
  clearCollisionState({ keepRobotPose: false });
  route.visible=marker.visible=false;
  clearWaypoints();
  resetCriticPanel();
  syncRunControlButtons();
  update(zero(),0,0,'已就绪','ready');
}
function detectSoftwareWebGL(){
  try {
    const canvas = document.createElement('canvas');
    const gl = canvas.getContext('webgl2') || canvas.getContext('webgl');
    if (!gl) return true;
    const ext = gl.getExtension('WEBGL_debug_renderer_info');
    const param = ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER;
    const gpu = String(gl.getParameter(param) || '');
    gl.getExtension('WEBGL_lose_context')?.loseContext();
    return /SwiftShader|llvmpipe|softpipe|Software|Basic Render/i.test(gpu);
  } catch {
    return false;
  }
}

function init(){
  isSoftwareGl = detectSoftwareWebGL();
  scene=new T.Scene();scene.background=new T.Color(0xd8e5f1);scene.fog=new T.Fog(0xd8e5f1,15,46);
  camera=new T.PerspectiveCamera(43,1,.025,120);
  renderer=new T.WebGLRenderer({antialias:!isSoftwareGl,powerPreference:'high-performance'});
  renderer.setPixelRatio(isSoftwareGl ? 1 : Math.min(devicePixelRatio,1.75));
  renderer.outputColorSpace=T.SRGBColorSpace;
  renderer.toneMapping=T.ACESFilmicToneMapping;
  renderer.toneMappingExposure=1.05;
  renderer.shadowMap.enabled=!isSoftwareGl;
  renderer.shadowMap.type=T.PCFSoftShadowMap;
  host.append(renderer.domElement);
  controls=new OrbitControls(camera,renderer.domElement);
  controls.enablePan=false;controls.maxPolarAngle=Math.PI*.485;controls.minPolarAngle=.16;
  controls.minDistance=.55;controls.maxDistance=5.2;
  controls.addEventListener('change',render);
  hemiLight=new T.HemisphereLight(0xf7faff,0x7d8696,2.35);
  scene.add(hemiLight);
  keyLight=new T.DirectionalLight(0xfff5e7,2);
  keyLight.position.set(2,4,1);
  keyLight.shadow.mapSize.set(1536,1536);
  scene.add(keyLight);
  fillLight=new T.DirectionalLight(0xc5dcf2,0);
  fillLight.position.set(-6,5,-5);
  scene.add(fillLight);
  basePlane=new T.Mesh(new T.PlaneGeometry(24,24),new T.MeshBasicMaterial({color:0xdce5eb}));
  basePlane.rotation.x=-Math.PI/2;basePlane.position.y=-.004;scene.add(basePlane);
  gridHelper=new T.GridHelper(2.7,18,0x8599a9,0xa3b5c3);
  gridHelper.position.y=.002;
  scene.add(gridHelper);
  originRing=new T.Mesh(new T.RingGeometry(.031,.036,36),new T.MeshBasicMaterial({color:0x748c9d,depthWrite:false}));
  originRing.rotation.x=-Math.PI/2;originRing.position.y=.0025;scene.add(originRing);
  marker=new T.Group();
  const accents=[[new T.RingGeometry(.040,.049,40),0x175fc6],[new T.CircleGeometry(.012,20),0x175fc6]];
  for(const [g,color] of accents){
    const m=new T.Mesh(g,new T.MeshBasicMaterial({color,depthWrite:false}));m.rotation.x=-Math.PI/2;marker.add(m);
  }
  const normalStem = new T.Line(
    new T.BufferGeometry().setFromPoints([new T.Vector3(0,0,0), new T.Vector3(0,.055,0)]),
    new T.LineBasicMaterial({color:0x175fc6})
  );
  marker.add(normalStem);
  route=new T.Line(new T.BufferGeometry().setAttribute('position', new T.BufferAttribute(new Float32Array(65 * 3), 3)),new T.LineDashedMaterial({color:0x125ac5,dashSize:.034,gapSize:.024}));
  route.frustumCulled=false;route.visible=marker.visible=false;
  cancelledRoute=new T.Line(new T.BufferGeometry().setAttribute('position', new T.BufferAttribute(new Float32Array(65 * 3), 3)),new T.LineDashedMaterial({color:0xdc2626,dashSize:.032,gapSize:.022}));
  cancelledRoute.frustumCulled=false;cancelledRoute.visible=false;
  collisionMarker = new T.Group();
  const cRing = new T.Mesh(
    new T.RingGeometry(0.052, 0.075, 32),
    new T.MeshBasicMaterial({ color: 0xdc2626, side: T.DoubleSide, depthWrite: false })
  );
  cRing.rotation.x = -Math.PI / 2;
  const cCrossA = new T.Line(
    new T.BufferGeometry().setFromPoints([new T.Vector3(-0.04, 0.002, -0.04), new T.Vector3(0.04, 0.002, 0.04)]),
    new T.LineBasicMaterial({ color: 0xdc2626 })
  );
  const cCrossB = new T.Line(
    new T.BufferGeometry().setFromPoints([new T.Vector3(-0.04, 0.002, 0.04), new T.Vector3(0.04, 0.002, -0.04)]),
    new T.LineBasicMaterial({ color: 0xdc2626 })
  );
  const cStem = new T.Line(
    new T.BufferGeometry().setFromPoints([new T.Vector3(0, 0, 0), new T.Vector3(0, 0.22, 0)]),
    new T.LineBasicMaterial({ color: 0xdc2626 })
  );
  const cTip = new T.Mesh(new T.SphereGeometry(0.019, 12, 10), new T.MeshBasicMaterial({ color: 0xdc2626 }));
  cTip.position.set(0, 0.22, 0);
  collisionMarker.add(cRing, cCrossA, cCrossB, cStem, cTip);
  collisionMarker.visible = false;

  obstacleVisuals = new T.Group();
  waypointGroup = new T.Group();
  issueVisualGroup = new T.Group();
  issueVisualGroup.visible = false;
  clickFeedbackRing = new T.Mesh(
    new T.RingGeometry(.058, .085, 28),
    new T.MeshBasicMaterial({ color: 0x125ac5, side: T.DoubleSide, transparent: true, opacity: .9, depthWrite: false })
  );
  clickFeedbackRing.rotation.x = -Math.PI / 2;
  clickFeedbackRing.visible = false;
  scene.add(route,cancelledRoute,marker,collisionMarker,obstacleVisuals,waypointGroup,issueVisualGroup,clickFeedbackRing);
  envManager = new EnvironmentManager(scene);
  buildEnvironmentSelector();
  buildTaskSelector();
  for (const btn of document.querySelectorAll('.nav-mode-btn')) {
    btn.addEventListener('click', () => setMovementMode(btn.dataset.navMode));
  }
  new ResizeObserver(resize).observe(host);
  setView();resize();

  let down=null;
  host.addEventListener('pointerdown',e=>{down=e.isPrimary&&e.button===0?{x:e.clientX,y:e.clientY,moved:false,id:e.pointerId}:null;});
  host.addEventListener('pointermove',e=>{if(down&&Math.hypot(e.clientX-down.x,e.clientY-down.y)>5)down.moved=true;});
  host.addEventListener('pointercancel',()=>{down=null;});
  host.addEventListener('pointerup',e=>{
    const start=down;down=null;
    if(!start||start.id!==e.pointerId||start.moved||Math.hypot(e.clientX-start.x,e.clientY-start.y)>5)return;
    const b=host.getBoundingClientRect(), ndc=new T.Vector2((e.clientX-b.left)/b.width*2-1,1-(e.clientY-b.top)/b.height*2);
    ray.setFromCamera(ndc,camera);
    const limit = getPlayableLimit();
    const picked = envManager ? envManager.pickGroundPoint(ray, { includeSteppable: true, checkObstacles: true }) : null;
    if (picked?.blocked && movementMode !== 'direct-challenge') {
      showClickFeedback(picked.point, false, '点击位置为障碍物，请选择地面目标');
      return;
    }
    if (picked?.water) {
      showClickFeedback(picked.point, false, '水域及海岸线不可行走，请选择沙滩地面');
      return;
    }
    if (!picked && envManager && envManager.walkableMeshes.length > 0) {
      const outsidePt = ray.ray.intersectPlane(floor, new T.Vector3());
      if (outsidePt) showClickFeedback(outsidePt, false, '请点击可行走地面');
      return;
    }
    const point = picked ? picked.point : ray.ray.intersectPlane(floor,new T.Vector3());
    if (!point) return;
    if (Math.abs(point.x) > limit || Math.abs(point.z) > limit) {
      showClickFeedback(point, false, `目标超出可行走区域 (±${limit.toFixed(2)} m)`);
      return;
    }
    if (envManager?.terrainSampler?.(point.x, point.z)?.isWater) {
      showClickFeedback(point, false, '水域及海岸线不可行走，请选择沙滩地面');
      return;
    }
    const slopeNormal = picked?.blocked ? null : picked?.normal;
    if (envManager?.isSlopeTooSteep?.(point.x, point.z, slopeNormal)) {
      const msg = envManager?.currentMeta?.id === 'urban-sidewalk'
        ? '该区域不可行走，请选择人行道、坡道或斑马线路面'
        : '该区域坡度过陡，请选择步道或缓坡地面';
      showClickFeedback(point, false, msg);
      return;
    }
    plan(Math.round(point.x*100)/100,Math.round(point.z*100)/100);
  });
}
function fail(e){
  console.error(e);
  setRunStatus('failed', '预览无法启动');
  const box = $('failure');
  if (box) {
    box.hidden = false;
    box.innerHTML = '';
    const msg = document.createElement('div');
    msg.textContent = '无法加载三维场景（WebGL 初始化或资源加载异常）。请检查浏览器图形加速设置或点击重试。';
    const act = document.createElement('div');
    act.className = 'recovery-actions';
    const reloadBtn = document.createElement('button');
    reloadBtn.type = 'button';
    reloadBtn.textContent = '重新加载页面';
    reloadBtn.addEventListener('click', () => window.location.reload());
    act.appendChild(reloadBtn);
    box.append(msg, act);
  }
}
try{
  init();
  Promise.all([
    new Promise((resolve, reject) => new GLTFLoader().load('./assets/Roadrunner-IROS.glb', resolve, undefined, reject)),
    envManager.load('flat-ground', { renderer }),
  ]).then(([asset, loadedEnv])=>{
    try{
      const model=asset.scene;
      model.traverse((child) => {
        if (child.isMesh) {
          child.castShadow = true;
          child.receiveShadow = true;
        }
      });
      const left=model.getObjectByName('L_Wheel_spin'), right=model.getObjectByName('R_Wheel_spin');
      if(!left||!right) throw new Error('Wheel nodes missing');
      model.updateMatrixWorld(true);
      const ground=Math.min(new T.Box3().setFromObject(left,true).min.y,new T.Box3().setFromObject(right,true).min.y);
      robot=new T.Group();
      posture = new T.Group();
      model.position.y -= .248;
      posture.add(model);
      robot.add(posture);
      poseRig = makeRig(model, ground);
      const shade=document.createElement('canvas'); shade.width=shade.height=64;
      const ctx=shade.getContext('2d'), gradient=ctx.createRadialGradient(32,32,0,32,32,31);
      gradient.addColorStop(0,'rgba(27,41,54,.24)'); gradient.addColorStop(.55,'rgba(27,41,54,.10)'); gradient.addColorStop(1,'rgba(27,41,54,0)');
      ctx.fillStyle=gradient;ctx.fillRect(0,0,64,64);
      const shadow=new T.Mesh(new T.PlaneGeometry(.43,.31),new T.MeshBasicMaterial({map:new T.CanvasTexture(shade),transparent:true,depthWrite:false}));
      shadow.rotation.x=-Math.PI/2;shadow.position.y=.003;robot.add(shadow);
      scene.add(robot);
      if (loadedEnv?.meta) {
        applyEnvironmentViewportState(loadedEnv);
        rebuildObstacleVisuals();
      }
      $('go').disabled=$('reset').disabled=false;
      reset();
    }catch(e){fail(e);}
  }).catch(fail);
}catch(e){fail(e);}
$('target').addEventListener('submit',e=>{e.preventDefault();plan($('x').valueAsNumber,$('z').valueAsNumber);});
$('reset').addEventListener('click', () => reset({ keepTask: false }));
$('task-select')?.addEventListener('change', (e) => {
  activeTaskId = e.target.value || 'free';
  clearActiveMotionState({ keepRobotPose: true });
  const task = getTaskById(activeTaskId);
  if (task.target) {
    $('x').value = clamp(task.target.x, -getPlayableLimit(), getPlayableLimit()).toFixed(2);
    $('z').value = clamp(task.target.z, -getPlayableLimit(), getPlayableLimit()).toFixed(2);
  } else {
    $('x').value = '0.45';
    $('z').value = '0.65';
  }
  activeFeasibility = evaluateTaskFeasibility({
    task,
    envManager,
    movementMode,
  });
  update(pose, 0, 0, activeFeasibility.feasible ? `${task.code} 已就绪` : `${task.code} 不可行`, activeFeasibility.feasible ? 'ready' : 'infeasible');
  renderTaskPanel(pose);
  syncRunControlButtons();
});
$('run-task')?.addEventListener('click', () => runSelectedTask(activeTaskId));
$('view').addEventListener('click',()=>{if(controls)setView();});
$('play').addEventListener('click',()=>{if(playing){stop();sample(elapsed);}else play();});
$('stop-run')?.addEventListener('click', stopCurrentRun);
$('time').addEventListener('input',()=>{
  if(!motion)return;
  const v=Number($('time').value);
  stop();
  isReplaying = false;
  const targetT = v * motion.duration;
  if (movementMode === 'direct-challenge' && !motion.cancelled && !motion.stoppedManually && targetT > elapsed) {
    const envId = envManager?.currentMeta?.id || 'flat-ground';
    const hit = checkSweptCollisionWindow({
      motion,
      fromTime: elapsed,
      toTime: targetT,
      robot,
      posture,
      poseRig,
      envManager,
      envId,
    });
    if (hit) {
      cancelMotionAtCollision(hit);
      return;
    }
  }
  elapsed = targetT;
  sample(elapsed);
});
$('analyze-motion')?.addEventListener('click', analyzeCurrentMotion);
$('request-ai-btn')?.addEventListener('click', handleRequestAiAnalysis);
$('clear-issue')?.addEventListener('click', () => { clearIssueVisuals(); updateObstacleVisuals(pose.x, pose.z); render(); });
$('live-monitor')?.addEventListener('change', (e) => {
  liveMonitorEnabled = !!e.target.checked;
  const pill = $('live-status');
  if (pill) {
    pill.hidden = !liveMonitorEnabled;
    pill.textContent = '实时监测待机';
    pill.className = 'live-pill';
  }
});
for (const tabBtn of document.querySelectorAll('.eval-tab')) {
  tabBtn.addEventListener('click', () => setActiveEvalTab(tabBtn.dataset.evalTab));
}
$('clear-history-btn')?.addEventListener('click', () => {
  evalHistory = [];
  activeHistoryRunId = null;
  selectedRunAId = '';
  selectedRunBId = '';
  if (motion) motion.evaluatedRunId = null;
  if (currentReport) {
    $('critic-meta').textContent = '历史记录已清空（当前评估视图仅保留在面板中）';
  }
  renderRunHistoryAndSelectors();
  renderRunComparison();
  syncRunControlButtons();
});
$('compare-run-a')?.addEventListener('change', (e) => { selectedRunAId = e.target.value; });
$('compare-run-b')?.addEventListener('change', (e) => { selectedRunBId = e.target.value; });
$('run-compare-btn')?.addEventListener('click', renderRunComparison);
