/* ═══════════════════════════════════════════════════════════════
 *  Site script — uses SimplePhysicsLib (SP)
 *  Part A: Robot-car footer
 *  Part B: 3-DOF robot arm
 * ═══════════════════════════════════════════════════════════════ */

/* ──────────────────────────────────────────────────────────────
 *  PART A  —  Robot Car Footer
 * ────────────────────────────────────────────────────────────── */
const footerSection = document.getElementById('footer-section');
const carEl = document.getElementById('car');
const terrainFillEl = document.getElementById('terrain-fill');
const terrainLineEl = document.getElementById('terrain-surface');
const pupilLeftEl = document.getElementById('pupil-left');
const pupilRightEl = document.getElementById('pupil-right');

let terrainSeed = Math.random() * 1000;
let terrainSegs = [];
let footerW = 0, footerH = 0, footerRect = null;

const CAR_SCALE = 0.55;
const WHEEL_R = 22 * CAR_SCALE;
const WHEEL_OFFSETS = [
  { x: -42 * CAR_SCALE, y: 18 * CAR_SCALE },
  { x: 42 * CAR_SCALE, y: 18 * CAR_SCALE }
];

const carPhys = {
  springK: 4000, dampingC: 900, tractionMu: 1.5,
  engineForce: 2100, maxPen: 12
};

let footerCursorX = 0, footerCursorY = 0;
let footerHidden = false;

// Car physics world
const carWorld = new SP.World({
  gravity: 882, subSteps: 8,
  linearDamping: 0.92, angularDamping: 0.90, constraintIters: 0
});
const carBody = carWorld.addBody(new SP.Body({
  x: 180, y: 120, mass: 12, inertia: 26000, maxSpeed: 600
}));

/* Wheel spring-damper contacts */
function applyWheelContacts(forces, dt) {
  let grounded = 0, totalN = 0;

  for (const off of WHEEL_OFFSETS) {
    const wPos = carBody.localToWorld(off);
    const r = SP.Vec2.rotate(off, carBody.angle);
    let hadContact = false, support = 0;

    for (const seg of terrainSegs) {
      const closest = SP.Collision.closestPointOnSegment(wPos, seg.a, seg.b);
      const sep = SP.Vec2.sub(wPos, closest);
      const dist = SP.Vec2.length(sep);
      const pen = Math.min(WHEEL_R - dist, carPhys.maxPen);
      if (pen <= 0) continue;

      const normal = SP.Vec2.normalize(dist > 1e-6 ? sep : { x: 0, y: -1 });
      const vPt = carBody.velocityAt(wPos);
      const vn = SP.Vec2.dot(vPt, normal);
      const fn = SP.Collision.springDamperForce(pen, vn, carPhys.springK, carPhys.dampingC);
      if (fn <= 0) continue;

      hadContact = true;
      support += fn;
      const fVec = SP.Vec2.scale(normal, fn);
      carBody.applyForceAt(fVec, wPos);
    }
    if (hadContact) { grounded++; totalN += support; }
  }
  return { grounded, totalN };
}

/* Car pre-step: contacts + engine drive */
carWorld.onPreStep = (dt) => {
  const contact = applyWheelContacts({}, dt);
  if (contact.grounded > 0) {
    const err = footerCursorX - carBody.pos.x;
    const tgtV = SP.clamp(err * 2.0, -260, 260);
    const vErr = tgtV - carBody.vel.x;
    let fx = carBody.mass * vErr * 6;
    const tLim = carPhys.tractionMu * contact.totalN;
    fx = SP.clamp(fx, -tLim, tLim);
    fx = SP.clamp(fx, -carPhys.engineForce * 2, carPhys.engineForce * 2);
    carBody.applyForce({ x: fx, y: 0 });
  }
};

/* Car post-step: boundary clamping */
carWorld.onPostStep = () => {
  const hw = 50, hh = 30;
  if (carBody.pos.x < hw) { carBody.pos.x = hw; carBody.vel.x = Math.max(carBody.vel.x, 0); }
  if (carBody.pos.x > footerW - hw) { carBody.pos.x = footerW - hw; carBody.vel.x = Math.min(carBody.vel.x, 0); }
  if (carBody.pos.y < hh) { carBody.pos.y = hh; carBody.vel.y = Math.max(carBody.vel.y, 0); }
  if (carBody.pos.y > footerH - hh) { carBody.pos.y = footerH - hh; carBody.vel.y = 0; }
};

/* Terrain generation */
function buildTerrain() {
  footerRect = footerSection.getBoundingClientRect();
  footerW = footerSection.clientWidth;
  footerH = footerSection.clientHeight;

  const baseY = footerH - 80, amp = 50, margin = 20;
  const nPts = Math.max(40, Math.ceil(footerW / 22));
  const pts = [];
  for (let i = 0; i <= nPts; i++) {
    const t = i / nPts;
    const x = margin + t * (footerW - 2 * margin);
    const n = SP.Noise.fbm(t * 5.5, terrainSeed, 4, 2.0, 0.45);
    const edge = Math.min(t * 6, (1 - t) * 6, 1.0);
    pts.push({ x, y: baseY - n * amp * edge });
  }

  terrainSegs = [];
  for (let i = 0; i < pts.length - 1; i++) terrainSegs.push({ a: pts[i], b: pts[i + 1] });

  const btm = footerH + 10;
  let fill = `M ${pts[0].x} ${btm}`, line = `M ${pts[0].x} ${pts[0].y}`;
  for (const p of pts) { fill += ` L ${p.x} ${p.y}`; line += ` L ${p.x} ${p.y}`; }
  fill += ` L ${pts[pts.length - 1].x} ${btm} Z`;
  terrainFillEl.setAttribute('d', fill);
  terrainLineEl.setAttribute('d', line);

  const si = Math.min(4, pts.length - 1);
  carBody.pos.x = pts[si].x;
  carBody.pos.y = pts[si].y - (WHEEL_OFFSETS[0].y + WHEEL_R);
  carBody.vel.x = 0; carBody.vel.y = 0;
  carBody.angle = 0; carBody.omega = 0;
  footerCursorX = carBody.pos.x;
}

function renderCar() {
  carEl.style.left = `${carBody.pos.x}px`;
  carEl.style.top = `${carBody.pos.y}px`;
  carEl.style.transform = `translate(-50%,-50%) scale(${CAR_SCALE}) rotate(${carBody.angle}rad)`;

  // Eye tracking
  const dx = footerCursorX - carBody.pos.x;
  const dy = footerCursorY - carBody.pos.y;
  const c = Math.cos(-carBody.angle), s = Math.sin(-carBody.angle);
  const lx = dx * c - dy * s, ly = dx * s + dy * c;
  const d = Math.hypot(lx, ly), mx = 3.5;
  let ox = 0, oy = 0;
  if (d > 1) { ox = (lx / d) * mx; oy = (ly / d) * mx; }
  const pt = `translate(calc(-50% + ${ox.toFixed(1)}px), calc(-50% + ${oy.toFixed(1)}px))`;
  pupilLeftEl.style.transform = pt;
  pupilRightEl.style.transform = pt;
}

/* ──────────────────────────────────────────────────────────────
 *  PART B  —  3-DOF Robot Arm  (physics-based with PD control)
 * ────────────────────────────────────────────────────────────── */
const armSection = document.getElementById('arm-section');
const armSvg = document.getElementById('arm-svg');

// Arm configuration
const LINK_LENGTHS = [220, 180, 110];   // upper arm, forearm, hand (px)
const LINK_WIDTH = 14;
const JOINT_RADIUS = 8;

// Arm base position (updated on resize)
let armBaseX = 0, armBaseY = 0;
let armW = 0, armH = 0, armRect = null;
let armCursorX = 0, armCursorY = 0;

// IK target angles (what CCD produces)
const ikAngles = [0, 0, 0];

const DEG = Math.PI / 180;

// Joint limits (relative for elbow/wrist) and passive friction
const ARM_JOINT_LIMITS = [
  { min: -160 * DEG, max: 160 * DEG },  // shoulder absolute
  { min: -150 * DEG, max: 150 * DEG },   // elbow relative to shoulder
  { min: -120 * DEG, max: 120 * DEG }   // wrist relative to elbow
];

const armFriction = [
  { viscous: 180000, coulomb: 220000 },
  { viscous: 90000, coulomb: 120000 },
  { viscous: 50000, coulomb: 70000 }
];

function wrapPi(a) {
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a < -Math.PI) a += 2 * Math.PI;
  return a;
}

function clampArmAnglesInPlace(angles) {
  angles[0] = SP.clamp(wrapPi(angles[0]), ARM_JOINT_LIMITS[0].min, ARM_JOINT_LIMITS[0].max);
  for (let i = 1; i < 3; i++) {
    const rel = wrapPi(angles[i] - angles[i - 1]);
    const relClamped = SP.clamp(rel, ARM_JOINT_LIMITS[i].min, ARM_JOINT_LIMITS[i].max);
    angles[i] = angles[i - 1] + relClamped;
  }
}

function normalizeVec(x, y) {
  const len = Math.hypot(x, y);
  if (len < 1e-9) return { x: 0, y: -1 };
  return { x: x / len, y: y / len };
}

function buildJointPositionsFromAngles(angles) {
  const pts = [{ x: armBaseX, y: armBaseY }];
  for (let i = 0; i < 3; i++) {
    const prev = pts[i];
    pts.push({
      x: prev.x + LINK_LENGTHS[i] * Math.sin(angles[i]),
      y: prev.y - LINK_LENGTHS[i] * Math.cos(angles[i])
    });
  }
  return pts;
}

function buildAnglesFromJointPositions(pts) {
  const angles = [0, 0, 0];
  for (let i = 0; i < 3; i++) {
    const dx = pts[i + 1].x - pts[i].x;
    const dy = pts[i + 1].y - pts[i].y;
    angles[i] = Math.atan2(dx, -dy);
  }
  return angles;
}

function projectJointLimitsOnPositions(pts) {
  const angles = buildAnglesFromJointPositions(pts);
  clampArmAnglesInPlace(angles);
  const rebuilt = buildJointPositionsFromAngles(angles);
  for (let i = 0; i < 4; i++) {
    pts[i].x = rebuilt[i].x;
    pts[i].y = rebuilt[i].y;
  }
}

function applyJointLimitTorques() {
  const limitK = [180000000, 140000000, 90000000];
  const limitD = [1800000, 1300000, 850000];

  // Shoulder absolute limit
  {
    const b0 = armBodies[0];
    const a0 = b0.angle;
    if (a0 > ARM_JOINT_LIMITS[0].max) {
      const pen = a0 - ARM_JOINT_LIMITS[0].max;
      const tau = -limitK[0] * pen - limitD[0] * Math.max(0, b0.omega);
      b0.applyTorque(tau);
    } else if (a0 < ARM_JOINT_LIMITS[0].min) {
      const pen = ARM_JOINT_LIMITS[0].min - a0;
      const tau = limitK[0] * pen + limitD[0] * Math.max(0, -b0.omega);
      b0.applyTorque(tau);
    }
  }

  // Elbow + wrist relative limits
  for (let i = 1; i < 3; i++) {
    const parent = armBodies[i - 1];
    const body = armBodies[i];
    const rel = body.angle - parent.angle;
    const relOmega = body.omega - parent.omega;

    if (rel > ARM_JOINT_LIMITS[i].max) {
      const pen = rel - ARM_JOINT_LIMITS[i].max;
      const tau = -limitK[i] * pen - limitD[i] * Math.max(0, relOmega);
      body.applyTorque(tau);
      parent.applyTorque(-tau);
    } else if (rel < ARM_JOINT_LIMITS[i].min) {
      const pen = ARM_JOINT_LIMITS[i].min - rel;
      const tau = limitK[i] * pen + limitD[i] * Math.max(0, -relOmega);
      body.applyTorque(tau);
      parent.applyTorque(-tau);
    }
  }
}

// PD controller gains per joint
// Tuned so natural freq ≈ 40 rad/s, near-critical damping
const armPD = [
  { kp: 420000000, kd: 400000 },   // shoulder
  { kp: 66000000, kd: 60000 },   // elbow
  { kp: 7200000, kd: 10000 }    // wrist
];

// Arm physics world (low gravity for natural droop feel)
const armWorld = new SP.World({
  gravity: 120, subSteps: 16,
  linearDamping: 0.96, angularDamping: 0.92, constraintIters: 16
});

// Create 3 link bodies (mass decreases toward end)
const linkMasses = [1.0, 0.6, 0.3];
function linkInertia(mass, len) { return mass * len * len / 12; }

const armBodies = [];
const armJoints = [];
let pinJoint = null;

function buildArm() {
  armW = armSection.clientWidth;
  armH = armSection.clientHeight;
  armRect = armSection.getBoundingClientRect();
  armBaseX = armW * 0.75;
  armBaseY = armH - 60;   // 60px from bottom for pedestal

  // Clear previous
  armWorld.bodies.length = 0;
  armWorld.joints.length = 0;
  armBodies.length = 0;
  armJoints.length = 0;

  // Create link bodies positioned straight up from base
  let y = armBaseY;
  for (let i = 0; i < 3; i++) {
    const len = LINK_LENGTHS[i];
    y -= len / 2;
    const b = armWorld.addBody(new SP.Body({
      x: armBaseX, y: y,
      mass: linkMasses[i],
      inertia: linkInertia(linkMasses[i], len),
      maxSpeed: 800
    }));
    armBodies.push(b);
    y -= len / 2;
  }

  // Pin link 0 base to the section
  pinJoint = armWorld.addJoint(new SP.PinJoint(
    armBodies[0],
    { x: 0, y: LINK_LENGTHS[0] / 2 },   // bottom of link 0 in local frame
    { x: armBaseX, y: armBaseY }          // fixed world point
  ));

  // Revolute joints connecting links
  for (let i = 0; i < 2; i++) {
    const topOfCurr = { x: 0, y: -LINK_LENGTHS[i] / 2 };
    const botOfNext = { x: 0, y: LINK_LENGTHS[i + 1] / 2 };
    armJoints.push(armWorld.addJoint(
      new SP.RevoluteJoint(armBodies[i], topOfCurr, armBodies[i + 1], botOfNext)
    ));
  }

  // Reset IK angles
  ikAngles[0] = 0; ikAngles[1] = 0; ikAngles[2] = 0;
  armCursorX = armBaseX;
  armCursorY = armBaseY - 200;
}

/* CCD Inverse Kinematics */
function solveCCD(targetX, targetY, iterations) {
  const angles = ikAngles.slice();

  for (let iter = 0; iter < iterations; iter++) {
    for (let i = 2; i >= 0; i--) {
      const curJoint = getJointPosition(angles, i);
      const endEffector = getEndEffector(angles);

      const toEnd = { x: endEffector.x - curJoint.x, y: endEffector.y - curJoint.y };
      const toTarget = { x: targetX - curJoint.x, y: targetY - curJoint.y };

      const distEnd = Math.hypot(toEnd.x, toEnd.y);
      const distTarget = Math.hypot(toTarget.x, toTarget.y);
      if (distEnd < 1e-4 || distTarget < 1e-4) continue;

      const angE = Math.atan2(toEnd.x, -toEnd.y);
      const angT = Math.atan2(toTarget.x, -toTarget.y);
      let diff = angT - angE;
      while (diff > Math.PI) diff -= 2 * Math.PI;
      while (diff < -Math.PI) diff += 2 * Math.PI;

      angles[i] += diff;
      clampArmAnglesInPlace(angles);
    }

    const finalEff = getEndEffector(angles);
    if (Math.hypot(finalEff.x - targetX, finalEff.y - targetY) < 0.75) break;
  }

  ikAngles[0] = angles[0];
  ikAngles[1] = angles[1];
  ikAngles[2] = angles[2];
}

/** Get world position of joint i (base of link i). */
function getJointPosition(angles, jointIdx) {
  let x = armBaseX, y = armBaseY;
  for (let i = 0; i < jointIdx; i++) {
    x += LINK_LENGTHS[i] * Math.sin(angles[i]);
    y -= LINK_LENGTHS[i] * Math.cos(angles[i]);
  }
  return { x, y };
}

/** Get world position of end effector (tip of last link). */
function getEndEffector(angles) {
  let x = armBaseX, y = armBaseY;
  for (let i = 0; i < 3; i++) {
    x += LINK_LENGTHS[i] * Math.sin(angles[i]);
    y -= LINK_LENGTHS[i] * Math.cos(angles[i]);
  }
  return { x, y };
}

/* PD torque controllers — drive bodies toward IK target angles */
armWorld.onPreStep = (dt) => {
  for (let i = 0; i < 3; i++) {
    const body = armBodies[i];
    const target = ikAngles[i];
    let err = wrapPi(target - body.angle);

    const pd = armPD[i];
    const jointOmega = i === 0 ? body.omega : (body.omega - armBodies[i - 1].omega);
    const friction = -armFriction[i].viscous * jointOmega
      - armFriction[i].coulomb * Math.tanh(jointOmega / 0.35);
    const torque = pd.kp * err - pd.kd * body.omega + friction;
    body.applyTorque(torque);
  }

  applyJointLimitTorques();
};

armWorld.onPostStep = () => {
  for (let i = 0; i < 3; i++) ikAngles[i] = wrapPi(ikAngles[i]);
};

/* Arm SVG rendering */
function renderArm() {
  const positions = [{ x: armBaseX, y: armBaseY }];
  for (let i = 0; i < 3; i++) {
    const prev = positions[i];
    const b = armBodies[i];
    positions.push({
      x: prev.x + LINK_LENGTHS[i] * Math.sin(b.angle),
      y: prev.y - LINK_LENGTHS[i] * Math.cos(b.angle)
    });
  }

  let svg = '';

  // Reach envelope hint circle (faint)
  const totalReach = LINK_LENGTHS[0] + LINK_LENGTHS[1] + LINK_LENGTHS[2];
  svg += `<circle cx="${armBaseX}" cy="${armBaseY}" r="${totalReach}" class="arm-reach"/>`;

  // Links
  for (let i = 0; i < 3; i++) {
    const a = positions[i], b = positions[i + 1];
    svg += `<line x1="${a.x}" y1="${a.y}" x2="${b.x}" y2="${b.y}" class="arm-link arm-link-${i}"/>`;
  }

  // Joints
  for (let i = 0; i <= 3; i++) {
    const p = positions[i];
    const cls = i === 3 ? 'arm-effector' : 'arm-joint';
    const r = i === 3 ? 6 : JOINT_RADIUS - i;
    svg += `<circle cx="${p.x}" cy="${p.y}" r="${r}" class="${cls}"/>`;
  }

  // Target indicator
  svg += `<circle cx="${armCursorX}" cy="${armCursorY}" r="4" class="arm-target"/>`;
  svg += `<circle cx="${armCursorX}" cy="${armCursorY}" r="12" class="arm-target-ring"/>`;

  armSvg.innerHTML = svg;
}

/* ──────────────────────────────────────────────────────────────
 *  PART C  —  Navigation Robot (SLAM + A* + Pure Pursuit + VFH)
 * ────────────────────────────────────────────────────────────── */
const navSection = document.getElementById('nav-section');
const navCanvas = document.getElementById('nav-canvas');
const navRobotEl = document.getElementById('nav-robot');
const navCtx = navCanvas.getContext('2d');

// ── LiDAR configuration ──
const LIDAR_RAYS = 72;
const LIDAR_RANGE = 250;
const ROBOT_R = 14;
const OBS_PAD = 12;
const NAV_MAX_SPEED = 160;

// ── Costmap configuration ──
const GRID_COLS = 24;            // fixed cell count (cell size scales with section)
const GRID_ROWS = 16;
let cellW = 0, cellH = 0;
const globalCostmap = new Uint8Array(GRID_COLS * GRID_ROWS);  // 0=free → 100=occupied

const LOCAL_GRID = 10;          // 10×10 local grid
const LOCAL_RANGE = 120;         // px radius around robot
const localCostmap = new Uint8Array(LOCAL_GRID * LOCAL_GRID);

// ── A* pathfinding ──
let globalPath = [];             // [{x,y}, ...] in world coords
let lastPathTime = 0;
const PATH_INTERVAL = 250;       // replan every 250ms

// ── Pure Pursuit ──
const LOOKAHEAD = 80;            // px lookahead on path

// ── VFH (local planner) ──
const REPEL_DIST = 80;
const REPEL_K = 3.0;

// ── Robot state ──
const trueBot = { x: 60, y: 60, angle: 0, vx: 0, vy: 0 };
const navBot = { x: 60, y: 60, angle: 0, vx: 0, vy: 0 };
let navW = 0, navH = 0, navRect = null;
let navCursorX = 0, navCursorY = 0;
let navObstacles = [];

// ── Map popup ──
let mapPopupOpen = false;
const mapPopupEl = document.createElement('div');
mapPopupEl.id = 'map-popup';
mapPopupEl.innerHTML = `
  <p class="map-popup-title">SLAM Map</p>
  <div class="map-popup-row">
    <div>
      <p class="map-popup-label">Global</p>
      <canvas id="map-global-canvas"></canvas>
    </div>
    <div>
      <p class="map-popup-label">Local</p>
      <canvas id="map-local-canvas"></canvas>
    </div>
  </div>`;
navSection.appendChild(mapPopupEl);

const MAP_SCALE = 8;
const mapGlobalCanvas = document.getElementById('map-global-canvas');
const mapLocalCanvas = document.getElementById('map-local-canvas');
mapGlobalCanvas.width = GRID_COLS * MAP_SCALE;
mapGlobalCanvas.height = GRID_ROWS * MAP_SCALE;
mapLocalCanvas.width = LOCAL_GRID * MAP_SCALE;
mapLocalCanvas.height = LOCAL_GRID * MAP_SCALE;
const mapGlobalCtx = mapGlobalCanvas.getContext('2d');
const mapLocalCtx = mapLocalCanvas.getContext('2d');

function toggleMapPopup() {
  mapPopupOpen = !mapPopupOpen;
  mapPopupEl.style.display = mapPopupOpen ? 'block' : 'none';
}

/* ── MinHeap (for A*) ── */
class MinHeap {
  constructor() { this.d = []; }
  get length() { return this.d.length; }
  push(n) { this.d.push(n); this._up(this.d.length - 1); }
  pop() {
    const top = this.d[0], last = this.d.pop();
    if (this.d.length > 0) { this.d[0] = last; this._down(0); }
    return top;
  }
  _up(i) {
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (this.d[p].f <= this.d[i].f) break;
      [this.d[p], this.d[i]] = [this.d[i], this.d[p]];
      i = p;
    }
  }
  _down(i) {
    const n = this.d.length;
    while (true) {
      let s = i, l = 2 * i + 1, r = 2 * i + 2;
      if (l < n && this.d[l].f < this.d[s].f) s = l;
      if (r < n && this.d[r].f < this.d[s].f) s = r;
      if (s === i) break;
      [this.d[s], this.d[i]] = [this.d[i], this.d[s]];
      i = s;
    }
  }
}

/* ── Build / Reset ── */
function buildNav() {
  navW = navSection.clientWidth;
  navH = navSection.clientHeight;
  navRect = navSection.getBoundingClientRect();
  navCanvas.width = navW;
  navCanvas.height = navH;

  cellW = navW / GRID_COLS;
  cellH = navH / GRID_ROWS;

  // Init costmaps to 0 (unknown / free)
  globalCostmap.fill(0);
  localCostmap.fill(0);

  // Cache obstacle rects
  navObstacles = [];
  const allElements = navSection.querySelectorAll('*');
  const obstacleEls = Array.from(allElements).filter(el =>
    Array.from(el.classList).some(cls => cls.endsWith('collision') || cls.endsWith('colliision'))
  );
  for (const el of obstacleEls) {
    const r = el.getBoundingClientRect();
    navObstacles.push({
      minX: r.left - navRect.left - OBS_PAD,
      minY: r.top - navRect.top - OBS_PAD,
      maxX: r.right - navRect.left + OBS_PAD,
      maxY: r.bottom - navRect.top + OBS_PAD,
    });
  }

  trueBot.x = 60; trueBot.y = navH - 60;
  trueBot.vx = 0; trueBot.vy = 0;
  trueBot.angle = 0;
  navBot.x = trueBot.x; navBot.y = trueBot.y;
  navBot.vx = 0; navBot.vy = 0;
  navBot.angle = trueBot.angle;
  navCursorX = navW / 2;
  navCursorY = navH / 2;
  globalPath = [];
  lastPathTime = 0;
}

/* ── Ray-AABB (kept from before) ── */
function rayAABB(ox, oy, dx, dy, minX, minY, maxX, maxY) {
  let tmin = 0, tmax = 1e9;
  if (Math.abs(dx) > 1e-8) {
    let t1 = (minX - ox) / dx, t2 = (maxX - ox) / dx;
    if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
    tmin = Math.max(tmin, t1); tmax = Math.min(tmax, t2);
  } else if (ox < minX || ox > maxX) return Infinity;
  if (Math.abs(dy) > 1e-8) {
    let t1 = (minY - oy) / dy, t2 = (maxY - oy) / dy;
    if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
    tmin = Math.max(tmin, t1); tmax = Math.min(tmax, t2);
  } else if (oy < minY || oy > maxY) return Infinity;
  if (tmin > tmax || tmax < 0) return Infinity;
  return tmin > 0 ? tmin : tmax;
}

/* ── Cast LiDAR (kept from before) ── */
function castLidar() {
  const distances = new Float32Array(LIDAR_RAYS);
  const rx = trueBot.x, ry = trueBot.y;
  for (let i = 0; i < LIDAR_RAYS; i++) {
    const angle = (i / LIDAR_RAYS) * Math.PI * 2;
    const dx = Math.cos(angle), dy = Math.sin(angle);
    let minD = LIDAR_RANGE;
    if (dx > 1e-8) minD = Math.min(minD, (navW - rx) / dx);
    if (dx < -1e-8) minD = Math.min(minD, -rx / dx);
    if (dy > 1e-8) minD = Math.min(minD, (navH - ry) / dy);
    if (dy < -1e-8) minD = Math.min(minD, -ry / dy);
    for (const obs of navObstacles) {
      const d = rayAABB(rx, ry, dx, dy, obs.minX, obs.minY, obs.maxX, obs.maxY);
      if (d < minD) minD = d;
    }
    distances[i] = Math.max(0, minD);
  }
  return distances;
}

/* ═══════════════════════════════════════════════════════════════
 *  SLAM — Occupancy Grid Mapping from LiDAR
 * ═══════════════════════════════════════════════════════════════ */

/** Bresenham line trace on the global grid.
 *  Marks cells along the ray as free, and the hit cell as occupied. */
function traceRayOnGrid(x0, y0, x1, y1, hasHit) {
  const dx = Math.abs(x1 - x0), dy = Math.abs(y1 - y0);
  const sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
  let err = dx - dy, cx = x0, cy = y0;

  while (true) {
    if (cx >= 0 && cx < GRID_COLS && cy >= 0 && cy < GRID_ROWS) {
      const idx = cy * GRID_COLS + cx;
      if (cx === x1 && cy === y1 && hasHit) {
        // Hit cell → increase occupancy (capped at 100)
        globalCostmap[idx] = Math.min(100, globalCostmap[idx] + 32);
      }
      // } else {
      //   // Ray passed through → decrease occupancy (free space)
      //   globalCostmap[idx] = Math.max(0, globalCostmap[idx] > 0.1 ? globalCostmap[idx] - 0.1 : 0);
      // }
    }
    if (cx === x1 && cy === y1) break;
    const e2 = 2 * err;
    if (e2 > -dy) { err -= dy; cx += sx; }
    if (e2 < dx) { err += dx; cy += sy; }
  }
}

/** Update global costmap from current lidar scan + robot odometry. */
function updateGlobalCostmap(lidar) {
  const rx = navBot.x, ry = navBot.y;
  const rc = Math.floor(rx / cellW), rr = Math.floor(ry / cellH);

  for (let i = 0; i < LIDAR_RAYS; i++) {
    const angle = (i / LIDAR_RAYS) * Math.PI * 2;
    const dist = lidar[i];
    const hitX = rx + Math.cos(angle) * dist;
    const hitY = ry + Math.sin(angle) * dist;
    const hc = SP.clamp(Math.floor(hitX / cellW), 0, GRID_COLS - 1);
    const hr = SP.clamp(Math.floor(hitY / cellH), 0, GRID_ROWS - 1);
    const hasHit = dist < LIDAR_RANGE - 1;
    traceRayOnGrid(rc, rr, hc, hr, hasHit);
  }
}

/** Update local costmap (10×10 grid centred on robot) from lidar. */
function updateLocalCostmap(lidar) {
  localCostmap.fill(0);
  const localCellSize = (LOCAL_RANGE * 2) / LOCAL_GRID;

  for (let i = 0; i < LIDAR_RAYS; i++) {
    const angle = (i / LIDAR_RAYS) * Math.PI * 2;
    const dist = Math.min(lidar[i], LOCAL_RANGE);
    if (dist < LOCAL_RANGE) {
      const lx = Math.cos(angle) * dist;
      const ly = Math.sin(angle) * dist;
      const lc = Math.floor((lx + LOCAL_RANGE) / localCellSize);
      const lr = Math.floor((ly + LOCAL_RANGE) / localCellSize);
      if (lc >= 0 && lc < LOCAL_GRID && lr >= 0 && lr < LOCAL_GRID) {
        localCostmap[lr * LOCAL_GRID + lc] = 100;
      }
    }
  }
}

/* ═══════════════════════════════════════════════════════════════
 *  A* Global Planner
 * ═══════════════════════════════════════════════════════════════ */

function heuristic(c1, r1, c2, r2) {
  const dc = Math.abs(c1 - c2), dr = Math.abs(r1 - r2);
  return Math.max(dc, dr) + 0.414 * Math.min(dc, dr);   // octile
}

function runAstar() {
  const sc = SP.clamp(Math.floor(navBot.x / cellW), 0, GRID_COLS - 1);
  const sr = SP.clamp(Math.floor(navBot.y / cellH), 0, GRID_ROWS - 1);
  const gc = SP.clamp(Math.floor(navCursorX / cellW), 0, GRID_COLS - 1);
  const gr = SP.clamp(Math.floor(navCursorY / cellH), 0, GRID_ROWS - 1);

  const N = GRID_COLS * GRID_ROWS;
  const OBSTACLE_THRESH = 20;
  const open = new MinHeap();
  const gScore = new Float32Array(N).fill(Infinity);
  const cameFrom = new Int32Array(N).fill(-1);
  const closed = new Uint8Array(N);

  const sk = sr * GRID_COLS + sc;
  const gk = gr * GRID_COLS + gc;
  gScore[sk] = 0;
  open.push({ key: sk, f: heuristic(sc, sr, gc, gr) });

  const dirs = [[-1, 0], [1, 0], [0, -1], [0, 1], [-1, -1], [-1, 1], [1, -1], [1, 1]];

  while (open.length > 0) {
    const cur = open.pop();
    if (cur.key === gk) break;
    if (closed[cur.key]) continue;
    closed[cur.key] = 1;

    const cc = cur.key % GRID_COLS;
    const cr = (cur.key - cc) / GRID_COLS;

    for (const [dc, dr] of dirs) {
      const nc = cc + dc, nr = cr + dr;
      if (nc < 0 || nc >= GRID_COLS || nr < 0 || nr >= GRID_ROWS) continue;
      const nk = nr * GRID_COLS + nc;
      if (closed[nk]) continue;
      if (globalCostmap[nk] > OBSTACLE_THRESH) continue;

      const diagCost = (dc !== 0 && dr !== 0) ? 1.414 : 1.0;
      // Prefer explored free space over unknown (slight cost for higher values)
      const cellCost = 1 + globalCostmap[nk] * 0.02;
      const tentG = gScore[cur.key] + diagCost * cellCost;

      if (tentG < gScore[nk]) {
        cameFrom[nk] = cur.key;
        gScore[nk] = tentG;
        open.push({ key: nk, f: tentG + heuristic(nc, nr, gc, gr) });
      }
    }
  }

  // Reconstruct path as world-space waypoints
  if (cameFrom[gk] === -1 && sk !== gk) return [];
  const path = [];
  let k = gk;
  while (k !== -1) {
    const c = k % GRID_COLS;
    const r = (k - c) / GRID_COLS;
    path.unshift({ x: (c + 0.5) * cellW, y: (r + 0.5) * cellH });
    k = cameFrom[k];
  }
  return path;
}

/* ═══════════════════════════════════════════════════════════════
 *  Pure Pursuit — pick lookahead point on global path
 * ═══════════════════════════════════════════════════════════════ */

function getPursuitTarget() {
  if (globalPath.length === 0) return { x: navCursorX, y: navCursorY };

  // Find the first path waypoint beyond LOOKAHEAD distance from robot
  for (let i = 0; i < globalPath.length; i++) {
    const d = Math.hypot(globalPath[i].x - navBot.x, globalPath[i].y - navBot.y);
    if (d >= LOOKAHEAD) return globalPath[i];
  }
  // All within lookahead → aim for the end
  return globalPath[globalPath.length - 1];
}

/* ═══════════════════════════════════════════════════════════════
 *  Main Navigation Update (called each frame)
 * ═══════════════════════════════════════════════════════════════ */

function updateNavRobot(dt) {
  const lidar = castLidar();

  // ── 0. SLAM Scan Matching (Localizer) ──
  // navBot holds odometry projection from last frame. Align to map.
  let bestScore = -1, bestX = navBot.x, bestY = navBot.y;
  for (let ox = -8; ox <= 8; ox += 2) {
    for (let oy = -8; oy <= 8; oy += 2) {
      const cx = navBot.x + ox, cy = navBot.y + oy;
      let score = 0;
      for (let i = 0; i < LIDAR_RAYS; i++) {
        if (lidar[i] >= LIDAR_RANGE - 1) continue;
        const a = (i / LIDAR_RAYS) * Math.PI * 2;
        const c = Math.floor((cx + lidar[i] * Math.cos(a)) / cellW);
        const r = Math.floor((cy + lidar[i] * Math.sin(a)) / cellH);
        if (c >= 0 && c < GRID_COLS && r >= 0 && r < GRID_ROWS) {
          score += globalCostmap[r * GRID_COLS + c];
        }
      }
      if (score > bestScore) { bestScore = score; bestX = cx; bestY = cy; }
    }
  }
  if (bestScore > 0) { navBot.x = bestX; navBot.y = bestY; }

  // ── 1. SLAM: update costmaps from lidar ──
  updateGlobalCostmap(lidar);
  updateLocalCostmap(lidar);

  // ── 2. Global planner: periodic A* replan ──
  const now = performance.now();
  if (now - lastPathTime > PATH_INTERVAL) {
    lastPathTime = now;
    globalPath = runAstar();
  }

  // ── 3. Pure pursuit: get lookahead target on global path ──
  const pursuit = getPursuitTarget();

  // ── 4. VFH local planner: steer toward pursuit target ──
  const goalDx = pursuit.x - navBot.x;
  const goalDy = pursuit.y - navBot.y;
  const goalDist = Math.hypot(goalDx, goalDy);
  const goalAngle = Math.atan2(goalDy, goalDx);

  let targetVx = 0, targetVy = 0;

  if (goalDist > 5) {
    const FREE_THRESH = ROBOT_R + 15;
    const WINDOW = 4;

    let bestAngle = goalAngle;
    let bestScore = -Infinity;

    for (let i = 0; i < LIDAR_RAYS; i++) {
      let minDist = Infinity;
      for (let j = -WINDOW; j <= WINDOW; j++) {
        const idx = ((i + j) % LIDAR_RAYS + LIDAR_RAYS) % LIDAR_RAYS;
        minDist = Math.min(minDist, lidar[idx]);
      }
      if (minDist < FREE_THRESH) continue;

      const sectorAngle = (i / LIDAR_RAYS) * Math.PI * 2;
      let diff = goalAngle - sectorAngle;
      while (diff > Math.PI) diff -= 2 * Math.PI;
      while (diff < -Math.PI) diff += 2 * Math.PI;

      const score = -Math.abs(diff) + minDist * 0.002;
      if (score > bestScore) { bestScore = score; bestAngle = sectorAngle; }
    }

    // Slow down near the final cursor goal (not just the pursuit point)
    const cursorDist = Math.hypot(navCursorX - navBot.x, navCursorY - navBot.y);
    const goalFactor = SP.clamp(cursorDist / 60, 0.15, 1);
    const speed = NAV_MAX_SPEED * goalFactor;

    targetVx = Math.cos(bestAngle) * speed;
    targetVy = Math.sin(bestAngle) * speed;

    // Repulsive nudge
    for (let i = 0; i < LIDAR_RAYS; i++) {
      if (lidar[i] < REPEL_DIST) {
        const a = (i / LIDAR_RAYS) * Math.PI * 2;
        const t = (REPEL_DIST - lidar[i]) / REPEL_DIST;
        targetVx -= Math.cos(a) * REPEL_K * t * t;
        targetVy -= Math.sin(a) * REPEL_K * t * t;
      }
    }

    const tSpeed = Math.hypot(targetVx, targetVy);
    if (tSpeed > NAV_MAX_SPEED) {
      targetVx *= NAV_MAX_SPEED / tSpeed;
      targetVy *= NAV_MAX_SPEED / tSpeed;
    }
  }

  // ── 5. Motion update ──
  const alpha = 1 - Math.exp(-6 * dt);
  
  trueBot.vx += (targetVx - trueBot.vx) * alpha;
  trueBot.vy += (targetVy - trueBot.vy) * alpha;
  trueBot.x += trueBot.vx * dt;
  trueBot.y += trueBot.vy * dt;

  trueBot.x = SP.clamp(trueBot.x, ROBOT_R, navW - ROBOT_R);
  trueBot.y = SP.clamp(trueBot.y, ROBOT_R, navH - ROBOT_R);

  for (const obs of navObstacles) {
    if (trueBot.x > obs.minX && trueBot.x < obs.maxX &&
      trueBot.y > obs.minY && trueBot.y < obs.maxY) {
      const dL = trueBot.x - obs.minX, dR = obs.maxX - trueBot.x;
      const dT = trueBot.y - obs.minY, dB = obs.maxY - trueBot.y;
      const m = Math.min(dL, dR, dT, dB);
      if (m === dL) trueBot.x = obs.minX;
      else if (m === dR) trueBot.x = obs.maxX;
      else if (m === dT) trueBot.y = obs.minY;
      else trueBot.y = obs.maxY;
    }
  }

  const speed = Math.hypot(trueBot.vx, trueBot.vy);
  if (speed > 2) {
    const targetA = Math.atan2(trueBot.vy, trueBot.vx);
    let diff = targetA - trueBot.angle;
    while (diff > Math.PI) diff -= 2 * Math.PI;
    while (diff < -Math.PI) diff += 2 * Math.PI;
    trueBot.angle += diff * Math.min(1, 8 * dt);
  }

  // Odometry update for SLAM estimate (Simulating Wheel Encoders)
  // We use the true physical velocity which naturally stops when the robot hits a wall.
  navBot.vx = trueBot.vx;
  navBot.vy = trueBot.vy;
  navBot.x += navBot.vx * dt;
  navBot.y += navBot.vy * dt;
  navBot.angle = trueBot.angle;

  // ── 6. Render ──
  renderNavBot(lidar);
  renderMapPopup();
}

/* ═══════════════════════════════════════════════════════════════
 *  Rendering
 * ═══════════════════════════════════════════════════════════════ */

function renderNavBot(lidar) {
  navCtx.clearRect(0, 0, navW, navH);
  const rx = trueBot.x, ry = trueBot.y;

  // Lidar range circle
  navCtx.strokeStyle = 'rgba(255, 60, 60, 0.04)';
  navCtx.lineWidth = 1;
  navCtx.setLineDash([4, 8]);
  navCtx.beginPath();
  navCtx.arc(rx, ry, LIDAR_RANGE, 0, Math.PI * 2);
  navCtx.stroke();
  navCtx.setLineDash([]);

  // Lidar rays
  for (let i = 0; i < LIDAR_RAYS; i++) {
    const a = (i / LIDAR_RAYS) * Math.PI * 2;
    const d = lidar[i];
    const ex = rx + Math.cos(a) * d;
    const ey = ry + Math.sin(a) * d;
    const t = 1 - d / LIDAR_RANGE;
    const r = Math.floor(80 + 175 * t);
    const g = Math.floor(200 * (1 - t * 0.8));
    navCtx.strokeStyle = `rgba(${r}, ${g}, 60, ${0.06 + 0.3 * t})`;
    navCtx.lineWidth = 1;
    navCtx.beginPath(); navCtx.moveTo(rx, ry); navCtx.lineTo(ex, ey); navCtx.stroke();
    if (d < LIDAR_RANGE - 1) {
      navCtx.fillStyle = `rgba(${r}, ${g}, 60, ${0.2 + 0.6 * t})`;
      navCtx.beginPath(); navCtx.arc(ex, ey, 2, 0, Math.PI * 2); navCtx.fill();
    }
  }

  // A* global path
  // Removed lookahead point and global path visibliy on page, might add that back later
  // if (globalPath.length > 1) {
  //   navCtx.strokeStyle = 'rgba(0, 255, 120, 0.15)';
  //   navCtx.lineWidth = 2;
  //   navCtx.setLineDash([6, 4]);
  //   navCtx.beginPath();
  //   navCtx.moveTo(globalPath[0].x, globalPath[0].y);
  //   for (let i = 1; i < globalPath.length; i++) {
  //     navCtx.lineTo(globalPath[i].x, globalPath[i].y);
  //   }
  //   navCtx.stroke();
  //   navCtx.setLineDash([]);
  // }

  // Pure pursuit lookahead point
  // const pursuit = getPursuitTarget();
  // navCtx.fillStyle = 'rgba(0, 255, 120, 0.35)';
  // navCtx.beginPath();
  // navCtx.arc(pursuit.x, pursuit.y, 5, 0, Math.PI * 2);
  // navCtx.fill();
  // navCtx.strokeStyle = 'rgba(0, 255, 120, 0.15)';
  // navCtx.lineWidth = 1;
  // navCtx.beginPath();
  // navCtx.arc(pursuit.x, pursuit.y, 12, 0, Math.PI * 2);
  // navCtx.stroke();

  // Lookahead radius (dashed circle around robot)
  navCtx.strokeStyle = 'rgba(0, 255, 120, 0.06)';
  navCtx.setLineDash([3, 5]);
  navCtx.beginPath();
  navCtx.arc(rx, ry, LOOKAHEAD, 0, Math.PI * 2);
  navCtx.stroke();
  navCtx.setLineDash([]);

  // Cursor crosshair
  navCtx.strokeStyle = 'rgba(255, 255, 255, 0.15)';
  navCtx.lineWidth = 1;
  navCtx.beginPath(); navCtx.arc(navCursorX, navCursorY, 6, 0, Math.PI * 2); navCtx.stroke();
  navCtx.beginPath();
  navCtx.moveTo(navCursorX - 10, navCursorY); navCtx.lineTo(navCursorX + 10, navCursorY);
  navCtx.moveTo(navCursorX, navCursorY - 10); navCtx.lineTo(navCursorX, navCursorY + 10);
  navCtx.stroke();

  // Robot glow (true position)
  const glow = navCtx.createRadialGradient(rx, ry, 0, rx, ry, 24);
  glow.addColorStop(0, 'rgba(255, 50, 50, 0.12)');
  glow.addColorStop(1, 'rgba(255, 50, 50, 0)');
  navCtx.fillStyle = glow;
  navCtx.beginPath(); navCtx.arc(rx, ry, 24, 0, Math.PI * 2); navCtx.fill();

  // SLAM Estimated Position Ghost (navBot)
  navCtx.strokeStyle = 'rgba(100, 200, 255, 0.5)';
  navCtx.lineWidth = 1;
  navCtx.beginPath();
  navCtx.arc(navBot.x, navBot.y, ROBOT_R, 0, Math.PI * 2);
  navCtx.stroke();
  navCtx.fillStyle = 'rgba(100, 200, 255, 0.15)';
  navCtx.fill();

  // Robot DOM
  navRobotEl.style.left = `${rx}px`;
  navRobotEl.style.top = `${ry}px`;
  navRobotEl.style.transform = `translate(-50%, -50%) rotate(${trueBot.angle + Math.PI / 2}rad)`;
}

/* ── Map Popup Rendering ── */
function renderMapPopup() {
  if (!mapPopupOpen) return;

  // Position above robot
  mapPopupEl.style.left = `${trueBot.x}px`;
  mapPopupEl.style.top = `${trueBot.y - 24}px`;

  // ── Global costmap ──
  mapGlobalCtx.fillStyle = '#0a0e14';
  mapGlobalCtx.fillRect(0, 0, mapGlobalCanvas.width, mapGlobalCanvas.height);

  for (let r = 0; r < GRID_ROWS; r++) {
    for (let c = 0; c < GRID_COLS; c++) {
      const val = globalCostmap[r * GRID_COLS + c];
      if (val > 55) {
        const t = (val - 55) / 45;
        mapGlobalCtx.fillStyle = `rgb(${Math.floor(80 + 175 * t)}, ${Math.floor(30 - 20 * t)}, 20)`;
      } else if (val > 10) {
        mapGlobalCtx.fillStyle = `rgb(50, 45, 45)`;
      } else {
        mapGlobalCtx.fillStyle = `rgb(20, ${Math.floor(40 + (10 - val) * 4)}, 30)`;
      }
      mapGlobalCtx.fillRect(c * MAP_SCALE, r * MAP_SCALE, MAP_SCALE - 1, MAP_SCALE - 1);
    }
  }

  // Path on global map
  if (globalPath.length > 1) {
    mapGlobalCtx.strokeStyle = '#00ff88';
    mapGlobalCtx.lineWidth = 1.5;
    mapGlobalCtx.beginPath();
    for (let i = 0; i < globalPath.length; i++) {
      const mx = (globalPath[i].x / navW) * mapGlobalCanvas.width;
      const my = (globalPath[i].y / navH) * mapGlobalCanvas.height;
      if (i === 0) mapGlobalCtx.moveTo(mx, my);
      else mapGlobalCtx.lineTo(mx, my);
    }
    mapGlobalCtx.stroke();
  }

  // True robot on global map
  const rmx = (trueBot.x / navW) * mapGlobalCanvas.width;
  const rmy = (trueBot.y / navH) * mapGlobalCanvas.height;
  mapGlobalCtx.fillStyle = '#ff4040';
  mapGlobalCtx.beginPath(); mapGlobalCtx.arc(rmx, rmy, 3, 0, Math.PI * 2); mapGlobalCtx.fill();

  // SLAM robot on global map
  const emx = (navBot.x / navW) * mapGlobalCanvas.width;
  const emy = (navBot.y / navH) * mapGlobalCanvas.height;
  mapGlobalCtx.fillStyle = '#00ff88';
  mapGlobalCtx.beginPath(); mapGlobalCtx.arc(emx, emy, 2.5, 0, Math.PI * 2); mapGlobalCtx.fill();

  // Cursor on global map
  const cmx = (navCursorX / navW) * mapGlobalCanvas.width;
  const cmy = (navCursorY / navH) * mapGlobalCanvas.height;
  mapGlobalCtx.fillStyle = '#ffffff';
  mapGlobalCtx.beginPath(); mapGlobalCtx.arc(cmx, cmy, 2.5, 0, Math.PI * 2); mapGlobalCtx.fill();

  // ── Local costmap ──
  mapLocalCtx.fillStyle = '#0a0e14';
  mapLocalCtx.fillRect(0, 0, mapLocalCanvas.width, mapLocalCanvas.height);

  for (let r = 0; r < LOCAL_GRID; r++) {
    for (let c = 0; c < LOCAL_GRID; c++) {
      const val = localCostmap[r * LOCAL_GRID + c];
      if (val > 50) {
        mapLocalCtx.fillStyle = `rgb(${Math.floor(120 + 135 * val / 100)}, 25, 20)`;
      } else {
        mapLocalCtx.fillStyle = `rgb(20, 50, 30)`;
      }
      mapLocalCtx.fillRect(c * MAP_SCALE, r * MAP_SCALE, MAP_SCALE - 1, MAP_SCALE - 1);
    }
  }

  // Robot at centre of local map
  const lc = mapLocalCanvas.width / 2, lr = mapLocalCanvas.height / 2;
  mapLocalCtx.fillStyle = '#ff4040';
  mapLocalCtx.beginPath(); mapLocalCtx.arc(lc, lr, 3, 0, Math.PI * 2); mapLocalCtx.fill();
}

/* ──────────────────────────────────────────────────────────────
 *  MAIN LOOP
 * ────────────────────────────────────────────────────────────── */
let lastTime = performance.now();

function tick(now) {
  const frameDt = Math.min((now - lastTime) / 1000, 0.033);
  lastTime = now;

  solveCCD(armCursorX, armCursorY, 14);
  carWorld.step(frameDt);
  armWorld.step(frameDt);
  updateNavRobot(frameDt);
  renderCar();
  renderArm();

  requestAnimationFrame(tick);
}

/* ──────────────────────────────────────────────────────────────
 *  EVENTS & INIT
 * ────────────────────────────────────────────────────────────── */

/* Cursor tracking — footer */
function onFooterPointer(e) {
  footerRect = footerSection.getBoundingClientRect();
  footerCursorX = SP.clamp(e.clientX - footerRect.left, 0, footerW);
  footerCursorY = SP.clamp(e.clientY - footerRect.top, 0, footerH);
}
footerSection.addEventListener('mousemove', onFooterPointer);
footerSection.addEventListener('pointermove', onFooterPointer);

/* Cursor tracking — arm */
function onArmPointer(e) {
  armRect = armSection.getBoundingClientRect();
  armCursorX = SP.clamp(e.clientX - armRect.left, 0, armW);
  armCursorY = SP.clamp(e.clientY - armRect.top, 0, armH);
}
armSection.addEventListener('mousemove', onArmPointer);
armSection.addEventListener('pointermove', onArmPointer);

/* Cursor tracking — nav robot */
function onNavPointer(e) {
  navRect = navSection.getBoundingClientRect();
  navCursorX = SP.clamp(e.clientX - navRect.left, 0, navW);
  navCursorY = SP.clamp(e.clientY - navRect.top, 0, navH);
}
navSection.addEventListener('mousemove', onNavPointer);
navSection.addEventListener('pointermove', onNavPointer);

/* Click robot to toggle SLAM map popup */
navSection.addEventListener('click', (e) => {
  const rect = navSection.getBoundingClientRect();
  const cx = e.clientX - rect.left;
  const cy = e.clientY - rect.top;
  if (Math.hypot(cx - trueBot.x, cy - trueBot.y) < 22) {
    toggleMapPopup();
  }
});

/* Terrain regen on scroll */
const footerObserver = new IntersectionObserver((entries) => {
  for (const entry of entries) {
    if (!entry.isIntersecting) footerHidden = true;
    else if (footerHidden) { footerHidden = false; terrainSeed = Math.random() * 1000; buildTerrain(); }
  }
}, { threshold: 0.05 });
footerObserver.observe(footerSection);

/* Resize */
window.addEventListener('resize', () => { buildNav(); buildTerrain(); buildArm(); });

/* Mobile Hamburger Logic */
const hamburgerBtn = document.getElementById('hamburger-btn');
const navMenu = document.getElementById('nav-menu');

if (hamburgerBtn && navMenu) {
  hamburgerBtn.addEventListener('click', () => {
    navMenu.classList.toggle('open');
  });

  navMenu.querySelectorAll('a').forEach(link => {
    link.addEventListener('click', () => {
      navMenu.classList.remove('open');
    });
  });
}

/* Boot & Touch Guard */
document.addEventListener('DOMContentLoaded', () => {
  const isTouchDevice = window.matchMedia("(hover: none) and (pointer: coarse)").matches;

  if (!isTouchDevice) {
    buildNav();
    buildTerrain();
    buildArm();
    requestAnimationFrame(tick);
  }
});
