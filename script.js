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
const LINK_LENGTHS = [110, 90, 55];   // upper arm, forearm, hand (px)
const LINK_WIDTH = 14;
const JOINT_RADIUS = 8;

// Arm base position (updated on resize)
let armBaseX = 0, armBaseY = 0;
let armW = 0, armH = 0, armRect = null;
let armCursorX = 0, armCursorY = 0;

// IK target angles (what CCD produces)
const ikAngles = [0, 0, 0];

// PD controller gains per joint
// Tuned so natural freq ≈ 40 rad/s, near-critical damping
const armPD = [
  { kp: 120000000, kd: 100000 },   // shoulder
  { kp: 36000000, kd: 30000 },   // elbow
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
  armBaseX = armW / 2;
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
  // Work with absolute angles of each link
  const angles = armBodies.map(b => b.angle);

  for (let iter = 0; iter < iterations; iter++) {
    for (let i = 2; i >= 0; i--) {
      const jointPos = getJointPosition(angles, i);
      const endPos = getEndEffector(angles);

      const toEnd = { x: endPos.x - jointPos.x, y: endPos.y - jointPos.y };
      const toTarget = { x: targetX - jointPos.x, y: targetY - jointPos.y };

      const aEnd = Math.atan2(toEnd.y, toEnd.x);
      const aTarget = Math.atan2(toTarget.y, toTarget.x);
      let delta = aTarget - aEnd;

      // Normalise to [-π, π]
      while (delta > Math.PI) delta -= 2 * Math.PI;
      while (delta < -Math.PI) delta += 2 * Math.PI;

      // Clamp per-iteration rotation
      delta = SP.clamp(delta, -0.35, 0.35);

      // Apply rotation to this joint AND all children (they're attached)
      for (let j = i; j < 3; j++) angles[j] += delta;
    }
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
    let err = target - body.angle;
    while (err > Math.PI) err -= 2 * Math.PI;
    while (err < -Math.PI) err += 2 * Math.PI;

    const pd = armPD[i];
    const torque = pd.kp * err - pd.kd * body.omega;
    body.applyTorque(torque);
  }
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
 *  MAIN LOOP
 * ────────────────────────────────────────────────────────────── */
let lastTime = performance.now();

function tick(now) {
  const frameDt = Math.min((now - lastTime) / 1000, 0.033);
  lastTime = now;

  // Solve IK for arm
  solveCCD(armCursorX, armCursorY, 12);

  // Step both worlds
  carWorld.step(frameDt);
  armWorld.step(frameDt);

  // Render
  renderCar();
  renderArm();

  requestAnimationFrame(tick);
}

/* ──────────────────────────────────────────────────────────────
 *  EVENTS & INIT
 * ────────────────────────────────────────────────────────────── */

/* Cursor tracking for footer */
function onFooterPointer(e) {
  footerRect = footerSection.getBoundingClientRect();
  footerCursorX = SP.clamp(e.clientX - footerRect.left, 0, footerW);
  footerCursorY = SP.clamp(e.clientY - footerRect.top, 0, footerH);
}
document.addEventListener('mousemove', onFooterPointer);
document.addEventListener('pointermove', onFooterPointer);

/* Cursor tracking for arm */
function onArmPointer(e) {
  armRect = armSection.getBoundingClientRect();
  armCursorX = SP.clamp(e.clientX - armRect.left, 0, armW);
  armCursorY = SP.clamp(e.clientY - armRect.top, 0, armH);
}
document.addEventListener('mousemove', onArmPointer);
document.addEventListener('pointermove', onArmPointer);

/* Terrain regen on scroll */
const footerObserver = new IntersectionObserver((entries) => {
  for (const entry of entries) {
    if (!entry.isIntersecting) footerHidden = true;
    else if (footerHidden) { footerHidden = false; terrainSeed = Math.random() * 1000; buildTerrain(); }
  }
}, { threshold: 0.05 });
footerObserver.observe(footerSection);

/* Resize */
window.addEventListener('resize', () => { buildTerrain(); buildArm(); });

/* Boot */
buildTerrain();
buildArm();
requestAnimationFrame(tick);
