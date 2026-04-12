const firstSection = document.getElementById('first-section');
const carEl = document.getElementById('car');

const terrainFillPath = document.getElementById('terrain-fill');
const terrainSurfacePath = document.getElementById('terrain-surface');
const terrainSeed = Math.random() * 1000;

const gravityMetersPerSecond = 9.8;
const pixelsPerMeter = 90;
const gravity = gravityMetersPerSecond * pixelsPerMeter;

const wheelRadius = 22;
const wheelOffsets = [
  { x: -42, y: 18 },
  { x: 42, y: 18 }
];

const physics = {
  mass: 12,
  inertia: 26000,
  springK: 4000,
  dampingC: 900,
  tractionMu: 1.5,
  engineForce: 2100,
  sideSlipDamping: 180,
  maxPenetration: 12,
  maxSpeed: 600
};

let cursorX = 0;
let body = {
  x: 180,
  y: 120,
  angle: 0,
  vx: 0,
  vy: 0,
  omega: 0
};

let terrainSegments = [];
let sectionRect = null;
let sectionWidth = 0;
let sectionHeight = 0;
let lastTime = performance.now();

function clamp(value, min, max) {
  return Math.max(min, Math.min(max, value));
}

function vecSub(a, b) {
  return { x: a.x - b.x, y: a.y - b.y };
}

function vecAdd(a, b) {
  return { x: a.x + b.x, y: a.y + b.y };
}

function vecScale(v, s) {
  return { x: v.x * s, y: v.y * s };
}

function dot(a, b) {
  return a.x * b.x + a.y * b.y;
}

function length(v) {
  return Math.hypot(v.x, v.y);
}

function normalize(v) {
  const len = length(v);
  if (len < 1e-6) {
    return { x: 0, y: -1 };
  }
  return { x: v.x / len, y: v.y / len };
}

function perpendicular(v) {
  return { x: -v.y, y: v.x };
}

function rotateLocalToWorld(local, angle) {
  const cosA = Math.cos(angle);
  const sinA = Math.sin(angle);
  return {
    x: local.x * cosA - local.y * sinA,
    y: local.x * sinA + local.y * cosA
  };
}

/* ── Noise functions for terrain generation ── */

function fract(x) {
  return x - Math.floor(x);
}

function hash1D(p) {
  return fract(Math.sin(p * 127.1 + 311.7) * 43758.5453123);
}

function valueNoise(x) {
  const i = Math.floor(x);
  const f = x - i;
  // Quintic smoothstep for C2 continuity (no visible seams)
  const u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
  return hash1D(i) * (1.0 - u) + hash1D(i + 1.0) * u;
}

function fbmNoise(x, octaves, lacunarity, persistence) {
  let value = 0;
  let amplitude = 1;
  let frequency = 1;
  let maxAmp = 0;
  let offset = terrainSeed;

  for (let i = 0; i < octaves; i++) {
    value += amplitude * valueNoise(x * frequency + offset);
    maxAmp += amplitude;
    offset += 97.31;
    frequency *= lacunarity;
    amplitude *= persistence;
  }

  return value / maxAmp;
}

function closestPointOnSegment(point, a, b) {
  const ab = vecSub(b, a);
  const abLenSq = dot(ab, ab);
  if (abLenSq < 1e-8) {
    return a;
  }

  const ap = vecSub(point, a);
  const t = clamp(dot(ap, ab) / abLenSq, 0, 1);
  return {
    x: a.x + ab.x * t,
    y: a.y + ab.y * t
  };
}

function velocityAtPoint(offset) {
  return {
    x: body.vx - body.omega * offset.y,
    y: body.vy + body.omega * offset.x
  };
}

function applyForceAtPoint(force, offset, accumulator) {
  accumulator.fx += force.x;
  accumulator.fy += force.y;
  accumulator.tau += offset.x * force.y - offset.y * force.x;
}

function buildTerrain() {
  sectionRect = firstSection.getBoundingClientRect();
  sectionWidth = firstSection.clientWidth;
  sectionHeight = firstSection.clientHeight;

  // Terrain layout parameters
  const baseY = sectionHeight - 180;  // centre line of terrain
  const amplitude = 110;               // max hill height above baseY
  const margin = 30;                   // px inset from section edges
  const numPoints = Math.max(40, Math.ceil(sectionWidth / 22));
  const noiseScale = 5.5;              // how many "hills" across the width

  // Sample the noise to build terrain points
  const terrainPoints = [];
  for (let i = 0; i <= numPoints; i++) {
    const t = i / numPoints;           // 0 → 1, normalised across width
    const x = margin + t * (sectionWidth - 2 * margin);

    // FBM: 4 octaves, lacunarity 2, persistence 0.45
    const n = fbmNoise(t * noiseScale, 4, 2.0, 0.45);

    // Fade edges down so terrain meets the section bottom
    const edgeFade = Math.min(t * 6, (1 - t) * 6, 1.0);

    const y = baseY - n * amplitude * edgeFade;
    terrainPoints.push({ x, y });
  }

  // Build physics segments between adjacent points
  terrainSegments = [];
  for (let i = 0; i < terrainPoints.length - 1; i++) {
    terrainSegments.push({
      a: terrainPoints[i],
      b: terrainPoints[i + 1]
    });
  }

  // Render terrain as SVG filled polygon + surface stroke
  const bottomY = sectionHeight + 10;
  let fillD = `M ${terrainPoints[0].x} ${bottomY}`;
  let surfaceD = `M ${terrainPoints[0].x} ${terrainPoints[0].y}`;

  for (const pt of terrainPoints) {
    fillD += ` L ${pt.x} ${pt.y}`;
    surfaceD += ` L ${pt.x} ${pt.y}`;
  }

  fillD += ` L ${terrainPoints[terrainPoints.length - 1].x} ${bottomY} Z`;

  terrainFillPath.setAttribute('d', fillD);
  terrainSurfacePath.setAttribute('d', surfaceD);

  // Place car on a flat-ish area near the left side
  const spawnIdx = Math.min(4, terrainPoints.length - 1);
  body.x = terrainPoints[spawnIdx].x;
  body.y = terrainPoints[spawnIdx].y - (wheelOffsets[0].y + wheelRadius);
  body.vx = 0;
  body.vy = 0;
  body.angle = 0;
  body.omega = 0;
  cursorX = body.x;
}

function getWheelWorldPosition(localOffset) {
  const rotated = rotateLocalToWorld(localOffset, body.angle);
  return vecAdd({ x: body.x, y: body.y }, rotated);
}

function applyWheelContacts(accumulator, driveDirX) {
  let groundedWheels = 0;
  let totalSupportNormal = 0;

  for (const localOffset of wheelOffsets) {
    const wheelPos = getWheelWorldPosition(localOffset);
    const r = rotateLocalToWorld(localOffset, body.angle);
    let wheelHadContact = false;
    let wheelSupport = 0;

    for (const segment of terrainSegments) {
      const closest = closestPointOnSegment(wheelPos, segment.a, segment.b);
      const separation = vecSub(wheelPos, closest);
      const dist = length(separation);
      const penetration = Math.min(wheelRadius - dist, physics.maxPenetration);

      if (penetration <= 0) {
        continue;
      }

      const normal = normalize(dist > 1e-6 ? separation : { x: 0, y: -1 });
      const vPoint = velocityAtPoint(r);
      const vn = dot(vPoint, normal);

      let fn = physics.springK * penetration - physics.dampingC * vn;
      if (fn < 0) {
        fn = 0;
      }

      if (fn <= 0) {
        continue;
      }

      wheelHadContact = true;
      wheelSupport += fn;

      const forceNormal = vecScale(normal, fn);
      applyForceAtPoint(forceNormal, r, accumulator);
    }

    if (wheelHadContact) {
      groundedWheels += 1;
      totalSupportNormal += wheelSupport;
    }
  }

  return {
    groundedWheels,
    totalSupportNormal
  };
}

function keepBodyInSection() {
  const halfW = 80;
  const halfH = 48;

  if (body.x < halfW) {
    body.x = halfW;
    body.vx = Math.max(body.vx, 0);
  }
  if (body.x > sectionWidth - halfW) {
    body.x = sectionWidth - halfW;
    body.vx = Math.min(body.vx, 0);
  }
  if (body.y < halfH) {
    body.y = halfH;
    body.vy = Math.max(body.vy, 0);
  }
  if (body.y > sectionHeight - halfH) {
    body.y = sectionHeight - halfH;
    body.vy = 0;
  }
}

function render() {
  carEl.style.left = `${body.x}px`;
  carEl.style.top = `${body.y}px`;
  carEl.style.transform = `translate(-50%, -50%) rotate(${body.angle}rad)`;
}

function stepSimulation(now) {
  const frameDt = Math.min((now - lastTime) / 1000, 0.033);
  lastTime = now;

  const subSteps = 8;
  const dt = frameDt / subSteps;

  for (let step = 0; step < subSteps; step++) {
    const horizontalError = cursorX - body.x;
    const driveDirX = Math.abs(horizontalError) > 4 ? Math.sign(horizontalError) : 0;

    const forces = {
      fx: 0,
      fy: physics.mass * gravity,
      tau: 0
    };

    const contactInfo = applyWheelContacts(forces, driveDirX);

    if (contactInfo.groundedWheels > 0) {
      const targetVx = clamp(horizontalError * 2.0, -260, 260);
      const velocityError = targetVx - body.vx;
      let controllerFx = physics.mass * velocityError * 6;

      const tractionLimit = physics.tractionMu * contactInfo.totalSupportNormal;
      controllerFx = clamp(controllerFx, -tractionLimit, tractionLimit);
      controllerFx = clamp(controllerFx, -physics.engineForce * 2, physics.engineForce * 2);

      forces.fx += controllerFx;
    }

    body.vx += (forces.fx / physics.mass) * dt;
    body.vy += (forces.fy / physics.mass) * dt;
    body.omega += (forces.tau / physics.inertia) * dt;

    // Damping (per sub-step, scaled appropriately)
    const dampFactor = Math.pow(0.92, dt);
    body.vx *= dampFactor;
    body.vy *= dampFactor;
    body.omega *= Math.pow(0.90, dt);

    // Clamp velocities to prevent runaway
    const speed = Math.hypot(body.vx, body.vy);
    if (speed > physics.maxSpeed) {
      const scale = physics.maxSpeed / speed;
      body.vx *= scale;
      body.vy *= scale;
    }

    body.x += body.vx * dt;
    body.y += body.vy * dt;
    body.angle += body.omega * dt;

    keepBodyInSection();
  }

  render();
  requestAnimationFrame(stepSimulation);
}

function updateCursorFromEvent(event) {
  sectionRect = firstSection.getBoundingClientRect();
  cursorX = clamp(event.clientX - sectionRect.left, 0, sectionWidth);
}

document.addEventListener('mousemove', updateCursorFromEvent);
document.addEventListener('pointermove', updateCursorFromEvent);
firstSection.addEventListener('mousemove', updateCursorFromEvent);
firstSection.addEventListener('pointermove', updateCursorFromEvent);
window.addEventListener('resize', buildTerrain);

buildTerrain();
render();
requestAnimationFrame(stepSimulation);
