# Robot Car — Terrain-Driving Footer

The robot car is a rigid body that drives across procedurally generated terrain in the
footer section. It chases the cursor using spring-damper wheel contacts and a
traction-limited engine.

---

## Overview

```
            ◉ antenna
         ┌──────────┐
         │  👁  👁  │  ← visor with tracking eyes
         │  body    │
         └──┬────┬──┘
           ◯    ◯     ← wheels (spring-damper contact)
    ~~~~~~~~~~~~~~~~~~~~~~~~  ← procedural terrain
```

---

## Pipeline (every frame)

```
Mouse position
     │
     ▼
┌──────────────────┐
│  onPreStep       │
│  1. Wheel        │  For each wheel:
│     contacts     │    - Find closest terrain segment
│                  │    - Compute penetration depth
│                  │    - Apply spring-damper normal force
│  2. Engine       │  PD velocity control toward cursor
│     drive        │    - Traction-limited by normal force
└──────┬───────────┘
       │
       ▼
┌──────────────────┐
│  SP.World.step() │  8 sub-steps:
│                  │    gravity → contacts → integrate → damp
└──────┬───────────┘
       │
       ▼
┌──────────────────┐
│  onPostStep      │  Boundary clamping (keep car on screen)
└──────┬───────────┘
       │
       ▼
┌──────────────────┐
│  renderCar()     │  Update CSS transform + eye pupils
└──────────────────┘
```

---

## Terrain Generation (`buildTerrain`)

Terrain is generated procedurally using **fBm noise** from the physics library.

### Algorithm

1. Divide the footer width into ~40+ evenly spaced points
2. For each point, sample `SP.Noise.fbm()` to get a height offset
3. Apply an edge taper so terrain smoothly meets the edges
4. Store as line segments for collision detection
5. Build two SVG paths: a filled shape and a surface line

```javascript
const baseY = footerH - 80;     // terrain sits 80px from bottom
const amp = 50;                  // max height variation (px)
const nPts = Math.ceil(footerW / 22);  // one point per ~22px

for (let i = 0; i <= nPts; i++) {
  const t = i / nPts;            // 0 → 1 across width
  const x = margin + t * (footerW - 2 * margin);
  const n = SP.Noise.fbm(t * 5.5, terrainSeed, 4, 2.0, 0.45);
  const edge = Math.min(t * 6, (1 - t) * 6, 1.0);  // taper at edges
  pts.push({ x, y: baseY - n * amp * edge });
}
```

### fBm Parameters

| Parameter | Value | Effect |
|---|---|---|
| Input scale | `t × 5.5` | ~5.5 "hills" across the width |
| Seed | random | Different terrain each time |
| Octaves | 4 | 4 layers of detail |
| Lacunarity | 2.0 | Each octave doubles frequency |
| Persistence | 0.45 | Each octave is 45% amplitude of previous |

### Terrain Regeneration

An `IntersectionObserver` watches the footer section. When the footer scrolls off-screen
and comes back, a new random seed is generated and `buildTerrain()` is called, giving
fresh terrain each time.

---

## Wheel-Terrain Contact (`applyWheelContacts`)

The car has **two wheels** defined by offsets from the car body's centre of mass.
Each wheel acts as a circle that presses against terrain segments.

### Contact Detection

```
        wheel centre (wPos)
            ○
           /|
          / |
    pen ←/  | ← WHEEL_R
        /   |
   ────●────────── terrain segment
      closest
```

1. Transform wheel offset from car's local frame to world space
2. For each terrain segment, find the closest point to the wheel centre
3. Compute penetration: `pen = WHEEL_R − distance`
4. If `pen > 0`, there's contact

### Spring-Damper Response

The contact force uses the same spring-damper model as `SP.Collision.springDamperForce`:

```
F_normal = k × penetration − c × v_normal
```

| Parameter | Value | Purpose |
|---|---|---|
| `springK` | 4000 | Stiffness — how hard the ground pushes back |
| `dampingC` | 900 | Damping — prevents bouncing |
| `maxPen` | 12 px | Cap penetration to prevent explosion |

The force is applied **at the wheel point** via `carBody.applyForceAt()`, which also
generates torque — allowing the car to tilt on uneven terrain.

---

## Engine Drive

When wheels are grounded, a **velocity PD controller** drives the car toward the cursor.

### Control Law

```javascript
const err  = footerCursorX - carBody.pos.x;        // position error
const tgtV = SP.clamp(err * 2.0, -260, 260);        // desired velocity
const vErr = tgtV - carBody.vel.x;                   // velocity error
let fx = carBody.mass * vErr * 6;                    // drive force
```

### Traction Limiting

Like a real car, the drive force is limited by available traction:

```
max_traction = μ × normal_force
```

| Parameter | Value | Meaning |
|---|---|---|
| `tractionMu` | 1.5 | Friction coefficient |
| `engineForce` | 2100 | Max engine force cap |

```javascript
const tLim = carPhys.tractionMu * contact.totalN;
fx = SP.clamp(fx, -tLim, tLim);                     // can't exceed traction
fx = SP.clamp(fx, -carPhys.engineForce * 2, carPhys.engineForce * 2);  // engine limit
```

This means:
- On flat terrain with good contact → full engine force available
- In the air (no contact) → no drive force at all
- On slopes with reduced normal force → less traction

---

## Physics Setup

### World

```javascript
const carWorld = new SP.World({
  gravity: 882,            // full Earth gravity (9.8 × 90 px/m)
  subSteps: 8,
  linearDamping: 0.92,
  angularDamping: 0.90,
  constraintIters: 0       // no joints, only manual contacts
});
```

Note: `constraintIters: 0` because the car uses no joints — all contacts are handled
manually in `onPreStep`.

### Body

```javascript
const carBody = carWorld.addBody(new SP.Body({
  x: 180, y: 120,
  mass: 12,                // relatively heavy
  inertia: 26000,          // high inertia resists tipping
  maxSpeed: 600
}));
```

### Post-Step Boundary Clamping

```javascript
carWorld.onPostStep = () => {
  // Keep car within the footer section bounds
  if (pos.x < 50)  → clamp left
  if (pos.x > footerW - 50)  → clamp right
  if (pos.y < 30)  → clamp top
  if (pos.y > footerH - 30)  → clamp bottom
};
```

---

## Eye Tracking

The robot's eyes follow the cursor. The pupil offset is computed in the car's
**local frame** (so eyes stay correct when the car is tilted):

```javascript
// Transform cursor-to-car vector into car's local frame
const dx = footerCursorX - carBody.pos.x;
const dy = footerCursorY - carBody.pos.y;
const c = Math.cos(-carBody.angle), s = Math.sin(-carBody.angle);
const lx = dx * c - dy * s;  // local X
const ly = dx * s + dy * c;  // local Y

// Normalise to max pupil offset of 3.5px
const d = Math.hypot(lx, ly);
const ox = (lx / d) * 3.5;
const oy = (ly / d) * 3.5;
```

---

## CSS Car Construction

The car is built entirely from CSS (no images):

```
.car                      ← positioned by JS, scaled 0.55×
├── .car-body             ← main rectangle with gradient
│   └── .body-accent      ← cyan LED strip at bottom
├── .robot-visor          ← rounded rectangle with eyes
│   ├── .eye              ← circle with radial gradient
│   │   └── .pupil        ← glowing cyan dot (JS-controlled)
│   └── .eye
│       └── .pupil
├── .antenna              ← thin line + pulsing dot
├── .wheel.wheel-left     ← circle with hub
│   └── .hub
└── .wheel.wheel-right
    └── .hub
```

The car DOM element is positioned absolutely using `left`/`top` CSS properties,
and rotated via `transform: rotate(angle)` from the physics body.

---

## Rendering

```javascript
function renderCar() {
  carEl.style.left = `${carBody.pos.x}px`;
  carEl.style.top  = `${carBody.pos.y}px`;
  carEl.style.transform = `translate(-50%,-50%) scale(0.55) rotate(${carBody.angle}rad)`;
  // + eye tracking
}
```

The CSS `translate(-50%, -50%)` centres the element on the physics body's position.
