# Main Loop, Timing & Events

How the simulations are driven frame-by-frame and how user input flows through the system.

---

## The Game Loop (`tick`)

A single `requestAnimationFrame` loop drives both simulations:

```javascript
let lastTime = performance.now();

function tick(now) {
  const frameDt = Math.min((now - lastTime) / 1000, 0.033);
  lastTime = now;

  solveCCD(armCursorX, armCursorY, 12);   // 1. IK
  carWorld.step(frameDt);                  // 2. Car physics
  armWorld.step(frameDt);                  // 3. Arm physics
  renderCar();                             // 4. Draw car
  renderArm();                             // 5. Draw arm

  requestAnimationFrame(tick);
}
```

### Timing

| Detail | Value | Why |
|---|---|---|
| Time source | `performance.now()` | Sub-millisecond precision |
| Delta cap | 33ms (0.033s) | Prevents spiral of death if tab is backgrounded |
| Frame target | ~60fps | Driven by `requestAnimationFrame` |

### What `frameDt` cap means

If the user switches tabs and comes back after 5 seconds, `now - lastTime` would be 5000ms.
Without capping, the physics would try to simulate 5 seconds in one step, which would be
wildly unstable. The `0.033` cap makes it seem like at most one frame was missed.

### Order of Operations

```
1. CCD IK          Compute target angles for arm from cursor position
2. carWorld.step   Run car physics (contacts, engine, integrate, clamp)
3. armWorld.step   Run arm physics (PD torques, integrate, constraints)
4. renderCar       Update car DOM element transforms + eye tracking
5. renderArm       Rebuild arm SVG from current body angles
```

The IK runs **before** the arm physics step so that the PD controllers in
`armWorld.onPreStep` have fresh targets.

---

## Sub-Step Breakdown

Each `world.step(frameDt)` internally runs multiple sub-steps. Here's the full
per-frame computation:

### Car World (8 sub-steps)

```
frameDt ≈ 16.7ms → subDt ≈ 2.1ms

Per sub-step:
  1. Reset forces
  2. Gravity: +882 px/s² downward
  3. onPreStep:
     a. For each wheel (2):
        - For each terrain segment (~40):
          - closestPointOnSegment
          - penetration check
          - spring-damper force
     b. Engine velocity control
  4. Integrate (symplectic Euler)
  5. No constraint solving (constraintIters = 0)
  6. Damping + speed clamp
  7. onPostStep: boundary clamping

Total per frame: 8 × (2 wheel checks × ~40 segments) = ~640 collision tests
```

### Arm World (16 sub-steps)

```
frameDt ≈ 16.7ms → subDt ≈ 1.04ms

Per sub-step:
  1. Reset forces
  2. Gravity: +120 px/s² downward
  3. onPreStep:
     - 3 PD torque calculations
  4. Integrate
  5. Constraint solving (16 iterations):
     - 1 PinJoint solve
     - 2 RevoluteJoint solves
     = 16 × 3 = 48 constraint solves
  6. Damping + speed clamp

Total per frame: 16 × (3 PD + 48 constraints) = 48 PD + 768 constraint solves
```

---

## Event Handling

### Mouse Tracking

Both sections track the mouse cursor on the entire document, converting coordinates
to section-local space:

```javascript
function onArmPointer(e) {
  armRect = armSection.getBoundingClientRect();
  armCursorX = SP.clamp(e.clientX - armRect.left, 0, armW);
  armCursorY = SP.clamp(e.clientY - armRect.top, 0, armH);
}

function onFooterPointer(e) {
  footerRect = footerSection.getBoundingClientRect();
  footerCursorX = SP.clamp(e.clientX - footerRect.left, 0, footerW);
  footerCursorY = SP.clamp(e.clientY - footerRect.top, 0, footerH);
}
```

Both `mousemove` and `pointermove` are registered for compatibility.

### Coordinate Transformation

```
Browser viewport coords (e.clientX, e.clientY)
         │
         ▼
section.getBoundingClientRect()  → section's position in viewport
         │
         ▼
Subtract section offset → section-local coords
         │
         ▼
SP.clamp(0, sectionWidth/Height) → keep within bounds
```

### Why Both Events?

| Event | Coverage |
|---|---|
| `mousemove` | Desktop mouse movement |
| `pointermove` | Touch + pen + mouse (unified pointer events) |

Using both ensures the simulation responds to all input types.

---

## Terrain Regeneration (IntersectionObserver)

```javascript
const footerObserver = new IntersectionObserver((entries) => {
  for (const entry of entries) {
    if (!entry.isIntersecting) footerHidden = true;
    else if (footerHidden) {
      footerHidden = false;
      terrainSeed = Math.random() * 1000;
      buildTerrain();
    }
  }
}, { threshold: 0.05 });
```

**Behaviour**: When the footer scrolls out of view and comes back, new terrain
is generated. This creates a "surprise" effect — the terrain is different each
time you scroll down.

The `threshold: 0.05` means the callback fires when 5% of the section is visible.

---

## Resize Handling

```javascript
window.addEventListener('resize', () => {
  buildTerrain();   // regenerate terrain for new width
  buildArm();       // recalculate arm base position
});
```

Both systems are fully rebuilt on resize to adapt to the new viewport dimensions.

---

## Boot Sequence

```javascript
buildTerrain();              // Generate initial terrain + position car
buildArm();                  // Create arm bodies + joints
requestAnimationFrame(tick); // Start the game loop
```

This runs synchronously at script load time (script is at the bottom of `<body>`,
so all DOM elements exist by this point).

---

## Performance Characteristics

| Metric | Approximate Value |
|---|---|
| JS execution per frame | ~0.5–1ms |
| DOM mutations per frame | 5 (car: left, top, transform, 2 pupils) |
| SVG innerHTML per frame | 1 rebuild (~10 elements) |
| Memory allocation | Minimal (mostly reused objects) |
| GC pressure | Low (Vec2 creates small objects but they're short-lived) |

The main performance consideration is the SVG `innerHTML` rebuild for the arm.
For 7 SVG elements per frame at 60fps, this is well within budget on modern browsers.
