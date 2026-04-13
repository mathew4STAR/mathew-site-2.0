# SimplePhysicsLib (`simplephysicslib.js`)

A tiny, zero-dependency 2D rigid-body physics engine exposed as the global `SP` namespace.
It provides the foundational physics primitives that both the robot arm and robot car use.

---

## Architecture

```
SP (global namespace)
├── Vec2           — 2D vector math (pure functions, no mutation)
├── Body           — Rigid body (position, velocity, forces, integration)
├── World          — Simulation loop (substeps, gravity, callbacks)
├── RevoluteJoint  — Two-body hinge constraint
├── PinJoint       — Pin a body to a fixed world point
├── Collision      — Contact helpers (closest point, spring-damper)
├── Noise          — 1D procedural noise (value noise + fBm)
└── clamp()        — Utility
```

---

## `SP.Vec2` — Vector Math

A plain-object vector library. Every function returns a **new** `{x, y}` object (no mutation).

```javascript
SP.Vec2.add({x:1,y:2}, {x:3,y:4})    // → {x:4, y:6}
SP.Vec2.rotate({x:1,y:0}, Math.PI/2)  // → {x:0, y:1}  (90° rotation)
SP.Vec2.cross(a, b)                   // → scalar (2D cross product)
```

| Method | Description |
|---|---|
| `create(x, y)` | Make a vector |
| `clone(v)` | Copy a vector |
| `add(a, b)` | Vector addition |
| `sub(a, b)` | Vector subtraction |
| `scale(v, s)` | Scalar multiply |
| `dot(a, b)` | Dot product |
| `cross(a, b)` | 2D cross product (scalar) |
| `length(v)` | Magnitude |
| `lengthSq(v)` | Squared magnitude (avoids sqrt) |
| `distance(a, b)` | Distance between two points |
| `normalize(v)` | Unit vector (defaults to `{0, -1}` if zero-length) |
| `perpendicular(v)` | 90° CCW rotation: `{-y, x}` |
| `rotate(v, angle)` | Rotate by angle (radians) |
| `lerp(a, b, t)` | Linear interpolation |
| `negate(v)` | Flip direction |

---

## `SP.Body` — Rigid Body

Each body has linear + angular state and a force accumulator.

### Constructor Options

```javascript
new SP.Body({
  x: 100, y: 200,        // initial position
  angle: 0,               // initial angle (radians)
  mass: 5,                // kg  (affects linear motion)
  inertia: 500,           // kg·px²  (affects angular motion)
  isStatic: false,        // true → immovable (invMass = 0)
  maxSpeed: 800           // px/s speed clamp
})
```

### Key Properties

| Property | Type | Description |
|---|---|---|
| `pos` | `{x, y}` | World-space position (centre of mass) |
| `vel` | `{x, y}` | Linear velocity (px/s) |
| `angle` | `number` | Rotation (radians) |
| `omega` | `number` | Angular velocity (rad/s) |
| `force` | `{x, y}` | Force accumulator (reset each sub-step) |
| `torque` | `number` | Torque accumulator (reset each sub-step) |
| `invMass` | `number` | `1/mass` (0 if static) |
| `invInertia` | `number` | `1/inertia` (0 if static) |

### Key Methods

| Method | Description |
|---|---|
| `applyForce({x, y})` | Add force at centre of mass |
| `applyForceAt(f, worldPt)` | Add force at a point (generates torque via cross product) |
| `applyTorque(tau)` | Add pure torque |
| `localToWorld(local)` | Transform local-frame point to world-space |
| `worldToLocal(world)` | Transform world-space point to local-frame |
| `velocityAt(worldPt)` | World velocity at a point on this body (includes angular component) |
| `integrate(dt)` | Symplectic Euler: update vel/omega from forces, then update pos/angle |
| `damp(linFactor, angFactor, dt)` | Frame-rate-independent velocity damping |
| `clampSpeed()` | Enforce `maxSpeed` limit |

### Integration Method: Symplectic Euler

```
vel     += (force / mass) × dt        ← velocity updated first
pos     += vel × dt                   ← then position uses new velocity
omega   += (torque / inertia) × dt
angle   += omega × dt
```

This is more stable than standard (explicit) Euler because position uses the
already-updated velocity, creating an implicit coupling that conserves energy better.

---

## `SP.World` — Simulation Loop

The World orchestrates the full physics pipeline. Each call to `world.step(frameDt)` runs
multiple **sub-steps** for stability.

### Constructor Options

```javascript
new SP.World({
  gravity: 882,           // pixels/s² downward (≈ 9.8 m/s² × 90 px/m)
  subSteps: 8,            // how many mini-steps per frame
  linearDamping: 0.92,    // velocity retention per second (0 = freeze, 1 = no damping)
  angularDamping: 0.90,   // angular velocity retention per second
  constraintIters: 6      // how many times to solve constraints per sub-step
})
```

### Step Pipeline (per sub-step)

```
 1. Reset forces on all bodies
 2. Apply gravity:   body.force.y += mass × gravityY
 3. User callback:   world.onPreStep(dt)     ← apply custom forces here
 4. Integrate:       body.integrate(dt)       ← symplectic Euler
 5. Solve constraints (N iterations):
    - RevoluteJoints correct anchor drift
    - PinJoints correct anchor drift
 6. Damping + speed clamping
 7. User callback:   world.onPostStep(dt)    ← boundary clamping, etc.
```

### Why Sub-steps?

Physics with hard constraints and stiff springs needs small `dt` to stay stable.
Instead of running at a tiny fixed timestep, we divide each frame's `dt` into
`subSteps` smaller intervals. With 16 sub-steps at 60fps:

```
frameDt ≈ 16.7ms  →  subDt ≈ 1.04ms
```

This keeps springs from exploding and constraints from drifting.

### Callbacks

```javascript
world.onPreStep = (dt) => {
  // Apply custom forces (PD torques, engine drive, contacts, etc.)
};

world.onPostStep = (dt) => {
  // Boundary clamping, collision response, etc.
};
```

---

## `SP.RevoluteJoint` — Hinge Constraint

Constrains two bodies so that a local anchor on body A stays at the same world
position as a local anchor on body B. The bodies can rotate freely relative to each other.

```javascript
const joint = new SP.RevoluteJoint(
  bodyA, { x: 0, y: -55 },    // top of body A (local frame)
  bodyB, { x: 0, y:  45 }     // bottom of body B (local frame)
);
world.addJoint(joint);
```

### How It Works (Position-Level Solve)

Each iteration:
1. Transform both local anchors to world space
2. Compute the separation vector `delta = worldA − worldB`
3. Compute effective mass (accounts for both bodies' mass + inertia + lever arms)
4. Apply position correction to both bodies proportional to their inverse masses
5. Also adjust angles based on the torque the correction generates

This is a **position-based** solver (not impulse-based), which is simpler and
works well for kinematic chains.

---

## `SP.PinJoint` — World-Space Pin

Pins a body's local anchor to a fixed world position. Like a RevoluteJoint but
one side is the immovable world.

```javascript
const pin = new SP.PinJoint(
  body,
  { x: 0, y: 55 },            // local anchor (bottom of body)
  { x: screenCenterX, y: 540 } // fixed world position
);
```

The solve is identical to RevoluteJoint but with only one movable body.

---

## `SP.Collision` — Contact Helpers

### `closestPointOnSegment(point, segA, segB)`

Returns the closest point on line segment `AB` to the given point.
Used for wheel-terrain contact detection in the car simulation.

```
        point •
              |
   segA ●─────●──── segB
              ↑
         closest point
```

### `springDamperForce(penetration, vNormal, k, c)`

Computes a spring-damper contact force:

```
F = k × penetration − c × vNormal
```

- `k` = spring stiffness (pushes bodies apart when overlapping)
- `c` = damping coefficient (resists relative velocity)
- Result is clamped ≥ 0 (contact forces only push, never pull)

---

## `SP.Noise` — Procedural Noise

### `valueNoise(x)`

1D value noise using a hash-based pseudo-random function with quintic interpolation.
The quintic smoothing `f³(6f² − 15f + 10)` gives C² continuity (smooth second derivatives).

### `fbm(x, seed, octaves, lacunarity, persistence)`

**Fractal Brownian Motion** — layers multiple noise octaves for natural-looking terrain:

```
result = noise(x × 1) × 1.0
       + noise(x × 2) × 0.45
       + noise(x × 4) × 0.20
       + noise(x × 8) × 0.09
         ↑ frequency     ↑ amplitude
```

| Parameter | Meaning |
|---|---|
| `x` | Input coordinate |
| `seed` | Offset for reproducible randomness |
| `octaves` | Number of layers (4 in terrain gen) |
| `lacunarity` | Frequency multiplier per octave (2.0 = double) |
| `persistence` | Amplitude decay per octave (0.45 = each layer is 45% of previous) |

---

## Unit Conventions

The engine uses **pixels** as the spatial unit and **seconds** for time:

| Quantity | Unit | Example |
|---|---|---|
| Position | px | `body.pos = {x: 400, y: 300}` |
| Velocity | px/s | `body.vel = {x: 200, y: 0}` |
| Mass | arbitrary (kg-like) | `mass: 5` |
| Inertia | mass × px² | `inertia: mass × len² / 12` |
| Gravity | px/s² | `882` (≈ 9.8 m/s² × 90 px/m) |
| Force | mass × px/s² | via `applyForce()` |
| Torque | mass × px² / s² | via `applyTorque()` |
