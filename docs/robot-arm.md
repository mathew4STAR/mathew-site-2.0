# Robot Arm — 3-DOF Cursor Tracker

The robot arm is a 3-link serial manipulator that physically tracks the user's cursor
using **CCD inverse kinematics** to find target angles, then **PD torque controllers**
to drive physics bodies toward those targets.

---

## Overview

```
                    ● cursor target
                   ╱
           ╱──── link 2 (hand, 55px)
          ╱
    ╱──── link 1 (forearm, 90px)
   ╱
──── link 0 (upper arm, 110px)
   │
   ■ base (pinned to pedestal)
```

The arm consists of:
- **3 rigid bodies** (link 0, 1, 2) connected by revolute joints
- **1 pin joint** fixing the base of link 0 to the pedestal
- **CCD IK** solver computing target angles each frame
- **PD controllers** applying torques to track those targets

---

## Pipeline (every frame)

```
Mouse position
     │
     ▼
┌─────────────┐
│  CCD IK     │  Compute target angles (ikAngles[])
│  12 iters   │  from current body angles
└─────┬───────┘
      │
      ▼
┌─────────────┐
│  PD Torque  │  For each joint:
│  Controller │    torque = kp × (target − actual) − kd × omega
└─────┬───────┘
      │
      ▼
┌─────────────┐
│  SP.World   │  16 sub-steps:
│  .step()    │    gravity → PD torques → integrate → constraints → damp
└─────┬───────┘
      │
      ▼
┌─────────────┐
│  Render     │  FK from body angles → SVG lines + circles
│  (SVG)      │
└─────────────┘
```

---

## CCD Inverse Kinematics

**Cyclic Coordinate Descent** is an iterative IK algorithm. It processes one joint
at a time, rotating it to point the end effector toward the target.

### Algorithm (`solveCCD`)

```
for each iteration (12 total):
    for joint i = 2, 1, 0  (wrist → elbow → shoulder):
        1. Compute joint position via FK
        2. Compute end-effector position via FK
        3. Find angle from joint to end-effector
        4. Find angle from joint to target
        5. delta = target_angle − end_angle  (clamped to ±0.35 rad)
        6. Rotate joint i AND all children by delta
```

### Why Rotate Children Too?

The FK model uses **absolute angles** — each link's direction is independent of its
parent. In a physical chain, rotating the shoulder rotates the entire arm. So when
CCD rotates joint `i`, it must also add the same delta to joints `i+1`, `i+2`, etc.

```javascript
// CORRECT — rotate this joint and all children
for (let j = i; j < 3; j++) angles[j] += delta;

// WRONG — only rotates this joint, children stay fixed
angles[i] += delta;  // ← This was the bug that caused the arm to go haywire
```

### Forward Kinematics

Each joint position is computed by chaining link directions:

```javascript
function getJointPosition(angles, jointIdx) {
  let x = armBaseX, y = armBaseY;   // start at base
  for (let i = 0; i < jointIdx; i++) {
    x += LINK_LENGTHS[i] * Math.sin(angles[i]);   // sin = horizontal component
    y -= LINK_LENGTHS[i] * Math.cos(angles[i]);   // -cos = upward component
  }
  return { x, y };
}
```

The angle convention: `angle = 0` means the link points **straight up** (negative Y).
`sin(angle)` gives the horizontal offset, `-cos(angle)` gives the vertical.

---

## PD Torque Control

After CCD produces target angles (`ikAngles[]`), the physics engine needs to actually
move the bodies. This is done with **PD (Proportional-Derivative) controllers** —
the same control law used in real robotic actuators.

### The Control Law

```
torque = kp × error − kd × omega
         ↑               ↑
    spring-like       damper-like
   (pulls toward     (resists fast
    target angle)      spinning)
```

where:
- `error = targetAngle − bodyAngle` (normalised to `[−π, π]`)
- `omega = body.omega` (current angular velocity)
- `kp` = proportional gain (stiffness)
- `kd` = derivative gain (damping)

### Gain Values

| Joint | kp | kd | Why |
|---|---|---|---|
| Shoulder | 120,000,000 | 100,000 | Heaviest load — must move the entire arm |
| Elbow | 36,000,000 | 30,000 | Moves forearm + hand |
| Wrist | 7,200,000 | 10,000 | Lightest — only moves the hand |

These are high because the torques must overcome both **gravity** (120 px/s²) and
the arm's **inertia** (calculated as `mass × length² / 12`).

### Stability Considerations

High `kp` can cause oscillation or instability if `dt` is too large. The stability
criterion for a spring-damper in Euler integration is approximately:

```
dt < 2 / ω_n    where ω_n = √(kp / inertia)
```

With 16 sub-steps at 60fps: `dt ≈ 1.04ms`. For the shoulder:
`ω_n = √(120,000,000 / 1008) ≈ 345`,  `2/345 ≈ 5.8ms >> 1.04ms` ✓ Stable.

---

## Physics Setup

### Bodies

```javascript
const linkMasses = [1.0, 0.6, 0.3];   // kg (light for less gravity torque)

// Inertia for a uniform rod about its centre:  I = mL²/12
function linkInertia(mass, len) { return mass * len * len / 12; }
```

| Link | Length | Mass | Inertia |
|---|---|---|---|
| 0 (upper arm) | 110 px | 1.0 | 1008 |
| 1 (forearm) | 90 px | 0.6 | 405 |
| 2 (hand) | 55 px | 0.3 | 75.6 |

### Joints

- **PinJoint**: Fixes the bottom of link 0 to the world at `(screenCenter, sectionBottom − 60px)`
- **RevoluteJoint 0→1**: Connects top of link 0 to bottom of link 1
- **RevoluteJoint 1→2**: Connects top of link 1 to bottom of link 2

### World Configuration

```javascript
const armWorld = new SP.World({
  gravity: 120,          // low gravity — just enough for natural droop
  subSteps: 16,          // high for stability with stiff PD gains
  linearDamping: 0.96,
  angularDamping: 0.92,
  constraintIters: 16    // many iterations to keep joints tight
});
```

---

## SVG Rendering

The arm is rendered as SVG elements rebuilt every frame:

```
┌─────────────────────────────────────────┐
│  arm-reach     faint dashed circle      │
│  arm-link-0    thick line (16px)        │
│  arm-link-1    medium line (13px)       │
│  arm-link-2    thin line (10px)         │
│  arm-joint     glowing circle per joint │
│  arm-effector  bright dot at tip        │
│  arm-target    cursor crosshair         │
│  arm-target-ring  dashed circle at cursor│
└─────────────────────────────────────────┘
```

Positions are computed via FK from the actual physics body angles (not the IK targets),
so the rendered arm reflects the true physical state with any lag or oscillation.

---

## Initialisation (`buildArm`)

Called on page load and window resize:

1. Measure section dimensions
2. Set base position to `(width/2, height − 60)`
3. Clear all bodies and joints from arm world
4. Create 3 link bodies positioned straight up from base
5. Add pin joint (base to world) and revolute joints (link to link)
6. Reset IK angles and cursor position
