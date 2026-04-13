# Physics Playground — Project Documentation

A static website with two interactive physics-based demos rendered in real time:
a **3-DOF robot arm** that tracks the cursor, and a **robot car** that drives across
procedural terrain toward the mouse.

Everything runs in the browser with zero dependencies — no build tools, no npm, just
vanilla HTML + CSS + JS.

---

## File Structure

```
newsite/
├── index.html            # Page skeleton (2 sections)
├── styles.css            # All visual styling (arm, car, terrain, effects)
├── simplephysicslib.js   # Reusable 2D physics engine (SP namespace)
├── script.js             # Application logic (arm + car simulations)
└── docs/
    ├── README.md          ← you are here
    ├── physics-engine.md  # How SimplePhysicsLib works
    ├── robot-arm.md       # 3-DOF arm: IK, PD control, rendering
    ├── robot-car.md       # Car: terrain, contacts, engine drive
    └── main-loop.md       # Game loop, timing, events
```

---

## What Lives Where

### `simplephysicslib.js` — **The Engine** (generic, reusable)

This file knows **nothing** about arms or cars. It provides building blocks:

| Module | Purpose |
|---|---|
| `SP.Vec2` | 2D vector math (add, sub, dot, cross, rotate, normalize, …) |
| `SP.Body` | Rigid body with position, angle, velocity, forces, integration |
| `SP.World` | Simulation loop: gravity → user forces → integrate → constraints → damping |
| `SP.RevoluteJoint` | Constrains two bodies to share a pivot point (hinge) |
| `SP.PinJoint` | Pins one body to a fixed world point |
| `SP.Collision` | Helpers: closest-point-on-segment, spring-damper force |
| `SP.Noise` | 1D value noise + fBm (for terrain generation) |
| `SP.clamp` | Utility clamp function |

### `script.js` — **The Application** (site-specific)

Uses `SP` to build two simulations:

| Section | Lines | What it does |
|---|---|---|
| **Part A — Robot Car** | 1–152 | Terrain generation, wheel contacts, engine drive, eye tracking, rendering |
| **Part B — Robot Arm** | 154–351 | 3-DOF arm bodies, CCD inverse kinematics, PD torque control, SVG rendering |
| **Main Loop** | 353–374 | `requestAnimationFrame` tick: IK → physics step → render |
| **Events & Init** | 376–414 | Mouse tracking, IntersectionObserver, resize handler, boot |

### `index.html` — **Structure**

Two `<section>` elements:
1. `#arm-section` — dark background with an SVG overlay for the arm
2. `#footer-section` — terrain SVG + car DOM elements + footer credits

### `styles.css` — **Visuals**

All styling: dark theme, glow effects, arm link/joint appearance, car body/visor/wheels/antenna, terrain gradients.

---

## How It All Fits Together

```
┌──────────────────────────────────────────────────────┐
│                   Browser Tab                        │
│                                                      │
│  ┌─ index.html ────────────────────────────────────┐ │
│  │  <section #arm-section>   ← SVG arm drawn here │ │
│  │  <section #footer-section> ← car DOM + terrain  │ │
│  └─────────────────────────────────────────────────┘ │
│                                                      │
│  ┌─ simplephysicslib.js ──┐  ┌─ script.js ────────┐ │
│  │  SP.World (2 instances)│←─│  carWorld           │ │
│  │  SP.Body               │  │  armWorld           │ │
│  │  SP.RevoluteJoint      │  │  CCD IK solver      │ │
│  │  SP.PinJoint           │  │  PD torque control   │ │
│  │  SP.Collision          │  │  Terrain + contacts  │ │
│  │  SP.Noise              │  │  Rendering           │ │
│  │  SP.Vec2               │  │  Event handling      │ │
│  └────────────────────────┘  └─────────────────────┘ │
│                                                      │
│  ┌─ styles.css ───────────────────────────────────┐  │
│  │  Dark theme, glow effects, car parts, arm SVG  │  │
│  └────────────────────────────────────────────────┘  │
└──────────────────────────────────────────────────────┘
```

---

## Quick Start

Just open `index.html` in a browser. No server needed.

```bash
# Or use any static server:
python3 -m http.server 8000
# → http://localhost:8000
```

Move your mouse over the page:
- **Top section**: the robot arm tracks your cursor
- **Bottom section**: the robot car drives toward your cursor

---

For detailed explanations, see the individual docs:

- [Physics Engine →](physics-engine.md)
- [Robot Arm →](robot-arm.md)
- [Robot Car →](robot-car.md)
- [Main Loop & Timing →](main-loop.md)
