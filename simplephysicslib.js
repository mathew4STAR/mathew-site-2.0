/* ═══════════════════════════════════════════════════════════════
 *  SimplePhysicsLib  —  tiny 2-D rigid-body physics engine
 *  Zero dependencies.  Exposes the global namespace  SP.
 * ═══════════════════════════════════════════════════════════════ */
const SP = (() => {
  'use strict';

  /* ── Vec2 ─────────────────────────────────────────────────── */
  const Vec2 = {
    create(x, y)        { return { x, y }; },
    clone(v)             { return { x: v.x, y: v.y }; },
    add(a, b)            { return { x: a.x + b.x, y: a.y + b.y }; },
    sub(a, b)            { return { x: a.x - b.x, y: a.y - b.y }; },
    scale(v, s)          { return { x: v.x * s, y: v.y * s }; },
    dot(a, b)            { return a.x * b.x + a.y * b.y; },
    cross(a, b)          { return a.x * b.y - a.y * b.x; },
    length(v)            { return Math.hypot(v.x, v.y); },
    lengthSq(v)          { return v.x * v.x + v.y * v.y; },
    distance(a, b)       { return Math.hypot(a.x - b.x, a.y - b.y); },
    normalize(v) {
      const len = Math.hypot(v.x, v.y);
      return len < 1e-9 ? { x: 0, y: -1 } : { x: v.x / len, y: v.y / len };
    },
    perpendicular(v)     { return { x: -v.y, y: v.x }; },
    rotate(v, angle) {
      const c = Math.cos(angle), s = Math.sin(angle);
      return { x: v.x * c - v.y * s, y: v.x * s + v.y * c };
    },
    lerp(a, b, t)        { return { x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t }; },
    negate(v)            { return { x: -v.x, y: -v.y }; }
  };

  /* ── Body ─────────────────────────────────────────────────── */
  class Body {
    /**
     * @param {Object} opts
     * @param {number} opts.x
     * @param {number} opts.y
     * @param {number} [opts.angle=0]
     * @param {number} [opts.mass=1]
     * @param {number} [opts.inertia=1]
     * @param {boolean} [opts.isStatic=false]
     * @param {number} [opts.maxSpeed=Infinity]
     */
    constructor(opts = {}) {
      this.pos     = Vec2.create(opts.x || 0, opts.y || 0);
      this.angle   = opts.angle || 0;
      this.vel     = Vec2.create(0, 0);
      this.omega   = 0;
      this.mass    = opts.mass    || 1;
      this.inertia = opts.inertia || 1;
      this.invMass    = opts.isStatic ? 0 : 1 / this.mass;
      this.invInertia = opts.isStatic ? 0 : 1 / this.inertia;
      this.isStatic   = !!opts.isStatic;
      this.maxSpeed   = opts.maxSpeed ?? Infinity;

      // force accumulator (reset each sub-step)
      this.force  = Vec2.create(0, 0);
      this.torque = 0;
    }

    resetForces() { this.force.x = 0; this.force.y = 0; this.torque = 0; }

    /** Apply force at centre of mass. */
    applyForce(f) { this.force.x += f.x; this.force.y += f.y; }

    /** Apply force at a world-space point (generates torque). */
    applyForceAt(f, worldPt) {
      this.force.x += f.x;
      this.force.y += f.y;
      const r = Vec2.sub(worldPt, this.pos);
      this.torque += Vec2.cross(r, f);
    }

    /** Apply pure torque (no linear force). */
    applyTorque(tau) { this.torque += tau; }

    /** Convert local-space point to world-space. */
    localToWorld(local) {
      return Vec2.add(this.pos, Vec2.rotate(local, this.angle));
    }

    /** Convert world-space point to local-space. */
    worldToLocal(world) {
      return Vec2.rotate(Vec2.sub(world, this.pos), -this.angle);
    }

    /** World-space velocity at a world-space point on this body. */
    velocityAt(worldPt) {
      const r = Vec2.sub(worldPt, this.pos);
      return {
        x: this.vel.x - this.omega * r.y,
        y: this.vel.y + this.omega * r.x
      };
    }

    /** Symplectic Euler integration. */
    integrate(dt) {
      if (this.isStatic) return;
      this.vel.x += this.force.x * this.invMass * dt;
      this.vel.y += this.force.y * this.invMass * dt;
      this.omega += this.torque * this.invInertia * dt;
      this.pos.x += this.vel.x * dt;
      this.pos.y += this.vel.y * dt;
      this.angle += this.omega * dt;
    }

    /** Frame-rate-independent velocity damping. */
    damp(linFactor, angFactor, dt) {
      if (this.isStatic) return;
      const lf = Math.pow(linFactor, dt);
      this.vel.x *= lf;
      this.vel.y *= lf;
      this.omega *= Math.pow(angFactor, dt);
    }

    /** Clamp speed to maxSpeed. */
    clampSpeed() {
      if (this.isStatic || this.maxSpeed === Infinity) return;
      const spd = Math.hypot(this.vel.x, this.vel.y);
      if (spd > this.maxSpeed) {
        const s = this.maxSpeed / spd;
        this.vel.x *= s;
        this.vel.y *= s;
      }
    }
  }

  /* ── RevoluteJoint ────────────────────────────────────────── */
  /**
   * Constrains two bodies to share a common anchor point.
   * The bodies can rotate freely relative to each other.
   */
  class RevoluteJoint {
    /**
     * @param {Body} bodyA
     * @param {Object} localA  — anchor in A's local frame {x,y}
     * @param {Body} bodyB
     * @param {Object} localB  — anchor in B's local frame {x,y}
     */
    constructor(bodyA, localA, bodyB, localB) {
      this.bodyA  = bodyA;
      this.localA = Vec2.clone(localA);
      this.bodyB  = bodyB;
      this.localB = Vec2.clone(localB);
    }

    /** Position-level constraint solve (called multiple times per sub-step). */
    solve() {
      const wA = this.bodyA.localToWorld(this.localA);
      const wB = this.bodyB.localToWorld(this.localB);
      const delta = Vec2.sub(wA, wB);

      const rA = Vec2.sub(wA, this.bodyA.pos);
      const rB = Vec2.sub(wB, this.bodyB.pos);

      // Effective inverse mass along X and Y independently
      const imA = this.bodyA.invMass;
      const imB = this.bodyB.invMass;
      const iiA = this.bodyA.invInertia;
      const iiB = this.bodyB.invInertia;

      const emX = imA + imB + iiA * rA.y * rA.y + iiB * rB.y * rB.y;
      const emY = imA + imB + iiA * rA.x * rA.x + iiB * rB.x * rB.x;

      if (emX < 1e-12 && emY < 1e-12) return;

      const px = emX > 1e-12 ? -delta.x / emX : 0;
      const py = emY > 1e-12 ? -delta.y / emY : 0;

      // Apply to body A
      this.bodyA.pos.x += px * imA;
      this.bodyA.pos.y += py * imA;
      this.bodyA.angle += iiA * (rA.x * py - rA.y * px);

      // Apply to body B (opposite)
      this.bodyB.pos.x -= px * imB;
      this.bodyB.pos.y -= py * imB;
      this.bodyB.angle -= iiB * (rB.x * py - rB.y * px);
    }
  }

  /* ── PinJoint ─────────────────────────────────────────────── */
  /**
   * Pins a body's local anchor to a fixed world position.
   */
  class PinJoint {
    /**
     * @param {Body}   body
     * @param {Object} localAnchor — point on body in local frame {x,y}
     * @param {Object} worldAnchor — fixed world position {x,y}
     */
    constructor(body, localAnchor, worldAnchor) {
      this.body        = body;
      this.localAnchor = Vec2.clone(localAnchor);
      this.worldAnchor = Vec2.clone(worldAnchor);
    }

    solve() {
      const w = this.body.localToWorld(this.localAnchor);
      const delta = Vec2.sub(w, this.worldAnchor);

      const r   = Vec2.sub(w, this.body.pos);
      const im  = this.body.invMass;
      const ii  = this.body.invInertia;

      const emX = im + ii * r.y * r.y;
      const emY = im + ii * r.x * r.x;

      if (emX < 1e-12 && emY < 1e-12) return;

      const px = emX > 1e-12 ? -delta.x / emX : 0;
      const py = emY > 1e-12 ? -delta.y / emY : 0;

      this.body.pos.x += px * im;
      this.body.pos.y += py * im;
      this.body.angle += ii * (r.x * py - r.y * px);
    }
  }

  /* ── World ────────────────────────────────────────────────── */
  class World {
    /**
     * @param {Object} opts
     * @param {number} [opts.gravity=882]
     * @param {number} [opts.subSteps=8]
     * @param {number} [opts.linearDamping=0.92]
     * @param {number} [opts.angularDamping=0.90]
     * @param {number} [opts.constraintIters=6]
     */
    constructor(opts = {}) {
      this.gravityY        = opts.gravity        ?? 882;
      this.subSteps        = opts.subSteps        ?? 8;
      this.linearDamping   = opts.linearDamping   ?? 0.92;
      this.angularDamping  = opts.angularDamping  ?? 0.90;
      this.constraintIters = opts.constraintIters ?? 6;
      this.bodies   = [];
      this.joints   = [];
      this.onPreStep  = null;   // (dt) => {}  — apply custom forces
      this.onPostStep = null;   // (dt) => {}  — boundary clamping, etc.
    }

    addBody(body)   { this.bodies.push(body); return body; }
    addJoint(joint)  { this.joints.push(joint);  return joint;  }

    step(frameDt) {
      const dt = frameDt / this.subSteps;
      for (let s = 0; s < this.subSteps; s++) {
        // 1. Reset + gravity
        for (const b of this.bodies) {
          b.resetForces();
          if (!b.isStatic) b.force.y += b.mass * this.gravityY;
        }
        // 2. User force callback
        if (this.onPreStep) this.onPreStep(dt);
        // 3. Integrate
        for (const b of this.bodies) b.integrate(dt);
        // 4. Solve constraints
        for (let i = 0; i < this.constraintIters; i++) {
          for (const j of this.joints) j.solve(dt);
        }
        // 5. Damping + speed cap
        for (const b of this.bodies) {
          b.damp(this.linearDamping, this.angularDamping, dt);
          b.clampSpeed();
        }
        // 6. User post-step callback
        if (this.onPostStep) this.onPostStep(dt);
      }
    }
  }

  /* ── Collision helpers ────────────────────────────────────── */
  const Collision = {
    /** Closest point on line-segment ab to point p. */
    closestPointOnSegment(p, a, b) {
      const ab = Vec2.sub(b, a);
      const sq = Vec2.dot(ab, ab);
      if (sq < 1e-10) return Vec2.clone(a);
      const t = clamp(Vec2.dot(Vec2.sub(p, a), ab) / sq, 0, 1);
      return { x: a.x + ab.x * t, y: a.y + ab.y * t };
    },

    /** Spring-damper normal magnitude (clamped ≥ 0). */
    springDamperForce(penetration, vNormal, k, c) {
      const f = k * penetration - c * vNormal;
      return f > 0 ? f : 0;
    }
  };

  /* ── Noise ────────────────────────────────────────────────── */
  const Noise = {
    fract(x)   { return x - Math.floor(x); },
    hash1D(p)  { return Noise.fract(Math.sin(p * 127.1 + 311.7) * 43758.5453123); },

    valueNoise(x) {
      const i = Math.floor(x);
      const f = x - i;
      const u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
      return Noise.hash1D(i) * (1.0 - u) + Noise.hash1D(i + 1.0) * u;
    },

    fbm(x, seed, octaves, lacunarity, persistence) {
      let value = 0, amp = 1, freq = 1, maxAmp = 0, offset = seed;
      for (let i = 0; i < octaves; i++) {
        value  += amp * Noise.valueNoise(x * freq + offset);
        maxAmp += amp;
        offset += 97.31;
        freq   *= lacunarity;
        amp    *= persistence;
      }
      return value / maxAmp;
    }
  };

  /* ── Utility ──────────────────────────────────────────────── */
  function clamp(v, min, max) { return Math.max(min, Math.min(max, v)); }

  /* ── Public API ───────────────────────────────────────────── */
  return {
    Vec2, Body, World, RevoluteJoint, PinJoint,
    Collision, Noise, clamp
  };
})();
