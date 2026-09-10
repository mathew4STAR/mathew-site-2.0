const canvas = document.getElementById('ant-canvas');
const ctx = canvas.getContext('2d');

let width = window.innerWidth;
let height = window.innerHeight;
canvas.width = width;
canvas.height = height;

/* ═══════════════════════════════════════════════
   GLOBAL PARAMETERS
═══════════════════════════════════════════════ */
const ANTS_PER_SPECIES = 200;
const SENSOR_ANGLE     = Math.PI / 4;
const SENSOR_DIST      = 20;
const DECAY_HOME       = 0.995;
const DECAY_FOOD       = 0.997;
const DECAY_TERR       = 0.999;
const GRID_SCALE       = 4;      // pheromone grid
const SPATIAL_CELL     = 50;     // spatial hash cell size

/* ═══════════════════════════════════════════════
   PHEROMONE GRIDS  (Home, Food, Territory)
═══════════════════════════════════════════════ */
let gridW = Math.ceil(width  / GRID_SCALE);
let gridH = Math.ceil(height / GRID_SCALE);
let phHome = new Float32Array(gridW * gridH);
let phFood = new Float32Array(gridW * gridH);
let phTerr = new Float32Array(gridW * gridH);   // Species B territory

function getPh(grid, x, y) {
  const gx = Math.floor(x / GRID_SCALE);
  const gy = Math.floor(y / GRID_SCALE);
  if (gx < 0 || gx >= gridW || gy < 0 || gy >= gridH) return 0;
  return grid[gy * gridW + gx];
}

function setPh(grid, x, y, amount) {
  const gx = Math.floor(x / GRID_SCALE);
  const gy = Math.floor(y / GRID_SCALE);
  if (gx < 0 || gx >= gridW || gy < 0 || gy >= gridH) return;
  const idx = gy * gridW + gx;
  grid[idx] = Math.max(grid[idx], amount); // gradient, not sum
}

/* ═══════════════════════════════════════════════
   SPATIAL HASH  (avoids O(n²) neighbour search)
═══════════════════════════════════════════════ */
let spatialCols = Math.ceil(width  / SPATIAL_CELL);
let spatialRows = Math.ceil(height / SPATIAL_CELL);
let spatialGrid = [];

function rebuildSpatial() {
  spatialGrid = new Array(spatialCols * spatialRows).fill(null).map(() => []);
}

function insertSpatial(ant) {
  const col = Math.floor(ant.x / SPATIAL_CELL);
  const row = Math.floor(ant.y / SPATIAL_CELL);
  if (col < 0 || col >= spatialCols || row < 0 || row >= spatialRows) return;
  spatialGrid[row * spatialCols + col].push(ant);
}

// Returns all ants in this cell and 8 neighbours
function getNearby(x, y) {
  const col = Math.floor(x / SPATIAL_CELL);
  const row = Math.floor(y / SPATIAL_CELL);
  const results = [];
  for (let dr = -1; dr <= 1; dr++) {
    for (let dc = -1; dc <= 1; dc++) {
      const r = row + dr, c = col + dc;
      if (r < 0 || r >= spatialRows || c < 0 || c >= spatialCols) continue;
      const cell = spatialGrid[r * spatialCols + c];
      for (let i = 0; i < cell.length; i++) results.push(cell[i]);
    }
  }
  return results;
}

/* ═══════════════════════════════════════════════
   NEST  (Species B only)
═══════════════════════════════════════════════ */
const nest = { x: width - 100, y: height - 100, radius: 40 };

/* ═══════════════════════════════════════════════
   FOOD SOURCES
═══════════════════════════════════════════════ */
let foods = [];

function spawnFood() {
  if (foods.length < 6) {
    foods.push({
      x: Math.random() * (width  - 160) + 80,
      y: Math.random() * (height - 160) + 80,
      radius: 12 + Math.random() * 14
    });
  }
}

setInterval(spawnFood, 3500);
spawnFood(); spawnFood(); spawnFood(); // start with a few

/* ═══════════════════════════════════════════════
   ANT CLASS
═══════════════════════════════════════════════ */
/*
  species: 'A' nomad  | 'B' fortress | 'C' opportunist
*/
class Ant {
  constructor(x, y, angle, species) {
    this.x = x; this.y = y;
    this.angle = angle;
    this.species = species;

    /* --- per-species tuning --- */
    if (species === 'A') {
      this.speed    = 2.2;
      this.wander   = 0.25;
      this.hp       = 60;
      this.dmg      = 12;
      this.turnSpd  = 0.18;
      this.color    = 'rgba(255, 80, 80, 0.85)';
    } else if (species === 'B') {
      this.speed    = 1.3;
      this.wander   = 0.15;
      this.hp       = 120;
      this.dmg      = 8;
      this.turnSpd  = 0.12;
      this.color    = 'rgba(80, 140, 255, 0.85)';
      this.hasFood    = false;
      this.homeEnergy = 255;
      this.foodEnergy = 0;
    } else {
      this.speed    = 3.0;
      this.wander   = 0.7;
      this.hp       = 30;
      this.dmg      = 4;
      this.turnSpd  = 0.28;
      this.color    = 'rgba(255, 230, 50, 0.85)';
    }

    /* Boids state for Species A */
    this.vx = Math.cos(angle) * this.speed;
    this.vy = Math.sin(angle) * this.speed;
  }

  /* ---- helper: steer towards angle ---- */
  steerTo(targetAngle, strength) {
    let diff = targetAngle - this.angle;
    while (diff < -Math.PI) diff += Math.PI * 2;
    while (diff >  Math.PI) diff -= Math.PI * 2;
    this.angle += diff * strength;
  }

  /* ---- helper: sample pheromone and steer ---- */
  senseAndSteer(grid) {
    const L = getPh(grid, this.x + Math.cos(this.angle - SENSOR_ANGLE) * SENSOR_DIST,
                          this.y + Math.sin(this.angle - SENSOR_ANGLE) * SENSOR_DIST);
    const C = getPh(grid, this.x + Math.cos(this.angle) * SENSOR_DIST,
                          this.y + Math.sin(this.angle) * SENSOR_DIST);
    const R = getPh(grid, this.x + Math.cos(this.angle + SENSOR_ANGLE) * SENSOR_DIST,
                          this.y + Math.sin(this.angle + SENSOR_ANGLE) * SENSOR_DIST);
    if      (C > L && C > R) { /* straight */ }
    else if (L > R)            this.angle -= this.turnSpd;
    else if (R > L)            this.angle += this.turnSpd;
  }

  /* ============================
     SPECIES A — Nomads (Boids)
     ============================ */
  updateA(nearby) {
    const FIGHT_RADIUS  = 18;
    const FLOCK_RADIUS  = 60;
    const SEP_RADIUS    = 12;

    let sepX = 0, sepY = 0;
    let alignX = 0, alignY = 0;
    let cohX = 0, cohY = 0;
    let cohN = 0;
    let enemyX = 0, enemyY = 0, hasEnemy = false;

    for (const other of nearby) {
      if (other === this) continue;
      const dx = other.x - this.x;
      const dy = other.y - this.y;
      const d2 = dx * dx + dy * dy;

      if (other.species !== 'A') {
        // Fight
        const fd = Math.sqrt(d2);
        if (fd < FIGHT_RADIUS) {
          other.hp -= this.dmg * 0.016;
          this.hp  -= other.dmg * 0.016;
        }
        // Steer towards enemies
        if (fd < 120) { enemyX += dx; enemyY += dy; hasEnemy = true; }
      } else {
        // Flock with allies
        if (d2 < SEP_RADIUS * SEP_RADIUS) {
          sepX -= dx; sepY -= dy;
        } else if (d2 < FLOCK_RADIUS * FLOCK_RADIUS) {
          alignX += other.vx; alignY += other.vy;
          cohX += other.x;   cohY += other.y;
          cohN++;
        }
      }
    }

    // Apply boids forces
    const wx = this.vx + sepX * 0.04 + alignX * 0.02 + (cohN ? (cohX / cohN - this.x) * 0.005 : 0) + (hasEnemy ? enemyX * 0.02 : 0);
    const wy = this.vy + sepY * 0.04 + alignY * 0.02 + (cohN ? (cohY / cohN - this.y) * 0.005 : 0) + (hasEnemy ? enemyY * 0.02 : 0);
    const len = Math.sqrt(wx * wx + wy * wy) || 1;
    this.vx = (wx / len) * this.speed;
    this.vy = (wy / len) * this.speed;
    this.angle = Math.atan2(this.vy, this.vx);
    this.angle += (Math.random() - 0.5) * this.wander;

    // Consume food
    for (let i = foods.length - 1; i >= 0; i--) {
      const f = foods[i];
      const dx = f.x - this.x, dy = f.y - this.y;
      if (dx * dx + dy * dy < f.radius * f.radius) {
        f.radius -= 0.3;
        if (f.radius <= 0) foods.splice(i, 1);
        // Mitosis
        if (Math.random() < 0.006) spawnAnt('A', this.x, this.y);
      }
    }

    this.moveAndBounce();
  }

  /* ============================
     SPECIES B — Fortress Builders
     ============================ */
  updateB(nearby) {
    const FIGHT_RADIUS = 16;

    // Combat: engage any non-B within range
    for (const other of nearby) {
      if (other === this || other.species === 'B') continue;
      const dx = other.x - this.x, dy = other.y - this.y;
      const d = Math.sqrt(dx * dx + dy * dy);
      if (d < FIGHT_RADIUS) {
        other.hp -= this.dmg * 0.016;
        this.hp  -= other.dmg * 0.016;
      }
    }

    // Drop territory pheromone constantly
    setPh(phTerr, this.x, this.y, 200);

    // Dual-pheromone foraging (same logic as single-species version)
    let movedToTarget = false;

    if (this.hasFood) {
      this.foodEnergy = Math.max(0, this.foodEnergy - 0.15);
      setPh(phFood, this.x, this.y, this.foodEnergy);

      // Check for nest
      const dx = nest.x - this.x, dy = nest.y - this.y;
      const d = Math.sqrt(dx * dx + dy * dy);
      if (d < nest.radius) {
        this.hasFood = false;
        this.homeEnergy = 255;
        this.angle += Math.PI;
        movedToTarget = true;
        // Spawn a new ant as reward for delivering food
        if (Math.random() < 0.3) spawnAnt('B', nest.x, nest.y);
      } else if (d < 100) {
        this.steerTo(Math.atan2(dy, dx), 0.2);
        movedToTarget = true;
      }
      if (!movedToTarget) this.senseAndSteer(phHome);
    } else {
      this.homeEnergy = Math.max(0, this.homeEnergy - 0.15);
      setPh(phHome, this.x, this.y, this.homeEnergy);

      // Check for food
      for (let i = foods.length - 1; i >= 0; i--) {
        const f = foods[i];
        const dx = f.x - this.x, dy = f.y - this.y;
        const d = Math.sqrt(dx * dx + dy * dy);
        if (d < f.radius) {
          f.radius -= 0.5;
          if (f.radius <= 0) foods.splice(i, 1);
          this.hasFood = true;
          this.foodEnergy = 255;
          this.angle += Math.PI;
          movedToTarget = true;
          break;
        } else if (d < 50) {
          this.steerTo(Math.atan2(dy, dx), 0.2);
          movedToTarget = true;
        }
      }
      if (!movedToTarget) this.senseAndSteer(phFood);
    }

    this.angle += (Math.random() - 0.5) * this.wander;
    this.moveAndBounce();
  }

  /* ============================
     SPECIES C — Opportunists
     ============================ */
  updateC(nearby) {
    const FIGHT_RADIUS  = 14;
    const FLEE_RADIUS   = 80;
    const FOOD_RADAR    = 140;

    let fleeX = 0, fleeY = 0, needsFlee = false;
    let closestFood = null, closestFoodDist = Infinity;

    for (const other of nearby) {
      if (other === this) continue;
      const dx = other.x - this.x, dy = other.y - this.y;
      const d  = Math.sqrt(dx * dx + dy * dy);

      if (other.species !== 'C') {
        // Fight (but weakly)
        if (d < FIGHT_RADIUS) {
          other.hp -= this.dmg * 0.016;
          this.hp  -= other.dmg * 0.016;
        }
        // Flee!
        if (d < FLEE_RADIUS) {
          fleeX -= dx / d;
          fleeY -= dy / d;
          needsFlee = true;
        }
      }
    }

    if (needsFlee) {
      // Sprint away
      const fleeDist = Math.sqrt(fleeX * fleeX + fleeY * fleeY) || 1;
      this.steerTo(Math.atan2(fleeY / fleeDist, fleeX / fleeDist), 0.35);
    } else {
      // Radar: look for closest food
      for (const f of foods) {
        const dx = f.x - this.x, dy = f.y - this.y;
        const d  = Math.sqrt(dx * dx + dy * dy);
        if (d < FOOD_RADAR && d < closestFoodDist) {
          closestFoodDist = d;
          closestFood = f;
        }
      }

      if (closestFood) {
        this.steerTo(Math.atan2(closestFood.y - this.y, closestFood.x - this.x), 0.25);
        // Eat it
        const i = foods.indexOf(closestFood);
        if (closestFoodDist < closestFood.radius) {
          closestFood.radius -= 0.4;
          if (closestFood.radius <= 0 && i !== -1) foods.splice(i, 1);
          // Mitosis
          if (Math.random() < 0.005) spawnAnt('C', this.x, this.y);
        }
      } else {
        // Erratic wander
        this.angle += (Math.random() - 0.5) * this.wander;
      }
    }

    this.angle += (Math.random() - 0.5) * (this.wander * 0.3);
    this.moveAndBounce();
  }

  /* ---- shared movement with wall bounce ---- */
  moveAndBounce() {
    this.x += Math.cos(this.angle) * this.speed;
    this.y += Math.sin(this.angle) * this.speed;
    if (this.x < 0)     { this.x = 0;     this.angle = Math.PI - this.angle; }
    else if (this.x > width)  { this.x = width;  this.angle = Math.PI - this.angle; }
    if (this.y < 0)     { this.y = 0;     this.angle = -this.angle; }
    else if (this.y > height) { this.y = height; this.angle = -this.angle; }
  }

  draw() {
    ctx.fillStyle = this.color;
    ctx.beginPath();
    ctx.arc(this.x, this.y, 1.5, 0, Math.PI * 2);
    ctx.fill();

    // Food indicator for Species B
    if (this.species === 'B' && this.hasFood) {
      ctx.fillStyle = 'rgba(100, 255, 100, 1)';
      ctx.beginPath();
      ctx.arc(this.x, this.y, 1, 0, Math.PI * 2);
      ctx.fill();
    }
  }
}

/* ═══════════════════════════════════════════════
   ANT POOL
═══════════════════════════════════════════════ */
let ants = [];
const MAX_POP = 350; // per-species cap to avoid lag

function spawnAnt(species, x, y) {
  const count = ants.filter(a => a.species === species).length;
  if (count >= MAX_POP) return;
  const angle = Math.random() * Math.PI * 2;
  ants.push(new Ant(x, y, angle, species));
}

function initAnts() {
  ants = [];
  // Species A — spawn scattered across the screen
  for (let i = 0; i < ANTS_PER_SPECIES; i++) {
    spawnAnt('A', Math.random() * width * 0.6 + width * 0.1, Math.random() * height * 0.6 + height * 0.1);
  }
  // Species B — spawn at their nest (bottom-right)
  for (let i = 0; i < ANTS_PER_SPECIES; i++) {
    spawnAnt('B', nest.x + (Math.random() - 0.5) * nest.radius,
                  nest.y + (Math.random() - 0.5) * nest.radius);
  }
  // Species C — spawn top-left
  for (let i = 0; i < ANTS_PER_SPECIES; i++) {
    spawnAnt('C', Math.random() * width * 0.3 + 20, Math.random() * height * 0.3 + 20);
  }
}

/* ═══════════════════════════════════════════════
   ANIMATION LOOP
═══════════════════════════════════════════════ */
function animate() {
  // Fade / trail
  ctx.fillStyle = 'rgba(13, 13, 13, 0.07)';
  ctx.fillRect(0, 0, width, height);

  // Decay pheromones
  const total = gridW * gridH;
  for (let i = 0; i < total; i++) {
    phHome[i] *= DECAY_HOME;
    phFood[i] *= DECAY_FOOD;
    phTerr[i] *= DECAY_TERR;
  }

  // Draw nest (Species B)
  ctx.fillStyle   = 'rgba(40, 60, 120, 0.45)';
  ctx.strokeStyle = 'rgba(80, 130, 255, 0.7)';
  ctx.lineWidth   = 2;
  ctx.beginPath();
  ctx.arc(nest.x, nest.y, nest.radius, 0, Math.PI * 2);
  ctx.fill();
  ctx.stroke();

  // Draw food
  for (const f of foods) {
    ctx.fillStyle = 'rgba(100, 255, 100, 0.55)';
    ctx.beginPath();
    ctx.arc(f.x, f.y, f.radius, 0, Math.PI * 2);
    ctx.fill();
  }

  // Rebuild spatial hash this frame
  rebuildSpatial();
  for (const ant of ants) insertSpatial(ant);

  // Update ants
  for (const ant of ants) {
    const nearby = getNearby(ant.x, ant.y);
    if      (ant.species === 'A') ant.updateA(nearby);
    else if (ant.species === 'B') ant.updateB(nearby);
    else                          ant.updateC(nearby);
    ant.draw();
  }

  // Cull dead ants
  for (let i = ants.length - 1; i >= 0; i--) {
    if (ants[i].hp <= 0) ants.splice(i, 1);
  }

  requestAnimationFrame(animate);
}

/* ═══════════════════════════════════════════════
   RESIZE
═══════════════════════════════════════════════ */
window.addEventListener('resize', () => {
  width  = window.innerWidth;
  height = window.innerHeight;
  canvas.width  = width;
  canvas.height = height;

  nest.x = width  - 100;
  nest.y = height - 100;

  gridW   = Math.ceil(width  / GRID_SCALE);
  gridH   = Math.ceil(height / GRID_SCALE);
  phHome  = new Float32Array(gridW * gridH);
  phFood  = new Float32Array(gridW * gridH);
  phTerr  = new Float32Array(gridW * gridH);

  spatialCols = Math.ceil(width  / SPATIAL_CELL);
  spatialRows = Math.ceil(height / SPATIAL_CELL);

  ctx.fillStyle = '#0d0d0d';
  ctx.fillRect(0, 0, width, height);
});

/* ═══════════════════════════════════════════════
   START
═══════════════════════════════════════════════ */
ctx.fillStyle = '#0d0d0d';
ctx.fillRect(0, 0, width, height);
rebuildSpatial();
initAnts();
animate();
