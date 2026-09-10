const canvas = document.getElementById('ant-canvas');
const ctx = canvas.getContext('2d');

let width = window.innerWidth;
let height = window.innerHeight;
canvas.width = width;
canvas.height = height;

// Sim parameters
const ANT_COUNT = 500;
const ANT_SPEED = 2.0;
const WANDER_STRENGTH = 0.3; // hOw DrunK the aNt bEhAHVES
const SENSOR_ANGLE = Math.PI / 4; // 45 degrees
const SENSOR_DIST = 15;
const TURN_SPEED = 0.15;
const DECAY_RATE_HOME = 0.99; // Evaporates slowly
const DECAY_RATE_FOOD = 0.995; // Food trails must persist longer to be found
const PHEROMONE_STRENGTH = 1.0; // Keep at 1.0 when using Math.max gradient

// Nest
const nest = {
  x: width - 80,
  y: height - 80,
  radius: 40
};

// Pheromone Grids
const GRID_SCALE = 4;
let gridW = Math.ceil(width / GRID_SCALE);
let gridH = Math.ceil(height / GRID_SCALE);
let pheromonesHome = new Float32Array(gridW * gridH);
let pheromonesFood = new Float32Array(gridW * gridH);

// Food sources
let foods = [];

function getPheromone(grid, x, y) {
  const gx = Math.floor(x / GRID_SCALE);
  const gy = Math.floor(y / GRID_SCALE);
  if (gx < 0 || gx >= gridW || gy < 0 || gy >= gridH) return 0;
  return grid[gy * gridW + gx];
}

function addPheromone(grid, x, y, amount) {
  const gx = Math.floor(x / GRID_SCALE);
  const gy = Math.floor(y / GRID_SCALE);
  if (gx >= 0 && gx < gridW && gy >= 0 && gy < gridH) {
    const idx = gy * gridW + gx;
    // Use Math.max to prevent looping ants from creating fake local maxima.
    // The gradient will strictly point back to the source (Nest or Food).
    grid[idx] = Math.max(grid[idx], amount);
  }
}

// The Ant class
class Ant {
  constructor(x, y, angle) {
    this.x = x;
    this.y = y;
    this.angle = angle;
    this.hasFood = false;
    this.homeEnergy = 255;
    this.foodEnergy = 0;
  }

  update() {
    let targetGrid = this.hasFood ? pheromonesHome : pheromonesFood;
    let movedToTarget = false;

    // Energy decay and Pheromone Deposition
    if (this.hasFood) {
      // Drain slowly so they can cross large screens (0.15 per frame = ~3400px range)
      this.foodEnergy = Math.max(0, this.foodEnergy - 0.15);
      // Drop Food Pheromone
      addPheromone(pheromonesFood, this.x, this.y, this.foodEnergy);
    } else {
      this.homeEnergy = Math.max(0, this.homeEnergy - 0.15);
      // Drop Home Pheromone
      addPheromone(pheromonesHome, this.x, this.y, this.homeEnergy);
    }

    if (!this.hasFood) {
      // 1. Foraging: Check for Food
      for (let i = foods.length - 1; i >= 0; i--) {
        const f = foods[i];
        const dx = f.x - this.x;
        const dy = f.y - this.y;
        const dist = Math.sqrt(dx * dx + dy * dy);

        if (dist < f.radius) {
          // Grab food
          f.radius -= 0.5;
          if (f.radius <= 0) foods.splice(i, 1);

          this.hasFood = true;
          this.foodEnergy = 255;
          this.angle += Math.PI; // Turn around
          movedToTarget = true;
          break;
        } else if (dist < 50) {
          // Steer towards food if close
          const angleToFood = Math.atan2(dy, dx);
          let diff = angleToFood - this.angle;
          while (diff < -Math.PI) diff += Math.PI * 2;
          while (diff > Math.PI) diff -= Math.PI * 2;
          this.angle += diff * 0.2;
          movedToTarget = true;
        }
      }
    } else {
      // 2. Returning: Check for Nest
      const dx = nest.x - this.x;
      const dy = nest.y - this.y;
      const dist = Math.sqrt(dx * dx + dy * dy);

      if (dist < nest.radius) {
        // Drop food at nest
        this.hasFood = false;
        this.homeEnergy = 255; // Reset home energy since we are at home
        this.angle += Math.PI; // Turn around and go back out
        movedToTarget = true;
      } else if (dist < 100) {
        // Steer towards nest if close
        const angleToNest = Math.atan2(dy, dx);
        let diff = angleToNest - this.angle;
        while (diff < -Math.PI) diff += Math.PI * 2;
        while (diff > Math.PI) diff -= Math.PI * 2;
        this.angle += diff * 0.2;
        movedToTarget = true;
      }
    }

    // 3. Sense Pheromones if no direct target nearby
    if (!movedToTarget) {
      const leftS = getPheromone(
        targetGrid,
        this.x + Math.cos(this.angle - SENSOR_ANGLE) * SENSOR_DIST,
        this.y + Math.sin(this.angle - SENSOR_ANGLE) * SENSOR_DIST
      );
      const centerS = getPheromone(
        targetGrid,
        this.x + Math.cos(this.angle) * SENSOR_DIST,
        this.y + Math.sin(this.angle) * SENSOR_DIST
      );
      const rightS = getPheromone(
        targetGrid,
        this.x + Math.cos(this.angle + SENSOR_ANGLE) * SENSOR_DIST,
        this.y + Math.sin(this.angle + SENSOR_ANGLE) * SENSOR_DIST
      );

      // Steer towards strongest pheromone
      if (centerS > leftS && centerS > rightS) {
        // Keep going straight
      } else if (leftS > rightS) {
        this.angle -= TURN_SPEED;
      } else if (rightS > leftS) {
        this.angle += TURN_SPEED;
      }

      // Add random wander
      this.angle += (Math.random() - 0.5) * WANDER_STRENGTH;
    }

    // 4. Move forward
    this.x += Math.cos(this.angle) * ANT_SPEED;
    this.y += Math.sin(this.angle) * ANT_SPEED;

    // Wall bouncing
    if (this.x < 0) {
      this.x = 0;
      this.angle = Math.PI - this.angle;
    } else if (this.x > width) {
      this.x = width;
      this.angle = Math.PI - this.angle;
    }
    if (this.y < 0) {
      this.y = 0;
      this.angle = -this.angle;
    } else if (this.y > height) {
      this.y = height;
      this.angle = -this.angle;
    }
  }

  draw(ctx) {
    // Draw ant body
    ctx.fillStyle = 'rgba(255, 255, 255, 0.8)';
    ctx.beginPath();
    ctx.arc(this.x, this.y, 1.5, 0, Math.PI * 2);
    ctx.fill();

    // Draw food dot if carrying
    if (this.hasFood) {
      ctx.fillStyle = 'rgba(100, 255, 100, 1)';
      ctx.beginPath();
      ctx.arc(this.x, this.y, 1, 0, Math.PI * 2);
      ctx.fill();
    }
  }
}

// Initialize ants
let ants = [];
function initAnts() {
  ants = [];
  for (let i = 0; i < ANT_COUNT; i++) {
    // Spawn ants at the nest
    const x = nest.x + (Math.random() - 0.5) * nest.radius;
    const y = nest.y + (Math.random() - 0.5) * nest.radius;
    const angle = Math.random() * Math.PI * 2;
    ants.push(new Ant(x, y, angle));
  }
}

// Periodically spawn food
setInterval(() => {
  if (foods.length < 5) {
    foods.push({
      x: Math.random() * (width - 100) + 50,
      y: Math.random() * (height - 100) + 50,
      radius: 15 + Math.random() * 15 // Food size/amount
    });
  }
}, 3000);

// Animation loop
function animate() {
  // Trail fade effect
  ctx.fillStyle = 'rgba(13, 13, 13, 0.08)';
  ctx.fillRect(0, 0, width, height);

  // Decay pheromones
  for (let i = 0; i < gridW * gridH; i++) {
    pheromonesHome[i] *= DECAY_RATE_HOME;
    pheromonesFood[i] *= DECAY_RATE_FOOD;
  }

  // Draw nest
  ctx.fillStyle = 'rgba(50, 30, 10, 0.5)'; // subtle brown for nest
  ctx.beginPath();
  ctx.arc(nest.x, nest.y, nest.radius, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = 'rgba(100, 60, 20, 0.8)';
  ctx.stroke();

  // Draw foods
  for (const f of foods) {
    ctx.fillStyle = 'rgba(100, 255, 100, 0.6)'; // Greenish food
    ctx.beginPath();
    ctx.arc(f.x, f.y, f.radius, 0, Math.PI * 2);
    ctx.fill();
  }

  // Update and draw ants
  for (const ant of ants) {
    ant.update();
    ant.draw(ctx);
  }

  requestAnimationFrame(animate);
}

// Handle resizing
window.addEventListener('resize', () => {
  width = window.innerWidth;
  height = window.innerHeight;
  canvas.width = width;
  canvas.height = height;

  nest.x = width - 80;
  nest.y = height - 80;

  // Resize pheromone grid
  gridW = Math.ceil(width / GRID_SCALE);
  gridH = Math.ceil(height / GRID_SCALE);
  pheromonesHome = new Float32Array(gridW * gridH);
  pheromonesFood = new Float32Array(gridW * gridH);

  ctx.fillStyle = '#0d0d0d';
  ctx.fillRect(0, 0, width, height);
});

// Start simulation
ctx.fillStyle = '#0d0d0d';
ctx.fillRect(0, 0, width, height);
initAnts();
animate();
