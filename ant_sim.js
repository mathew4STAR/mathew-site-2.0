const canvas = document.getElementById('ant-canvas');
const ctx = canvas.getContext('2d');

let width = window.innerWidth;
let height = window.innerHeight;
canvas.width = width;
canvas.height = height;

// Sim parameters
const ANT_COUNT = 500;
const ANT_SPEED = 1.5;
const WANDER_STRENGTH = 0.6; // hOw DrunK the aNt bEhAHVES
const SENSOR_ANGLE = Math.PI / 4; // 45 degrees
const SENSOR_DIST = 15;
const TURN_SPEED = 0.15;
const DECAY_RATE = 0.98;

// Pheromone Grid
const GRID_SCALE = 4;
let gridW = Math.ceil(width / GRID_SCALE);
let gridH = Math.ceil(height / GRID_SCALE);
let pheromones = new Float32Array(gridW * gridH);

// Food sources
let foods = [];

function getPheromone(x, y) {
  const gx = Math.floor(x / GRID_SCALE);
  const gy = Math.floor(y / GRID_SCALE);
  if (gx < 0 || gx >= gridW || gy < 0 || gy >= gridH) return 0;
  return pheromones[gy * gridW + gx];
}

function addPheromone(x, y, amount) {
  const gx = Math.floor(x / GRID_SCALE);
  const gy = Math.floor(y / GRID_SCALE);
  if (gx >= 0 && gx < gridW && gy >= 0 && gy < gridH) {
    pheromones[gy * gridW + gx] = Math.min(255, pheromones[gy * gridW + gx] + amount);
  }
}

// The Ant class
class Ant {
  constructor(x, y, angle) {
    this.x = x;
    this.y = y;
    this.angle = angle;
  }

  update() {
    // 1. Sense Food (Attractor)
    let movedToFood = false;
    for (let i = foods.length - 1; i >= 0; i--) {
      const f = foods[i];
      const dx = f.x - this.x;
      const dy = f.y - this.y;
      const dist = Math.sqrt(dx * dx + dy * dy);

      if (dist < f.radius) {
        // Eat food (deplete it)
        f.radius -= 0.5;
        if (f.radius <= 0) foods.splice(i, 1);
        movedToFood = true;
        // Strong trail when eating
        addPheromone(this.x, this.y, 50);
        break;
      } else if (dist < 100) {
        // Steer towards food if close
        const angleToFood = Math.atan2(dy, dx);

        // Normalize angle difference to avoid spinning
        let diff = angleToFood - this.angle;
        while (diff < -Math.PI) diff += Math.PI * 2;
        while (diff > Math.PI) diff -= Math.PI * 2;

        this.angle += diff * 0.1;
        movedToFood = true;
      }
    }

    // 2. Sense Pheromones if no food nearby
    if (!movedToFood) {
      const leftS = getPheromone(
        this.x + Math.cos(this.angle - SENSOR_ANGLE) * SENSOR_DIST,
        this.y + Math.sin(this.angle - SENSOR_ANGLE) * SENSOR_DIST
      );
      const centerS = getPheromone(
        this.x + Math.cos(this.angle) * SENSOR_DIST,
        this.y + Math.sin(this.angle) * SENSOR_DIST
      );
      const rightS = getPheromone(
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

    // 3. Move forward
    this.x += Math.cos(this.angle) * ANT_SPEED;
    this.y += Math.sin(this.angle) * ANT_SPEED;

    // 4. Deposit Pheromone
    addPheromone(this.x, this.y, 10);

    // Screen wrapping
    if (this.x < 0) this.x += width;
    if (this.x > width) this.x -= width;
    if (this.y < 0) this.y += height;
    if (this.y > height) this.y -= height;
  }

  draw(ctx) {
    ctx.fillStyle = 'rgba(255, 255, 255, 0.8)';
    ctx.beginPath();
    ctx.arc(this.x, this.y, 1, 0, Math.PI * 2);
    ctx.fill();
  }
}

// Initialize ants
let ants = [];
function initAnts() {
  ants = [];
  for (let i = 0; i < ANT_COUNT; i++) {
    const x = Math.random() * width;
    const y = Math.random() * height;
    const angle = Math.random() * Math.PI * 2;
    ants.push(new Ant(x, y, angle));
  }
}

// Periodically spawn food
setInterval(() => {
  if (foods.length < 5) {
    foods.push({
      x: Math.random() * width,
      y: Math.random() * height,
      radius: 15 + Math.random() * 15 // Food size/amount
    });
  }
}, 3000);

// Animation loop
function animate() {
  // Trail fade effect (draw semi-transparent black rectangle over previous frame)
  ctx.fillStyle = 'rgba(13, 13, 13, 0.08)'; // Slightly more persistent trails
  ctx.fillRect(0, 0, width, height);

  // Decay pheromones
  for (let i = 0; i < pheromones.length; i++) {
    pheromones[i] *= DECAY_RATE;
  }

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

  // Resize pheromone grid
  gridW = Math.ceil(width / GRID_SCALE);
  gridH = Math.ceil(height / GRID_SCALE);
  pheromones = new Float32Array(gridW * gridH);

  // Re-fill the background immediately on resize
  ctx.fillStyle = '#0d0d0d';
  ctx.fillRect(0, 0, width, height);
});

// Start simulation
ctx.fillStyle = '#0d0d0d';
ctx.fillRect(0, 0, width, height);
initAnts();
animate();
