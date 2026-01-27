#!/usr/bin/env node
// piecewise_connected_vinit.js
// Connected piecewise track + configurable initial velocity
// Usage examples:
//   node piecewise_connected_vinit.js --start=15 --vinit=4
//   node piecewise_connected_vinit.js -s 5 -v 6
//
// Controls: Space=play/pause  r=reset  q=quit

const readline = require('readline');

// ---- CLI args: --start / -s and --vinit / -v ----
let startX = 0;
let v_init = 30.0; // default initial forward speed (m/s)

for (let i = 2; i < process.argv.length; i++) {
  const a = process.argv[i];
  if (a.startsWith('--start=')) startX = parseFloat(a.split('=')[1]);
  else if (a === '-s' && i + 1 < process.argv.length) { startX = parseFloat(process.argv[i + 1]); i++; }
  else if (a.startsWith('--vinit=')) v_init = parseFloat(a.split('=')[1]);
  else if (a === '-v' && i + 1 < process.argv.length) { v_init = parseFloat(process.argv[i + 1]); i++; }
}
if (Number.isNaN(startX)) startX = 0;
if (Number.isNaN(v_init) || v_init < 0) v_init = 4.0;

// ----- Original piecewise functions (no offsets) -----
function f1_raw(x) { return 20 - 0.2 * x * x; }                      // intended on [0,10]
function f2_raw(x) { return 0.004 * Math.pow(x - 10, 4) + 12.5; }    // intended on (10,20]
function f3_raw(x) { return 20 - 0.2 * Math.pow(x - 20, 2); }        // intended on (20,40]

// boundaries
const xA = 10, xB = 20;

// compute offsets so segments connect exactly at boundaries x=10 and x=20
const f1_atA = f1_raw(xA);
const f2_atA = f2_raw(xA);
const offset2 = f1_atA - f2_atA; // shift for f2 so f2(xA)+offset2 === f1(xA)

const f2_atB = f2_raw(xB) + offset2;
const f3_atB = f3_raw(xB);
const offset3 = f2_atB - f3_atB; // shift for f3 so f3(xB)+offset3 === f2(xB)+offset2

// shifted functions (connected)
function f1(x) { return f1_raw(x); }
function f2(x) { return f2_raw(x) + offset2; }
function f3(x) { return f3_raw(x) + offset3; }

function piecewise(x) {
  if (x <= xA) return f1(x);
  if (x <= xB) return f2(x);
  return f3(x);
}

// ----- Sampling / geometry -----
const X_MIN = 0;
const X_MAX = 40;
const SAMPLES = 900;
const pts = new Array(SAMPLES);

for (let i = 0; i < SAMPLES; i++) {
  const x = X_MIN + (i / (SAMPLES - 1)) * (X_MAX - X_MIN);
  pts[i] = { x, y: piecewise(x) };
}

// compute cumulative arc-length
const lens = new Array(SAMPLES).fill(0);
for (let i = 1; i < SAMPLES; i++) {
  const dx = pts[i].x - pts[i - 1].x;
  const dy = pts[i].y - pts[i - 1].y;
  lens[i] = lens[i - 1] + Math.hypot(dx, dy);
}
const totalS = lens[SAMPLES - 1];

function sAtX(x) {
  if (x <= pts[0].x) return 0;
  if (x >= pts[SAMPLES - 1].x) return totalS;
  // binary search on pts[].x
  let lo = 0, hi = SAMPLES - 1;
  while (lo < hi) {
    const mid = Math.floor((lo + hi) / 2);
    if (pts[mid].x <= x) lo = mid + 1; else hi = mid;
  }
  const i = Math.max(1, lo);
  const x0 = pts[i - 1].x, x1 = pts[i].x;
  const t = (x - x0) / (x1 - x0 || 1e-9);
  const s0 = lens[i - 1], s1 = lens[i];
  return s0 + t * (s1 - s0);
}

function posAtS(s) {
  if (s <= 0) return { x: pts[0].x, y: pts[0].y, idx: 0, t: 0 };
  if (s >= totalS) return { x: pts[SAMPLES - 1].x, y: pts[SAMPLES - 1].y, idx: SAMPLES - 1, t: 1 };
  // binary search on lens
  let lo = 0, hi = SAMPLES - 1;
  while (lo < hi) {
    const mid = Math.floor((lo + hi) / 2);
    if (lens[mid] <= s) lo = mid + 1; else hi = mid;
  }
  const i = Math.max(1, lo);
  const s0 = lens[i - 1], s1 = lens[i];
  const t = (s - s0) / (s1 - s0);
  const x = pts[i - 1].x + (pts[i].x - pts[i - 1].x) * t;
  const y = pts[i - 1].y + (pts[i].y - pts[i - 1].y) * t;
  return { x, y, idx: i - 1, t };
}

function angleAtIndex(i) {
  if (i < 0) i = 0;
  if (i >= SAMPLES - 1) i = SAMPLES - 2;
  const dx = pts[i + 1].x - pts[i].x;
  const dy = pts[i + 1].y - pts[i].y;
  return Math.atan2(dy, dx);
}

// ----- Physics (simple robust model) -----
const GRAVITY = 9.81;
const MU_KINETIC = 0.012; // slightly smaller so climbs are easier
const AIR_DRAG = 0.004;

// set initial state from CLI
let s = sAtX(startX);
let v = Math.abs(v_init); // ensure forward positive
let running = true;

// print helpful info
console.error('Offsets applied:');
console.error(` offset2 (middle) = ${offset2.toFixed(6)}, offset3 (right) = ${offset3.toFixed(6)}`);
console.error(`start x=${startX}, v_init=${v.toFixed(6)} m/s`);
console.error(`f(5) = ${piecewise(5).toFixed(6)}, f(15) = ${piecewise(15).toFixed(6)}`);
console.error(`total track length ≈ ${totalS.toFixed(6)}\n`);

// ----- Terminal / Rendering -----
const COLS = 120;
const ROWS = Math.max(12, Math.min(36, process.stdout.rows ? process.stdout.rows - 6 : 24));
const TRACK_CHAR = '=';
const BALL_CHAR = 'O';
const BOUND_CHAR = '|';

function xToCol(x) {
  const rel = (x - X_MIN) / (X_MAX - X_MIN);
  return Math.round(rel * (COLS - 1));
}

function buildColumnHeights() {
  const cols = new Array(COLS);
  for (let c = 0; c < COLS; c++) {
    const rel = c / (COLS - 1);
    const x = X_MIN + rel * (X_MAX - X_MIN);
    // binary search by x in pts
    let lo = 0, hi = SAMPLES - 1;
    while (lo < hi) {
      const mid = Math.floor((lo + hi) / 2);
      if (pts[mid].x <= x) lo = mid + 1; else hi = mid;
    }
    const i = Math.max(1, lo);
    const denom = (pts[i].x - pts[i - 1].x) || 1e-9;
    const t = (x - pts[i - 1].x) / denom;
    const y = pts[i - 1].y + (pts[i].y - pts[i - 1].y) * t;
    cols[c] = y;
  }
  return cols;
}

function clearScreen() { process.stdout.write('\x1b[2J'); process.stdout.write('\x1b[0;0H'); }
function hideCursor(){ process.stdout.write('\x1b[?25l'); }
function showCursor(){ process.stdout.write('\x1b[?25h'); }

const allYs = pts.map(p => p.y);
let yMin = Math.min(...allYs);
let yMax = Math.max(...allYs);
const yPad = (yMax - yMin) * 0.08 || 1;
yMin -= yPad; yMax += yPad;
function yToRow(y) {
  const rel = (y - yMin) / (yMax - yMin);
  const row = Math.round((1 - rel) * (ROWS - 1));
  return Math.max(0, Math.min(ROWS - 1, row));
}

function renderFrame() {
  const colsHeights = buildColumnHeights();
  const grid = Array.from({ length: ROWS }, () => Array(COLS).fill(' '));

  // draw track
  for (let c = 0; c < COLS; c++) {
    const row = yToRow(colsHeights[c]);
    grid[row][c] = TRACK_CHAR;
    // small rail below
    if (row + 1 < ROWS && grid[row + 1][c] === ' ') grid[row + 1][c] = TRACK_CHAR;
  }

  // mark piece boundaries at xA and xB
  [xA, xB].forEach(xb => {
    const col = xToCol(xb);
    if (col >= 0 && col < COLS) {
      for (let r = 0; r < ROWS; r++) {
        if (grid[r][col] === ' ') grid[r][col] = BOUND_CHAR;
      }
    }
  });

  // ball
  const pos = posAtS(s);
  const ballCol = xToCol(pos.x);
  const ballRow = Math.max(0, yToRow(pos.y) - 1);
  if (ballRow >= 0 && ballRow < ROWS && ballCol >= 0 && ballCol < COLS) grid[ballRow][ballCol] = BALL_CHAR;

  clearScreen();
  let out = '';
  out += 'Piecewise connected roller — configurable initial speed\n';
  out += ` Controls: Space=play/pause  r=reset  q=quit\n`;
  out += ` offsets: middle=${offset2.toFixed(6)}, right=${offset3.toFixed(6)}\n`;
  out += ` s=${s.toFixed(3)} m  v=${v.toFixed(3)} m/s  ${running ? '[RUNNING]' : '[PAUSED]'}\n`;
  out += '-'.repeat(COLS) + '\n';
  for (let r = 0; r < ROWS; r++) out += grid[r].join('') + '\n';
  out += '-'.repeat(COLS) + '\n';
  out += `x range [${X_MIN}, ${X_MAX}]  total track length ≈ ${totalS.toFixed(3)} m\n`;
  out += `ball at x=${pos.x.toFixed(3)}, y=${pos.y.toFixed(3)}\n`;
  process.stdout.write(out);
}

// ----- Simulation integration -----
let lastTime = Date.now() / 1000;
const MAX_DT = 0.05;

function step() {
  const now = Date.now() / 1000;
  let dt = now - lastTime;
  if (dt > MAX_DT) dt = MAX_DT;
  lastTime = now;

  if (running) {
    const p = posAtS(s);
    const idx = p.idx;
    const angle = angleAtIndex(idx);
    // gravity along tangent (downhill positive)
    const a_grav = -GRAVITY * Math.sin(angle);
    const normal = GRAVITY * Math.cos(angle);
    const a_fric = -Math.sign(v || a_grav) * MU_KINETIC * normal;
    const a_drag = -AIR_DRAG * v * Math.abs(v);
    const a = a_grav + a_fric + a_drag;
    v += a * dt;
    s += v * dt;

    // small safeguard: if the ball somehow reverses into negative s, reapply forward push
    if (s < 0) { s = 0; v = Math.abs(v_init); }
    if (s > totalS) { s = totalS; v = 0; running = false; }
  }
  renderFrame();
}

// ----- Loop & keyboard -----
hideCursor();
renderFrame();
const interval = setInterval(step, 1000 / 60);

readline.emitKeypressEvents(process.stdin);
if (process.stdin.isTTY) process.stdin.setRawMode(true);
process.stdin.on('keypress', (str, key) => {
  if (key && key.ctrl && key.name === 'c') cleanupAndExit();
  const name = key && key.name ? key.name : str;
  if (name === 'space') { running = !running; renderFrame(); }
  else if (name === 'r') { s = sAtX(startX); v = Math.abs(v_init); running = true; renderFrame(); }
  else if (name === 'q') { cleanupAndExit(); }
});

function cleanupAndExit() {
  clearInterval(interval);
  showCursor();
  clearScreen();
  process.exit(0);
}

process.on('SIGINT', cleanupAndExit);
