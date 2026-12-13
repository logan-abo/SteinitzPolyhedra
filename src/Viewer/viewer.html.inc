R"HTML(<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Steinitz polyhedra</title>
<style>
  * { box-sizing: border-box }
  header[hidden] { display: none }
  body {
    --ink: #253042;
    --blue: #2563c7;
    --orange: #c65a1b;
    margin: 0;
    height: 100vh;
    height: 100dvh;
    display: flex;
    flex-direction: column;
    background: white;
    color: var(--ink);
    font: 500 14px/1.4 system-ui, sans-serif;
  }
  #modes, .layers, label {
    display: flex;
    align-items: center;
    justify-content: center;
  }
  header {
    display: grid;
    grid-template-columns: auto auto;
    justify-content: center;
    align-items: center;
    padding: 14px;
    gap: 26px;
    border-bottom: 1px solid #e6e9ed;
    user-select: none;
  }
  #modes {
    padding: 3px;
    background: #eef1f5;
    border-radius: 8px;
  }
  button {
    border: 0;
    padding: 5px 16px;
    background: transparent;
    border-radius: 6px;
    color: inherit;
    font: inherit;
    font-weight: 600;
    cursor: pointer;
  }
  button[aria-pressed=true] { background: var(--ink); color: white }
  /* Reserve the same space in either mode so the switch stays put. */
  .layers { grid-area: 1 / 2; flex-wrap: wrap; justify-content: start; gap: 0 22px }
  .layers[hidden] { visibility: hidden }
  label { gap: 7px; min-height: 32px; cursor: pointer }
  label.packing { --color: var(--blue) }
  label.dual { --color: var(--orange) }
  input {
    appearance: none;
    margin: 0;
    width: 16px;
    height: 16px;
    border: 1.5px solid var(--color, var(--ink));
    border-radius: 4px;
    cursor: pointer;
  }
  input:checked { background: var(--color, var(--ink)) }
  input:checked::before {
    display: block;
    content: "";
    margin: 2px auto;
    width: 4px;
    height: 8px;
    border: solid white;
    border-width: 0 2px 2px 0;
    transform: rotate(45deg);
  }
  :focus-visible { outline: 2px solid var(--blue); outline-offset: 3px }
  canvas { width: 100%; flex: 1; min-height: 0 }
  canvas.spatial { touch-action: none }
  @media (max-width: 620px) {
    header { padding: 9px 6px 5px; grid-template-columns: 100%; justify-items: center; gap: 4px }
    .layers { grid-area: 2 / 1; justify-content: center; gap: 0 12px; font-size: 13px }
    label { gap: 5px }
  }
  @media (max-width: 360px) {
    .layers { gap: 0 8px; font-size: 12px }
    label { gap: 4px }
    input { width: 14px; height: 14px }
    input:checked::before { margin-top: 0 }
  }
</style>
<header>
  <div id="modes" role="group" aria-label="View">
    <button id="flat" aria-pressed="true">2D</button>
    <button id="spatial" aria-pressed="false">3D</button>
  </div>
  <div class="layers" id="layers2d">
    <label class="packing"><input type="checkbox" id="packing" checked>Circle packing</label>
    <label><input type="checkbox" id="graph" checked>Planar graph</label>
    <label class="dual"><input type="checkbox" id="dual">Dual packing</label>
  </div>
  <div class="layers" id="layers3d" hidden>
    <label class="packing"><input type="checkbox" id="rings" checked>Circle packing</label>
    <label><input type="checkbox" id="skeleton">1-skeleton</label>
  </div>
</header>
<canvas aria-label="Steinitz polyhedron and circle packing"></canvas>
<script>
"use strict";
const scene = __SCENE__;
const byId = id => document.getElementById(id);
const canvas = document.querySelector("canvas");
const ctx = canvas.getContext("2d");
const colors = getComputedStyle(document.body);
const ink = colors.getPropertyValue("--ink");
const blue = colors.getPropertyValue("--blue");
const orange = colors.getPropertyValue("--orange");
const tau = 2 * Math.PI;
let width, height, spatial;

// Fit every flat layer once, including hidden circles, to keep toggles stationary.
function flatBounds() {
  let left = Infinity, bottom = Infinity, right = -Infinity, top = -Infinity;
  for (const [x, y, r] of [...scene.planar, ...scene.dual]) {
    left = Math.min(left, x - r);
    right = Math.max(right, x + r);
    bottom = Math.min(bottom, y - r);
    top = Math.max(top, y + r);
  }
  return { x: (left + right) / 2, y: (top + bottom) / 2,
           w: right - left, h: top - bottom };
}
const bounds = flatBounds();

function drawGraph(points, size) {
  // Projected points carry a depth relative to the rotation center.
  const shade = z => "rgba(22, 34, 53," + Math.min(1, 0.7 + 0.5 * z) + ")";
  ctx.lineWidth = size;
  for (const [a, b] of scene.edges) {
    const [x, y, z] = points[a], [u, v, w] = points[b];
    if (spatial) {
      const gradient = ctx.createLinearGradient(x, y, u, v);
      gradient.addColorStop(0, shade(z));
      gradient.addColorStop(1, shade(w));
      ctx.strokeStyle = gradient;
    } else ctx.strokeStyle = ink;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(u, v);
    ctx.stroke();
  }
  for (const [x, y, z] of points) {
    ctx.fillStyle = spatial ? shade(z) : ink;
    ctx.beginPath();
    ctx.arc(x, y, 2 * size, 0, tau);
    ctx.fill();
  }
}

function drawFlat(size) {
  const scale = scene.scale || 0.9 / (Math.max(bounds.w / width, bounds.h / height) || 1);
  const project = ([x, y]) => [(x - bounds.x) * scale, (bounds.y - y) * scale];
  function circles(layer, color) {
    ctx.lineWidth = size;
    ctx.strokeStyle = color;
    for (const circle of layer) {
      const [x, y] = project(circle);
      ctx.beginPath();
      ctx.arc(x, y, circle[2] * scale, 0, tau);
      ctx.stroke();
    }
  }

  if (byId("packing").checked) circles(scene.planar, blue);
  if (byId("dual").checked) circles(scene.dual, orange);
  if (byId("graph").checked) drawGraph(scene.planar.map(project), size);
}

let yaw = 0.46, pitch = -0.33;
let targetYaw = yaw, targetPitch = pitch;

// A packing can occupy just one hemisphere. Include the sphere center
// and the apices when choosing a fixed pivot for both layers.
const pivot = [0, 1, 2].map(k => {
  let low = 0, high = 0;
  for (const p of scene.apices) {
    low = Math.min(low, p[k]);
    high = Math.max(high, p[k]);
  }
  return (low + high) / 2;
});
let extent = 0;
for (const [x, y, z] of scene.apices) {
  const [u, v, w] = pivot;
  extent = Math.max(extent, Math.hypot(x - u, y - v, z - w));
  const n = Math.hypot(x, y, z);
  if (n <= 1 || !scene.planar.length) continue;
  // Farthest point on the circle, measured parallel and normal to its plane.
  const h = (x*u + y*v + z*w) / n;
  const lateral = Math.sqrt(Math.max(0, u*u + v*v + w*w - h*h));
  const radius = Math.sqrt(1 - 1 / (n*n));
  extent = Math.max(extent, Math.hypot(lateral + radius, h - 1/n));
}

function drawSpatial(size) {
  const scale = scene.scale || 0.46 * Math.min(width, height) / (extent || 1);
  const c = Math.cos(yaw), s = Math.sin(yaw);
  const a = Math.cos(pitch), b = Math.sin(pitch);
  function rotate([x, y, z]) {
    const depth = -s * x - c * z;
    return [c * x - s * z, b * depth - a * y, a * depth + b * y];
  }
  const points = scene.apices.map(rotate);
  const [px, py, pz] = rotate(pivot);
  ctx.translate(-px * scale, -py * scale);

  if (byId("rings").checked) {
    ctx.lineWidth = 1.15 * size;
    // The polar plane of the apex P cuts the unit sphere at center P/|P|^2.
    // Orthographic projection gives an exact ellipse, even near edge-on.
    for (const [x, y, z] of points.slice().sort((p, q) => p[2] - q[2])) {
      const length = Math.hypot(x, y, z);
      if (length <= 1) continue;
      const cx = scale * x / (length * length), cy = scale * y / (length * length);
      const r = scale * Math.sqrt(1 - 1 / (length * length));
      const angle = Math.atan2(y, x);
      const minor = r * z / length;
      const dx = minor * Math.cos(angle), dy = minor * Math.sin(angle);
      const span = r * Math.hypot(x, y) / (scale * length);
      const depth = z / (length * length);

      // Fade the far side without drawing or occluding it with a sphere.
      const tint = t => "rgba(24, 86, 190," + (0.62 + 0.38 * t) + ")";
      ctx.beginPath();
      if (Math.abs(minor) < 0.5) {
        ctx.strokeStyle = tint(depth + span);
        const u = r * Math.sin(angle), v = r * Math.cos(angle);
        ctx.moveTo(cx - u, cy + v);
        ctx.lineTo(cx + u, cy - v);
      } else {
        const gradient = ctx.createLinearGradient(cx + dx, cy + dy, cx - dx, cy - dy);
        gradient.addColorStop(0, tint(depth - span));
        gradient.addColorStop(1, tint(depth + span));
        ctx.strokeStyle = gradient;
        ctx.ellipse(cx, cy, Math.abs(minor), r, angle, 0, tau);
      }
      ctx.stroke();
    }
  }
  if (byId("skeleton").checked) {
    drawGraph(points.map(([x, y, z]) => [scale * x, scale * y, (z - pz) / (extent || 1)]), size);
  }
}

function draw() {
  if (!width || !height) return;
  ctx.clearRect(0, 0, width, height);
  ctx.save();
  ctx.translate(width / 2, height / 2);
  const size = Math.max(1.25, Math.min(2, Math.min(width, height) / 350));
  if (spatial) drawSpatial(size);
  else drawFlat(size);
  ctx.restore();
}

function resize() {
  width = canvas.clientWidth;
  height = canvas.clientHeight;
  const ratio = window.devicePixelRatio || 1;
  const w = Math.round(width * ratio), h = Math.round(height * ratio);
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  draw();
}

let frame = 0;
function followPointer() {
  const dx = targetYaw - yaw, dy = targetPitch - pitch;
  if (Math.abs(dx) + Math.abs(dy) < 0.001) {
    yaw = targetYaw;
    pitch = targetPitch;
    frame = 0;
  } else {
    yaw += 0.2 * dx;
    pitch += 0.2 * dy;
    frame = requestAnimationFrame(followPointer);
  }
  draw();
}

canvas.addEventListener("pointermove", event => {
  if (!spatial) return;
  targetYaw = (event.offsetX / width - 0.5) * tau;
  targetPitch = (event.offsetY / height - 0.5) * Math.PI;
  if (!frame) frame = requestAnimationFrame(followPointer);
});

function showMode(use3D) {
  cancelAnimationFrame(frame);
  frame = 0;
  spatial = use3D;
  canvas.classList.toggle("spatial", spatial);
  byId("flat").setAttribute("aria-pressed", !spatial);
  byId("spatial").setAttribute("aria-pressed", spatial);
  byId("layers2d").hidden = spatial;
  byId("layers3d").hidden = !spatial;
  resize();
}

// A bare ObjectViewer DCEL has only one view.
if (!scene.planar.length || !scene.apices.length) {
  document.querySelector("header").hidden = true;
  byId("packing").checked = byId("rings").checked = false;
  byId("skeleton").checked = true;
}
byId("flat").onclick = () => showMode(false);
byId("spatial").onclick = () => showMode(true);
document.querySelector("header").onchange = draw;
showMode(!scene.planar.length);
new ResizeObserver(resize).observe(canvas);
window.addEventListener("resize", resize);
</script>
</html>)HTML"
