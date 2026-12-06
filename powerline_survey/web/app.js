"use strict";

const canvas = document.getElementById("map");
const ctx = canvas.getContext("2d");
const SIZE = canvas.width;
const MARGIN = 26;

const STATE_RU = {
  idle: "ожидание",
  takeoff: "взлёт",
  searching: "поиск опор",
  inspecting: "осмотр опоры",
  returning: "возврат",
  landing: "посадка",
  landed: "миссия завершена",
  paused: "пауза",
  killed: "аварийный стоп",
  error: "ошибка",
  "нет данных": "нет данных",
};

const UNIT_RU = { ok: "исправен", wear: "износ", defect: "дефект" };

let state = null;
let map = { half_extent: 7, markers: [] };
let pollTimer = null;

function worldToCanvas(x, y) {
  const half = map.half_extent || 7;
  const scale = (SIZE - 2 * MARGIN) / (2 * half);
  return [SIZE / 2 + x * scale, SIZE / 2 - y * scale];
}

function drawGrid() {
  ctx.clearRect(0, 0, SIZE, SIZE);
  ctx.fillStyle = "#0a0f16";
  ctx.fillRect(0, 0, SIZE, SIZE);

  const half = map.half_extent || 7;
  const scale = (SIZE - 2 * MARGIN) / (2 * half);

  // оси
  ctx.strokeStyle = "#1b2532";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(MARGIN, SIZE / 2);
  ctx.lineTo(SIZE - MARGIN, SIZE / 2);
  ctx.moveTo(SIZE / 2, MARGIN);
  ctx.lineTo(SIZE / 2, SIZE - MARGIN);
  ctx.stroke();

  // плитки ArUco
  const tile = 0.44 * scale;
  for (const marker of map.markers) {
    const [px, py] = worldToCanvas(marker.x, marker.y);
    ctx.fillStyle = "#141c27";
    ctx.strokeStyle = "#233041";
    ctx.fillRect(px - tile / 2, py - tile / 2, tile, tile);
    ctx.strokeRect(px - tile / 2, py - tile / 2, tile, tile);
  }

  // подписи осей
  ctx.fillStyle = "#5b6b7f";
  ctx.font = "11px Consolas, monospace";
  ctx.fillText("+x, м", SIZE - MARGIN - 40, SIZE / 2 - 8);
  ctx.fillText("+y, м", SIZE / 2 + 8, MARGIN + 12);
  ctx.fillText("0", SIZE / 2 + 5, SIZE / 2 + 14);

  // масштаб
  ctx.strokeStyle = "#5b6b7f";
  ctx.beginPath();
  ctx.moveTo(MARGIN, SIZE - 14);
  ctx.lineTo(MARGIN + scale, SIZE - 14);
  ctx.stroke();
  ctx.fillText("1 м", MARGIN + scale / 2 - 12, SIZE - 20);
}

function drawTower(tower) {
  const scale = (SIZE - 2 * MARGIN) / (2 * (map.half_extent || 7));
  const yaw = tower.yaw || 0;
  const c = Math.cos(yaw), s = Math.sin(yaw);
  const local = (lx, ly) => {
    const wx = tower.x + lx * c - ly * s;
    const wy = tower.y + lx * s + ly * c;
    return worldToCanvas(wx, wy);
  };
  const lift = ([px, py], z) => [px, py - z * scale];

  const base = local(0, 0);
  ctx.strokeStyle = "#8b98a8";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(base[0], base[1]);
  ctx.lineTo(base[0], base[1] - 1.5 * scale);
  for (const z of [1.2, 0.9]) {
    const a = lift(local(0, -0.65), z);
    const b = lift(local(0, 0.65), z);
    ctx.moveTo(a[0], a[1]);
    ctx.lineTo(b[0], b[1]);
  }
  ctx.stroke();

  const slot = { 1: 0.6, 2: -0.6, 3: -0.6, 4: 0.6 };
  const height = { 1: 1.2, 2: 1.2, 3: 0.9, 4: 0.9 };
  const colors = { ok: "#3fb950", wear: "#d29922", defect: "#f85149" };
  for (const unit of tower.insulators || []) {
    if (!(unit.number in slot)) continue;
    const [ux, uy] = lift(local(0, slot[unit.number]), height[unit.number]);
    ctx.beginPath();
    ctx.arc(ux, uy, 4.2, 0, Math.PI * 2);
    ctx.fillStyle = colors[unit.state] || "#8b98a8";
    ctx.fill();
    ctx.strokeStyle = "#0a0f16";
    ctx.stroke();
  }

  ctx.fillStyle = "#c9d6e5";
  ctx.font = "600 12px Segoe UI, sans-serif";
  ctx.fillText(tower.id, base[0] + 8, base[1] - 1.6 * scale);
  ctx.fillStyle = "#6e7f93";
  ctx.font = "10.5px Consolas, monospace";
  ctx.fillText(`${tower.x.toFixed(2)}, ${tower.y.toFixed(2)}`, base[0] + 8, base[1] - 1.6 * scale + 13);
}

function drawDrone(drone) {
  if (!drone) return;
  const [px, py] = worldToCanvas(drone.x, drone.y);
  ctx.save();
  ctx.translate(px, py);
  ctx.rotate(-drone.yaw + Math.PI / 2);
  ctx.fillStyle = "#58a6ff";
  ctx.beginPath();
  ctx.moveTo(0, -9);
  ctx.lineTo(6, 7);
  ctx.lineTo(0, 4);
  ctx.lineTo(-6, 7);
  ctx.closePath();
  ctx.fill();
  ctx.restore();
  ctx.strokeStyle = "#58a6ff66";
  ctx.beginPath();
  ctx.arc(px, py, 13, 0, Math.PI * 2);
  ctx.stroke();
}

function render() {
  drawGrid();
  if (state) {
    for (const tower of state.towers || []) drawTower(tower);
    drawDrone(state.drone);
  }
}

function setText(id, value) {
  const el = document.getElementById(id);
  if (el) el.textContent = value;
}

function renderTowers(towers) {
  const host = document.getElementById("towers");
  if (!towers || !towers.length) {
    host.innerHTML = '<p class="muted">Опора ещё не обнаружена.</p>';
    return;
  }
  host.innerHTML = "";
  for (const tower of towers) {
    const card = document.createElement("div");
    card.className = "tower";

    const head = document.createElement("div");
    head.className = "tower-head";
    const title = document.createElement("strong");
    title.textContent = tower.id;
    const coords = document.createElement("span");
    coords.textContent = `x ${tower.x.toFixed(2)} · y ${tower.y.toFixed(2)}`;
    head.append(title, coords);

    const units = document.createElement("div");
    units.className = "units";
    for (const unit of tower.insulators || []) {
      const cell = document.createElement("div");
      cell.className = `unit ${unit.state}`;
      const number = document.createElement("b");
      number.textContent = `№${unit.number}`;
      const label = document.createElement("span");
      label.textContent = UNIT_RU[unit.state] || unit.state;
      cell.append(number, label);
      units.append(cell);
    }
    card.append(head, units);
    host.append(card);
  }
}

function renderState() {
  if (!state) return;
  const chip = document.getElementById("state-chip");
  const raw = state.state || "нет данных";
  chip.textContent = STATE_RU[raw] || raw;
  chip.className = "chip";
  if (["searching", "inspecting", "takeoff", "returning", "landing"].includes(raw)) {
    chip.classList.add("running");
  } else if (raw === "killed" || raw === "error") {
    chip.classList.add("danger");
  } else {
    chip.classList.add("ghost");
  }

  const source = state.pose_source;
  setText("source-chip", "позиция: " +
    (source === "aruco_map" ? "ArUco (aruco_map)" : source === "local_position" ? "PX4 local" : "—"));
  setText("command-note", state.command || "");
  setText("tower-count", state.tower_count ?? (state.towers || []).length);

  const counts = state.insulator_counts || { ok: 0, wear: 0, defect: 0 };
  setText("ok-count", counts.ok ?? 0);
  setText("wear-count", counts.wear ?? 0);
  setText("defect-count", counts.defect ?? 0);

  if (state.drone) {
    setText("drone-pos", `x ${state.drone.x.toFixed(2)}, y ${state.drone.y.toFixed(2)}, z ${state.drone.z.toFixed(2)}`);
  } else {
    setText("drone-pos", "нет данных");
  }

  renderTowers(state.towers);
  const log = document.getElementById("log");
  if (state.log && state.log.length) log.textContent = state.log.join("\n");
  if (state.stamp) {
    const date = new Date(state.stamp * 1000);
    setText("stamp", "обновлено " + date.toLocaleTimeString("ru-RU"));
  }

  const finished = state.complete || raw === "landed" || raw === "killed";
  document.getElementById("btn-start").disabled = !["idle"].includes(raw);
  document.getElementById("btn-kill").disabled = finished;
  document.getElementById("btn-land").disabled = finished;
  document.getElementById("btn-pause").disabled = finished;
  document.getElementById("btn-resume").disabled = finished;
}

async function postCommand(command) {
  try {
    const response = await fetch("/api/command", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ command }),
    });
    if (!response.ok) throw new Error("HTTP " + response.status);
    setText("command-note", "отправлено: " + command);
  } catch (error) {
    setText("command-note", "ошибка команды: " + error.message);
  }
  await poll();
}

async function poll() {
  try {
    const response = await fetch("/api/state", { cache: "no-store" });
    state = await response.json();
    renderState();
    render();
  } catch (error) {
    setText("state-chip", "нет связи");
  }
}

async function loadMap() {
  try {
    const response = await fetch("/api/map", { cache: "no-store" });
    map = await response.json();
    setText("map-info", `${map.markers.length} маркеров · поле ${(2 * map.half_extent).toFixed(0)}×${(2 * map.half_extent).toFixed(0)} м`);
  } catch (error) {
    setText("map-info", "карта недоступна");
  }
  render();
}

document.getElementById("btn-start").addEventListener("click", () => postCommand("start"));
document.getElementById("btn-pause").addEventListener("click", () => postCommand("pause"));
document.getElementById("btn-resume").addEventListener("click", () => postCommand("resume"));
document.getElementById("btn-land").addEventListener("click", () => postCommand("land"));
document.getElementById("btn-kill").addEventListener("click", () => {
  if (confirm("Аварийно отключить моторы?")) postCommand("kill");
});

(async function init() {
  await loadMap();
  await poll();
  pollTimer = setInterval(poll, 700);
})();
