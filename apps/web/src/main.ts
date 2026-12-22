import {
  createRunAroundDemo,
  createSignalledLoopDemo,
  createThreeStationNetworkDemo,
  type SimEvent,
  type SimulationEngine,
} from "@railway/core";
import { ViewportCamera } from "./camera.js";
import { renderSnapshot } from "./renderer.js";

/** Fixed simulation step: changing speed ONLY changes TPS, never dt precision. */
const BASE_TPS = 20;
const FIXED_DT = 1 / BASE_TPS;
const MAX_TICKS_PER_FRAME = 20;

const canvas = document.getElementById("viewport") as HTMLCanvasElement;
const ctx = canvas.getContext("2d")!;
const btnPlay = document.getElementById("btn-play") as HTMLButtonElement;
const btnStep = document.getElementById("btn-step") as HTMLButtonElement;
const btnReset = document.getElementById("btn-reset") as HTMLButtonElement;
const btnView = document.getElementById("btn-view") as HTMLButtonElement;
const btnTopo = document.getElementById("btn-topo") as HTMLButtonElement;
const btnLogic = document.getElementById("btn-logic") as HTMLButtonElement;
const btnScenario = document.getElementById("btn-scenario") as HTMLButtonElement;
const statusEl = document.getElementById("status") as HTMLSpanElement;
const eventListEl = document.getElementById("event-list") as HTMLDivElement;
const speedButtons = [...document.querySelectorAll<HTMLButtonElement>(".speed-btn")];

type ScenarioKey = "runaround" | "signalled" | "three-station";
const SCENARIO_ORDER: readonly ScenarioKey[] = ["runaround", "signalled", "three-station"];
const SCENARIO_LABELS: Record<ScenarioKey, string> = {
  runaround: "Demo: Run-Around",
  signalled: "Demo: Signalled Loop",
  "three-station": "Demo: 3-Station Net",
};

const camera = new ViewportCamera();
let scenarioKey: ScenarioKey = "three-station";
let engine: SimulationEngine = createScenarioEngine(scenarioKey);
let showTopology = false;
let showLogical = true;
let speedMult = 1;
let accumulator = 0;
let lastFrameMs = performance.now();
const eventLog: SimEvent[] = [];

function createScenarioEngine(key: ScenarioKey): SimulationEngine {
  if (key === "runaround") return createRunAroundDemo().engine;
  if (key === "signalled") return createSignalledLoopDemo().engine;
  return createThreeStationNetworkDemo().engine;
}

function appendEvents(events: readonly SimEvent[]): void {
  if (events.length === 0) return;
  for (const e of events) {
    eventLog.unshift(e);
  }
  if (eventLog.length > 40) eventLog.length = 40;
  eventListEl.innerHTML = eventLog
    .map((e) => `<div>[${e.time.toFixed(2)}s] <b>${e.kind}</b>: ${e.detail}</div>`)
    .join("");
}

function updateToolbar(): void {
  const paused = engine.paused;
  btnPlay.textContent = paused ? "Play [Space]" : "Pause [Space]";
  btnView.textContent = `View: ${camera.mode} [V]`;
  btnScenario.textContent = SCENARIO_LABELS[scenarioKey];
  const snap = engine.getSnapshot();
  statusEl.textContent = `t=${snap.frame.simTime.toFixed(2)}s | tick=${snap.frame.tickCount} | ${(BASE_TPS * speedMult).toFixed(0)} TPS | wagons=${snap.frame.wagons.length} | sigs=${snap.frame.signals.length}`;
}

function togglePause(): void {
  engine.dispatch({ type: "SET_PAUSED", paused: !engine.paused });
  accumulator = 0;
  updateToolbar();
}

function stepSingleTick(): void {
  if (!engine.paused) {
    engine.dispatch({ type: "SET_PAUSED", paused: true });
  }
  accumulator = 0;
  appendEvents(engine.stepOnce(FIXED_DT));
  updateToolbar();
}

function resetDemo(): void {
  engine = createScenarioEngine(scenarioKey);
  accumulator = 0;
  eventLog.length = 0;
  eventListEl.innerHTML = "";
  updateToolbar();
}

function switchScenario(): void {
  const idx = SCENARIO_ORDER.indexOf(scenarioKey);
  scenarioKey = SCENARIO_ORDER[(idx + 1) % SCENARIO_ORDER.length]!;
  resetDemo();
}

function toggleView(): void {
  camera.mode = camera.mode === "2D" ? "3D" : "2D";
  updateToolbar();
}

function toggleTopology(): void {
  showTopology = !showTopology;
  btnTopo.classList.toggle("active", showTopology);
}

function toggleLogical(): void {
  showLogical = !showLogical;
  btnLogic.classList.toggle("active", showLogical);
}

btnPlay.addEventListener("click", togglePause);
btnStep.addEventListener("click", stepSingleTick);
btnReset.addEventListener("click", resetDemo);
btnView.addEventListener("click", toggleView);
btnTopo.addEventListener("click", toggleTopology);
btnLogic.addEventListener("click", toggleLogical);
btnScenario.addEventListener("click", switchScenario);

for (const btn of speedButtons) {
  btn.addEventListener("click", () => {
    speedMult = Number(btn.dataset.mult ?? "1");
    for (const b of speedButtons) b.classList.toggle("active", b === btn);
    updateToolbar();
  });
}

window.addEventListener("keydown", (e) => {
  if (e.code === "Space") {
    e.preventDefault();
    togglePause();
  } else if (e.key === ".") {
    stepSingleTick();
  } else if (e.key === "v" || e.key === "V") {
    toggleView();
  } else if (e.key === "t" || e.key === "T") {
    toggleTopology();
  } else if (e.key === "l" || e.key === "L") {
    toggleLogical();
  }
});

// Mouse pan (2D) / orbit (3D) & wheel zoom
let dragging = false;
let lastX = 0;
let lastY = 0;
canvas.addEventListener("mousedown", (e) => {
  dragging = true;
  lastX = e.clientX;
  lastY = e.clientY;
});
window.addEventListener("mouseup", () => {
  dragging = false;
});
window.addEventListener("mousemove", (e) => {
  if (!dragging) return;
  camera.drag(e.clientX - lastX, e.clientY - lastY);
  lastX = e.clientX;
  lastY = e.clientY;
});
canvas.addEventListener(
  "wheel",
  (e) => {
    e.preventDefault();
    camera.zoom(e.deltaY);
  },
  { passive: false },
);

function resize(): void {
  canvas.width = window.innerWidth;
  canvas.height = window.innerHeight;
}
window.addEventListener("resize", resize);
resize();
updateToolbar();

function loop(nowMs: number): void {
  const realDt = Math.min(0.1, (nowMs - lastFrameMs) / 1000);
  lastFrameMs = nowMs;

  if (!engine.paused) {
    accumulator += realDt * speedMult;
    let ticks = 0;
    while (accumulator >= FIXED_DT && ticks < MAX_TICKS_PER_FRAME) {
      appendEvents(engine.tick(FIXED_DT));
      accumulator -= FIXED_DT;
      ticks++;
    }
    if (ticks === MAX_TICKS_PER_FRAME) {
      accumulator = 0;
    }
  }

  const snap = engine.getSnapshot();
  renderSnapshot(ctx, canvas.width, canvas.height, camera, snap, {
    showTopology,
    showLogical,
  });
  updateToolbar();
  requestAnimationFrame(loop);
}

requestAnimationFrame(loop);
