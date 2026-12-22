import { formatHexId, type WorldSnapshot } from "@railway/core";

const hud = document.getElementById("hud");
const canvas = document.getElementById("viewport") as HTMLCanvasElement | null;

const emptySnapshot: WorldSnapshot = {
  staticWorld: { revision: 0, tracks: [] },
  frame: { simTime: 0, paused: false, wagons: [], activeRoutes: [] },
};

if (hud) {
  hud.textContent = `Railway Web Shell | rev=${formatHexId(emptySnapshot.staticWorld.revision)} | tracks=${emptySnapshot.staticWorld.tracks.length} | wagons=${emptySnapshot.frame.wagons.length}`;
}

if (canvas) {
  const ctx = canvas.getContext("2d");
  const resize = () => {
    canvas.width = window.innerWidth;
    canvas.height = window.innerHeight;
    if (ctx) {
      ctx.fillStyle = "#11161d";
      ctx.fillRect(0, 0, canvas.width, canvas.height);
    }
  };
  window.addEventListener("resize", resize);
  resize();
}
