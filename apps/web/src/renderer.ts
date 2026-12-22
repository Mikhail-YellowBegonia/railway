import { formatHexId, type Vec3, type WagonFrameSnapshot, type WorldSnapshot } from "@railway/core";
import type { ViewportCamera } from "./camera.js";

const WAGON_WIDTH = 4.2;
const WAGON_HEIGHT = 4.0;

export interface OverlayToggles {
  readonly showTopology: boolean;
  readonly showLogical: boolean;
}

/**
 * Pure snapshot renderer: reads ONLY WorldSnapshot (3D Vec3 coordinates).
 * Supports both 2D wireframe and 3D perspective wireframe from the exact same data,
 * plus toggleable Topology and Logical debug overlays.
 */
export function renderSnapshot(
  ctx: CanvasRenderingContext2D,
  width: number,
  height: number,
  camera: ViewportCamera,
  snapshot: WorldSnapshot,
  overlays: OverlayToggles = { showTopology: false, showLogical: true },
): void {
  ctx.fillStyle = "#10151c";
  ctx.fillRect(0, 0, width, height);

  drawGroundGrid(ctx, width, height, camera);

  const activeTrackIds = new Set<number>();
  for (const r of snapshot.frame.activeRoutes) {
    for (const id of r.trackIds) {
      activeTrackIds.add(id);
    }
  }

  // 1. Static tracks (with elevation pillars in 3D when z > 0)
  for (const track of snapshot.staticWorld.tracks) {
    const isActive = activeTrackIds.has(track.id);
    if (camera.mode === "3D") {
      ctx.strokeStyle = "#263242";
      ctx.lineWidth = 1;
      for (const pt of track.points) {
        if (pt.z > 0.2) {
          drawLine3D(ctx, width, height, camera, { x: pt.x, y: pt.y, z: 0 }, pt);
        }
      }
    }

    ctx.strokeStyle = isActive ? "#4cc38a" : "#6b7d93";
    ctx.lineWidth = isActive ? 2.5 : 1.5;
    drawPolyline3D(ctx, width, height, camera, track.points);

    // Track elevation label on elevated midpoints
    const mid = track.points[Math.floor(track.points.length / 2)];
    if (mid && mid.z > 0.5) {
      const sp = camera.project(mid, width, height);
      if (sp.visible) {
        ctx.fillStyle = "#8aa4c2";
        ctx.font = "11px ui-monospace, monospace";
        ctx.fillText(`z=${mid.z.toFixed(0)}m`, sp.x + 4, sp.y - 4);
      }
    }
  }

  // 1b. Optional Topology debug overlay (directed arrows, junctions, dead-end reversals)
  if (overlays.showTopology && snapshot.staticWorld.topologyDebug) {
    const topo = snapshot.staticWorld.topologyDebug;
    ctx.strokeStyle = "#a78bfa";
    ctx.lineWidth = 1.5;
    for (const arrow of topo.trackArrows) {
      drawLine3D(ctx, width, height, camera, arrow.from, arrow.to);
      const tip = camera.project(arrow.to, width, height);
      if (tip.visible) {
        ctx.fillStyle = "#a78bfa";
        ctx.fillRect(tip.x - 2, tip.y - 2, 4, 4);
      }
    }
    for (const jp of topo.junctionNodes) {
      const sp = camera.project(jp, width, height);
      if (!sp.visible) continue;
      ctx.strokeStyle = "#f472b6";
      ctx.strokeRect(sp.x - 5, sp.y - 5, 10, 10);
    }
    for (const rp of topo.reversalNodes) {
      const sp = camera.project(rp, width, height);
      if (!sp.visible) continue;
      ctx.fillStyle = "#fbbf24";
      ctx.font = "11px ui-monospace, monospace";
      ctx.fillText("R", sp.x - 3, sp.y - 6);
    }
  }

  // 1c. Optional Logical debug overlay (occupied segments, PBS reserved paths, locked junctions)
  if (overlays.showLogical && snapshot.frame.logicalDebug) {
    const logic = snapshot.frame.logicalDebug;
    for (const seg of logic.segments) {
      if (seg.occupied) {
        ctx.strokeStyle = "#ff7a45";
        ctx.lineWidth = 4;
        drawPolyline3D(ctx, width, height, camera, seg.points);
      } else if (seg.reservedBy !== null) {
        ctx.strokeStyle = "#22d3ee";
        ctx.lineWidth = 3.5;
        drawPolyline3D(ctx, width, height, camera, seg.points);
      }
    }
    for (const lj of logic.lockedJunctions) {
      const sp = camera.project(lj.position, width, height);
      if (!sp.visible) continue;
      ctx.beginPath();
      ctx.moveTo(sp.x, sp.y - 6);
      ctx.lineTo(sp.x + 6, sp.y);
      ctx.lineTo(sp.x, sp.y + 6);
      ctx.lineTo(sp.x - 6, sp.y);
      ctx.closePath();
      ctx.fillStyle = "#22d3ee";
      ctx.fill();
    }
  }

  // 2. Trackside signals (red/green dot + one-way ring + deadlock duty ratio when Logical is on)
  const aspectById = new Map(snapshot.frame.signals.map((s) => [s.id, s]));
  for (const sig of snapshot.staticWorld.signals) {
    const dyn = aspectById.get(sig.id);
    const sp = camera.project(
      { x: sig.position.x, y: sig.position.y, z: sig.position.z + (camera.mode === "3D" ? 3 : 0) },
      width,
      height,
    );
    if (!sp.visible) continue;
    ctx.beginPath();
    ctx.arc(sp.x, sp.y, 4, 0, Math.PI * 2);
    ctx.fillStyle = dyn?.aspect === "RED" ? "#ff4d4f" : "#3ddc84";
    ctx.fill();
    if (sig.oneWay) {
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1;
      ctx.stroke();
    }
    if (overlays.showLogical && dyn) {
      ctx.fillStyle = dyn.openDutyRatio < 0.2 ? "#ff7875" : "#9fb4cc";
      ctx.font = "10px ui-monospace, monospace";
      ctx.fillText(`${Math.round(dyn.openDutyRatio * 100)}%`, sp.x + 6, sp.y + 3);
    }
  }

  // 3. Dynamic wagons (oriented wireframe boxes + physical front nose marker)
  for (const wagon of snapshot.frame.wagons) {
    drawWagonWireframe(ctx, width, height, camera, wagon);
  }
}

function drawGroundGrid(
  ctx: CanvasRenderingContext2D,
  width: number,
  height: number,
  camera: ViewportCamera,
): void {
  ctx.strokeStyle = "#1a222d";
  ctx.lineWidth = 1;
  for (let x = -120; x <= 360; x += 40) {
    drawLine3D(ctx, width, height, camera, { x, y: -80, z: 0 }, { x, y: 120, z: 0 });
  }
  for (let y = -80; y <= 120; y += 40) {
    drawLine3D(ctx, width, height, camera, { x: -120, y, z: 0 }, { x: 360, y, z: 0 });
  }
}

function drawWagonWireframe(
  ctx: CanvasRenderingContext2D,
  width: number,
  height: number,
  camera: ViewportCamera,
  wagon: WagonFrameSnapshot,
): void {
  const { position: pos, heading: fwd, length, isControlCar } = wagon;
  // Lateral vector in XY plane perpendicular to heading
  const latLen = Math.hypot(fwd.x, fwd.y) || 1;
  const rx = (-fwd.y / latLen) * (WAGON_WIDTH / 2);
  const ry = (fwd.x / latLen) * (WAGON_WIDTH / 2);
  const halfL = length / 2;

  const fx = fwd.x * halfL;
  const fy = fwd.y * halfL;
  const fz = fwd.z * halfL;

  const bottomCorners: [Vec3, Vec3, Vec3, Vec3] = [
    { x: pos.x + fx + rx, y: pos.y + fy + ry, z: pos.z + fz },
    { x: pos.x + fx - rx, y: pos.y + fy - ry, z: pos.z + fz },
    { x: pos.x - fx - rx, y: pos.y - fy - ry, z: pos.z - fz },
    { x: pos.x - fx + rx, y: pos.y - fy + ry, z: pos.z - fz },
  ];

  ctx.strokeStyle = isControlCar ? "#f5a524" : "#66b2ff";
  ctx.lineWidth = isControlCar ? 2 : 1.5;

  // Bottom rectangle (also serves as 2D wireframe)
  drawClosedLoop(ctx, width, height, camera, bottomCorners);

  if (camera.mode === "3D") {
    const topCorners: [Vec3, Vec3, Vec3, Vec3] = [
      { x: bottomCorners[0].x, y: bottomCorners[0].y, z: bottomCorners[0].z + WAGON_HEIGHT },
      { x: bottomCorners[1].x, y: bottomCorners[1].y, z: bottomCorners[1].z + WAGON_HEIGHT },
      { x: bottomCorners[2].x, y: bottomCorners[2].y, z: bottomCorners[2].z + WAGON_HEIGHT },
      { x: bottomCorners[3].x, y: bottomCorners[3].y, z: bottomCorners[3].z + WAGON_HEIGHT },
    ];
    drawClosedLoop(ctx, width, height, camera, topCorners);
    for (let i = 0; i < 4; i++) {
      drawLine3D(ctx, width, height, camera, bottomCorners[i]!, topCorners[i]!);
    }
  }

  // Physical front nose indicator (kept inside wagon length so coupled cars do not overlap)
  const nose: Vec3 = {
    x: pos.x + fx * 0.85,
    y: pos.y + fy * 0.85,
    z: pos.z + fz * 0.85 + (camera.mode === "3D" ? WAGON_HEIGHT / 2 : 0),
  };
  const centerTop: Vec3 = {
    x: pos.x,
    y: pos.y,
    z: pos.z + (camera.mode === "3D" ? WAGON_HEIGHT / 2 : 0),
  };
  ctx.strokeStyle = "#ff5c5c";
  drawLine3D(ctx, width, height, camera, centerTop, nose);

  const labelPos = camera.project(
    { x: pos.x, y: pos.y, z: pos.z + (camera.mode === "3D" ? WAGON_HEIGHT + 2 : 0) },
    width,
    height,
  );
  if (labelPos.visible) {
    ctx.fillStyle = isControlCar ? "#ffd180" : "#b8d9ff";
    ctx.font = "11px ui-monospace, monospace";
    ctx.fillText(
      `${isControlCar ? "C" : "W"}-${formatHexId(wagon.id)}`,
      labelPos.x - 18,
      labelPos.y - 6,
    );
  }
}

function drawPolyline3D(
  ctx: CanvasRenderingContext2D,
  width: number,
  height: number,
  camera: ViewportCamera,
  points: readonly Vec3[],
): void {
  for (let i = 1; i < points.length; i++) {
    drawLine3D(ctx, width, height, camera, points[i - 1]!, points[i]!);
  }
}

function drawClosedLoop(
  ctx: CanvasRenderingContext2D,
  width: number,
  height: number,
  camera: ViewportCamera,
  pts: readonly Vec3[],
): void {
  for (let i = 0; i < pts.length; i++) {
    drawLine3D(ctx, width, height, camera, pts[i]!, pts[(i + 1) % pts.length]!);
  }
}

function drawLine3D(
  ctx: CanvasRenderingContext2D,
  width: number,
  height: number,
  camera: ViewportCamera,
  a: Vec3,
  b: Vec3,
): void {
  const sa = camera.project(a, width, height);
  const sb = camera.project(b, width, height);
  if (!sa.visible || !sb.visible) return;
  ctx.beginPath();
  ctx.moveTo(sa.x, sa.y);
  ctx.lineTo(sb.x, sb.y);
  ctx.stroke();
}
