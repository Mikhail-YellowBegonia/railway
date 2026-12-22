import { SimulationEngine } from "../engine.js";
import { vec3 } from "../math.js";
import { WorldMap } from "../track/map.js";
import type { SignalId, TrackId, WagonId } from "../types.js";
import { WagonRegistry } from "../wagon/registry.js";

export interface SignalledLoopDemoHandle {
  readonly engine: SimulationEngine;
  readonly train1LocoId: WagonId;
  readonly train2LocoId: WagonId;
  readonly signalIds: readonly SignalId[];
  readonly tracks: {
    readonly north: TrackId;
    readonly south: TrackId;
    readonly westCurve: TrackId;
    readonly eastCurve: TrackId;
  };
}

/**
 * Signalled 2-Train Directional Loop Demo:
 *
 *         +---[North Track 240m: oneWay East (+1), signals @ s=80, 160]---+
 *   [West Curve 100m]                                               [East Curve 100m]
 *         +---[South Track 240m: oneWay West (-1), signals @ s=160, 80]---+
 *
 * - One-way signals enforce clockwise circulation via LogicalOverlay.
 * - Intermediate signals logically partition each 240m PhysicalTrack into 3 blocks
 *   without splitting PhysicalTrack.
 * - Two 2-wagon consists follow each other: the trailing train halts at RED signals
 *   and resumes automatically once the lead train clears each block.
 */
export function createSignalledLoopDemo(): SignalledLoopDemoHandle {
  const map = new WorldMap();

  const nNW = map.addNode(vec3(0, 40, 0));
  const nNE = map.addNode(vec3(240, 40, 0));
  const nSE = map.addNode(vec3(240, -40, 0));
  const nSW = map.addNode(vec3(0, -40, 0));

  const tNorth = map.addTrack(nNW.id, nNE.id, {
    kind: "polyline",
    interiorPoints: [vec3(120, 40, 10)], // gentle 3D crest
  });
  const tEast = map.addTrack(nNE.id, nSE.id, {
    kind: "polyline",
    interiorPoints: [vec3(270, 0, 0)],
  });
  const tSouth = map.addTrack(nSE.id, nSW.id);
  const tWest = map.addTrack(nSW.id, nNW.id, {
    kind: "polyline",
    interiorPoints: [vec3(-30, 0, 0)],
  });

  // One-way signals on North (+1) & South (+1 from nSE->nSW) + back-transparent curve entry signals
  const sN1 = map.addSignal(tNorth.id, 80, 1, { oneWay: true });
  const sN2 = map.addSignal(tNorth.id, 160, 1, { oneWay: true });
  const sE = map.addSignal(tEast.id, 30, 1, { oneWay: false });
  const sS1 = map.addSignal(tSouth.id, 80, 1, { oneWay: true });
  const sS2 = map.addSignal(tSouth.id, 160, 1, { oneWay: true });
  const sW = map.addSignal(tWest.id, 30, 1, { oneWay: false });

  const registry = new WagonRegistry();
  const engine = new SimulationEngine({ map, registry, defaultSpeed: 22, deadlockWindowTicks: 200 });
  const phys = engine.getPhysical();
  const topo = engine.getTopology();

  // Train 1 (lead): 2 wagons on North block 2 [100..140]
  const t1Loco = registry.spawnWagonOnTrack(phys, tNorth.id, 140, 1, {
    length: 20,
    isControlCar: true,
    awake: true,
  });
  const t1Car = registry.spawnWagonOnTrack(phys, tNorth.id, 120, 1, { length: 20 });
  registry.couple({ wagonId: t1Loco.id, end: "rear" }, { wagonId: t1Car.id, end: "front" });
  registry.setLeadingEndPreference([t1Loco.id, t1Car.id], { wagonId: t1Loco.id, end: "front" });

  // Train 2 (trailing): 2 wagons on North block 1 [30..70], immediately behind sN1 (s=80)
  const t2Loco = registry.spawnWagonOnTrack(phys, tNorth.id, 70, 1, {
    length: 20,
    isControlCar: true,
    awake: true,
  });
  const t2Car = registry.spawnWagonOnTrack(phys, tNorth.id, 50, 1, { length: 20 });
  registry.couple({ wagonId: t2Loco.id, end: "rear" }, { wagonId: t2Car.id, end: "front" });
  registry.setLeadingEndPreference([t2Loco.id, t2Car.id], { wagonId: t2Loco.id, end: "front" });

  const northExit = topo.getExitNode(tNorth.id, 1)!;
  const southExit = topo.getExitNode(tSouth.id, 1)!;

  engine.dispatch({
    type: "ASSIGN_PLAN",
    wagonId: t1Loco.id,
    plan: [
      { verb: "GOTO", target: southExit },
      { verb: "GOTO", target: northExit },
    ],
  });
  engine.dispatch({
    type: "ASSIGN_PLAN",
    wagonId: t2Loco.id,
    plan: [
      { verb: "GOTO", target: southExit },
      { verb: "GOTO", target: northExit },
    ],
  });

  return {
    engine,
    train1LocoId: t1Loco.id,
    train2LocoId: t2Loco.id,
    signalIds: [sN1.id, sN2.id, sE.id, sS1.id, sS2.id, sW.id],
    tracks: {
      north: tNorth.id,
      south: tSouth.id,
      westCurve: tWest.id,
      eastCurve: tEast.id,
    },
  };
}
