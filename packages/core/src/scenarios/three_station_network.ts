import { SimulationEngine } from "../engine.js";
import { vec3 } from "../math.js";
import { WorldMap } from "../track/map.js";
import type { SignalId, TrackId, WagonId } from "../types.js";
import { WagonRegistry } from "../wagon/registry.js";

export interface ThreeStationDemoHandle {
  readonly engine: SimulationEngine;
  readonly locoIds: readonly [WagonId, WagonId, WagonId];
  readonly signalIds: readonly SignalId[];
  readonly tracks: {
    readonly a1: TrackId;
    readonly a2: TrackId;
    readonly singleAB: TrackId;
    readonly bNorth: TrackId;
    readonly bSouth: TrackId;
    readonly bcNorth: TrackId;
    readonly bcSouth: TrackId;
    readonly c1: TrackId;
    readonly c2: TrackId;
  };
}

/**
 * 3-Station Mixed Single-Track / Double-Track Signalled Network:
 *
 *  [Station A: 2 terminals]  [Single-Track]   [Station B: Passing Hub]   [3D Double-Track]   [Station C: 2 terminals]
 *  nA1 --80m(tA1)--\                                                                            /--80m(tC1)-- nC1
 *                   nSwA --140m(tAB)-- nSwBW --+--120m(tB_N, +1)--+-- nSwBE ==160m(tBC_N, +1)== nSwC
 *  nA2 --80m(tA2)--/                           +--120m(tB_S, -1)--+         ==160m(tBC_S, -1)== \--80m(tC2)-- nC2
 *
 * 3 single-wagon locomotives shuttle continuously:
 *   - Loco 1: Station A1 <-> Station C1 (full single-track + passing hub + double-track)
 *   - Loco 2: Station C2 <-> Station A2 (opposite phase, meets Loco 1 on single-track & B hub)
 *   - Loco 3: Station B_North -> C1 -> B_South -> C2 (shares double-track & Station C terminals)
 */
export function createThreeStationNetworkDemo(): ThreeStationDemoHandle {
  const map = new WorldMap();

  // Station A (West Terminal)
  const nA1 = map.addNode(vec3(-260, 28, 0));
  const nA2 = map.addNode(vec3(-260, -28, 0));
  const nSwA = map.addNode(vec3(-180, 0, 0));

  // Station B (Middle Passing Hub)
  const nSwBW = map.addNode(vec3(-40, 0, 0));
  const nSwBE = map.addNode(vec3(80, 0, 0));

  // Station C (East Terminal)
  const nSwC = map.addNode(vec3(240, 0, 0));
  const nC1 = map.addNode(vec3(320, 28, 0));
  const nC2 = map.addNode(vec3(320, -28, 0));

  const tA1 = map.addTrack(nA1.id, nSwA.id);
  const tA2 = map.addTrack(nA2.id, nSwA.id);
  const tAB = map.addTrack(nSwA.id, nSwBW.id);

  const tBNorth = map.addTrack(nSwBW.id, nSwBE.id, {
    kind: "polyline",
    interiorPoints: [vec3(-15, 24, 0), vec3(55, 24, 0)],
  });
  const tBSouth = map.addTrack(nSwBE.id, nSwBW.id, {
    kind: "polyline",
    interiorPoints: [vec3(55, -24, 0), vec3(-15, -24, 0)],
  });

  // 3D elevated directional double-track between B and C (z climbs to 12m)
  const tBCNorth = map.addTrack(nSwBE.id, nSwC.id, {
    kind: "polyline",
    interiorPoints: [vec3(120, 20, 12), vec3(200, 20, 12)],
  });
  const tBCSouth = map.addTrack(nSwC.id, nSwBE.id, {
    kind: "polyline",
    interiorPoints: [vec3(200, -20, 12), vec3(120, -20, 12)],
  });

  const tC1 = map.addTrack(nSwC.id, nC1.id);
  const tC2 = map.addTrack(nSwC.id, nC2.id);

  // Explicit junction connections
  map.connectTracksAtNode(nSwA.id, tA1.id, tAB.id);
  map.connectTracksAtNode(nSwA.id, tA2.id, tAB.id);

  map.connectTracksAtNode(nSwBW.id, tAB.id, tBNorth.id);
  map.connectTracksAtNode(nSwBW.id, tAB.id, tBSouth.id);

  map.connectTracksAtNode(nSwBE.id, tBNorth.id, tBCNorth.id);
  map.connectTracksAtNode(nSwBE.id, tBCSouth.id, tBSouth.id);
  // Allow B_South -> tBCNorth? No, keep directional B_North->BC_North (+1) and BC_South->B_South (-1)
  // plus turnaround link at nSwBW (via tAB) or Station A/C terminals.

  map.connectTracksAtNode(nSwC.id, tBCNorth.id, tC1.id);
  map.connectTracksAtNode(nSwC.id, tBCNorth.id, tC2.id);
  map.connectTracksAtNode(nSwC.id, tBCSouth.id, tC1.id);
  map.connectTracksAtNode(nSwC.id, tBCSouth.id, tC2.id);

  // Signals:
  // Station A exit signals (back-transparent so arriving trains enter platforms freely)
  const sA1Out = map.addSignal(tA1.id, 62, 1, { oneWay: false });
  const sA2Out = map.addSignal(tA2.id, 62, 1, { oneWay: false });
  // Single-track tAB throat signals (back-transparent for bidirectional single-track use)
  const sABWest = map.addSignal(tAB.id, 18, -1, { oneWay: false });
  const sABEast = map.addSignal(tAB.id, 122, 1, { oneWay: false });
  // Station B directional passing signals (oneWay enforces North=+1, South=+1 i.e. East->West)
  const sBNOut = map.addSignal(tBNorth.id, 105, 1, { oneWay: true });
  const sBSOut = map.addSignal(tBSouth.id, 105, 1, { oneWay: true });
  // Double-track B<->C directional block signals (oneWay)
  const sBCN1 = map.addSignal(tBCNorth.id, 55, 1, { oneWay: true });
  const sBCN2 = map.addSignal(tBCNorth.id, 125, 1, { oneWay: true });
  const sBCS1 = map.addSignal(tBCSouth.id, 55, 1, { oneWay: true });
  const sBCS2 = map.addSignal(tBCSouth.id, 125, 1, { oneWay: true });
  // Station C exit signals (back-transparent so arriving trains enter platforms freely)
  const sC1Out = map.addSignal(tC1.id, 18, -1, { oneWay: false });
  const sC2Out = map.addSignal(tC2.id, 18, -1, { oneWay: false });

  const registry = new WagonRegistry();
  const engine = new SimulationEngine({ map, registry, defaultSpeed: 24, deadlockWindowTicks: 300 });
  const phys = engine.getPhysical();
  const topo = engine.getTopology();

  // 3 single-wagon locomotives
  const loco1 = registry.spawnWagonOnTrack(phys, tA1.id, 40, 1, {
    length: 20,
    isControlCar: true,
    awake: true,
  });
  const loco2 = registry.spawnWagonOnTrack(phys, tC2.id, 40, -1, {
    length: 20,
    isControlCar: true,
    awake: true,
  });
  const loco3 = registry.spawnWagonOnTrack(phys, tBNorth.id, 60, 1, {
    length: 20,
    isControlCar: true,
    awake: true,
  });

  const a1End = topo.getExitNode(tA1.id, -1)!;
  const a2End = topo.getExitNode(tA2.id, -1)!;
  const c1End = topo.getExitNode(tC1.id, 1)!;
  const c2End = topo.getExitNode(tC2.id, 1)!;

  engine.dispatch({
    type: "ASSIGN_PLAN",
    wagonId: loco1.id,
    plan: [
      { verb: "GOTO", target: c1End },
      { verb: "GOTO", target: a1End },
    ],
  });
  engine.dispatch({
    type: "ASSIGN_PLAN",
    wagonId: loco2.id,
    plan: [
      { verb: "GOTO", target: a2End },
      { verb: "GOTO", target: c2End },
    ],
  });
  engine.dispatch({
    type: "ASSIGN_PLAN",
    wagonId: loco3.id,
    plan: [
      { verb: "GOTO", target: c1End },
      { verb: "GOTO", target: a2End },
      { verb: "GOTO", target: c2End },
      { verb: "GOTO", target: a1End },
    ],
  });

  return {
    engine,
    locoIds: [loco1.id, loco2.id, loco3.id],
    signalIds: [
      sA1Out.id,
      sA2Out.id,
      sABWest.id,
      sABEast.id,
      sBNOut.id,
      sBSOut.id,
      sBCN1.id,
      sBCN2.id,
      sBCS1.id,
      sBCS2.id,
      sC1Out.id,
      sC2Out.id,
    ],
    tracks: {
      a1: tA1.id,
      a2: tA2.id,
      singleAB: tAB.id,
      bNorth: tBNorth.id,
      bSouth: tBSouth.id,
      bcNorth: tBCNorth.id,
      bcSouth: tBCSouth.id,
      c1: tC1.id,
      c2: tC2.id,
    },
  };
}
