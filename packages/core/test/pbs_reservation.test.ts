import { describe, expect, it } from "vitest";
import {
  deriveConsistForWagon,
  SimulationEngine,
  vec3,
  WagonRegistry,
  WorldMap,
} from "../src/index.js";

describe("Gate #2: PBS path reservation, junction locking & two-tier routing", () => {
  it("dynamically detours onto a free parallel siding at a throat signal when main is occupied", () => {
    // nW --tIn(100m, sig@80)--> nSwW --+--tMain(100m)--+-- nSwE --tOut(100m)--> nE
    //                                  +--tSiding(120m)+
    const map = new WorldMap();
    const nW = map.addNode(vec3(0, 0, 0));
    const nSwW = map.addNode(vec3(100, 0, 0));
    const nSwE = map.addNode(vec3(200, 0, 0));
    const nE = map.addNode(vec3(300, 0, 0));

    const tIn = map.addTrack(nW.id, nSwW.id);
    const tMain = map.addTrack(nSwW.id, nSwE.id);
    const tSiding = map.addTrack(nSwW.id, nSwE.id, {
      kind: "polyline",
      interiorPoints: [vec3(150, 35, 0)],
    });
    const tOut = map.addTrack(nSwE.id, nE.id);

    map.connectTracksAtNode(nSwW.id, tIn.id, tMain.id);
    map.connectTracksAtNode(nSwW.id, tIn.id, tSiding.id);
    map.connectTracksAtNode(nSwE.id, tMain.id, tOut.id);
    map.connectTracksAtNode(nSwE.id, tSiding.id, tOut.id);

    map.addSignal(tIn.id, 80, 1);

    const registry = new WagonRegistry();
    const engine = new SimulationEngine({ map, registry, defaultSpeed: 20 });
    const phys = engine.getPhysical();
    const eastEnd = engine.getTopology().getExitNode(tOut.id, 1)!;

    // Blocker parked on shorter tMain
    registry.spawnWagonOnTrack(phys, tMain.id, 60, 1, { length: 20 });

    // Express starts on tIn -> Current Reachability routes it onto free tSiding!
    const express = registry.spawnWagonOnTrack(phys, tIn.id, 30, 1, {
      length: 20,
      isControlCar: true,
    });
    engine.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: express.id,
      plan: [{ verb: "GOTO", target: eastEnd }, { verb: "SLEEP" }],
    });

    let usedSiding = false;
    for (let i = 0; i < 40; i++) {
      engine.tick(0.5);
      if (deriveConsistForWagon(registry, express.id).headPoint.trackId === tSiding.id) {
        usedSiding = true;
      }
    }

    expect(usedSiding).toBe(true);
    expect(deriveConsistForWagon(registry, express.id).headPoint.trackId).toBe(tOut.id);
    expect(deriveConsistForWagon(registry, express.id).headPoint.s).toBeCloseTo(100, 4);
    // Zero zombie reservations after arrival
    expect(engine.getReservations().allLockedJunctions().length).toBe(0);
  });

  it("mutually excludes crossing trains at a shared junction and progressively releases after tail clears", () => {
    // Two converging branches into a shared junction nSw -> tOut(150m):
    //   nA --tA(100m, sigA@80)--> nSw --tOut(150m)--> nE
    //   nB --tB(100m, sigB@80)--/
    const map = new WorldMap();
    const nA = map.addNode(vec3(0, 0, 0));
    const nB = map.addNode(vec3(0, 40, 0));
    const nSw = map.addNode(vec3(100, 0, 0));
    const nE = map.addNode(vec3(250, 0, 0));

    const tA = map.addTrack(nA.id, nSw.id);
    const tB = map.addTrack(nB.id, nSw.id);
    const tOut = map.addTrack(nSw.id, nE.id);
    map.connectTracksAtNode(nSw.id, tA.id, tOut.id);
    map.connectTracksAtNode(nSw.id, tB.id, tOut.id);

    map.addSignal(tA.id, 80, 1);
    map.addSignal(tB.id, 80, 1);
    map.addSignal(tOut.id, 60, 1);

    const registry = new WagonRegistry();
    const engine = new SimulationEngine({ map, registry, defaultSpeed: 20 });
    const phys = engine.getPhysical();
    const eastEnd = engine.getTopology().getExitNode(tOut.id, 1)!;

    // Train A starts closer to nSw (s=75 on tA); Train B starts at s=65 on tB
    const trainA = registry.spawnWagonOnTrack(phys, tA.id, 75, 1, {
      length: 20,
      isControlCar: true,
    });
    const trainB = registry.spawnWagonOnTrack(phys, tB.id, 65, 1, {
      length: 20,
      isControlCar: true,
    });

    engine.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: trainA.id,
      plan: [{ verb: "GOTO", target: eastEnd }, { verb: "SLEEP" }],
    });
    engine.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: trainB.id,
      plan: [{ verb: "GOTO", target: eastEnd }, { verb: "SLEEP" }],
    });

    let sawBWaitingAtSignal = false;
    for (let i = 0; i < 40; i++) {
      engine.tick(0.5);
      const snap = engine.getSnapshot();
      const consistB = deriveConsistForWagon(registry, trainB.id);
      const routeB = snap.frame.activeRoutes.find((r) => r.consistKey === consistB.key);
      if (routeB?.status === "waiting-signal" && consistB.headPoint.trackId === tB.id) {
        sawBWaitingAtSignal = true;
      }
    }

    // Train B waited at sigB while Train A held the junction nSw + tOut[0..60]
    expect(sawBWaitingAtSignal).toBe(true);
    // After Train A cleared nSw & s=60, Train B resumed and entered tOut
    expect(deriveConsistForWagon(registry, trainA.id).headPoint.trackId).toBe(tOut.id);
    expect(deriveConsistForWagon(registry, trainB.id).headPoint.trackId).toBe(tOut.id);
    expect(engine.getReservations().allLockedJunctions().length).toBe(0);
  });

  it("allows non-crossing parallel routes to reserve and run simultaneously", () => {
    // Two independent parallel lines with signals
    const map = new WorldMap();
    const nA1 = map.addNode(vec3(0, 0, 0));
    const nA2 = map.addNode(vec3(200, 0, 0));
    const nB1 = map.addNode(vec3(0, 30, 0));
    const nB2 = map.addNode(vec3(200, 30, 0));
    const tA = map.addTrack(nA1.id, nA2.id);
    const tB = map.addTrack(nB1.id, nB2.id);
    map.addSignal(tA.id, 60, 1);
    map.addSignal(tB.id, 60, 1);

    const registry = new WagonRegistry();
    const engine = new SimulationEngine({ map, registry, defaultSpeed: 20 });
    const phys = engine.getPhysical();

    const wA = registry.spawnWagonOnTrack(phys, tA.id, 40, 1, { length: 20, isControlCar: true });
    const wB = registry.spawnWagonOnTrack(phys, tB.id, 40, 1, { length: 20, isControlCar: true });

    engine.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: wA.id,
      plan: [{ verb: "GOTO", target: engine.getTopology().getExitNode(tA.id, 1)! }, { verb: "SLEEP" }],
    });
    engine.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: wB.id,
      plan: [{ verb: "GOTO", target: engine.getTopology().getExitNode(tB.id, 1)! }, { verb: "SLEEP" }],
    });

    for (let i = 0; i < 12; i++) {
      engine.tick(0.5);
      const snap = engine.getSnapshot();
      expect(snap.frame.activeRoutes.every((r) => r.status !== "waiting-signal")).toBe(true);
    }

    expect(deriveConsistForWagon(registry, wA.id).headPoint.s).toBeCloseTo(160, 4);
    expect(deriveConsistForWagon(registry, wB.id).headPoint.s).toBeCloseTo(160, 4);
  });
});
