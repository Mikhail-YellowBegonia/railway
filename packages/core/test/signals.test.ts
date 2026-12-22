import { describe, expect, it } from "vitest";
import {
  createSignalledLoopDemo,
  deriveConsistForWagon,
  SimulationEngine,
  vec3,
  WagonRegistry,
  WorldMap,
} from "../src/index.js";

describe("Gate #1: signals, LogicalSegment partitioning, occupancy & deadlock stats", () => {
  it("partitions a single PhysicalTrack into LogicalSegments and Blocks without splitting PhysicalTrack", () => {
    const map = new WorldMap();
    const n1 = map.addNode(vec3(0, 0, 0));
    const n2 = map.addNode(vec3(300, 0, 0));
    const t1 = map.addTrack(n1.id, n2.id);

    map.addSignal(t1.id, 100, 1);
    map.addSignal(t1.id, 200, 1);

    const engine = new SimulationEngine({ map });
    // PhysicalTrack is NEVER split
    expect(engine.getPhysical().allTracks().length).toBe(1);
    expect(engine.getPhysical().getTrack(t1.id)!.length).toBeCloseTo(300, 6);

    // Logical layer has 3 sub-segments and 3 distinct blocks
    const segs = engine.getSignals().getSegmentsForTrack(t1.id);
    expect(segs.length).toBe(3);
    expect(segs.map((s) => [s.sMin, s.sMax])).toEqual([
      [0, 100],
      [100, 200],
      [200, 300],
    ]);
    expect(engine.getSignals().allBlocks().length).toBe(3);
  });

  it("stops a following consist at a RED block signal and resumes automatically when the block clears", () => {
    const map = new WorldMap();
    const n1 = map.addNode(vec3(0, 0, 0));
    const n2 = map.addNode(vec3(300, 0, 0));
    const t1 = map.addTrack(n1.id, n2.id);

    const sig1 = map.addSignal(t1.id, 100, 1);
    map.addSignal(t1.id, 200, 1);

    const registry = new WagonRegistry();
    const engine = new SimulationEngine({ map, registry, defaultSpeed: 20 });
    const phys = engine.getPhysical();
    const eastEnd = engine.getTopology().getExitNode(t1.id, 1)!;

    // Lead wagon parked in block 2 [100, 200] (at [110, 130]); trailing wagon approaches sig1 at s=100
    const lead = registry.spawnWagonOnTrack(phys, t1.id, 130, 1, {
      length: 20,
      isControlCar: true,
      awake: true,
    });
    const trail = registry.spawnWagonOnTrack(phys, t1.id, 70, 1, {
      length: 20,
      isControlCar: true,
      awake: true,
    });

    engine.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: trail.id,
      plan: [{ verb: "GOTO", target: eastEnd }, { verb: "SLEEP" }],
    });

    // Advance 5 seconds: trail reaches s=100 and MUST stop at RED sig1
    for (let i = 0; i < 10; i++) {
      engine.tick(0.5);
    }
    expect(engine.getSignals().getSignalState(sig1.id)!.aspect).toBe("RED");
    expect(deriveConsistForWagon(registry, trail.id).headPoint.s).toBeCloseTo(100, 5);

    // Now send lead wagon out of block 2 into block 3 ([200, 300])
    engine.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: lead.id,
      plan: [{ verb: "GOTO", target: eastEnd }, { verb: "SLEEP" }],
    });

    for (let i = 0; i < 20; i++) {
      engine.tick(0.5);
    }

    // Once lead cleared s=200, sig1 turned GREEN and trail resumed past s=100!
    expect(deriveConsistForWagon(registry, lead.id).headPoint.s).toBeCloseTo(300, 4);
    expect(deriveConsistForWagon(registry, trail.id).headPoint.s).toBeGreaterThan(150);
  });

  it("distinguishes back-transparent (oneWay=false) vs back-impassable (oneWay=true) signals", () => {
    // Part A: back-transparent signal facing +1 does NOT block a train heading -1 even when RED
    const mapA = new WorldMap();
    const a1 = mapA.addNode(vec3(0, 0, 0));
    const a2 = mapA.addNode(vec3(200, 0, 0));
    const ta = mapA.addTrack(a1.id, a2.id);
    const sigBackOk = mapA.addSignal(ta.id, 100, 1, { oneWay: false });

    const regA = new WagonRegistry();
    const engA = new SimulationEngine({ map: mapA, registry: regA, defaultSpeed: 20 });
    const physA = engA.getPhysical();
    const westEndA = engA.getTopology().getExitNode(ta.id, -1)!;

    // Stationary wagon in [100, 200] makes sigBackOk RED, while mover starts at 120 heading -1 through sigBackOk's back
    regA.spawnWagonOnTrack(physA, ta.id, 190, 1, { length: 20 });
    const moverA = regA.spawnWagonOnTrack(physA, ta.id, 120, -1, {
      length: 20,
      isControlCar: true,
    });
    engA.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: moverA.id,
      plan: [{ verb: "GOTO", target: westEndA }, { verb: "SLEEP" }],
    });

    for (let i = 0; i < 16; i++) engA.tick(0.5);
    expect(engA.getSignals().getSignalState(sigBackOk.id)!.aspect).toBe("RED");
    expect(deriveConsistForWagon(regA, moverA.id).headPoint.s).toBeCloseTo(0, 4);

    // Part B: oneWay=true signal facing +1 on tMain forces -1 routing onto parallel tAlt
    const mapB = new WorldMap();
    const nW = mapB.addNode(vec3(0, 0, 0));
    const nSwW = mapB.addNode(vec3(60, 0, 0));
    const nSwE = mapB.addNode(vec3(160, 0, 0));
    const nE = mapB.addNode(vec3(220, 0, 0));
    const tW = mapB.addTrack(nW.id, nSwW.id);
    const tMain = mapB.addTrack(nSwW.id, nSwE.id);
    const tAlt = mapB.addTrack(nSwW.id, nSwE.id, {
      kind: "polyline",
      interiorPoints: [vec3(110, 30, 0)],
    });
    const tE = mapB.addTrack(nSwE.id, nE.id);
    mapB.connectTracksAtNode(nSwW.id, tW.id, tMain.id);
    mapB.connectTracksAtNode(nSwW.id, tW.id, tAlt.id);
    mapB.connectTracksAtNode(nSwE.id, tE.id, tMain.id);
    mapB.connectTracksAtNode(nSwE.id, tE.id, tAlt.id);

    // One-way signal facing East (+1) on tMain blocks Westbound (-1) routing on tMain
    mapB.addSignal(tMain.id, 50, 1, { oneWay: true });

    const regB = new WagonRegistry();
    const engB = new SimulationEngine({ map: mapB, registry: regB, defaultSpeed: 20 });
    const moverB = regB.spawnWagonOnTrack(engB.getPhysical(), tE.id, 20, -1, {
      length: 20,
      isControlCar: true,
    });
    const westEndB = engB.getTopology().getExitNode(tW.id, -1)!;
    engB.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: moverB.id,
      plan: [{ verb: "GOTO", target: westEndB }, { verb: "SLEEP" }],
    });

    engB.tick(0.5);
    const activeTracks = engB.getSnapshot().frame.activeRoutes[0]!.trackIds;
    expect(activeTracks).toContain(tAlt.id);
    expect(activeTracks).not.toContain(tMain.id);
  });

  it("tracks O(1) EWMA deadlock open duty ratio initialized to 0.5", () => {
    const map = new WorldMap();
    const n1 = map.addNode(vec3(0, 0, 0));
    const n2 = map.addNode(vec3(200, 0, 0));
    const t1 = map.addTrack(n1.id, n2.id);
    const sig = map.addSignal(t1.id, 100, 1);

    const registry = new WagonRegistry();
    const engine = new SimulationEngine({ map, registry, deadlockWindowTicks: 10 });

    // Initial ratio = (n / 2) / n = 0.5
    expect(engine.getSignals().getOpenDutyRatio(sig.id)).toBeCloseTo(0.5, 6);

    // 20 ticks GREEN -> ratio climbs well above 0.85
    for (let i = 0; i < 20; i++) engine.tick(0.05);
    const greenRatio = engine.getSignals().getOpenDutyRatio(sig.id);
    expect(greenRatio).toBeGreaterThan(0.85);
    expect(greenRatio).toBeLessThanOrEqual(1.0);

    // Park a wagon in ahead block [100, 200] -> RED for 40 ticks -> ratio decays below 0.05
    registry.spawnWagonOnTrack(engine.getPhysical(), t1.id, 150, 1, { length: 20 });
    for (let i = 0; i < 40; i++) engine.tick(0.05);
    const redRatio = engine.getSignals().getOpenDutyRatio(sig.id);
    expect(redRatio).toBeLessThan(0.05);
    expect(redRatio).toBeGreaterThanOrEqual(0);
  });

  it("runs the 2-train Signalled Loop demo with one-way routing, RED stop/resume, and deadlock telemetry", () => {
    const demo = createSignalledLoopDemo();
    const { engine, train2LocoId, signalIds } = demo;

    // 4 physical tracks remain unsplit despite 6 signals
    expect(engine.getPhysical().allTracks().length).toBe(4);
    expect(engine.getSignals().allBlocks().length).toBe(6);

    let sawWaitingSignal = false;
    let sawError = false;
    for (let i = 0; i < 120; i++) {
      const events = engine.tick(0.25);
      if (events.some((e) => e.kind.endsWith("ERROR") || e.kind === "CONSIST_CONFLICT")) {
        sawError = true;
      }
      const snap = engine.getSnapshot();
      if (snap.frame.activeRoutes.some((r) => r.status === "waiting-signal")) {
        sawWaitingSignal = true;
      }
    }

    expect(sawError).toBe(false);
    expect(sawWaitingSignal).toBe(true);
    // Trailing train resumed and completed past North onto South/West
    expect(deriveConsistForWagon(engine.registry, train2LocoId).headPoint.trackId).not.toBe(
      demo.tracks.north,
    );
    // Deadlock duty ratios are live and strictly within [0, 1]
    for (const id of signalIds) {
      const ratio = engine.getSignals().getOpenDutyRatio(id);
      expect(ratio).toBeGreaterThanOrEqual(0);
      expect(ratio).toBeLessThanOrEqual(1);
    }
  });
});
