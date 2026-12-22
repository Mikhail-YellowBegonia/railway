import { describe, expect, it } from "vitest";
import {
  createRunAroundDemo,
  deriveAllConsists,
  deriveConsistForWagon,
  SimulationEngine,
  trailLength,
  vec3,
  WagonRegistry,
  WorldMap,
} from "../src/index.js";

describe("Week 3: 3-step dispatch pipeline & complex 3D Demo", () => {
  it("runs the full 3D run-around shunting demo autonomously without manual input", () => {
    const demo = createRunAroundDemo();
    const { engine, locoId, freightAId, freightBId, tracks } = demo;

    const events = [];
    let maxZ = 0;
    let reachedCoupledAndElevated = false;

    for (let step = 0; step < 200; step++) {
      const tickEvents = engine.tick(0.5);
      events.push(...tickEvents);

      const snap = engine.getSnapshot();
      for (const w of snap.frame.wagons) {
        if (w.position.z > maxZ) maxZ = w.position.z;
      }

      const consist = deriveConsistForWagon(engine.registry, locoId);
      const loco = engine.registry.getWagon(locoId)!;
      if (
        events.some((e) => e.kind === "COUPLED") &&
        consist.members.length === 3 &&
        loco.planCursor === 0 &&
        consist.headPoint.trackId === tracks.eastMainline
      ) {
        reachedCoupledAndElevated = true;
        break;
      }
    }

    // Must complete full sequence: pull in -> decouple -> reverse & run-around -> couple opposite end -> pull up 3D bridge
    expect(events.some((e) => e.kind === "DECOUPLED")).toBe(true);
    expect(events.some((e) => e.kind === "REVERSED")).toBe(true);
    expect(events.some((e) => e.kind === "COUPLED")).toBe(true);
    expect(events.some((e) => e.kind.endsWith("ERROR"))).toBe(false);
    expect(reachedCoupledAndElevated).toBe(true);

    // 3D elevation check: wagons actually climbed the z=12m elevated bridge
    expect(maxZ).toBeGreaterThan(10);

    // Final consist contains all 3 wagons with intact 60m length
    const finalConsist = deriveConsistForWagon(engine.registry, locoId);
    expect(finalConsist.members.map((m) => m.wagon.id)).toEqual(
      expect.arrayContaining([locoId, freightAId, freightBId]),
    );
    expect(trailLength(finalConsist.trail)).toBeCloseTo(60, 4);
  });

  it("advances WAIT_COUPLE on the target consist upon coupling without transferring plans", () => {
    const map = new WorldMap();
    const n1 = map.addNode(vec3(0, 0, 0));
    const n2 = map.addNode(vec3(200, 0, 0));
    const t1 = map.addTrack(n1.id, n2.id);

    const registry = new WagonRegistry();
    const engine = new SimulationEngine({ map, registry, defaultSpeed: 20 });
    const physical = engine.getPhysical();
    const topology = engine.getTopology();

    // Wagon A (priority 10) at [20, 40] heading +1; Wagon B (priority 1) at [100, 120] facing +1
    const wA = registry.spawnWagonOnTrack(physical, t1.id, 40, 1, {
      length: 20,
      isControlCar: true,
      priority: 10,
    });
    const wB = registry.spawnWagonOnTrack(physical, t1.id, 120, 1, {
      length: 20,
      isControlCar: true,
      priority: 1,
    });

    const eastEnd = topology.getExitNode(t1.id, 1)!;
    engine.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: wA.id,
      plan: [
        { verb: "COUPLE", target: { wagonId: wB.id, end: "rear" } },
        { verb: "GOTO", target: eastEnd },
      ],
    });
    engine.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: wB.id,
      plan: [{ verb: "WAIT_COUPLE" }, { verb: "REVERSE" }],
    });

    const events = [];
    for (let i = 0; i < 30; i++) {
      events.push(...engine.tick(0.5));
      if (events.some((e) => e.kind === "COUPLED")) break;
    }

    expect(events.some((e) => e.kind === "COUPLED")).toBe(true);
    expect(deriveAllConsists(registry).length).toBe(1);
    const merged = deriveConsistForWagon(registry, wA.id);
    // Higher-priority wA wins control; wB kept its own plan and stepped past WAIT_COUPLE
    expect(merged.controlWinner?.id).toBe(wA.id);
    expect(wA.planCursor).toBe(1);
    expect(wB.planCursor).toBe(1);
    expect(wB.plan.length).toBe(2);
  });

  it("rebuilds Physical/Topology and re-solves Step 2 automatically when WorldMap changes, and honors SET_PAUSED", () => {
    const map = new WorldMap();
    const n1 = map.addNode(vec3(0, 0, 0));
    const n2 = map.addNode(vec3(100, 0, 0));
    const t1 = map.addTrack(n1.id, n2.id);

    const registry = new WagonRegistry();
    const engine = new SimulationEngine({ map, registry, defaultSpeed: 10 });
    const w1 = registry.spawnWagonOnTrack(engine.getPhysical(), t1.id, 20, 1, {
      length: 20,
      isControlCar: true,
    });

    const exit1 = engine.getTopology().getExitNode(t1.id, 1)!;
    engine.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: w1.id,
      plan: [{ verb: "GOTO", target: exit1 }],
    });

    engine.tick(1);
    const revBefore = engine.getSnapshot().staticWorld.revision;

    // Pause freezes time and movement
    engine.dispatch({ type: "SET_PAUSED", paused: true });
    const posBeforePause = engine.getSnapshot().frame.wagons[0]!.position;
    expect(engine.tick(2)).toEqual([]);
    expect(engine.getSnapshot().frame.wagons[0]!.position).toEqual(posBeforePause);
    engine.dispatch({ type: "SET_PAUSED", paused: false });

    // Mutating WorldMap increments revision -> engine syncs Physical/Topology cleanly
    const n3 = map.addNode(vec3(200, 0, 0));
    map.addTrack(n2.id, n3.id);
    engine.tick(1);
    const snapAfter = engine.getSnapshot();
    expect(snapAfter.staticWorld.revision).toBeGreaterThan(revBefore);
    expect(snapAfter.staticWorld.tracks.length).toBe(2);
    // Snapshot must be pure JSON-serializable for light frontend boundary
    expect(() => JSON.stringify(snapAfter)).not.toThrow();
  });

  it("supports paused single-tick stepOnce with identical fixed-dt determinism", () => {
    const d1 = createRunAroundDemo();
    const d2 = createRunAroundDemo();
    const fixedDt = 0.05;

    // d1 runs continuously for 40 ticks
    for (let i = 0; i < 40; i++) {
      d1.engine.tick(fixedDt);
    }

    // d2 is paused and stepped 40 times via stepOnce
    d2.engine.dispatch({ type: "SET_PAUSED", paused: true });
    expect(d2.engine.tick(fixedDt)).toEqual([]);
    for (let i = 0; i < 40; i++) {
      d2.engine.stepOnce(fixedDt);
    }

    const s1 = d1.engine.getSnapshot();
    const s2 = d2.engine.getSnapshot();
    expect(s1.frame.tickCount).toBe(40);
    expect(s2.frame.tickCount).toBe(40);
    expect(s2.frame.paused).toBe(true);
    expect(s2.frame.wagons).toEqual(s1.frame.wagons);
  });
});
