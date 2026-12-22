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

describe("Week 3+4: strict COUPLE/DECOUPLE/SLEEP/AWAKE & 3D Demo", () => {
  it("runs the full 3D run-around shunting demo autonomously without reversal during COUPLE", () => {
    const demo = createRunAroundDemo();
    const { engine, locoId, freightAId, freightBId, tracks } = demo;

    const events = [];
    let maxZ = 0;
    let completedCycle = false;

    for (let step = 0; step < 300; step++) {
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
        completedCycle = true;
        break;
      }
    }

    expect(events.some((e) => e.kind === "DECOUPLED")).toBe(true);
    expect(events.some((e) => e.kind === "REVERSED")).toBe(true);
    expect(events.some((e) => e.kind === "COUPLED")).toBe(true);
    expect(events.some((e) => e.kind.endsWith("ERROR") || e.kind === "CONSIST_CONFLICT")).toBe(false);
    expect(completedCycle).toBe(true);
    expect(maxZ).toBeGreaterThan(10);

    const finalConsist = deriveConsistForWagon(engine.registry, locoId);
    expect(finalConsist.members.map((m) => m.wagon.id)).toEqual(
      expect.arrayContaining([locoId, freightAId, freightBId]),
    );
    expect(trailLength(finalConsist.trail)).toBeCloseTo(60, 4);
  });

  it("Rule 1 & 2: COUPLE forbids reversal and rejects 0 or 2 reachable ends with non-fatal COUPLE_ERROR", () => {
    // Case A: 0 reachable ends without reversal (loco faces away from target on a dead-end line)
    const mapA = new WorldMap();
    const n1 = mapA.addNode(vec3(0, 0, 0));
    const n2 = mapA.addNode(vec3(200, 0, 0));
    const t1 = mapA.addTrack(n1.id, n2.id);

    const regA = new WagonRegistry();
    const engA = new SimulationEngine({ map: mapA, registry: regA, defaultSpeed: 20 });
    // Loco at [40, 60] facing West (-1), Target at [120, 140] -> cannot reach without reversing!
    const locoA = regA.spawnWagonOnTrack(engA.getPhysical(), t1.id, 40, -1, {
      length: 20,
      isControlCar: true,
    });
    const targetA = regA.spawnWagonOnTrack(engA.getPhysical(), t1.id, 140, 1, { length: 20 });

    engA.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: locoA.id,
      plan: [{ verb: "COUPLE", target: targetA.id }],
    });
    const eventsA = engA.tick(0.5);
    expect(eventsA.some((e) => e.kind === "COUPLE_ERROR")).toBe(true);

    // Case B: 2 reachable ends without reversal (bidirectional triangle loop where both ends are reachable)
    const mapB = new WorldMap();
    const b1 = mapB.addNode(vec3(0, 0, 0));
    const b2 = mapB.addNode(vec3(100, 0, 0));
    const b3 = mapB.addNode(vec3(50, 80, 0));
    const tb1 = mapB.addTrack(b1.id, b2.id);
    const tb2 = mapB.addTrack(b2.id, b3.id);
    const tb3 = mapB.addTrack(b3.id, b1.id);
    // Add a reverse-entry balloon branch so both +1 and -1 directions on tb2 are reachable without reversing
    const tbReverse = mapB.addTrack(b2.id, b3.id, {
      kind: "polyline",
      interiorPoints: [vec3(120, 50, 0)],
    });
    mapB.connectTracksAtNode(b1.id, tb1.id, tb3.id);
    mapB.connectTracksAtNode(b2.id, tb1.id, tb2.id);
    mapB.connectTracksAtNode(b2.id, tb1.id, tbReverse.id);
    mapB.connectTracksAtNode(b3.id, tb2.id, tb3.id);
    // tbReverse connects at b3 to tb2 (allowing entry into tb2 from b3 in -1 direction!)
    mapB.connectTracksAtNode(b3.id, tbReverse.id, tb2.id);

    const regB = new WagonRegistry();
    const engB = new SimulationEngine({ map: mapB, registry: regB, defaultSpeed: 20 });
    const locoB = regB.spawnWagonOnTrack(engB.getPhysical(), tb1.id, 30, 1, {
      length: 20,
      isControlCar: true,
    });
    const targetB = regB.spawnWagonOnTrack(engB.getPhysical(), tb2.id, 60, 1, { length: 20 });

    engB.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: locoB.id,
      plan: [{ verb: "COUPLE", target: targetB.id }],
    });
    const eventsB = engB.tick(0.5);
    expect(eventsB.some((e) => e.kind === "COUPLE_ERROR" && e.detail.includes("ambiguous"))).toBe(
      true,
    );
  });

  it("Rule 3: signed DECOUPLE(+n behind loco, -n ahead of loco) works mid-consist and rejects 0", () => {
    const map = new WorldMap();
    const n1 = map.addNode(vec3(0, 0, 0));
    const n2 = map.addNode(vec3(200, 0, 0));
    const t1 = map.addTrack(n1.id, n2.id);

    const registry = new WagonRegistry();
    const engine = new SimulationEngine({ map, registry, defaultSpeed: 20 });
    const phys = engine.getPhysical();

    // Consist order (head -> tail): [frontCar, loco, rearCar1, rearCar2]
    const frontCar = registry.spawnWagonOnTrack(phys, t1.id, 120, 1, { length: 20 });
    const loco = registry.spawnWagonOnTrack(phys, t1.id, 100, 1, {
      length: 20,
      isControlCar: true,
    });
    const rearCar1 = registry.spawnWagonOnTrack(phys, t1.id, 80, 1, { length: 20 });
    const rearCar2 = registry.spawnWagonOnTrack(phys, t1.id, 60, 1, { length: 20 });

    registry.couple({ wagonId: frontCar.id, end: "rear" }, { wagonId: loco.id, end: "front" });
    registry.couple({ wagonId: loco.id, end: "rear" }, { wagonId: rearCar1.id, end: "front" });
    registry.couple({ wagonId: rearCar1.id, end: "rear" }, { wagonId: rearCar2.id, end: "front" });
    registry.setLeadingEndPreference([frontCar.id, loco.id, rearCar1.id, rearCar2.id], {
      wagonId: frontCar.id,
      end: "front",
    });

    // offset = 0 is illegal -> non-fatal PLAN_ERROR
    engine.dispatch({ type: "ASSIGN_PLAN", wagonId: loco.id, plan: [{ verb: "DECOUPLE", offset: 0 }] });
    expect(engine.tick(0.5).some((e) => e.kind === "PLAN_ERROR")).toBe(true);
    expect(deriveAllConsists(registry).length).toBe(1);

    // offset = -1 cuts 1 position AHEAD of loco (detaches frontCar)
    // offset = +2 cuts 2 positions BEHIND loco (detaches rearCar2, keeping loco + rearCar1)
    engine.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: loco.id,
      plan: [
        { verb: "DECOUPLE", offset: -1 },
        { verb: "DECOUPLE", offset: 2 },
        { verb: "SLEEP" },
      ],
    });

    const e1 = engine.tick(0.5);
    expect(e1.some((e) => e.kind === "DECOUPLED")).toBe(true);
    expect(deriveConsistForWagon(registry, frontCar.id).members.length).toBe(1);
    expect(deriveConsistForWagon(registry, loco.id).members.map((m) => m.wagon.id)).toEqual([
      loco.id,
      rearCar1.id,
      rearCar2.id,
    ]);

    const e2 = engine.tick(0.5);
    expect(e2.some((e) => e.kind === "DECOUPLED")).toBe(true);
    expect(deriveConsistForWagon(registry, loco.id).members.map((m) => m.wagon.id)).toEqual([
      loco.id,
      rearCar1.id,
    ]);
    expect(deriveConsistForWagon(registry, rearCar2.id).members.length).toBe(1);
  });

  it("Rule 4, 5 & 6: SLEEP, same-tick AWAKE+DECOUPLE handoff, and CONSIST_CONFLICT on dual-awake coupling", () => {
    const map = new WorldMap();
    const n1 = map.addNode(vec3(0, 0, 0));
    const n2 = map.addNode(vec3(300, 0, 0));
    const t1 = map.addTrack(n1.id, n2.id);

    const registry = new WagonRegistry();
    const engine = new SimulationEngine({ map, registry, defaultSpeed: 20 });
    const phys = engine.getPhysical();
    const topo = engine.getTopology();
    const eastEnd = topo.getExitNode(t1.id, 1)!;

    // Part 1: L1 (awake) couples to L2 (sleeping), then runs AWAKE -> DECOUPLE(+1) -> SLEEP
    const l1 = registry.spawnWagonOnTrack(phys, t1.id, 40, 1, {
      length: 20,
      isControlCar: true,
      awake: true,
    });
    const l2 = registry.spawnWagonOnTrack(phys, t1.id, 100, 1, {
      length: 20,
      isControlCar: true,
      awake: false,
    });

    engine.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: l1.id,
      plan: [
        { verb: "COUPLE", target: l2.id },
        { verb: "AWAKE" },
        { verb: "DECOUPLE", offset: -1 }, // l2 is ahead of l1 (head->tail: [l2, l1])
        { verb: "SLEEP" },
      ],
    });
    engine.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: l2.id,
      plan: [{ verb: "GOTO", target: eastEnd }, { verb: "SLEEP" }],
    });

    const events = [];
    for (let i = 0; i < 40; i++) {
      events.push(...engine.tick(0.5));
    }

    expect(events.some((e) => e.kind === "COUPLED")).toBe(true);
    expect(events.some((e) => e.kind === "AWOKE")).toBe(true);
    expect(events.some((e) => e.kind === "DECOUPLED")).toBe(true);
    expect(events.some((e) => e.kind === "SLEPT")).toBe(true);
    expect(events.some((e) => e.kind === "CONSIST_CONFLICT")).toBe(false);

    // L1 went to SLEEP after decoupling; L2 woke up on the same decouple tick and drove to eastEnd!
    expect(l1.awake).toBe(false);
    expect(deriveConsistForWagon(registry, l2.id).headPoint.s).toBeCloseTo(300, 4);

    // Part 2 (Rule 6): Coupling two AWAKE control cars immediately triggers non-fatal CONSIST_CONFLICT
    const l3 = registry.spawnWagonOnTrack(phys, t1.id, 140, 1, {
      length: 20,
      isControlCar: true,
      awake: true,
    });
    const l4 = registry.spawnWagonOnTrack(phys, t1.id, 180, 1, {
      length: 20,
      isControlCar: true,
      awake: true,
    });
    engine.dispatch({
      type: "ASSIGN_PLAN",
      wagonId: l3.id,
      plan: [{ verb: "COUPLE", target: l4.id }, { verb: "GOTO", target: eastEnd }],
    });
    const conflictEvents = [];
    for (let i = 0; i < 10; i++) {
      conflictEvents.push(...engine.tick(0.5));
    }
    expect(conflictEvents.some((e) => e.kind === "COUPLED")).toBe(true);
    expect(conflictEvents.some((e) => e.kind === "CONSIST_CONFLICT")).toBe(true);
    // Merged consist stops immediately and does NOT drive to eastEnd
    expect(deriveConsistForWagon(registry, l3.id).headPoint.s).toBeLessThan(200);
  });

  it("supports paused single-tick stepOnce with identical fixed-dt determinism", () => {
    const d1 = createRunAroundDemo();
    const d2 = createRunAroundDemo();
    const fixedDt = 0.05;

    for (let i = 0; i < 40; i++) {
      d1.engine.tick(fixedDt);
    }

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
