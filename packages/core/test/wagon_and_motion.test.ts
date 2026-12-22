import { describe, expect, it } from "vitest";
import {
  buildWagonSnapshots,
  deriveAllConsists,
  deriveConsistForWagon,
  distance,
  PhysicalLayer,
  planPointToPointRoute,
  reverseConsist,
  RouteConsumer,
  TopologyGraph,
  trailLength,
  vec3,
  WagonRegistry,
  WorldMap,
} from "../src/index.js";

function buildTurnoutWorld() {
  // nRoot (0,0) --100m tRoot--> nSwitch (100,0) --100m tMain--> nMain (200,0)
  //                                              \--100m tSiding--> nSiding (200,20)
  const map = new WorldMap();
  const nRoot = map.addNode(vec3(0, 0, 0));
  const nSwitch = map.addNode(vec3(100, 0, 0));
  const nMain = map.addNode(vec3(200, 0, 0));
  const nSiding = map.addNode(vec3(200, 20, 0));

  const tRoot = map.addTrack(nRoot.id, nSwitch.id);
  const tMain = map.addTrack(nSwitch.id, nMain.id);
  const tSiding = map.addTrack(nSwitch.id, nSiding.id);

  map.connectTracksAtNode(nSwitch.id, tRoot.id, tMain.id);
  map.connectTracksAtNode(nSwitch.id, tRoot.id, tSiding.id);

  const physical = PhysicalLayer.buildFrom(map);
  const topology = TopologyGraph.buildFrom(map, physical);
  return { map, physical, topology, tRoot, tMain, tSiding };
}

describe("Week 2: wagon-centric consist & constant-speed consumer", () => {
  it("GATEKEEPER: logical reversal moves zero wagons and preserves physical heading even when straddling a turnout", () => {
    const { physical, topology, tRoot, tSiding } = buildTurnoutWorld();
    const registry = new WagonRegistry();

    // Spawn 3 coupled wagons (20m each = 60m) on tRoot with mixed physical orientations
    const w1 = registry.spawnWagonOnTrack(physical, tRoot.id, 80, 1, {
      length: 20,
      isControlCar: true,
      priority: 1,
    });
    // w2 physically reversed (-1): front at 40, rear at 60 -> couples its rear to w1.rear (60)
    const w2 = registry.spawnWagonOnTrack(physical, tRoot.id, 40, -1, { length: 20 });
    const w3 = registry.spawnWagonOnTrack(physical, tRoot.id, 40, 1, {
      length: 20,
      isControlCar: true,
      priority: 5,
    });

    registry.couple({ wagonId: w1.id, end: "rear" }, { wagonId: w2.id, end: "rear" });
    registry.couple({ wagonId: w2.id, end: "front" }, { wagonId: w3.id, end: "front" });
    registry.setLeadingEndPreference([w1.id, w2.id, w3.id], { wagonId: w1.id, end: "front" });

    // Drive forward so w1 is on tSiding, w2 straddles nSwitch, w3 is on tRoot
    const initialConsist = deriveConsistForWagon(registry, w1.id);
    const route = planPointToPointRoute(
      physical,
      topology,
      initialConsist.headPoint,
      { trackId: tSiding.id, s: 30, direction: 1 },
    )!;
    const consumer = new RouteConsumer(w1.id, route, physical, 10);
    const events = consumer.step(10, 10, registry, physical);
    expect(consumer.status).toBe("arrived");
    expect(consumer.currentSpeed).toBe(0);
    expect(events.some((e) => e.kind === "ARRIVED")).toBe(true);

    // Confirm w2 actually straddles the turnout (spans 2 PhysicalTracks)
    expect(w2.physicalSpan.length).toBe(2);

    // Capture physical 3D poses BEFORE reversal
    const before = buildWagonSnapshots(registry, physical);
    const beforeConsist = deriveConsistForWagon(registry, w1.id);

    // Reverse consist!
    const afterConsist = reverseConsist(registry, w1.id);
    const after = buildWagonSnapshots(registry, physical);

    // Logical order and orientations flipped
    expect(afterConsist.members.map((m) => m.wagon.id)).toEqual([w3.id, w2.id, w1.id]);
    expect(afterConsist.leadingEnd).toEqual(beforeConsist.trailingEnd);
    expect(afterConsist.trailingEnd).toEqual(beforeConsist.leadingEnd);

    // GATEKEEPER ASSERTION: 0.000000m displacement & 0.000000 heading change for EVERY wagon
    for (const snapBefore of before) {
      const snapAfter = after.find((s) => s.id === snapBefore.id)!;
      expect(distance(snapBefore.position, snapAfter.position)).toBeLessThan(1e-9);
      expect(distance(snapBefore.heading, snapAfter.heading)).toBeLessThan(1e-9);
    }
  });

  it("consumes a route with dead-end reversal and arrives cleanly without body-length overshoot", () => {
    const { physical, topology, tMain, tSiding } = buildTurnoutWorld();
    const registry = new WagonRegistry();

    // 2 wagons (20m each = 40m <= 100m dead-end tRoot) on tMain facing toward nSwitch (-1)
    const w1 = registry.spawnWagonOnTrack(physical, tMain.id, 40, -1, {
      length: 20,
      isControlCar: true,
    });
    const w2 = registry.spawnWagonOnTrack(physical, tMain.id, 60, -1, { length: 20 });
    registry.couple({ wagonId: w1.id, end: "rear" }, { wagonId: w2.id, end: "front" });
    registry.setLeadingEndPreference([w1.id, w2.id], { wagonId: w1.id, end: "front" });

    const startConsist = deriveConsistForWagon(registry, w1.id);
    const route = planPointToPointRoute(
      physical,
      topology,
      startConsist.headPoint,
      { trackId: tSiding.id, s: 50, direction: 1 },
      { allowReversal: true },
    )!;
    expect(route.reversalCount).toBe(1);

    const consumer = new RouteConsumer(w1.id, route, physical, 20);
    const allEvents = [];
    for (let t = 1; t <= 30 && consumer.status === "moving"; t++) {
      allEvents.push(...consumer.step(1, t, registry, physical));
    }

    expect(consumer.status).toBe("arrived");
    expect(allEvents.some((e) => e.kind === "REVERSED")).toBe(true);
    expect(allEvents.some((e) => e.kind === "ARRIVED")).toBe(true);

    // After reversing at dead-end, w2 became the leading wagon and should stop at tSiding s=50
    const finalConsist = deriveConsistForWagon(registry, w1.id);
    expect(finalConsist.members[0]!.wagon.id).toBe(w2.id);
    expect(finalConsist.headPoint.trackId).toBe(tSiding.id);
    expect(finalConsist.headPoint.s).toBeCloseTo(50, 5);
    expect(finalConsist.headPoint.direction).toBe(1);
    expect(trailLength(finalConsist.trail)).toBeCloseTo(40, 5);
  });

  it("emits a non-fatal REVERSAL_ERROR when consist exceeds dead-end edge length", () => {
    // 120m consist (3x40m) on a 150m main track feeding a 100m dead-end
    const map2 = new WorldMap();
    const nDead = map2.addNode(vec3(0, 0, 0));
    const nSw = map2.addNode(vec3(100, 0, 0));
    const nM = map2.addNode(vec3(250, 0, 0));
    const nS = map2.addNode(vec3(250, 20, 0));
    const tDead = map2.addTrack(nDead.id, nSw.id); // 100m
    const tM = map2.addTrack(nSw.id, nM.id); // 150m
    const tS = map2.addTrack(nSw.id, nS.id);
    map2.connectTracksAtNode(nSw.id, tDead.id, tM.id);
    map2.connectTracksAtNode(nSw.id, tDead.id, tS.id);

    const phys2 = PhysicalLayer.buildFrom(map2);
    const topo2 = TopologyGraph.buildFrom(map2, phys2);
    const reg2 = new WagonRegistry();

    const a = reg2.spawnWagonOnTrack(phys2, tM.id, 10, -1, { length: 40, isControlCar: true });
    const b = reg2.spawnWagonOnTrack(phys2, tM.id, 50, -1, { length: 40 });
    const c = reg2.spawnWagonOnTrack(phys2, tM.id, 90, -1, { length: 40 });
    reg2.couple({ wagonId: a.id, end: "rear" }, { wagonId: b.id, end: "front" });
    reg2.couple({ wagonId: b.id, end: "rear" }, { wagonId: c.id, end: "front" });
    reg2.setLeadingEndPreference([a.id, b.id, c.id], { wagonId: a.id, end: "front" });

    const route = planPointToPointRoute(
      phys2,
      topo2,
      deriveConsistForWagon(reg2, a.id).headPoint,
      { trackId: tS.id, s: 50, direction: 1 },
      { allowReversal: true },
    )!;
    const consumer = new RouteConsumer(a.id, route, phys2, 25);
    const events = [];
    for (let t = 1; t <= 20 && consumer.status === "moving"; t++) {
      events.push(...consumer.step(1, t, reg2, phys2));
    }

    expect(consumer.status).toBe("blocked");
    expect(consumer.currentSpeed).toBe(0);
    expect(events.some((e) => e.kind === "REVERSAL_ERROR")).toBe(true);
    // Wagon state remains completely intact
    expect(trailLength(a.physicalSpan)).toBeCloseTo(40, 5);
    expect(trailLength(b.physicalSpan)).toBeCloseTo(40, 5);
    expect(trailLength(c.physicalSpan)).toBeCloseTo(40, 5);
  });

  it("handles head-to-head coupling, decoupling, and deterministic control winner selection with zero displacement", () => {
    const { physical, tRoot } = buildTurnoutWorld();
    const registry = new WagonRegistry();

    // w1: [20, 40] facing +1 (front at 40)
    // w2: [60, 40] facing -1 (front at 40) -> touching w1 front-to-front!
    const w1 = registry.spawnWagonOnTrack(physical, tRoot.id, 40, 1, {
      length: 20,
      isControlCar: true,
      priority: 2,
    });
    const w2 = registry.spawnWagonOnTrack(physical, tRoot.id, 40, -1, {
      length: 20,
      isControlCar: true,
      priority: 2,
    });

    const before = buildWagonSnapshots(registry, physical);
    registry.couple({ wagonId: w1.id, end: "front" }, { wagonId: w2.id, end: "front" });

    const merged = deriveConsistForWagon(registry, w1.id);
    expect(merged.members.length).toBe(2);
    expect(merged.totalLength).toBeCloseTo(40, 6);
    // Tie-break on equal priority -> smaller wagonId wins
    expect(merged.controlWinner?.id).toBe(w1.id);

    const afterCouple = buildWagonSnapshots(registry, physical);
    for (const snap of before) {
      const cur = afterCouple.find((s) => s.id === snap.id)!;
      expect(distance(snap.position, cur.position)).toBeLessThan(1e-9);
      expect(distance(snap.heading, cur.heading)).toBeLessThan(1e-9);
    }

    // Decouple -> back to 2 independent consists with zero displacement
    expect(registry.decouple(w1.id, w2.id)).toBe(true);
    expect(deriveAllConsists(registry).length).toBe(2);
    const afterDecouple = buildWagonSnapshots(registry, physical);
    for (const snap of before) {
      const cur = afterDecouple.find((s) => s.id === snap.id)!;
      expect(distance(snap.position, cur.position)).toBeLessThan(1e-9);
      expect(distance(snap.heading, cur.heading)).toBeLessThan(1e-9);
    }
  });
});
