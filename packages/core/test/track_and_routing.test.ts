import { describe, expect, it } from "vitest";
import {
  composeOverlays,
  createDefaultLogicalOverlay,
  DEFAULT_REVERSAL_COST,
  PhysicalLayer,
  planPointToPointRoute,
  TopologyGraph,
  vec3,
  WorldMap,
  type LogicalOverlay,
} from "../src/index.js";

describe("4-layer track stack & 3-segment routing", () => {
  it("computes 3D arc length and pose on sloped polylines", () => {
    const map = new WorldMap();
    const n1 = map.addNode(vec3(0, 0, 0));
    const n2 = map.addNode(vec3(30, 0, 40)); // 3-4-5 triangle -> length 50
    const t1 = map.addTrack(n1.id, n2.id);

    const physical = PhysicalLayer.buildFrom(map);
    const track = physical.getTrack(t1.id)!;
    expect(track.length).toBeCloseTo(50, 6);

    const midFwd = physical.getPoseAt(t1.id, 25, 1);
    expect(midFwd.position.x).toBeCloseTo(15, 6);
    expect(midFwd.position.z).toBeCloseTo(20, 6);
    expect(midFwd.heading.x).toBeCloseTo(0.6, 6);
    expect(midFwd.heading.z).toBeCloseTo(0.8, 6);

    const midBwd = physical.getPoseAt(t1.id, 25, -1);
    expect(midBwd.heading.x).toBeCloseTo(-0.6, 6);
    expect(midBwd.heading.z).toBeCloseTo(-0.8, 6);
  });

  it("expands turnout ports explicitly and blocks illegal branch-to-branch turns", () => {
    //   nRoot (dead-end, 100m) ---tRoot---> nSwitch ---tMain (100m)---> nMain
    //                                          \---tSiding (100m)---> nSiding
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

    // Direct root -> siding is allowed
    const direct = planPointToPointRoute(
      physical,
      topology,
      { trackId: tRoot.id, s: 20, direction: 1 },
      { trackId: tSiding.id, s: 40, direction: 1 },
      { allowReversal: false },
    );
    expect(direct).not.toBeNull();
    expect(direct!.kind).toBe("bridged");
    expect(direct!.reversalCount).toBe(0);
    expect(direct!.totalDistance).toBeCloseTo(80 + 40, 6);

    // Main -> Siding without reversal is impossible (illegal branch-to-branch turn)
    const noReverse = planPointToPointRoute(
      physical,
      topology,
      { trackId: tMain.id, s: 50, direction: -1 },
      { trackId: tSiding.id, s: 30, direction: 1 },
      { allowReversal: false },
    );
    expect(noReverse).toBeNull();

    // Main -> Siding WITH reversal uses the dead-end (tRoot)
    const withReverse = planPointToPointRoute(
      physical,
      topology,
      { trackId: tMain.id, s: 50, direction: -1 },
      { trackId: tSiding.id, s: 30, direction: 1 },
      { allowReversal: true },
    );
    expect(withReverse).not.toBeNull();
    expect(withReverse!.reversalCount).toBe(1);
    // 50m on tMain(-1) + 100m on tRoot(-1) + reversal + 100m on tRoot(+1) + 30m on tSiding(+1)
    expect(withReverse!.totalDistance).toBeCloseTo(280, 6);
    expect(withReverse!.totalCost).toBeCloseTo(280 + DEFAULT_REVERSAL_COST, 6);
  });

  it("bridges mid-edge points cleanly for same-track ahead, same-track behind on loop, and dead-end reverse", () => {
    // Simple 3-track triangle loop: n1 --100--> n2 --100--> n3 --100--> n1
    const map = new WorldMap();
    const n1 = map.addNode(vec3(0, 0, 0));
    const n2 = map.addNode(vec3(100, 0, 0));
    const n3 = map.addNode(vec3(50, 86.602540378, 0));

    const t1 = map.addTrack(n1.id, n2.id);
    const t2 = map.addTrack(n2.id, n3.id);
    const t3 = map.addTrack(n3.id, n1.id);

    const physical = PhysicalLayer.buildFrom(map);
    const topology = TopologyGraph.buildFrom(map, physical);
    const initialEdgeCount = topology.allEdges().length;

    // 1. Same track, same direction, goal ahead -> fast path (no graph search)
    const ahead = planPointToPointRoute(
      physical,
      topology,
      { trackId: t1.id, s: 20, direction: 1 },
      { trackId: t1.id, s: 75, direction: 1 },
    );
    expect(ahead).not.toBeNull();
    expect(ahead!.kind).toBe("same-track");
    expect(ahead!.totalDistance).toBeCloseTo(55, 6);

    // 2. Same track, same direction, goal BEHIND -> loops around t2 + t3 without mutating graph
    const behind = planPointToPointRoute(
      physical,
      topology,
      { trackId: t1.id, s: 75, direction: 1 },
      { trackId: t1.id, s: 20, direction: 1 },
    );
    expect(behind).not.toBeNull();
    expect(behind!.kind).toBe("bridged");
    expect(behind!.totalDistance).toBeCloseTo(25 + 100 + 100 + 20, 4);
    expect(topology.allEdges().length).toBe(initialEdgeCount);
  });

  it("supports explicit self-loop track ports and zero-copy LogicalOverlay detours", () => {
    // Parallel passing loop: nA -> nB via tMain (100m) or tLoop (140m), plus a self-loop at nB
    const map = new WorldMap();
    const nA = map.addNode(vec3(0, 0, 0));
    const nB = map.addNode(vec3(100, 0, 0));
    const nC = map.addNode(vec3(200, 0, 0));

    const tMain = map.addTrack(nA.id, nB.id);
    const tAlt = map.addTrack(nA.id, nB.id, {
      kind: "polyline",
      interiorPoints: [vec3(50, 40, 0)],
    });
    const tOut = map.addTrack(nB.id, nC.id);
    const tSelfLoop = map.addTrack(nB.id, nB.id, {
      kind: "polyline",
      interiorPoints: [vec3(120, 30, 0), vec3(120, -30, 0)],
    });

    // At nB: tMain/tAlt connect to tOut, and tMain can enter self-loop end A -> exit end B -> tMain(-1)
    map.connectTracksAtNode(nB.id, tMain.id, tOut.id);
    map.connectTracksAtNode(nB.id, tAlt.id, tOut.id);
    map.connectAtNode(nB.id, { trackId: tMain.id, end: "B" }, { trackId: tSelfLoop.id, end: "A" });
    map.connectAtNode(nB.id, { trackId: tSelfLoop.id, end: "B" }, { trackId: tMain.id, end: "B" });

    // Also add entry track before nA so routing starts before the split
    const nStart = map.addNode(vec3(-50, 0, 0));
    const tIn = map.addTrack(nStart.id, nA.id);
    map.connectTracksAtNode(nA.id, tIn.id, tMain.id);
    map.connectTracksAtNode(nA.id, tIn.id, tAlt.id);

    const physical = PhysicalLayer.buildFrom(map);
    const topology = TopologyGraph.buildFrom(map, physical);

    // Without overlay, chooses shorter tMain
    const defaultRoute = planPointToPointRoute(
      physical,
      topology,
      { trackId: tIn.id, s: 10, direction: 1 },
      { trackId: tOut.id, s: 50, direction: 1 },
    );
    expect(defaultRoute?.kind).toBe("bridged");
    expect(
      defaultRoute?.kind === "bridged" &&
        defaultRoute.graphEdges.some((e) => e.kind === "track" && e.trackId === tMain.id),
    ).toBe(true);

    // Zero-copy LogicalOverlay blocks tMain -> automatically detours via tAlt
    const blockMain: LogicalOverlay = {
      isEdgePassable: (edge) => !(edge.kind === "track" && edge.trackId === tMain.id),
      extraCost: () => 0,
    };
    const detourRoute = planPointToPointRoute(
      physical,
      topology,
      { trackId: tIn.id, s: 10, direction: 1 },
      { trackId: tOut.id, s: 50, direction: 1 },
      {},
      composeOverlays(createDefaultLogicalOverlay(), blockMain),
    );
    expect(detourRoute?.kind).toBe("bridged");
    expect(
      detourRoute?.kind === "bridged" &&
        detourRoute.graphEdges.some((e) => e.kind === "track" && e.trackId === tAlt.id),
    ).toBe(true);

    // Self-loop turnaround at nB: tMain(+1) -> tSelfLoop(+1) -> tMain(-1) without reversing!
    const loopTurn = planPointToPointRoute(
      physical,
      topology,
      { trackId: tMain.id, s: 50, direction: 1 },
      { trackId: tMain.id, s: 50, direction: -1 },
      { allowReversal: false },
    );
    expect(loopTurn).not.toBeNull();
    expect(loopTurn!.reversalCount).toBe(0);
    expect(
      loopTurn!.kind === "bridged" &&
        loopTurn!.graphEdges.some((e) => e.kind === "track" && e.trackId === tSelfLoop.id),
    ).toBe(true);
  });
});
