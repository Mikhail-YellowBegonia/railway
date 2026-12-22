import { SimulationEngine } from "../engine.js";
import { vec3 } from "../math.js";
import { WorldMap } from "../track/map.js";
import type { TrackId, WagonId } from "../types.js";
import { WagonRegistry } from "../wagon/registry.js";

export interface RunAroundDemoHandle {
  readonly engine: SimulationEngine;
  readonly locoId: WagonId;
  readonly freightAId: WagonId;
  readonly freightBId: WagonId;
  readonly tracks: {
    readonly westHeadshunt: TrackId;
    readonly platform: TrackId;
    readonly runAroundLoop: TrackId;
    readonly eastMainline: TrackId;
  };
}

/**
 * 3D Run-Around Shunting Demo:
 *   [West Headshunt 80m] --SwW--+--[Platform 120m]--------+--SwE--[3D Elevated Mainline 180m]
 *                               +--[Run-Around Loop 135m]-+
 *
 * Autonomous cyclic plan (zero manual control):
 *   1. Pull freight cars into Platform
 *   2. Decouple locomotive (keepLeading: 1)
 *   3. Pull into West Headshunt -> reverse -> run around via Loop to East Mainline
 *   4. Reverse on East Mainline -> couple onto opposite end (freightB.rear)
 *   5. Pull coupled consist up the 3D elevated East Mainline -> repeat!
 */
export function createRunAroundDemo(): RunAroundDemoHandle {
  const map = new WorldMap();

  const nWestEnd = map.addNode(vec3(-80, 0, 0));
  const nSwW = map.addNode(vec3(0, 0, 0));
  const nSwE = map.addNode(vec3(120, 0, 0));
  const nEastEnd = map.addNode(vec3(300, 0, 0));

  const tWestHeadshunt = map.addTrack(nWestEnd.id, nSwW.id); // 80m
  const tPlatform = map.addTrack(nSwW.id, nSwE.id); // 120m
  const tLoop = map.addTrack(nSwW.id, nSwE.id, {
    kind: "polyline",
    interiorPoints: [vec3(25, 35, 0), vec3(95, 35, 0)],
  });
  // 3D elevated mainline climbing to z=12m over a bridge and back down
  const tEastMainline = map.addTrack(nSwE.id, nEastEnd.id, {
    kind: "polyline",
    interiorPoints: [vec3(180, 0, 12), vec3(240, 0, 12)],
  });

  // Explicit turnout connections
  map.connectTracksAtNode(nSwW.id, tWestHeadshunt.id, tPlatform.id);
  map.connectTracksAtNode(nSwW.id, tWestHeadshunt.id, tLoop.id);
  map.connectTracksAtNode(nSwE.id, tEastMainline.id, tPlatform.id);
  map.connectTracksAtNode(nSwE.id, tEastMainline.id, tLoop.id);

  const registry = new WagonRegistry();
  const engine = new SimulationEngine({ map, registry, defaultSpeed: 20 });
  const physical = engine.getPhysical();
  const topology = engine.getTopology();

  // Spawn Loco (20m) + FreightA (20m) + FreightB (20m) on East Mainline heading West (-1)
  const loco = registry.spawnWagonOnTrack(physical, tEastMainline.id, 60, -1, {
    length: 20,
    isControlCar: true,
    priority: 10,
  });
  const freightA = registry.spawnWagonOnTrack(physical, tEastMainline.id, 80, -1, { length: 20 });
  const freightB = registry.spawnWagonOnTrack(physical, tEastMainline.id, 100, -1, { length: 20 });

  registry.couple({ wagonId: loco.id, end: "rear" }, { wagonId: freightA.id, end: "front" });
  registry.couple({ wagonId: freightA.id, end: "rear" }, { wagonId: freightB.id, end: "front" });
  registry.setLeadingEndPreference([loco.id, freightA.id, freightB.id], {
    wagonId: loco.id,
    end: "front",
  });

  // Directed Topology Node targets (identity NounResolver)
  const platformWestExit = topology.getExitNode(tPlatform.id, -1)!;
  const westHeadshuntEnd = topology.getExitNode(tWestHeadshunt.id, -1)!;
  const loopEastExit = topology.getExitNode(tLoop.id, 1)!;
  const eastMainlineEnd = topology.getExitNode(tEastMainline.id, 1)!;

  engine.dispatch({
    type: "ASSIGN_PLAN",
    wagonId: loco.id,
    plan: [
      { verb: "GOTO", target: platformWestExit },
      { verb: "DECOUPLE", keepLeading: 1 },
      { verb: "GOTO", target: westHeadshuntEnd },
      { verb: "GOTO", target: loopEastExit },
      { verb: "COUPLE", target: { wagonId: freightB.id, end: "rear" } },
      { verb: "GOTO", target: eastMainlineEnd },
    ],
  });

  return {
    engine,
    locoId: loco.id,
    freightAId: freightA.id,
    freightBId: freightB.id,
    tracks: {
      westHeadshunt: tWestHeadshunt.id,
      platform: tPlatform.id,
      runAroundLoop: tLoop.id,
      eastMainline: tEastMainline.id,
    },
  };
}
