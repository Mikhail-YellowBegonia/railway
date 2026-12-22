import { createDefaultLogicalOverlay, type LogicalOverlay } from "../routing/logical.js";
import { planPointToPointRoute, type RoutePlan, type TrackPoint } from "../routing/pathfinder.js";
import type { PhysicalLayer } from "../track/physical.js";
import type { TopologyGraph } from "../track/topology.js";
import type { RouteTicket } from "./plan.js";

/**
 * Step 2 of the dispatch pipeline: RouteTicket -> RoutePlan.
 * Currently pure topological routing (theoretical reachability === current reachability).
 * Future signalling / reservation constraints plug into this boundary without impacting Step 1 or Step 3.
 */
export interface RouteSolver {
  solve(
    ticket: RouteTicket,
    physical: PhysicalLayer,
    topology: TopologyGraph,
  ): RoutePlan | null;
}

export class TopologicalRouteSolver implements RouteSolver {
  private readonly overlay: LogicalOverlay;

  constructor(overlay: LogicalOverlay = createDefaultLogicalOverlay()) {
    this.overlay = overlay;
  }

  solve(
    ticket: RouteTicket,
    physical: PhysicalLayer,
    topology: TopologyGraph,
  ): RoutePlan | null {
    const goalPoint = resolveGoalPoint(ticket, physical, topology);
    if (!goalPoint) {
      return null;
    }
    return planPointToPointRoute(
      physical,
      topology,
      ticket.start,
      goalPoint,
      { allowReversal: ticket.allowReversal },
      this.overlay,
    );
  }
}

function resolveGoalPoint(
  ticket: RouteTicket,
  physical: PhysicalLayer,
  topology: TopologyGraph,
): TrackPoint | null {
  if (ticket.goal.kind === "track-point") {
    return ticket.goal.point;
  }
  const node = topology.getNode(ticket.goal.nodeId);
  if (!node) {
    return null;
  }
  const track = physical.getTrack(node.trackId);
  if (!track) {
    return null;
  }
  const s =
    node.role === "entry"
      ? node.direction === 1
        ? 0
        : track.length
      : node.direction === 1
        ? track.length
        : 0;

  return {
    trackId: node.trackId,
    s,
    direction: node.direction,
  };
}
