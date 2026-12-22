import { composeOverlays, createDefaultLogicalOverlay, type LogicalOverlay } from "../routing/logical.js";
import { planPointToPointRoute, type RoutePlan, type TrackPoint } from "../routing/pathfinder.js";
import type { PhysicalLayer } from "../track/physical.js";
import type { TopologyGraph } from "../track/topology.js";
import type { CouplerPort } from "../wagon/registry.js";
import type { RouteTicket } from "./plan.js";

export type SolveResult =
  | { readonly ok: true; readonly route: RoutePlan; readonly couplePort?: CouplerPort }
  | { readonly ok: false; readonly errorKind: "ROUTE_ERROR" | "COUPLE_ERROR"; readonly reason: string };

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
    extraOverlay?: LogicalOverlay,
  ): SolveResult;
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
    extraOverlay?: LogicalOverlay,
  ): SolveResult {
    const effectiveOverlay = extraOverlay
      ? composeOverlays(this.overlay, extraOverlay)
      : this.overlay;

    if (ticket.goal.kind === "couple-candidates") {
      // Rule 1 & 2: COUPLE forbids reversal and must reach ONE AND ONLY ONE exposed end.
      const reachable: Array<{ port: CouplerPort; route: RoutePlan }> = [];
      for (const candidate of ticket.goal.candidates) {
        const route = planPointToPointRoute(
          physical,
          topology,
          ticket.start,
          candidate.approachPoint,
          { allowReversal: false },
          effectiveOverlay,
        );
        if (route) {
          reachable.push({ port: candidate.port, route });
        }
      }

      if (reachable.length === 0) {
        return {
          ok: false,
          errorKind: "COUPLE_ERROR",
          reason: `COUPLE failed: neither exposed end of target wagon ${ticket.goal.targetWagonId} is reachable without reversal`,
        };
      }
      if (reachable.length > 1) {
        return {
          ok: false,
          errorKind: "COUPLE_ERROR",
          reason: `COUPLE ambiguous: both exposed ends of target wagon ${ticket.goal.targetWagonId} are reachable without reversal`,
        };
      }
      return {
        ok: true,
        route: reachable[0]!.route,
        couplePort: reachable[0]!.port,
      };
    }

    const goalPoint = resolveNodeGoalPoint(ticket.goal.nodeId, physical, topology);
    if (!goalPoint) {
      return {
        ok: false,
        errorKind: "ROUTE_ERROR",
        reason: `Target topology node ${ticket.goal.nodeId} does not exist`,
      };
    }
    const route = planPointToPointRoute(
      physical,
      topology,
      ticket.start,
      goalPoint,
      { allowReversal: ticket.allowReversal },
      effectiveOverlay,
    );
    if (!route) {
      return {
        ok: false,
        errorKind: "ROUTE_ERROR",
        reason: `No topological route for ticket ${ticket.id} (consist ${ticket.consistKey})`,
      };
    }
    return { ok: true, route };
  }
}

function resolveNodeGoalPoint(
  nodeId: number,
  physical: PhysicalLayer,
  topology: TopologyGraph,
): TrackPoint | null {
  const node = topology.getNode(nodeId as never);
  if (!node) return null;
  const track = physical.getTrack(node.trackId);
  if (!track) return null;
  const s =
    node.role === "entry"
      ? node.direction === 1
        ? 0
        : track.length
      : node.direction === 1
        ? track.length
        : 0;
  return { trackId: node.trackId, s, direction: node.direction };
}
