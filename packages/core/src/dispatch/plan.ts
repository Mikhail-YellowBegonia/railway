import type { TrackPoint } from "../routing/pathfinder.js";
import type { Direction, PlanOrder, TicketId, TopoNodeId, WagonId } from "../types.js";
import type { ConsistView } from "../wagon/consist.js";
import type { CouplerEnd, Wagon, WagonRegistry } from "../wagon/registry.js";

/**
 * Runtime Noun -> directed Topology target resolver.
 * Currently an identity stub (TopoNodeId -> TopoNodeId); future station/yard resolution plugs in here.
 */
export interface NounResolver {
  resolveGotoTarget(noun: TopoNodeId): TopoNodeId;
}

export const identityNounResolver: NounResolver = {
  resolveGotoTarget: (noun) => noun,
};

export type TicketGoal =
  | { readonly kind: "topo-node"; readonly nodeId: TopoNodeId }
  | { readonly kind: "track-point"; readonly point: TrackPoint };

export interface RouteTicket {
  readonly id: TicketId;
  readonly consistKey: string;
  readonly anchorWagonId: WagonId;
  readonly controlWagonId: WagonId;
  readonly start: TrackPoint;
  readonly goal: TicketGoal;
  readonly allowReversal: boolean;
  readonly topologyRevision: number;
  readonly coupleTarget?: { readonly wagonId: WagonId; readonly end: CouplerEnd };
}

export type PlanStepIntent =
  | { readonly kind: "idle" }
  | { readonly kind: "wait-couple" }
  | { readonly kind: "reverse" }
  | { readonly kind: "decouple"; readonly keepLeading: number }
  | { readonly kind: "ticket"; readonly ticket: RouteTicket }
  | { readonly kind: "error"; readonly reason: string };

export function currentOrder(wagon: Wagon): PlanOrder | undefined {
  if (wagon.plan.length === 0) return undefined;
  return wagon.plan[wagon.planCursor % wagon.plan.length];
}

export function advancePlanCursor(wagon: Wagon): void {
  if (wagon.plan.length === 0) return;
  wagon.planCursor = (wagon.planCursor + 1) % wagon.plan.length;
}

/**
 * Step 1 of the dispatch pipeline: Plan -> RouteTicket (or immediate non-movement intent).
 */
export function buildPlanStepIntent(
  consist: ConsistView,
  registry: WagonRegistry,
  topologyRevision: number,
  nextTicketId: () => TicketId,
  resolver: NounResolver = identityNounResolver,
): PlanStepIntent {
  const winner = consist.controlWinner;
  if (!winner || winner.plan.length === 0) {
    return { kind: "idle" };
  }

  const order = currentOrder(winner);
  if (!order) {
    return { kind: "idle" };
  }

  switch (order.verb) {
    case "WAIT_COUPLE":
      return { kind: "wait-couple" };

    case "REVERSE":
      return { kind: "reverse" };

    case "DECOUPLE":
      return { kind: "decouple", keepLeading: order.keepLeading };

    case "GOTO": {
      const resolvedNodeId = resolver.resolveGotoTarget(order.target);
      return {
        kind: "ticket",
        ticket: {
          id: nextTicketId(),
          consistKey: consist.key,
          anchorWagonId: consist.members[0]!.wagon.id,
          controlWagonId: winner.id,
          start: consist.headPoint,
          goal: { kind: "topo-node", nodeId: resolvedNodeId },
          allowReversal: true,
          topologyRevision,
        },
      };
    }

    case "COUPLE": {
      const { wagonId: targetWagonId, end: targetEnd } = order.target;
      if (consist.members.some((m) => m.wagon.id === targetWagonId)) {
        return { kind: "error", reason: `Target wagon ${targetWagonId} is already in consist ${consist.key}` };
      }
      if (!registry.getWagon(targetWagonId)) {
        return { kind: "error", reason: `Target wagon ${targetWagonId} does not exist` };
      }
      if (registry.getLinkAt(targetWagonId, targetEnd)) {
        return { kind: "error", reason: `Target coupler (${targetWagonId}, ${targetEnd}) is already occupied` };
      }

      const targetPoint = registry.getWagonCouplerPoint(targetWagonId, targetEnd);
      const approachDir: Direction = targetPoint.outwardDir === 1 ? -1 : 1;

      return {
        kind: "ticket",
        ticket: {
          id: nextTicketId(),
          consistKey: consist.key,
          anchorWagonId: consist.members[0]!.wagon.id,
          controlWagonId: winner.id,
          start: consist.headPoint,
          goal: {
            kind: "track-point",
            point: {
              trackId: targetPoint.trackId,
              s: targetPoint.s,
              direction: approachDir,
            },
          },
          allowReversal: true,
          topologyRevision,
          coupleTarget: { wagonId: targetWagonId, end: targetEnd },
        },
      };
    }
  }
}
