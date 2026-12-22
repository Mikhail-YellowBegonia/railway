import type { TrackPoint } from "../routing/pathfinder.js";
import type { Direction, PlanOrder, TicketId, TopoNodeId, WagonId } from "../types.js";
import { deriveConsistForWagon, type ConsistView } from "../wagon/consist.js";
import type { CouplerPort, Wagon, WagonRegistry } from "../wagon/registry.js";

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

export interface CoupleCandidate {
  readonly port: CouplerPort;
  readonly approachPoint: TrackPoint;
}

export type TicketGoal =
  | { readonly kind: "topo-node"; readonly nodeId: TopoNodeId }
  | {
      readonly kind: "couple-candidates";
      readonly targetWagonId: WagonId;
      readonly candidates: readonly CoupleCandidate[];
    };

export interface RouteTicket {
  readonly id: TicketId;
  readonly consistKey: string;
  readonly anchorWagonId: WagonId;
  readonly controlWagonId: WagonId;
  readonly start: TrackPoint;
  readonly goal: TicketGoal;
  readonly allowReversal: boolean;
  readonly topologyRevision: number;
}

export type PlanStepIntent =
  | { readonly kind: "idle" }
  | { readonly kind: "conflict"; readonly reason: string }
  | { readonly kind: "reverse" }
  | { readonly kind: "sleep" }
  | { readonly kind: "awake"; readonly target: WagonId | "detached" }
  | { readonly kind: "decouple"; readonly offset: number }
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
  if (consist.hasAwakeConflict) {
    const ids = consist.awakeControlCars.map((w) => w.id).join(", ");
    return {
      kind: "conflict",
      reason: `Consist ${consist.key} has multiple awake control cars: [${ids}]`,
    };
  }

  const active = consist.activeControlCar;
  if (!active || active.plan.length === 0) {
    return { kind: "idle" };
  }

  const order = currentOrder(active);
  if (!order) {
    return { kind: "idle" };
  }

  switch (order.verb) {
    case "SLEEP":
      return { kind: "sleep" };

    case "AWAKE":
      return { kind: "awake", target: order.target ?? "detached" };

    case "REVERSE":
      return { kind: "reverse" };

    case "DECOUPLE":
      return { kind: "decouple", offset: order.offset };

    case "GOTO": {
      const resolvedNodeId = resolver.resolveGotoTarget(order.target);
      return {
        kind: "ticket",
        ticket: {
          id: nextTicketId(),
          consistKey: consist.key,
          anchorWagonId: consist.members[0]!.wagon.id,
          controlWagonId: active.id,
          start: consist.headPoint,
          goal: { kind: "topo-node", nodeId: resolvedNodeId },
          allowReversal: true,
          topologyRevision,
        },
      };
    }

    case "COUPLE": {
      const targetWagonId = order.target;
      if (consist.members.some((m) => m.wagon.id === targetWagonId)) {
        return {
          kind: "error",
          reason: `Target wagon ${targetWagonId} is already in consist ${consist.key}`,
        };
      }
      if (!registry.getWagon(targetWagonId)) {
        return { kind: "error", reason: `Target wagon ${targetWagonId} does not exist` };
      }

      const targetConsist = deriveConsistForWagon(registry, targetWagonId);
      const exposedPorts: readonly CouplerPort[] = [
        targetConsist.leadingEnd,
        targetConsist.trailingEnd,
      ];
      const candidates: CoupleCandidate[] = exposedPorts.map((port) => {
        const pt = registry.getWagonCouplerPoint(port.wagonId, port.end);
        const approachDir: Direction = pt.outwardDir === 1 ? -1 : 1;
        return {
          port,
          approachPoint: { trackId: pt.trackId, s: pt.s, direction: approachDir },
        };
      });

      return {
        kind: "ticket",
        ticket: {
          id: nextTicketId(),
          consistKey: consist.key,
          anchorWagonId: consist.members[0]!.wagon.id,
          controlWagonId: active.id,
          start: consist.headPoint,
          goal: { kind: "couple-candidates", targetWagonId, candidates },
          // Rule 1: COUPLE forbids mid-route reversal.
          allowReversal: false,
          topologyRevision,
        },
      };
    }
  }
}
