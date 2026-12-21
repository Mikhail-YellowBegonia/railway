import type { TopoEdge } from "../track/topology.js";

export interface RoutingContext {
  readonly allowReversal?: boolean;
}

export interface LogicalOverlay {
  isEdgePassable(edge: TopoEdge, ctx: RoutingContext): boolean;
  extraCost(edge: TopoEdge, ctx: RoutingContext): number;
}

export function createDefaultLogicalOverlay(): LogicalOverlay {
  return {
    isEdgePassable(edge, ctx) {
      if (edge.kind === "reversal" && ctx.allowReversal === false) {
        return false;
      }
      return true;
    },
    extraCost(_edge, _ctx) {
      return 0;
    },
  };
}

export function composeOverlays(...overlays: readonly LogicalOverlay[]): LogicalOverlay {
  return {
    isEdgePassable(edge, ctx) {
      for (const overlay of overlays) {
        if (!overlay.isEdgePassable(edge, ctx)) {
          return false;
        }
      }
      return true;
    },
    extraCost(edge, ctx) {
      let total = 0;
      for (const overlay of overlays) {
        total += overlay.extraCost(edge, ctx);
      }
      return total;
    },
  };
}
