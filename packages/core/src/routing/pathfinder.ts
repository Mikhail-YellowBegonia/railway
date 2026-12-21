import type { PhysicalLayer } from "../track/physical.js";
import type { TopoEdge, TopologyGraph } from "../track/topology.js";
import type { Direction, TopoNodeId, TrackId } from "../types.js";
import { createDefaultLogicalOverlay, type LogicalOverlay, type RoutingContext } from "./logical.js";

export interface TrackPoint {
  readonly trackId: TrackId;
  /** Arc length along the PhysicalTrack from nodeA -> nodeB, in [0, track.length]. */
  readonly s: number;
  readonly direction: Direction;
}

export interface IntraEdgeSegment {
  readonly trackId: TrackId;
  readonly direction: Direction;
  readonly startS: number;
  readonly endS: number;
  readonly length: number;
}

export interface NodePathResult {
  readonly edges: readonly TopoEdge[];
  readonly totalCost: number;
  readonly totalDistance: number;
  readonly reversalCount: number;
}

/**
 * Three-segment point-to-point route bridging mid-edge points (train heads, dangling couplers)
 * to pure Node -> Node graph search without ever mutating or splitting the Topology graph.
 */
export type RoutePlan =
  | {
      readonly kind: "same-track";
      readonly segment: IntraEdgeSegment;
      readonly totalDistance: number;
      readonly totalCost: number;
      readonly reversalCount: 0;
    }
  | {
      readonly kind: "bridged";
      readonly headExit: IntraEdgeSegment;
      readonly graphEdges: readonly TopoEdge[];
      readonly tailApproach: IntraEdgeSegment;
      readonly totalDistance: number;
      readonly totalCost: number;
      readonly reversalCount: number;
    };

/**
 * Pure textbook Node -> Node Dijkstra over the directed TopologyGraph + LogicalOverlay.
 * Has zero knowledge of turnouts, tangents, offsets, or mid-edge couplers.
 */
export function findNodePath(
  topology: TopologyGraph,
  startNodeId: TopoNodeId,
  goalNodeId: TopoNodeId,
  ctx: RoutingContext = {},
  overlay: LogicalOverlay = createDefaultLogicalOverlay(),
): NodePathResult | null {
  if (!topology.getNode(startNodeId) || !topology.getNode(goalNodeId)) {
    return null;
  }
  if (startNodeId === goalNodeId) {
    return { edges: [], totalCost: 0, totalDistance: 0, reversalCount: 0 };
  }

  const dist = new Map<TopoNodeId, number>();
  const prevEdge = new Map<TopoNodeId, TopoEdge>();
  const heap: Array<{ nodeId: TopoNodeId; cost: number }> = [];

  dist.set(startNodeId, 0);
  heapPush(heap, { nodeId: startNodeId, cost: 0 });

  while (heap.length > 0) {
    const current = heapPop(heap)!;
    const bestKnown = dist.get(current.nodeId);
    if (bestKnown === undefined || current.cost > bestKnown) {
      continue;
    }
    if (current.nodeId === goalNodeId) {
      break;
    }

    for (const edge of topology.getOutgoingEdges(current.nodeId)) {
      if (!overlay.isEdgePassable(edge, ctx)) {
        continue;
      }
      const nextCost = current.cost + edge.baseCost + overlay.extraCost(edge, ctx);
      const prevBest = dist.get(edge.to);
      if (prevBest === undefined || nextCost < prevBest) {
        dist.set(edge.to, nextCost);
        prevEdge.set(edge.to, edge);
        heapPush(heap, { nodeId: edge.to, cost: nextCost });
      }
    }
  }

  const finalCost = dist.get(goalNodeId);
  if (finalCost === undefined) {
    return null;
  }

  const edges: TopoEdge[] = [];
  let cursor: TopoNodeId = goalNodeId;
  while (cursor !== startNodeId) {
    const edge = prevEdge.get(cursor);
    if (!edge) {
      return null;
    }
    edges.push(edge);
    cursor = edge.from;
  }
  edges.reverse();

  let totalDistance = 0;
  let reversalCount = 0;
  for (const edge of edges) {
    totalDistance += edge.length;
    if (edge.kind === "reversal") {
      reversalCount++;
    }
  }

  return { edges, totalCost: finalCost, totalDistance, reversalCount };
}

/**
 * Bridge arbitrary mid-edge start/goal points to pure Node -> Node graph routing.
 */
export function planPointToPointRoute(
  physical: PhysicalLayer,
  topology: TopologyGraph,
  start: TrackPoint,
  goal: TrackPoint,
  ctx: RoutingContext = {},
  overlay: LogicalOverlay = createDefaultLogicalOverlay(),
): RoutePlan | null {
  const startTrack = physical.getTrack(start.trackId);
  const goalTrack = physical.getTrack(goal.trackId);
  if (!startTrack || !goalTrack) {
    return null;
  }

  const startS = clamp(start.s, 0, startTrack.length);
  const goalS = clamp(goal.s, 0, goalTrack.length);

  // Fast path: same directed track and goal is at or ahead of start.
  if (start.trackId === goal.trackId && start.direction === goal.direction) {
    const isAhead =
      start.direction === 1 ? startS <= goalS + 1e-9 : startS >= goalS - 1e-9;
    if (isAhead) {
      const length = Math.abs(goalS - startS);
      return {
        kind: "same-track",
        segment: {
          trackId: start.trackId,
          direction: start.direction,
          startS,
          endS: goalS,
          length,
        },
        totalDistance: length,
        totalCost: length,
        reversalCount: 0,
      };
    }
  }

  // Standard 3-segment bridge: [headExit] + [pure Node->Node graph path] + [tailApproach]
  const exitNodeId = topology.getExitNode(start.trackId, start.direction);
  const entryNodeId = topology.getEntryNode(goal.trackId, goal.direction);
  if (exitNodeId === undefined || entryNodeId === undefined) {
    return null;
  }

  const graphPath = findNodePath(topology, exitNodeId, entryNodeId, ctx, overlay);
  if (!graphPath) {
    return null;
  }

  const headExitEndS = start.direction === 1 ? startTrack.length : 0;
  const headExit: IntraEdgeSegment = {
    trackId: start.trackId,
    direction: start.direction,
    startS,
    endS: headExitEndS,
    length: Math.abs(headExitEndS - startS),
  };

  const tailApproachStartS = goal.direction === 1 ? 0 : goalTrack.length;
  const tailApproach: IntraEdgeSegment = {
    trackId: goal.trackId,
    direction: goal.direction,
    startS: tailApproachStartS,
    endS: goalS,
    length: Math.abs(goalS - tailApproachStartS),
  };

  const totalDistance = headExit.length + graphPath.totalDistance + tailApproach.length;
  const totalCost = headExit.length + graphPath.totalCost + tailApproach.length;

  return {
    kind: "bridged",
    headExit,
    graphEdges: graphPath.edges,
    tailApproach,
    totalDistance,
    totalCost,
    reversalCount: graphPath.reversalCount,
  };
}

function clamp(v: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, v));
}

function heapPush(
  heap: Array<{ nodeId: TopoNodeId; cost: number }>,
  item: { nodeId: TopoNodeId; cost: number },
): void {
  heap.push(item);
  let i = heap.length - 1;
  while (i > 0) {
    const parent = (i - 1) >> 1;
    if (heap[parent]!.cost <= heap[i]!.cost) break;
    const tmp = heap[parent]!;
    heap[parent] = heap[i]!;
    heap[i] = tmp;
    i = parent;
  }
}

function heapPop(
  heap: Array<{ nodeId: TopoNodeId; cost: number }>,
): { nodeId: TopoNodeId; cost: number } | undefined {
  if (heap.length === 0) return undefined;
  const top = heap[0]!;
  const last = heap.pop()!;
  if (heap.length > 0) {
    heap[0] = last;
    let i = 0;
    const n = heap.length;
    while (true) {
      let smallest = i;
      const left = 2 * i + 1;
      const right = 2 * i + 2;
      if (left < n && heap[left]!.cost < heap[smallest]!.cost) smallest = left;
      if (right < n && heap[right]!.cost < heap[smallest]!.cost) smallest = right;
      if (smallest === i) break;
      const tmp = heap[i]!;
      heap[i] = heap[smallest]!;
      heap[smallest] = tmp;
      i = smallest;
    }
  }
  return top;
}
