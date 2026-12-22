import type { Direction, TopoEdgeId, TopoNodeId, TopologyDebugSnapshot, TrackId, Vec3 } from "../types.js";
import type { MapNodeId, TrackEnd, TrackPort, WorldMap } from "./map.js";
import type { PhysicalLayer } from "./physical.js";

export const DEFAULT_REVERSAL_COST = 200;

export interface TopoNode {
  readonly id: TopoNodeId;
  readonly mapNodeId: MapNodeId;
  readonly trackId: TrackId;
  readonly direction: Direction;
  readonly role: "entry" | "exit";
}

export type TopoEdge =
  | {
      readonly id: TopoEdgeId;
      readonly kind: "track";
      readonly from: TopoNodeId;
      readonly to: TopoNodeId;
      readonly trackId: TrackId;
      readonly direction: Direction;
      readonly length: number;
      readonly baseCost: number;
    }
  | {
      readonly id: TopoEdgeId;
      readonly kind: "transition";
      readonly from: TopoNodeId;
      readonly to: TopoNodeId;
      readonly mapNodeId: MapNodeId;
      readonly length: 0;
      readonly baseCost: 0;
    }
  | {
      readonly id: TopoEdgeId;
      readonly kind: "reversal";
      readonly from: TopoNodeId;
      readonly to: TopoNodeId;
      readonly mapNodeId: MapNodeId;
      readonly trackId: TrackId;
      readonly fromDirection: Direction;
      readonly toDirection: Direction;
      readonly length: 0;
      readonly baseCost: number;
    };

/**
 * Layer 3: Persistent directed Topology graph with expanded junction nodes.
 *
 * Every PhysicalTrack T expands into two directed track edges:
 *   entry(T, +1) --[track +1]--> exit(T, +1)
 *   entry(T, -1) --[track -1]--> exit(T, -1)
 *
 * At each MapNode, turnouts/junctions expand into zero-length directed transition edges
 * connecting only explicitly allowed port pairs. Dead-end nodes with allowReversal=true
 * receive a directed reversal edge carrying static maxConsistLength.
 */
export class TopologyGraph {
  readonly revision: number;
  private readonly nodes = new Map<TopoNodeId, TopoNode>();
  private readonly edges = new Map<TopoEdgeId, TopoEdge>();
  private readonly outgoing = new Map<TopoNodeId, TopoEdge[]>();
  private readonly entryNodes = new Map<string, TopoNodeId>();
  private readonly exitNodes = new Map<string, TopoNodeId>();

  private constructor(
    revision: number,
    nodes: Map<TopoNodeId, TopoNode>,
    edges: Map<TopoEdgeId, TopoEdge>,
    outgoing: Map<TopoNodeId, TopoEdge[]>,
    entryNodes: Map<string, TopoNodeId>,
    exitNodes: Map<string, TopoNodeId>,
  ) {
    this.revision = revision;
    this.nodes = nodes;
    this.edges = edges;
    this.outgoing = outgoing;
    this.entryNodes = entryNodes;
    this.exitNodes = exitNodes;
  }

  static buildFrom(
    map: WorldMap,
    physical: PhysicalLayer,
    options?: { reversalCost?: number },
  ): TopologyGraph {
    const reversalCost = options?.reversalCost ?? DEFAULT_REVERSAL_COST;
    const nodes = new Map<TopoNodeId, TopoNode>();
    const edges = new Map<TopoEdgeId, TopoEdge>();
    const outgoing = new Map<TopoNodeId, TopoEdge[]>();
    const entryNodes = new Map<string, TopoNodeId>();
    const exitNodes = new Map<string, TopoNodeId>();

    let nextNodeId = 1;
    let nextEdgeId = 1;

    const addNode = (
      mapNodeId: MapNodeId,
      trackId: TrackId,
      direction: Direction,
      role: "entry" | "exit",
    ): TopoNodeId => {
      const id = nextNodeId++ as TopoNodeId;
      nodes.set(id, { id, mapNodeId, trackId, direction, role });
      outgoing.set(id, []);
      const key = dirKey(trackId, direction);
      if (role === "entry") {
        entryNodes.set(key, id);
      } else {
        exitNodes.set(key, id);
      }
      return id;
    };

    const addEdge = (edge: TopoEdge): void => {
      edges.set(edge.id, edge);
      outgoing.get(edge.from)!.push(edge);
    };

    // 1. Expand each PhysicalTrack into (+1) and (-1) directed track edges
    for (const track of physical.allTracks()) {
      const fwdEntry = addNode(track.nodeA, track.id, 1, "entry");
      const fwdExit = addNode(track.nodeB, track.id, 1, "exit");
      addEdge({
        id: nextEdgeId++ as TopoEdgeId,
        kind: "track",
        from: fwdEntry,
        to: fwdExit,
        trackId: track.id,
        direction: 1,
        length: track.length,
        baseCost: track.length,
      });

      const bwdEntry = addNode(track.nodeB, track.id, -1, "entry");
      const bwdExit = addNode(track.nodeA, track.id, -1, "exit");
      addEdge({
        id: nextEdgeId++ as TopoEdgeId,
        kind: "track",
        from: bwdEntry,
        to: bwdExit,
        trackId: track.id,
        direction: -1,
        length: track.length,
        baseCost: track.length,
      });
    }

    // Helper: direction arriving at port (trackId, end), and direction leaving that port
    const arrivingDir = (end: TrackEnd): Direction => (end === "B" ? 1 : -1);
    const leavingDir = (end: TrackEnd): Direction => (end === "A" ? 1 : -1);

    const addTransitionPair = (mapNodeId: MapNodeId, portA: TrackPort, portB: TrackPort): void => {
      const fromAB = exitNodes.get(dirKey(portA.trackId, arrivingDir(portA.end)))!;
      const toAB = entryNodes.get(dirKey(portB.trackId, leavingDir(portB.end)))!;
      addEdge({
        id: nextEdgeId++ as TopoEdgeId,
        kind: "transition",
        from: fromAB,
        to: toAB,
        mapNodeId,
        length: 0,
        baseCost: 0,
      });

      const fromBA = exitNodes.get(dirKey(portB.trackId, arrivingDir(portB.end)))!;
      const toBA = entryNodes.get(dirKey(portA.trackId, leavingDir(portA.end)))!;
      addEdge({
        id: nextEdgeId++ as TopoEdgeId,
        kind: "transition",
        from: fromBA,
        to: toBA,
        mapNodeId,
        length: 0,
        baseCost: 0,
      });
    };

    // 2. Expand MapNodes into directed transition edges
    const deadEndCandidates: Array<{ mapNodeId: MapNodeId; port: TrackPort }> = [];
    for (const mapNode of map.allNodes()) {
      const incident = map.getIncidentPorts(mapNode.id);
      const explicit = map.getExplicitConnections(mapNode.id);

      if (explicit.length > 0) {
        for (const conn of explicit) {
          addTransitionPair(mapNode.id, conn.portA, conn.portB);
        }
      } else if (incident.length === 2) {
        // Degree-2 simple join automatically connects its two ports
        addTransitionPair(mapNode.id, incident[0]!, incident[1]!);
      } else if (incident.length === 1 && mapNode.allowReversal) {
        deadEndCandidates.push({ mapNodeId: mapNode.id, port: incident[0]! });
      }
    }

    // 3. Add static reversal edges at dead-ends (pure topology, no consist-length coupling)
    for (const { mapNodeId, port } of deadEndCandidates) {
      const fromDir = arrivingDir(port.end);
      const toDir = leavingDir(port.end);
      const fromNode = exitNodes.get(dirKey(port.trackId, fromDir))!;
      const toNode = entryNodes.get(dirKey(port.trackId, toDir))!;

      addEdge({
        id: nextEdgeId++ as TopoEdgeId,
        kind: "reversal",
        from: fromNode,
        to: toNode,
        mapNodeId,
        trackId: port.trackId,
        fromDirection: fromDir,
        toDirection: toDir,
        length: 0,
        baseCost: reversalCost,
      });
    }

    return new TopologyGraph(map.revision, nodes, edges, outgoing, entryNodes, exitNodes);
  }

  getNode(id: TopoNodeId): TopoNode | undefined {
    return this.nodes.get(id);
  }

  getEdge(id: TopoEdgeId): TopoEdge | undefined {
    return this.edges.get(id);
  }

  getOutgoingEdges(nodeId: TopoNodeId): readonly TopoEdge[] {
    return this.outgoing.get(nodeId) ?? [];
  }

  getEntryNode(trackId: TrackId, direction: Direction): TopoNodeId | undefined {
    return this.entryNodes.get(dirKey(trackId, direction));
  }

  getExitNode(trackId: TrackId, direction: Direction): TopoNodeId | undefined {
    return this.exitNodes.get(dirKey(trackId, direction));
  }

  allNodes(): readonly TopoNode[] {
    return [...this.nodes.values()];
  }

  allEdges(): readonly TopoEdge[] {
    return [...this.edges.values()];
  }

  toDebugSnapshot(physical: PhysicalLayer, map: WorldMap): TopologyDebugSnapshot {
    const trackArrows: Array<{ readonly from: Vec3; readonly to: Vec3; readonly direction: Direction }> = [];
    const reversalNodes: Vec3[] = [];
    const seenReversal = new Set<MapNodeId>();

    for (const edge of this.edges.values()) {
      if (edge.kind === "track") {
        const track = physical.getTrack(edge.trackId);
        if (!track) continue;
        const midS = track.length * 0.5;
        const half = Math.min(8, track.length * 0.15);
        const fromS = edge.direction === 1 ? midS - half : midS + half;
        const toS = edge.direction === 1 ? midS + half : midS - half;
        trackArrows.push({
          from: physical.getPoseAt(edge.trackId, fromS, edge.direction).position,
          to: physical.getPoseAt(edge.trackId, toS, edge.direction).position,
          direction: edge.direction,
        });
      } else if (edge.kind === "reversal" && !seenReversal.has(edge.mapNodeId)) {
        seenReversal.add(edge.mapNodeId);
        const node = map.getNode(edge.mapNodeId);
        if (node) reversalNodes.push(node.position);
      }
    }

    const junctionNodes: Vec3[] = [];
    for (const node of map.allNodes()) {
      if (map.getIncidentPorts(node.id).length >= 3) {
        junctionNodes.push(node.position);
      }
    }

    return { trackArrows, junctionNodes, reversalNodes };
  }
}

function dirKey(trackId: TrackId, direction: Direction): string {
  return `${trackId}:${direction}`;
}
