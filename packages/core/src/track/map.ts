import type { Brand, Direction, SignalId, TrackId, Vec3 } from "../types.js";

export type MapNodeId = Brand<number, "MapNodeId">;
export type TrackEnd = "A" | "B";

export interface TrackPort {
  readonly trackId: TrackId;
  readonly end: TrackEnd;
}

export type TrackGeometry =
  | { readonly kind: "straight" }
  | { readonly kind: "polyline"; readonly interiorPoints: readonly Vec3[] };

export interface MapNode {
  readonly id: MapNodeId;
  readonly position: Vec3;
  readonly allowReversal: boolean;
}

export interface MapTrack {
  readonly id: TrackId;
  readonly nodeA: MapNodeId;
  readonly nodeB: MapNodeId;
  readonly geometry: TrackGeometry;
}

/**
 * Explicit allowed traversal pair at a MapNode.
 * Using TrackPort instead of bare TrackId keeps self-loops unambiguous.
 */
export interface JunctionConnection {
  readonly nodeId: MapNodeId;
  readonly portA: TrackPort;
  readonly portB: TrackPort;
}

/**
 * Static trackside signal anchored on a PhysicalTrack without splitting it.
 * `oneWay = false`: back-transparent (ignored from opposite direction).
 * `oneWay = true`: back-impassable (blocks opposite-direction traversal & routing).
 */
export interface MapSignal {
  readonly id: SignalId;
  readonly trackId: TrackId;
  readonly s: number;
  readonly direction: Direction;
  readonly oneWay: boolean;
}

/**
 * Layer 1: Static Map (single write entry point for all static world data).
 * Holds nodes, tracks, explicit junction rules, and static POIs.
 * Higher layers (Physical, Topology) derive from WorldMap one-way.
 */
export class WorldMap {
  private nextNodeId = 1;
  private nextTrackId = 1;
  private nextSignalId = 1;
  private _revision = 0;

  private readonly nodes = new Map<MapNodeId, MapNode>();
  private readonly tracks = new Map<TrackId, MapTrack>();
  private readonly signals = new Map<SignalId, MapSignal>();
  private readonly connectionsByNode = new Map<MapNodeId, JunctionConnection[]>();

  get revision(): number {
    return this._revision;
  }

  addNode(position: Vec3, options?: { allowReversal?: boolean }): MapNode {
    const id = this.nextNodeId++ as MapNodeId;
    const node: MapNode = {
      id,
      position,
      allowReversal: options?.allowReversal ?? true,
    };
    this.nodes.set(id, node);
    this._revision++;
    return node;
  }

  addTrack(
    nodeA: MapNodeId,
    nodeB: MapNodeId,
    geometry: TrackGeometry = { kind: "straight" },
  ): MapTrack {
    if (!this.nodes.has(nodeA) || !this.nodes.has(nodeB)) {
      throw new Error(`Track endpoints must exist in WorldMap (nodeA=${nodeA}, nodeB=${nodeB})`);
    }
    const id = this.nextTrackId++ as TrackId;
    const track: MapTrack = { id, nodeA, nodeB, geometry };
    this.tracks.set(id, track);
    this._revision++;
    return track;
  }

  /**
   * Explicitly declare that two track ports meeting at `nodeId` are traversable.
   * For degree-2 nodes without explicit rules, Topology auto-connects the two ports.
   * For turnouts / crossings (degree >= 3), explicit connections define exact passability.
   */
  connectAtNode(nodeId: MapNodeId, portA: TrackPort, portB: TrackPort): JunctionConnection {
    if (!this.nodes.has(nodeId)) {
      throw new Error(`Node ${nodeId} does not exist`);
    }
    this.assertPortAtNode(nodeId, portA);
    this.assertPortAtNode(nodeId, portB);
    if (portA.trackId === portB.trackId && portA.end === portB.end) {
      throw new Error("Cannot connect a track port to itself");
    }

    const list = this.connectionsByNode.get(nodeId) ?? [];
    const exists = list.some(
      (c) =>
        (samePort(c.portA, portA) && samePort(c.portB, portB)) ||
        (samePort(c.portA, portB) && samePort(c.portB, portA)),
    );
    if (!exists) {
      const conn: JunctionConnection = { nodeId, portA, portB };
      list.push(conn);
      this.connectionsByNode.set(nodeId, list);
      this._revision++;
      return conn;
    }
    return list.find(
      (c) =>
        (samePort(c.portA, portA) && samePort(c.portB, portB)) ||
        (samePort(c.portA, portB) && samePort(c.portB, portA)),
    )!;
  }

  /**
   * Convenience helper for connecting two distinct non-loop tracks at their shared node.
   */
  connectTracksAtNode(nodeId: MapNodeId, trackAId: TrackId, trackBId: TrackId): JunctionConnection {
    const portA = this.findUniquePortAtNode(nodeId, trackAId);
    const portB = this.findUniquePortAtNode(nodeId, trackBId);
    return this.connectAtNode(nodeId, portA, portB);
  }

  addSignal(
    trackId: TrackId,
    s: number,
    direction: Direction,
    options?: { oneWay?: boolean },
  ): MapSignal {
    if (!this.tracks.has(trackId)) {
      throw new Error(`Track ${trackId} does not exist`);
    }
    const id = this.nextSignalId++ as SignalId;
    const signal: MapSignal = {
      id,
      trackId,
      s,
      direction,
      oneWay: options?.oneWay ?? false,
    };
    this.signals.set(id, signal);
    this._revision++;
    return signal;
  }

  getNode(id: MapNodeId): MapNode | undefined {
    return this.nodes.get(id);
  }

  getTrack(id: TrackId): MapTrack | undefined {
    return this.tracks.get(id);
  }

  getSignal(id: SignalId): MapSignal | undefined {
    return this.signals.get(id);
  }

  allNodes(): readonly MapNode[] {
    return [...this.nodes.values()];
  }

  allTracks(): readonly MapTrack[] {
    return [...this.tracks.values()];
  }

  allSignals(): readonly MapSignal[] {
    return [...this.signals.values()];
  }

  getExplicitConnections(nodeId: MapNodeId): readonly JunctionConnection[] {
    return this.connectionsByNode.get(nodeId) ?? [];
  }

  getIncidentPorts(nodeId: MapNodeId): readonly TrackPort[] {
    const ports: TrackPort[] = [];
    for (const track of this.tracks.values()) {
      if (track.nodeA === nodeId) {
        ports.push({ trackId: track.id, end: "A" });
      }
      if (track.nodeB === nodeId) {
        ports.push({ trackId: track.id, end: "B" });
      }
    }
    return ports;
  }

  private assertPortAtNode(nodeId: MapNodeId, port: TrackPort): void {
    const track = this.tracks.get(port.trackId);
    if (!track) {
      throw new Error(`Track ${port.trackId} does not exist`);
    }
    const endpointNode = port.end === "A" ? track.nodeA : track.nodeB;
    if (endpointNode !== nodeId) {
      throw new Error(
        `Port (track=${port.trackId}, end=${port.end}) does not touch node ${nodeId}`,
      );
    }
  }

  private findUniquePortAtNode(nodeId: MapNodeId, trackId: TrackId): TrackPort {
    const track = this.tracks.get(trackId);
    if (!track) {
      throw new Error(`Track ${trackId} does not exist`);
    }
    const touchesA = track.nodeA === nodeId;
    const touchesB = track.nodeB === nodeId;
    if (touchesA && touchesB) {
      throw new Error(
        `Track ${trackId} is a self-loop at node ${nodeId}; use connectAtNode() with explicit TrackPort`,
      );
    }
    if (touchesA) return { trackId, end: "A" };
    if (touchesB) return { trackId, end: "B" };
    throw new Error(`Track ${trackId} does not touch node ${nodeId}`);
  }
}

export function samePort(a: TrackPort, b: TrackPort): boolean {
  return a.trackId === b.trackId && a.end === b.end;
}
