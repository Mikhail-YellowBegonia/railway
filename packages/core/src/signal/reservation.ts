import type { LogicalOverlay } from "../routing/logical.js";
import type { MapNodeId, WorldMap } from "../track/map.js";
import type { LogicalSegmentId, SignalId } from "../types.js";
import type { OccupancyIndex } from "./occupancy.js";
import type { SignalSystem } from "./system.js";

export interface ConsistReservation {
  readonly consistKey: string;
  readonly segmentIds: Set<LogicalSegmentId>;
  readonly junctionNodeIds: Set<MapNodeId>;
  readonly grantedSignalIds: Set<SignalId>;
}

/**
 * Gate #2 Path Reservation Table (PBS interlocking).
 * Atomically reserves both LogicalSegments and junction MapNodes (degree >= 3) per consist.
 * Non-crossing routes through the same throat proceed in parallel; crossing routes exclude each other.
 */
export class ReservationTable {
  private readonly byConsist = new Map<string, ConsistReservation>();
  private readonly segmentOwner = new Map<LogicalSegmentId, string>();
  private readonly junctionOwner = new Map<MapNodeId, string>();
  private _version = 0;

  get version(): number {
    return this._version;
  }

  getSegmentOwner(segId: LogicalSegmentId): string | null {
    return this.segmentOwner.get(segId) ?? null;
  }

  getJunctionOwner(nodeId: MapNodeId): string | null {
    return this.junctionOwner.get(nodeId) ?? null;
  }

  getConsistReservation(consistKey: string): ConsistReservation | undefined {
    return this.byConsist.get(consistKey);
  }

  isSignalGranted(signalId: SignalId): boolean {
    for (const res of this.byConsist.values()) {
      if (res.grantedSignalIds.has(signalId)) return true;
    }
    return false;
  }

  canReserve(
    consistKey: string,
    segmentIds: readonly LogicalSegmentId[],
    junctionNodeIds: readonly MapNodeId[],
    occupancy: OccupancyIndex,
    signals: SignalSystem,
  ): boolean {
    for (const segId of segmentIds) {
      const owner = this.segmentOwner.get(segId);
      if (owner !== undefined && owner !== consistKey) {
        return false;
      }
      const seg = signals.getSegment(segId);
      if (seg && occupancy.isSpanOccupied(seg.trackId, seg.sMin, seg.sMax, consistKey)) {
        return false;
      }
    }
    for (const nodeId of junctionNodeIds) {
      const owner = this.junctionOwner.get(nodeId);
      if (owner !== undefined && owner !== consistKey) {
        return false;
      }
    }
    return true;
  }

  reserve(
    consistKey: string,
    segmentIds: readonly LogicalSegmentId[],
    junctionNodeIds: readonly MapNodeId[],
    grantedSignalId?: SignalId,
  ): void {
    let entry = this.byConsist.get(consistKey);
    if (!entry) {
      entry = {
        consistKey,
        segmentIds: new Set(),
        junctionNodeIds: new Set(),
        grantedSignalIds: new Set(),
      };
      this.byConsist.set(consistKey, entry);
    }

    let changed = false;
    for (const segId of segmentIds) {
      if (!entry.segmentIds.has(segId)) {
        entry.segmentIds.add(segId);
        this.segmentOwner.set(segId, consistKey);
        changed = true;
      }
    }
    for (const nodeId of junctionNodeIds) {
      if (!entry.junctionNodeIds.has(nodeId)) {
        entry.junctionNodeIds.add(nodeId);
        this.junctionOwner.set(nodeId, consistKey);
        changed = true;
      }
    }
    if (grantedSignalId !== undefined && !entry.grantedSignalIds.has(grantedSignalId)) {
      entry.grantedSignalIds.add(grantedSignalId);
      changed = true;
    }
    if (changed) {
      this._version++;
    }
  }

  releaseConsist(consistKey: string): void {
    const entry = this.byConsist.get(consistKey);
    if (!entry) return;
    for (const segId of entry.segmentIds) {
      if (this.segmentOwner.get(segId) === consistKey) {
        this.segmentOwner.delete(segId);
      }
    }
    for (const nodeId of entry.junctionNodeIds) {
      if (this.junctionOwner.get(nodeId) === consistKey) {
        this.junctionOwner.delete(nodeId);
      }
    }
    this.byConsist.delete(consistKey);
    this._version++;
  }

  /**
   * Progressive tail-release: retain only segments/junctions still occupied by the consist
   * or still ahead in its active route; release everything the tail has cleared.
   */
  retainOnly(
    consistKey: string,
    keepSegments: ReadonlySet<LogicalSegmentId>,
    keepJunctions: ReadonlySet<MapNodeId>,
  ): void {
    const entry = this.byConsist.get(consistKey);
    if (!entry) return;

    let changed = false;
    for (const segId of [...entry.segmentIds]) {
      if (!keepSegments.has(segId)) {
        entry.segmentIds.delete(segId);
        if (this.segmentOwner.get(segId) === consistKey) {
          this.segmentOwner.delete(segId);
        }
        changed = true;
      }
    }
    for (const nodeId of [...entry.junctionNodeIds]) {
      if (!keepJunctions.has(nodeId)) {
        entry.junctionNodeIds.delete(nodeId);
        if (this.junctionOwner.get(nodeId) === consistKey) {
          this.junctionOwner.delete(nodeId);
        }
        changed = true;
      }
    }
    if (changed) {
      this._version++;
    }
  }

  clearAll(): void {
    if (this.byConsist.size === 0) return;
    this.byConsist.clear();
    this.segmentOwner.clear();
    this.junctionOwner.clear();
    this._version++;
  }

  allLockedJunctions(): ReadonlyArray<{ readonly nodeId: MapNodeId; readonly reservedBy: string }> {
    const out: Array<{ readonly nodeId: MapNodeId; readonly reservedBy: string }> = [];
    for (const [nodeId, reservedBy] of this.junctionOwner.entries()) {
      out.push({ nodeId, reservedBy });
    }
    return out;
  }

  /**
   * Zero-copy LogicalOverlay for Current Reachability (Actual Routing):
   * - Blocks junction transition edges whose MapNode is reserved by another consist.
   * - Blocks track edges whose entry LogicalSegment is occupied or reserved by another consist.
   */
  createCurrentReachabilityOverlay(
    consistKey: string,
    occupancy: OccupancyIndex,
    signals: SignalSystem,
    map: WorldMap,
  ): LogicalOverlay {
    return {
      isEdgePassable: (edge) => {
        if (edge.kind === "transition") {
          const isJunction = map.getIncidentPorts(edge.mapNodeId).length >= 3;
          if (isJunction) {
            const owner = this.junctionOwner.get(edge.mapNodeId);
            if (owner !== undefined && owner !== consistKey) {
              return false;
            }
          }
          return true;
        }
        if (edge.kind === "track") {
          const segs = signals.getSegmentsForTrack(edge.trackId);
          if (segs.length === 0) return true;
          const entrySeg = edge.direction === 1 ? segs[0]! : segs[segs.length - 1]!;
          const owner = this.segmentOwner.get(entrySeg.id);
          if (owner !== undefined && owner !== consistKey) {
            return false;
          }
          if (occupancy.isSpanOccupied(entrySeg.trackId, entrySeg.sMin, entrySeg.sMax, consistKey)) {
            return false;
          }
          return true;
        }
        return true;
      },
      extraCost: () => 0,
    };
  }
}
