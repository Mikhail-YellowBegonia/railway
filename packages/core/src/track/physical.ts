import { distance, lerp, negate, normalize, sub } from "../math.js";
import type { Direction, StaticWorldSnapshot, TrackId, Vec3 } from "../types.js";
import type { MapNodeId, WorldMap } from "./map.js";

export interface TrackPose {
  readonly position: Vec3;
  readonly heading: Vec3;
}

export interface PhysicalTrack {
  readonly id: TrackId;
  readonly nodeA: MapNodeId;
  readonly nodeB: MapNodeId;
  readonly length: number;
  readonly points: readonly Vec3[];
  readonly cumulativeLengths: readonly number[];
}

/**
 * Layer 2: Physical rail layer derived one-way from WorldMap.
 * Owns 3D curve arc-length parameterization and stable TrackId geometry.
 * Signal insertion or routing NEVER mutates or splits PhysicalTrack.
 */
export class PhysicalLayer {
  readonly revision: number;
  private readonly tracks = new Map<TrackId, PhysicalTrack>();

  private constructor(revision: number, tracks: readonly PhysicalTrack[]) {
    this.revision = revision;
    for (const track of tracks) {
      this.tracks.set(track.id, track);
    }
  }

  static buildFrom(map: WorldMap): PhysicalLayer {
    const built: PhysicalTrack[] = [];
    for (const mapTrack of map.allTracks()) {
      const nodeA = map.getNode(mapTrack.nodeA);
      const nodeB = map.getNode(mapTrack.nodeB);
      if (!nodeA || !nodeB) {
        throw new Error(`Missing endpoint node for track ${mapTrack.id}`);
      }

      const points: Vec3[] =
        mapTrack.geometry.kind === "straight"
          ? [nodeA.position, nodeB.position]
          : [nodeA.position, ...mapTrack.geometry.interiorPoints, nodeB.position];

      const cumulativeLengths: number[] = [0];
      let total = 0;
      for (let i = 1; i < points.length; i++) {
        total += distance(points[i - 1]!, points[i]!);
        cumulativeLengths.push(total);
      }

      if (total <= 1e-9) {
        throw new Error(`PhysicalTrack ${mapTrack.id} must have positive length`);
      }

      built.push({
        id: mapTrack.id,
        nodeA: mapTrack.nodeA,
        nodeB: mapTrack.nodeB,
        length: total,
        points,
        cumulativeLengths,
      });
    }
    return new PhysicalLayer(map.revision, built);
  }

  getTrack(id: TrackId): PhysicalTrack | undefined {
    return this.tracks.get(id);
  }

  allTracks(): readonly PhysicalTrack[] {
    return [...this.tracks.values()];
  }

  /**
   * Sample 3D position and unit heading along a PhysicalTrack.
   * Convention: `s` is always measured from nodeA -> nodeB in [0, track.length].
   * `direction = +1` faces nodeA -> nodeB; `direction = -1` faces nodeB -> nodeA.
   */
  getPoseAt(trackId: TrackId, s: number, direction: Direction): TrackPose {
    const track = this.tracks.get(trackId);
    if (!track) {
      throw new Error(`PhysicalTrack ${trackId} not found`);
    }
    const clampedS = Math.max(0, Math.min(track.length, s));
    const { points, cumulativeLengths } = track;

    for (let i = 1; i < points.length; i++) {
      const segStart = cumulativeLengths[i - 1]!;
      const segEnd = cumulativeLengths[i]!;
      if (clampedS <= segEnd + 1e-9 || i === points.length - 1) {
        const segLen = segEnd - segStart;
        const t = segLen > 1e-12 ? Math.max(0, Math.min(1, (clampedS - segStart) / segLen)) : 0;
        const p0 = points[i - 1]!;
        const p1 = points[i]!;
        const forward = normalize(sub(p1, p0));
        return {
          position: lerp(p0, p1, t),
          heading: direction === 1 ? forward : negate(forward),
        };
      }
    }

    const last = points[points.length - 1]!;
    const prev = points[points.length - 2]!;
    const forward = normalize(sub(last, prev));
    return {
      position: last,
      heading: direction === 1 ? forward : negate(forward),
    };
  }

  toStaticSnapshot(
    signals: readonly import("../types.js").StaticSignalSnapshot[] = [],
    topologyDebug?: import("../types.js").TopologyDebugSnapshot,
  ): StaticWorldSnapshot {
    return {
      revision: this.revision,
      tracks: this.allTracks().map((t) => ({
        id: t.id,
        points: t.points,
      })),
      signals,
      ...(topologyDebug !== undefined ? { topologyDebug } : {}),
    };
  }
}
