import type { PhysicalLayer } from "../track/physical.js";
import type { Direction, PlanOrder, TrackId, WagonId } from "../types.js";
import {
  normalizeTrail,
  sampleTrailFromHead,
  segmentLength,
  trailLength,
  type TrailSegment,
} from "./trail.js";

export type CouplerEnd = "front" | "rear";

export interface CouplerPort {
  readonly wagonId: WagonId;
  readonly end: CouplerEnd;
}

export interface CouplerLink {
  readonly a: CouplerPort;
  readonly b: CouplerPort;
}

/**
 * Authoritative wagon entity.
 * `physicalSpan` is ALWAYS oriented from this wagon's physical rear -> physical front.
 * Logical reversal NEVER mutates `physicalSpan`.
 */
export interface Wagon {
  readonly id: WagonId;
  readonly length: number;
  readonly isControlCar: boolean;
  awake: boolean;
  /** Armed by AWAKE command; takes effect on the subsequent DECOUPLE in the same tick. */
  pendingAwake: WagonId | "detached" | null;
  physicalSpan: readonly TrailSegment[];
  plan: readonly PlanOrder[];
  planCursor: number;
}

export interface SpawnWagonOptions {
  readonly length: number;
  readonly isControlCar?: boolean;
  readonly awake?: boolean;
  readonly plan?: readonly PlanOrder[];
  readonly physicalSpan: readonly TrailSegment[];
}

/**
 * Single source of truth for all wagons and coupler links (no persistent Train type).
 */
export class WagonRegistry {
  private nextWagonId = 1;
  private readonly wagons = new Map<WagonId, Wagon>();
  private readonly links: CouplerLink[] = [];
  /** Runtime logical leading-end preference keyed by any wagon in a connected component. */
  private readonly leadingEndPref = new Map<WagonId, CouplerPort>();

  spawnWagon(options: SpawnWagonOptions): Wagon {
    if (options.length <= 0) {
      throw new Error(`Wagon length must be > 0 (got ${options.length})`);
    }
    const span = normalizeTrail(options.physicalSpan);
    const spanLen = trailLength(span);
    if (Math.abs(spanLen - options.length) > 1e-4) {
      throw new Error(
        `Wagon physicalSpan length (${spanLen}) must match wagon length (${options.length})`,
      );
    }

    const id = this.nextWagonId++ as WagonId;
    const isControlCar = options.isControlCar ?? false;
    const wagon: Wagon = {
      id,
      length: options.length,
      isControlCar,
      awake: isControlCar ? (options.awake ?? true) : false,
      pendingAwake: null,
      physicalSpan: span,
      plan: options.plan ? [...options.plan] : [],
      planCursor: 0,
    };
    this.wagons.set(id, wagon);
    this.leadingEndPref.set(id, { wagonId: id, end: "front" });
    return wagon;
  }

  /**
   * Convenience helper to spawn a wagon on a single PhysicalTrack.
   * `frontS` is the physical front coupler's s; `physicalDir` is physical rear -> front direction.
   */
  spawnWagonOnTrack(
    physical: PhysicalLayer,
    trackId: TrackId,
    frontS: number,
    physicalDir: Direction,
    options: Omit<SpawnWagonOptions, "physicalSpan">,
  ): Wagon {
    const track = physical.getTrack(trackId);
    if (!track) {
      throw new Error(`PhysicalTrack ${trackId} not found`);
    }
    const rearS = physicalDir === 1 ? frontS - options.length : frontS + options.length;
    if (rearS < -1e-6 || rearS > track.length + 1e-6 || frontS < -1e-6 || frontS > track.length + 1e-6) {
      throw new Error(
        `Wagon [${rearS}, ${frontS}] exceeds track ${trackId} bounds [0, ${track.length}]`,
      );
    }
    return this.spawnWagon({
      ...options,
      physicalSpan: [
        {
          trackId,
          direction: physicalDir,
          startS: Math.max(0, Math.min(track.length, rearS)),
          endS: Math.max(0, Math.min(track.length, frontS)),
        },
      ],
    });
  }

  getWagon(id: WagonId): Wagon | undefined {
    return this.wagons.get(id);
  }

  allWagons(): readonly Wagon[] {
    return [...this.wagons.values()];
  }

  allLinks(): readonly CouplerLink[] {
    return this.links;
  }

  getLinkAt(wagonId: WagonId, end: CouplerEnd): CouplerPort | undefined {
    for (const link of this.links) {
      if (link.a.wagonId === wagonId && link.a.end === end) return link.b;
      if (link.b.wagonId === wagonId && link.b.end === end) return link.a;
    }
    return undefined;
  }

  getLeadingEndPreference(wagonId: WagonId): CouplerPort | undefined {
    return this.leadingEndPref.get(wagonId);
  }

  setLeadingEndPreference(memberIds: readonly WagonId[], leadingEnd: CouplerPort): void {
    for (const id of memberIds) {
      this.leadingEndPref.set(id, leadingEnd);
    }
  }

  couple(a: CouplerPort, b: CouplerPort): CouplerLink {
    if (a.wagonId === b.wagonId) {
      throw new Error("Cannot couple a wagon to itself");
    }
    if (!this.wagons.has(a.wagonId) || !this.wagons.has(b.wagonId)) {
      throw new Error("Both wagons must exist to couple");
    }
    if (this.getLinkAt(a.wagonId, a.end) || this.getLinkAt(b.wagonId, b.end)) {
      throw new Error("Coupler port is already occupied");
    }
    const link: CouplerLink = { a, b };
    this.links.push(link);
    return link;
  }

  decouple(wagonA: WagonId, wagonB: WagonId): boolean {
    const idx = this.links.findIndex(
      (l) =>
        (l.a.wagonId === wagonA && l.b.wagonId === wagonB) ||
        (l.a.wagonId === wagonB && l.b.wagonId === wagonA),
    );
    if (idx < 0) return false;
    this.links.splice(idx, 1);
    return true;
  }

  /**
   * Physical center pose inputs (always uses physicalSpan, never affected by logical reversal).
   */
  getWagonPhysicalCenter(wagonId: WagonId): { trackId: TrackId; s: number; physicalDir: Direction } {
    const wagon = this.wagons.get(wagonId);
    if (!wagon) {
      throw new Error(`Wagon ${wagonId} not found`);
    }
    const sample = sampleTrailFromHead(wagon.physicalSpan, wagon.length / 2);
    return { trackId: sample.trackId, s: sample.s, physicalDir: sample.direction };
  }

  getWagonCouplerPoint(
    wagonId: WagonId,
    end: CouplerEnd,
  ): { trackId: TrackId; s: number; outwardDir: Direction } {
    const wagon = this.wagons.get(wagonId);
    if (!wagon) {
      throw new Error(`Wagon ${wagonId} not found`);
    }
    if (end === "front") {
      const sample = sampleTrailFromHead(wagon.physicalSpan, 0);
      return { trackId: sample.trackId, s: sample.s, outwardDir: sample.direction };
    }
    const total = wagon.physicalSpan.reduce((acc, seg) => acc + segmentLength(seg), 0);
    const sample = sampleTrailFromHead(wagon.physicalSpan, total);
    return {
      trackId: sample.trackId,
      s: sample.s,
      outwardDir: (sample.direction === 1 ? -1 : 1) as Direction,
    };
  }
}

export function oppositeEnd(end: CouplerEnd): CouplerEnd {
  return end === "front" ? "rear" : "front";
}
