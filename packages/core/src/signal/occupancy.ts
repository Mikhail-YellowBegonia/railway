import type { TrackId, WagonId } from "../types.js";
import { deriveAllConsists } from "../wagon/consist.js";
import type { WagonRegistry } from "../wagon/registry.js";

export interface OccupiedSpan {
  readonly trackId: TrackId;
  readonly sMin: number;
  readonly sMax: number;
  readonly wagonId: WagonId;
  readonly consistKey: string;
}

const EPS = 1e-6;

/**
 * One-way derived per-track occupancy index built from Wagon.physicalSpan.
 * Never mutates wagon or track state; supports arbitrary sub-segment queries without splitting PhysicalTrack.
 */
export class OccupancyIndex {
  private readonly byTrack = new Map<TrackId, OccupiedSpan[]>();

  static buildFrom(registry: WagonRegistry): OccupancyIndex {
    const index = new OccupancyIndex();
    for (const consist of deriveAllConsists(registry)) {
      for (const { wagon } of consist.members) {
        for (const seg of wagon.physicalSpan) {
          const sMin = Math.min(seg.startS, seg.endS);
          const sMax = Math.max(seg.startS, seg.endS);
          if (sMax - sMin <= EPS) continue;
          const list = index.byTrack.get(seg.trackId) ?? [];
          list.push({
            trackId: seg.trackId,
            sMin,
            sMax,
            wagonId: wagon.id,
            consistKey: consist.key,
          });
          index.byTrack.set(seg.trackId, list);
        }
      }
    }
    return index;
  }

  getOccupiedSpans(trackId: TrackId): readonly OccupiedSpan[] {
    return this.byTrack.get(trackId) ?? [];
  }

  isSpanOccupied(
    trackId: TrackId,
    sMin: number,
    sMax: number,
    excludeConsistKey?: string,
  ): boolean {
    const spans = this.byTrack.get(trackId);
    if (!spans) return false;
    for (const span of spans) {
      if (excludeConsistKey !== undefined && span.consistKey === excludeConsistKey) {
        continue;
      }
      if (span.sMax > sMin + EPS && span.sMin < sMax - EPS) {
        return true;
      }
    }
    return false;
  }
}
