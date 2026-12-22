import type { Direction, TrackId } from "../types.js";

/**
 * Exact 1D span along a PhysicalTrack, oriented from tail-ward (startS) to head-ward (endS).
 * direction = +1 implies endS >= startS; direction = -1 implies endS <= startS.
 */
export interface TrailSegment {
  readonly trackId: TrackId;
  readonly direction: Direction;
  readonly startS: number;
  readonly endS: number;
}

export interface TrailSample {
  readonly trackId: TrackId;
  readonly s: number;
  readonly direction: Direction;
}

const EPS = 1e-9;

export function segmentLength(seg: TrailSegment): number {
  return Math.abs(seg.endS - seg.startS);
}

export function trailLength(trail: readonly TrailSegment[]): number {
  let total = 0;
  for (const seg of trail) {
    total += segmentLength(seg);
  }
  return total;
}

export function normalizeTrail(segments: readonly TrailSegment[]): TrailSegment[] {
  const out: TrailSegment[] = [];
  for (const seg of segments) {
    if (segmentLength(seg) <= EPS) continue;
    const prev = out[out.length - 1];
    if (
      prev &&
      prev.trackId === seg.trackId &&
      prev.direction === seg.direction &&
      Math.abs(prev.endS - seg.startS) <= 1e-6
    ) {
      out[out.length - 1] = {
        trackId: prev.trackId,
        direction: prev.direction,
        startS: prev.startS,
        endS: seg.endS,
      };
    } else {
      out.push(seg);
    }
  }
  return out;
}

export function reverseTrail(trail: readonly TrailSegment[]): TrailSegment[] {
  const out: TrailSegment[] = [];
  for (let i = trail.length - 1; i >= 0; i--) {
    const seg = trail[i]!;
    out.push({
      trackId: seg.trackId,
      direction: (seg.direction === 1 ? -1 : 1) as Direction,
      startS: seg.endS,
      endS: seg.startS,
    });
  }
  return out;
}

export function sampleTrailFromHead(
  trail: readonly TrailSegment[],
  distFromHead: number,
): TrailSample {
  if (trail.length === 0) {
    throw new Error("Cannot sample an empty trail");
  }
  let remaining = Math.max(0, distFromHead);
  for (let i = trail.length - 1; i >= 0; i--) {
    const seg = trail[i]!;
    const len = segmentLength(seg);
    if (remaining <= len + EPS || i === 0) {
      const clamped = Math.min(len, remaining);
      const s = seg.direction === 1 ? seg.endS - clamped : seg.endS + clamped;
      return { trackId: seg.trackId, s, direction: seg.direction };
    }
    remaining -= len;
  }
  const first = trail[0]!;
  return { trackId: first.trackId, s: first.startS, direction: first.direction };
}

export function sliceTrailFromHead(
  trail: readonly TrailSegment[],
  frontLength: number,
): { front: TrailSegment[]; rear: TrailSegment[] } {
  let remaining = Math.max(0, frontLength);
  const frontRev: TrailSegment[] = [];
  const rear: TrailSegment[] = [];

  for (let i = trail.length - 1; i >= 0; i--) {
    const seg = trail[i]!;
    const len = segmentLength(seg);
    if (remaining <= EPS) {
      rear.push(seg);
      continue;
    }
    if (remaining >= len - EPS) {
      frontRev.push(seg);
      remaining = Math.max(0, remaining - len);
    } else {
      const splitS = seg.direction === 1 ? seg.endS - remaining : seg.endS + remaining;
      frontRev.push({
        trackId: seg.trackId,
        direction: seg.direction,
        startS: splitS,
        endS: seg.endS,
      });
      rear.push({
        trackId: seg.trackId,
        direction: seg.direction,
        startS: seg.startS,
        endS: splitS,
      });
      remaining = 0;
    }
  }

  frontRev.reverse();
  rear.reverse();
  return {
    front: normalizeTrail(frontRev),
    rear: normalizeTrail(rear),
  };
}

export function advanceTrail(
  trail: readonly TrailSegment[],
  appended: readonly TrailSegment[],
  keepLength: number,
): TrailSegment[] {
  const merged = normalizeTrail([...trail, ...appended]);
  return sliceTrailFromHead(merged, keepLength).front;
}
