import type { PhysicalLayer } from "../track/physical.js";
import type { Direction, TrackId, WagonFrameSnapshot, WagonId } from "../types.js";
import {
  oppositeEnd,
  type CouplerEnd,
  type CouplerPort,
  type Wagon,
  type WagonRegistry,
} from "./registry.js";
import {
  normalizeTrail,
  reverseTrail,
  sampleTrailFromHead,
  sliceTrailFromHead,
  type TrailSegment,
} from "./trail.js";

export interface ConsistMember {
  readonly wagon: Wagon;
  /** +1 if wagon's physical front faces consist logical head; -1 if reversed relative to travel. */
  readonly logicalOrientation: Direction;
}

/**
 * Runtime-only view derived one-way from Wagon + CouplerLink connected components.
 * Never persisted; rebuilt whenever links or logical leading end change.
 */
export interface ConsistView {
  readonly key: string;
  /** Ordered from logical head (index 0) to logical tail (index n-1). */
  readonly members: readonly ConsistMember[];
  readonly leadingEnd: CouplerPort;
  readonly trailingEnd: CouplerPort;
  readonly totalLength: number;
  /** All control cars currently awake in this consist (invariant: at most 1). */
  readonly awakeControlCars: readonly Wagon[];
  /** Unique awake control car when awakeControlCars.length === 1; otherwise null. */
  readonly activeControlCar: Wagon | null;
  readonly hasAwakeConflict: boolean;
  /** Exact tail -> head occupied 1D trail across PhysicalTracks. */
  readonly trail: readonly TrailSegment[];
  readonly headPoint: { readonly trackId: TrackId; readonly s: number; readonly direction: Direction };
  readonly tailPoint: { readonly trackId: TrackId; readonly s: number; readonly direction: Direction };
}

export function deriveConsistForWagon(registry: WagonRegistry, startWagonId: WagonId): ConsistView {
  const startWagon = registry.getWagon(startWagonId);
  if (!startWagon) {
    throw new Error(`Wagon ${startWagonId} not found`);
  }

  // 1. Discover all wagons in this connected component
  const component = new Set<WagonId>();
  const queue: WagonId[] = [startWagonId];
  component.add(startWagonId);
  while (queue.length > 0) {
    const cur = queue.shift()!;
    for (const end of ["front", "rear"] as const) {
      const neighbor = registry.getLinkAt(cur, end);
      if (neighbor && !component.has(neighbor.wagonId)) {
        component.add(neighbor.wagonId);
        queue.push(neighbor.wagonId);
      }
    }
  }

  // 2. Find the two exposed (unlinked) ends of the chain
  const exposedEnds: CouplerPort[] = [];
  for (const id of component) {
    if (!registry.getLinkAt(id, "front")) exposedEnds.push({ wagonId: id, end: "front" });
    if (!registry.getLinkAt(id, "rear")) exposedEnds.push({ wagonId: id, end: "rear" });
  }
  if (exposedEnds.length !== 2) {
    throw new Error(`Consist must be a linear chain with 2 exposed ends (found ${exposedEnds.length})`);
  }

  // 3. Pick logical leading end from stored preference (or deterministic fallback)
  let leadingEnd = exposedEnds[0]!;
  for (const id of component) {
    const pref = registry.getLeadingEndPreference(id);
    if (pref && exposedEnds.some((e) => e.wagonId === pref.wagonId && e.end === pref.end)) {
      leadingEnd = pref;
      break;
    }
  }

  // 4. Walk from leadingEnd -> trailingEnd to build ordered members
  const members: ConsistMember[] = [];
  let curPort: CouplerPort | undefined = leadingEnd;
  let trailingEnd: CouplerPort = leadingEnd;
  const visited = new Set<WagonId>();

  while (curPort !== undefined) {
    const wagon = registry.getWagon(curPort.wagonId)!;
    if (visited.has(wagon.id)) {
      throw new Error("Cycle detected in consist coupler links");
    }
    visited.add(wagon.id);

    // If the end facing logical head is physical "front", logicalOrientation is +1, else -1.
    const logicalOrientation: Direction = curPort.end === "front" ? 1 : -1;
    members.push({ wagon, logicalOrientation });

    const backEnd: CouplerEnd = oppositeEnd(curPort.end);
    const nextLink = registry.getLinkAt(wagon.id, backEnd);
    if (!nextLink) {
      trailingEnd = { wagonId: wagon.id, end: backEnd };
      break;
    }
    curPort = nextLink;
  }

  // 5. Concatenate wagon physicalSpans from tail -> head in logical travel orientation
  const rawTrail: TrailSegment[] = [];
  let totalLength = 0;
  for (let i = members.length - 1; i >= 0; i--) {
    const { wagon, logicalOrientation } = members[i]!;
    totalLength += wagon.length;
    const orientedSpan =
      logicalOrientation === 1 ? wagon.physicalSpan : reverseTrail(wagon.physicalSpan);
    rawTrail.push(...orientedSpan);
  }
  const trail = normalizeTrail(rawTrail);

  const headSample = sampleTrailFromHead(trail, 0);
  const tailSample = sampleTrailFromHead(trail, totalLength);

  // 6. Awake control car invariant: at most 1 awake control car per consist (no competition)
  const awakeControlCars: Wagon[] = [];
  for (const { wagon } of members) {
    if (wagon.isControlCar && wagon.awake) {
      awakeControlCars.push(wagon);
    }
  }
  const hasAwakeConflict = awakeControlCars.length > 1;
  const activeControlCar = awakeControlCars.length === 1 ? awakeControlCars[0]! : null;

  const sortedIds = [...component].sort((a, b) => a - b);
  const key = sortedIds.map((id) => id.toString(16).toUpperCase().padStart(4, "0")).join("-");

  return {
    key,
    members,
    leadingEnd,
    trailingEnd,
    totalLength,
    awakeControlCars,
    activeControlCar,
    hasAwakeConflict,
    trail,
    headPoint: headSample,
    tailPoint: tailSample,
  };
}

export function deriveAllConsists(registry: WagonRegistry): ConsistView[] {
  const seen = new Set<WagonId>();
  const result: ConsistView[] = [];
  for (const wagon of registry.allWagons()) {
    if (seen.has(wagon.id)) continue;
    const consist = deriveConsistForWagon(registry, wagon.id);
    for (const m of consist.members) {
      seen.add(m.wagon.id);
    }
    result.push(consist);
  }
  return result;
}

/**
 * Logical reversal: flips ONLY the logical leading end to the opposite exposed coupler.
 * Guarantees ZERO movement and ZERO physical orientation change for every wagon.
 */
export function reverseConsist(registry: WagonRegistry, wagonId: WagonId): ConsistView {
  const current = deriveConsistForWagon(registry, wagonId);
  const memberIds = current.members.map((m) => m.wagon.id);
  registry.setLeadingEndPreference(memberIds, current.trailingEnd);
  return deriveConsistForWagon(registry, wagonId);
}

/**
 * Write an updated tail->head consist trail back onto each member's physicalSpan.
 */
export function applyConsistTrail(consist: ConsistView, newTrail: readonly TrailSegment[]): void {
  let remaining = normalizeTrail(newTrail);
  for (const { wagon, logicalOrientation } of consist.members) {
    const sliced = sliceTrailFromHead(remaining, wagon.length);
    wagon.physicalSpan = logicalOrientation === 1 ? sliced.front : reverseTrail(sliced.front);
    remaining = sliced.rear;
  }
}

export function buildWagonSnapshots(
  registry: WagonRegistry,
  physical: PhysicalLayer,
): WagonFrameSnapshot[] {
  const consists = deriveAllConsists(registry);
  const snapshots: WagonFrameSnapshot[] = [];

  for (const consist of consists) {
    for (const { wagon } of consist.members) {
      const center = registry.getWagonPhysicalCenter(wagon.id);
      const pose = physical.getPoseAt(center.trackId, center.s, center.physicalDir);
      snapshots.push({
        id: wagon.id,
        position: pose.position,
        heading: pose.heading,
        length: wagon.length,
        isControlCar: wagon.isControlCar,
        consistKey: consist.key,
      });
    }
  }
  return snapshots;
}
