import type { LogicalOverlay } from "../routing/logical.js";
import type { MapNodeId, MapSignal, TrackEnd, WorldMap } from "../track/map.js";
import type { PhysicalLayer } from "../track/physical.js";
import type {
  BlockId,
  Direction,
  LogicalSegmentId,
  SignalAspect,
  SignalFrameSnapshot,
  SignalId,
  StaticSignalSnapshot,
  TrackId,
} from "../types.js";
import type { OccupancyIndex } from "./occupancy.js";

export const DEFAULT_DEADLOCK_WINDOW_TICKS = 600;

/**
 * Atomic logical sub-segment of a PhysicalTrack partitioned by signals.
 * Serves as the shared foundation for Gate #1 blocks and Gate #2 PBS reservations.
 */
export interface LogicalSegment {
  readonly id: LogicalSegmentId;
  readonly trackId: TrackId;
  readonly sMin: number;
  readonly sMax: number;
  readonly blockId: BlockId;
}

export interface SignalBlock {
  readonly id: BlockId;
  readonly segmentIds: readonly LogicalSegmentId[];
}

export interface SignalRuntimeState {
  readonly signal: MapSignal;
  readonly aheadBlockId: BlockId | null;
  aspect: SignalAspect;
  /** O(1) EWMA open-duty score in [0, windowTicks], initialized to windowTicks / 2. */
  openScore: number;
}

const EPS = 1e-6;

/**
 * Gate #1 Signal System:
 * - Logically partitions PhysicalTracks into LogicalSegments and Blocks without splitting PhysicalTrack.
 * - Evaluates fixed-block aspects (GREEN/RED) from OccupancyIndex.
 * - Provides a zero-copy LogicalOverlay blocking back-impassable (oneWay) signal directions.
 * - Tracks O(1) sliding-window open duty ratio per signal for deadlock telemetry.
 */
export class SignalSystem {
  readonly revision: number;
  readonly windowTicks: number;

  private readonly segments = new Map<LogicalSegmentId, LogicalSegment>();
  private readonly segmentsByTrack = new Map<TrackId, LogicalSegment[]>();
  private readonly blocks = new Map<BlockId, SignalBlock>();
  private readonly states = new Map<SignalId, SignalRuntimeState>();
  private readonly signalsByTrack = new Map<TrackId, MapSignal[]>();

  private constructor(
    revision: number,
    windowTicks: number,
    segments: Map<LogicalSegmentId, LogicalSegment>,
    segmentsByTrack: Map<TrackId, LogicalSegment[]>,
    blocks: Map<BlockId, SignalBlock>,
    states: Map<SignalId, SignalRuntimeState>,
    signalsByTrack: Map<TrackId, MapSignal[]>,
  ) {
    this.revision = revision;
    this.windowTicks = windowTicks;
    this.segments = segments;
    this.segmentsByTrack = segmentsByTrack;
    this.blocks = blocks;
    this.states = states;
    this.signalsByTrack = signalsByTrack;
  }

  static buildFrom(
    map: WorldMap,
    physical: PhysicalLayer,
    options?: {
      windowTicks?: number;
      previousScores?: ReadonlyMap<SignalId, number>;
    },
  ): SignalSystem {
    const windowTicks = Math.max(1, options?.windowTicks ?? DEFAULT_DEADLOCK_WINDOW_TICKS);
    const signalsByTrack = new Map<TrackId, MapSignal[]>();
    for (const sig of map.allSignals()) {
      const track = physical.getTrack(sig.trackId);
      if (!track) continue;
      if (sig.s < -EPS || sig.s > track.length + EPS) {
        throw new Error(`Signal ${sig.id} s=${sig.s} out of track ${sig.trackId} bounds [0, ${track.length}]`);
      }
      const list = signalsByTrack.get(sig.trackId) ?? [];
      list.push(sig);
      signalsByTrack.set(sig.trackId, list);
    }

    // 1. Partition each PhysicalTrack into LogicalSegments at interior signal positions
    interface RawSeg {
      id: LogicalSegmentId;
      trackId: TrackId;
      sMin: number;
      sMax: number;
      touchesA: boolean;
      touchesB: boolean;
    }

    let nextSegId = 1;
    const rawSegs = new Map<LogicalSegmentId, RawSeg>();
    const rawByTrack = new Map<TrackId, RawSeg[]>();

    for (const track of physical.allTracks()) {
      const sigs = signalsByTrack.get(track.id) ?? [];
      const cutSet = new Set<number>([0, track.length]);
      for (const sig of sigs) {
        const clamped = Math.max(0, Math.min(track.length, sig.s));
        if (clamped > EPS && clamped < track.length - EPS) {
          cutSet.add(clamped);
        }
      }
      const cuts = [...cutSet].sort((a, b) => a - b);
      const trackSegs: RawSeg[] = [];
      for (let i = 0; i < cuts.length - 1; i++) {
        const sMin = cuts[i]!;
        const sMax = cuts[i + 1]!;
        if (sMax - sMin <= EPS) continue;
        const seg: RawSeg = {
          id: nextSegId++ as LogicalSegmentId,
          trackId: track.id,
          sMin,
          sMax,
          touchesA: sMin <= EPS,
          touchesB: sMax >= track.length - EPS,
        };
        rawSegs.set(seg.id, seg);
        trackSegs.push(seg);
      }
      rawByTrack.set(track.id, trackSegs);
    }

    // 2. Build undirected adjacency across MapNodes (not crossing interior signals)
    const adj = new Map<LogicalSegmentId, Set<LogicalSegmentId>>();
    for (const id of rawSegs.keys()) adj.set(id, new Set());

    const endSegForPort = (trackId: TrackId, end: TrackEnd): RawSeg | undefined => {
      const list = rawByTrack.get(trackId);
      if (!list || list.length === 0) return undefined;
      return end === "A" ? list[0] : list[list.length - 1];
    };

    const connectSegs = (a: RawSeg | undefined, b: RawSeg | undefined): void => {
      if (!a || !b || a.id === b.id) return;
      adj.get(a.id)!.add(b.id);
      adj.get(b.id)!.add(a.id);
    };

    for (const node of map.allNodes()) {
      const incident = map.getIncidentPorts(node.id);
      const explicit = map.getExplicitConnections(node.id);
      if (explicit.length > 0) {
        for (const conn of explicit) {
          connectSegs(
            endSegForPort(conn.portA.trackId, conn.portA.end),
            endSegForPort(conn.portB.trackId, conn.portB.end),
          );
        }
      } else if (incident.length === 2) {
        connectSegs(
          endSegForPort(incident[0]!.trackId, incident[0]!.end),
          endSegForPort(incident[1]!.trackId, incident[1]!.end),
        );
      }
    }

    // 3. Connected components of LogicalSegments -> SignalBlocks
    let nextBlockId = 1;
    const segToBlock = new Map<LogicalSegmentId, BlockId>();
    const blocks = new Map<BlockId, SignalBlock>();

    for (const segId of rawSegs.keys()) {
      if (segToBlock.has(segId)) continue;
      const blockId = nextBlockId++ as BlockId;
      const memberSegs: LogicalSegmentId[] = [];
      const queue: LogicalSegmentId[] = [segId];
      segToBlock.set(segId, blockId);

      while (queue.length > 0) {
        const cur = queue.shift()!;
        memberSegs.push(cur);
        for (const nbr of adj.get(cur)!) {
          if (!segToBlock.has(nbr)) {
            segToBlock.set(nbr, blockId);
            queue.push(nbr);
          }
        }
      }
      blocks.set(blockId, { id: blockId, segmentIds: memberSegs });
    }

    const segments = new Map<LogicalSegmentId, LogicalSegment>();
    const segmentsByTrack = new Map<TrackId, LogicalSegment[]>();
    for (const [trackId, list] of rawByTrack.entries()) {
      const built: LogicalSegment[] = list.map((r) => {
        const seg: LogicalSegment = {
          id: r.id,
          trackId: r.trackId,
          sMin: r.sMin,
          sMax: r.sMax,
          blockId: segToBlock.get(r.id)!,
        };
        segments.set(seg.id, seg);
        return seg;
      });
      segmentsByTrack.set(trackId, built);
    }

    // 4. Bind each signal to its ahead Block and initialize O(1) deadlock score to n/2
    const states = new Map<SignalId, SignalRuntimeState>();
    for (const sig of map.allSignals()) {
      const trackSegs = segmentsByTrack.get(sig.trackId) ?? [];
      let aheadSeg: LogicalSegment | undefined;
      if (sig.direction === 1) {
        aheadSeg = trackSegs.find((seg) => Math.abs(seg.sMin - sig.s) <= EPS);
      } else {
        aheadSeg = trackSegs.find((seg) => Math.abs(seg.sMax - sig.s) <= EPS);
      }
      const prevScore = options?.previousScores?.get(sig.id);
      states.set(sig.id, {
        signal: sig,
        aheadBlockId: aheadSeg?.blockId ?? null,
        aspect: "GREEN",
        openScore: prevScore ?? windowTicks / 2,
      });
    }

    return new SignalSystem(
      map.revision,
      windowTicks,
      segments,
      segmentsByTrack,
      blocks,
      states,
      signalsByTrack,
    );
  }

  /**
   * Re-evaluate signal aspects from current OccupancyIndex and update O(1) EWMA deadlock score.
   */
  update(occupancy: OccupancyIndex, advanceStats: boolean): void {
    const occupiedBlocks = new Set<BlockId>();
    for (const seg of this.segments.values()) {
      if (occupiedBlocks.has(seg.blockId)) continue;
      if (occupancy.isSpanOccupied(seg.trackId, seg.sMin, seg.sMax)) {
        occupiedBlocks.add(seg.blockId);
      }
    }

    const decay = (this.windowTicks - 1) / this.windowTicks;
    for (const state of this.states.values()) {
      const isOccupied = state.aheadBlockId !== null && occupiedBlocks.has(state.aheadBlockId);
      state.aspect = isOccupied ? "RED" : "GREEN";
      if (advanceStats) {
        state.openScore = state.openScore * decay + (state.aspect === "GREEN" ? 1 : 0);
      }
    }
  }

  /**
   * Zero-copy LogicalOverlay: blocks opposite-direction traversal on tracks with a oneWay signal.
   * Back-transparent signals (oneWay = false) impose zero routing restriction.
   */
  createRoutingOverlay(): LogicalOverlay {
    return {
      isEdgePassable: (edge) => {
        if (edge.kind !== "track") return true;
        const sigs = this.signalsByTrack.get(edge.trackId);
        if (!sigs) return true;
        for (const sig of sigs) {
          if (sig.oneWay && sig.direction !== edge.direction) {
            return false;
          }
        }
        return true;
      },
      extraCost: () => 0,
    };
  }

  /**
   * Consumer stop check along a single PhysicalTrack move from `fromS` to `toS`.
   * Returns the earliest blocking signal `s` to stop at, or `null` if clear.
   * - Forward (same direction): stops at RED signals.
   * - Backward (opposite direction): ignored if back-transparent; stops if oneWay.
   */
  findBlockingSignalS(
    trackId: TrackId,
    direction: Direction,
    fromS: number,
    toS: number,
  ): number | null {
    const sigs = this.signalsByTrack.get(trackId);
    if (!sigs || sigs.length === 0) return null;

    let stopS: number | null = null;
    for (const sig of sigs) {
      const isForward = sig.direction === direction;
      const state = this.states.get(sig.id);
      const blocks = isForward ? state?.aspect === "RED" : sig.oneWay;
      if (!blocks) continue;

      const inRange =
        direction === 1
          ? sig.s >= fromS - EPS && sig.s <= toS + EPS
          : sig.s <= fromS + EPS && sig.s >= toS - EPS;
      if (!inRange) continue;

      if (
        stopS === null ||
        (direction === 1 ? sig.s < stopS : sig.s > stopS)
      ) {
        stopS = sig.s;
      }
    }
    return stopS;
  }

  getSegmentsForTrack(trackId: TrackId): readonly LogicalSegment[] {
    return this.segmentsByTrack.get(trackId) ?? [];
  }

  allBlocks(): readonly SignalBlock[] {
    return [...this.blocks.values()];
  }

  getSignalState(id: SignalId): SignalRuntimeState | undefined {
    return this.states.get(id);
  }

  getOpenDutyRatio(id: SignalId): number {
    const state = this.states.get(id);
    if (!state) return 0;
    return state.openScore / this.windowTicks;
  }

  exportScores(): Map<SignalId, number> {
    const out = new Map<SignalId, number>();
    for (const [id, st] of this.states.entries()) {
      out.set(id, st.openScore);
    }
    return out;
  }

  toStaticSnapshots(physical: PhysicalLayer): StaticSignalSnapshot[] {
    const out: StaticSignalSnapshot[] = [];
    for (const state of this.states.values()) {
      const { signal } = state;
      const pose = physical.getPoseAt(signal.trackId, signal.s, signal.direction);
      out.push({
        id: signal.id,
        trackId: signal.trackId,
        position: pose.position,
        heading: pose.heading,
        oneWay: signal.oneWay,
      });
    }
    return out;
  }

  toFrameSnapshots(): SignalFrameSnapshot[] {
    const out: SignalFrameSnapshot[] = [];
    for (const state of this.states.values()) {
      out.push({
        id: state.signal.id,
        aspect: state.aspect,
        openDutyRatio: state.openScore / this.windowTicks,
      });
    }
    return out;
  }
}

export type { MapNodeId };
