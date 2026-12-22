import {
  advancePlanCursor,
  buildPlanStepIntent,
  identityNounResolver,
  type NounResolver,
  type RouteTicket,
} from "./dispatch/plan.js";
import { TopologicalRouteSolver, type RouteSolver } from "./dispatch/solver.js";
import { RouteConsumer, type SignalGateDecision } from "./motion/consumer.js";
import { composeOverlays } from "./routing/logical.js";
import type { RoutePlan } from "./routing/pathfinder.js";
import { OccupancyIndex } from "./signal/occupancy.js";
import { ReservationTable } from "./signal/reservation.js";
import { SignalSystem } from "./signal/system.js";
import type { MapNodeId, WorldMap } from "./track/map.js";
import { PhysicalLayer } from "./track/physical.js";
import { TopologyGraph } from "./track/topology.js";
import type {
  CommandResult,
  LogicalSegmentId,
  SimCommand,
  SimEvent,
  TicketId,
  TrackId,
  WorldSnapshot,
} from "./types.js";
import {
  buildWagonSnapshots,
  deriveAllConsists,
  deriveConsistForWagon,
  reverseConsist,
  type ConsistView,
} from "./wagon/consist.js";
import { WagonRegistry, type CouplerPort } from "./wagon/registry.js";

interface ActiveJob {
  readonly ticket: RouteTicket;
  route: RoutePlan;
  readonly consumer: RouteConsumer;
  readonly couplePort?: CouplerPort;
}

export interface SimulationEngineOptions {
  readonly map: WorldMap;
  readonly registry?: WagonRegistry;
  readonly resolver?: NounResolver;
  readonly solver?: RouteSolver;
  readonly defaultSpeed?: number;
  readonly deadlockWindowTicks?: number;
  /** Number of signal-bounded intervals to reserve ahead (default n = 1). */
  readonly reservationIntervals?: number;
}

/**
 * Headless simulation engine exposing the 3 lightweight frontend boundaries:
 *   dispatch(cmd) / tick(dt) / getSnapshot()
 */
export class SimulationEngine {
  readonly map: WorldMap;
  readonly registry: WagonRegistry;
  private physical: PhysicalLayer;
  private topology: TopologyGraph;
  private signals: SignalSystem;
  private readonly reservations = new ReservationTable();
  private readonly deadlockWindowTicks?: number;
  private readonly reservationIntervals: number;
  private readonly resolver: NounResolver;
  private readonly solver: RouteSolver;
  private readonly defaultSpeed: number;

  private readonly activeJobs = new Map<string, ActiveJob>();
  private readonly reportedErrors = new Map<string, string>();
  private nextTicketId = 1;
  private _simTime = 0;
  private _tickCount = 0;
  private _paused = false;

  constructor(options: SimulationEngineOptions) {
    this.map = options.map;
    this.registry = options.registry ?? new WagonRegistry();
    this.physical = PhysicalLayer.buildFrom(this.map);
    this.topology = TopologyGraph.buildFrom(this.map, this.physical);
    if (options.deadlockWindowTicks !== undefined) {
      this.deadlockWindowTicks = options.deadlockWindowTicks;
    }
    this.reservationIntervals = Math.max(1, options.reservationIntervals ?? 1);
    this.signals = SignalSystem.buildFrom(
      this.map,
      this.physical,
      this.deadlockWindowTicks !== undefined ? { windowTicks: this.deadlockWindowTicks } : undefined,
    );
    this.signals.update(OccupancyIndex.buildFrom(this.registry), false, this.reservations);
    this.resolver = options.resolver ?? identityNounResolver;
    this.solver = options.solver ?? new TopologicalRouteSolver();
    this.defaultSpeed = options.defaultSpeed ?? 15;
  }

  get simTime(): number {
    return this._simTime;
  }

  get tickCount(): number {
    return this._tickCount;
  }

  get paused(): boolean {
    return this._paused;
  }

  getPhysical(): PhysicalLayer {
    this.syncMapIfNeeded();
    return this.physical;
  }

  getTopology(): TopologyGraph {
    this.syncMapIfNeeded();
    return this.topology;
  }

  getSignals(): SignalSystem {
    this.syncMapIfNeeded();
    return this.signals;
  }

  getReservations(): ReservationTable {
    return this.reservations;
  }

  dispatch(cmd: SimCommand): CommandResult {
    switch (cmd.type) {
      case "NOOP":
        return { ok: true };
      case "SET_PAUSED":
        this._paused = cmd.paused;
        return { ok: true };
      case "ASSIGN_PLAN": {
        const wagon = this.registry.getWagon(cmd.wagonId);
        if (!wagon) {
          return { ok: false, message: `Wagon ${cmd.wagonId} not found` };
        }
        if (!wagon.isControlCar) {
          return { ok: false, message: `Wagon ${cmd.wagonId} is not a control car` };
        }
        wagon.plan = [...cmd.plan];
        wagon.planCursor = 0;
        wagon.pendingAwake = null;
        const consist = deriveConsistForWagon(this.registry, wagon.id);
        this.activeJobs.delete(consist.key);
        this.reservations.releaseConsist(consist.key);
        this.reportedErrors.delete(consist.key);
        return { ok: true };
      }
    }
  }

  tick(dt: number): SimEvent[] {
    if (this._paused || dt <= 0) {
      return [];
    }
    return this.executeTick(dt);
  }

  /** Advance exactly one fixed-dt tick even when paused (for step-by-step debugging). */
  stepOnce(dt: number): SimEvent[] {
    if (dt <= 0) {
      return [];
    }
    return this.executeTick(dt);
  }

  private executeTick(dt: number): SimEvent[] {
    this.syncMapIfNeeded();
    this._simTime += dt;
    this._tickCount += 1;
    const events: SimEvent[] = [];

    const initialOccupancy = OccupancyIndex.buildFrom(this.registry);
    this.signals.update(initialOccupancy, true, this.reservations);
    const signalOverlay = this.signals.createRoutingOverlay();

    const consists = deriveAllConsists(this.registry);
    const liveKeys = new Set(consists.map((c) => c.key));
    for (const key of this.activeJobs.keys()) {
      if (!liveKeys.has(key)) {
        this.activeJobs.delete(key);
        this.reservations.releaseConsist(key);
      }
    }

    const handledWagons = new Set<number>();

    for (const initialConsist of consists) {
      if (initialConsist.members.some((m) => handledWagons.has(m.wagon.id))) {
        continue;
      }

      const consist = deriveConsistForWagon(this.registry, initialConsist.members[0]!.wagon.id);

      // Rule 6: At most 1 awake control car per consist; abort immediately on conflict.
      if (consist.hasAwakeConflict) {
        this.activeJobs.delete(consist.key);
        this.reservations.releaseConsist(consist.key);
        const ids = consist.awakeControlCars.map((w) => w.id).join(", ");
        this.emitErrorOnce(
          consist.key,
          "CONSIST_CONFLICT",
          `Consist ${consist.key} has multiple awake control cars: [${ids}]`,
          events,
        );
        continue;
      }

      const existingJob = this.activeJobs.get(consist.key);

      if (!existingJob) {
        const intent = buildPlanStepIntent(
          consist,
          this.registry,
          this.topology.revision,
          () => this.nextTicketId++ as TicketId,
          this.resolver,
        );

        if (intent.kind === "idle") continue;

        if (intent.kind === "conflict") {
          this.emitErrorOnce(consist.key, "CONSIST_CONFLICT", intent.reason, events);
          continue;
        }

        if (intent.kind === "error") {
          this.emitErrorOnce(consist.key, "PLAN_ERROR", intent.reason, events);
          continue;
        }

        if (intent.kind === "sleep") {
          const active = consist.activeControlCar!;
          active.awake = false;
          advancePlanCursor(active);
          this.reservations.releaseConsist(consist.key);
          this.reportedErrors.delete(consist.key);
          events.push({
            time: this._simTime,
            kind: "SLEPT",
            detail: `Control car ${active.id} entered SLEEP`,
          });
          continue;
        }

        if (intent.kind === "awake") {
          const active = consist.activeControlCar!;
          active.pendingAwake = intent.target;
          advancePlanCursor(active);
          this.reportedErrors.delete(consist.key);
          continue;
        }

        if (intent.kind === "reverse") {
          const active = consist.activeControlCar!;
          reverseConsist(this.registry, consist.members[0]!.wagon.id);
          advancePlanCursor(active);
          this.reservations.releaseConsist(consist.key);
          this.reportedErrors.delete(consist.key);
          events.push({
            time: this._simTime,
            kind: "REVERSED",
            detail: `Consist ${consist.key} reversed by plan`,
          });
          continue;
        }

        if (intent.kind === "decouple") {
          const active = consist.activeControlCar!;
          const { offset } = intent;

          if (!Number.isInteger(offset) || offset === 0) {
            this.emitErrorOnce(
              consist.key,
              "PLAN_ERROR",
              `Invalid DECOUPLE offset=${offset}: must be a non-zero integer`,
              events,
            );
            continue;
          }

          const locoIdx = consist.members.findIndex((m) => m.wagon.id === active.id);
          const leftIdx = offset > 0 ? locoIdx + offset - 1 : locoIdx + offset;
          const rightIdx = leftIdx + 1;

          if (leftIdx < 0 || rightIdx >= consist.members.length) {
            this.emitErrorOnce(
              consist.key,
              "PLAN_ERROR",
              `DECOUPLE offset=${offset} out of range (locoIdx=${locoIdx}, count=${consist.members.length})`,
              events,
            );
            continue;
          }

          const leftWagon = consist.members[leftIdx]!.wagon;
          const rightWagon = consist.members[rightIdx]!.wagon;
          this.registry.decouple(leftWagon.id, rightWagon.id);
          this.reservations.releaseConsist(consist.key);
          advancePlanCursor(active);
          this.reportedErrors.delete(consist.key);

          const pendingAwake = active.pendingAwake;
          active.pendingAwake = null;
          if (pendingAwake !== null) {
            const detachedSeed = offset > 0 ? rightWagon.id : leftWagon.id;
            const detachedConsist = deriveConsistForWagon(this.registry, detachedSeed);
            if (pendingAwake === "detached") {
              const sleepers = detachedConsist.members
                .map((m) => m.wagon)
                .filter((w) => w.isControlCar && !w.awake);
              if (sleepers.length === 1) {
                sleepers[0]!.awake = true;
                events.push({
                  time: this._simTime,
                  kind: "AWOKE",
                  detail: `Control car ${sleepers[0]!.id} woke up on decouple`,
                });
              } else if (sleepers.length > 1) {
                this.emitErrorOnce(
                  detachedConsist.key,
                  "CONSIST_CONFLICT",
                  `Ambiguous AWAKE: detached consist ${detachedConsist.key} has ${sleepers.length} sleeping control cars`,
                  events,
                );
              }
            } else {
              const targetWagon = detachedConsist.members.find((m) => m.wagon.id === pendingAwake)?.wagon;
              if (targetWagon && targetWagon.isControlCar) {
                targetWagon.awake = true;
                events.push({
                  time: this._simTime,
                  kind: "AWOKE",
                  detail: `Control car ${targetWagon.id} woke up on decouple`,
                });
              } else {
                this.emitErrorOnce(
                  detachedConsist.key,
                  "PLAN_ERROR",
                  `AWAKE target wagon ${pendingAwake} not found as control car in detached consist`,
                  events,
                );
              }
            }
          }

          for (const m of consist.members) handledWagons.add(m.wagon.id);
          events.push({
            time: this._simTime,
            kind: "DECOUPLED",
            detail: `Consist ${consist.key} decoupled between ${leftWagon.id} and ${rightWagon.id} (offset=${offset})`,
          });
          continue;
        }

        // Gate #2 Step 1 & 2: Try Current Reachability first, fall back to Theoretical Reachability
        const liveOcc = OccupancyIndex.buildFrom(this.registry);
        const currentOverlay = composeOverlays(
          signalOverlay,
          this.reservations.createCurrentReachabilityOverlay(
            consist.key,
            liveOcc,
            this.signals,
            this.map,
          ),
        );

        let solved = this.solver.solve(intent.ticket, this.physical, this.topology, currentOverlay);
        let reservedInitial = false;
        if (solved.ok) {
          const horizon = this.signals.sliceRouteHorizon(
            solved.route,
            this.physical,
            this.map,
            this.reservationIntervals,
          );
          if (
            this.reservations.canReserve(
              consist.key,
              horizon.segmentIds,
              horizon.junctionNodeIds,
              liveOcc,
              this.signals,
            )
          ) {
            this.reservations.reserve(consist.key, horizon.segmentIds, horizon.junctionNodeIds);
            reservedInitial = true;
          }
        }

        if (!solved.ok) {
          // Fallback to Theoretical Reachability (no occupancy/reservation)
          solved = this.solver.solve(intent.ticket, this.physical, this.topology, signalOverlay);
          if (!solved.ok) {
            this.emitErrorOnce(consist.key, solved.errorKind, solved.reason, events);
            continue;
          }
        } else if (!reservedInitial) {
          // Route exists theoretically; reserve only the segments up to the first signal if free
          const horizon = this.signals.sliceRouteHorizon(
            solved.route,
            this.physical,
            this.map,
            1,
          );
          if (
            this.reservations.canReserve(
              consist.key,
              horizon.segmentIds,
              horizon.junctionNodeIds,
              liveOcc,
              this.signals,
            )
          ) {
            this.reservations.reserve(consist.key, horizon.segmentIds, horizon.junctionNodeIds);
          }
        }

        this.reportedErrors.delete(consist.key);
        const consumer = new RouteConsumer(
          intent.ticket.anchorWagonId,
          solved.route,
          this.physical,
          this.defaultSpeed,
        );
        const job: ActiveJob =
          solved.couplePort !== undefined
            ? { ticket: intent.ticket, route: solved.route, consumer, couplePort: solved.couplePort }
            : { ticket: intent.ticket, route: solved.route, consumer };
        this.activeJobs.set(consist.key, job);
      }

      // Step 3: RoutePlan -> Motion consumption with PBS signal gate
      const job = this.activeJobs.get(consist.key);
      if (!job) continue;

      const signalGate = (
        trackId: TrackId,
        dir: 1 | -1,
        fromS: number,
        toS: number,
      ): SignalGateDecision => {
        const encounter = this.signals.findEncounteredSignal(trackId, dir, fromS, toS);
        if (!encounter) return { action: "pass" };

        const { signal, isForward } = encounter;
        if (!isForward) {
          // Back-impassable oneWay signal
          return { action: "stop", stopS: signal.s };
        }

        const existingRes = this.reservations.getConsistReservation(consist.key);
        if (existingRes?.grantedSignalIds.has(signal.id)) {
          return { action: "pass" };
        }

        // Gate #2: At a forward signal, run Current Reachability -> slice n intervals -> reserve!
        const liveOcc = OccupancyIndex.buildFrom(this.registry);
        const currentOverlay = composeOverlays(
          signalOverlay,
          this.reservations.createCurrentReachabilityOverlay(
            consist.key,
            liveOcc,
            this.signals,
            this.map,
          ),
        );
        const signalTicket: RouteTicket = {
          ...job.ticket,
          start: { trackId: signal.trackId, s: signal.s, direction: signal.direction },
        };

        const actual = this.solver.solve(signalTicket, this.physical, this.topology, currentOverlay);
        if (actual.ok) {
          const horizon = this.signals.sliceRouteHorizon(
            actual.route,
            this.physical,
            this.map,
            this.reservationIntervals,
            signal.id,
          );
          if (
            this.reservations.canReserve(
              consist.key,
              horizon.segmentIds,
              horizon.junctionNodeIds,
              liveOcc,
              this.signals,
            )
          ) {
            this.reservations.reserve(
              consist.key,
              horizon.segmentIds,
              horizon.junctionNodeIds,
              signal.id,
            );
            const alreadyAtSignal = Math.abs(signal.s - fromS) <= 1e-6;
            const tracksChanged = !sameRouteTracks(job.route, actual.route);
            if (tracksChanged) {
              job.route = actual.route;
              if (alreadyAtSignal) {
                return { action: "reroute", route: actual.route };
              }
              // Advance precisely to signal.s first; next tick will seamlessly take the rerouted path
              return { action: "stop", stopS: signal.s };
            }
            return { action: "pass" };
          }
        } else {
          // Fallback: check Theoretical Reachability to distinguish temporary wait vs real ROUTE_ERROR
          const theoretical = this.solver.solve(
            signalTicket,
            this.physical,
            this.topology,
            signalOverlay,
          );
          if (!theoretical.ok) {
            this.emitErrorOnce(consist.key, theoretical.errorKind, theoretical.reason, events);
          }
        }

        return { action: "stop", stopS: signal.s };
      };

      const stepEvents = job.consumer.step(
        dt,
        this._simTime,
        this.registry,
        this.physical,
        signalGate,
      );
      events.push(...stepEvents);

      // Progressive tail-release: immediately free segments & junctions cleared by the tail
      const postConsist = deriveConsistForWagon(this.registry, job.ticket.anchorWagonId);
      this.pruneClearedReservations(postConsist, job.consumer);

      if (job.consumer.status === "arrived") {
        this.activeJobs.delete(consist.key);
        this.reservations.releaseConsist(consist.key);
        const controlWagon = this.registry.getWagon(job.ticket.controlWagonId);

        if (job.couplePort) {
          const target = job.couplePort;
          const updatedConsist = deriveConsistForWagon(this.registry, job.ticket.anchorWagonId);
          const targetConsist = deriveConsistForWagon(this.registry, target.wagonId);

          this.activeJobs.delete(targetConsist.key);
          this.reservations.releaseConsist(targetConsist.key);
          this.registry.couple(updatedConsist.leadingEnd, target);

          if (controlWagon) {
            advancePlanCursor(controlWagon);
          }

          const merged = deriveConsistForWagon(this.registry, job.ticket.anchorWagonId);
          for (const m of merged.members) handledWagons.add(m.wagon.id);

          events.push({
            time: this._simTime,
            kind: "COUPLED",
            detail: `Consist ${updatedConsist.key} coupled to wagon ${target.wagonId} (${target.end})`,
          });

          if (merged.hasAwakeConflict) {
            const ids = merged.awakeControlCars.map((w) => w.id).join(", ");
            this.emitErrorOnce(
              merged.key,
              "CONSIST_CONFLICT",
              `Consist ${merged.key} formed with multiple awake control cars: [${ids}]`,
              events,
            );
          }
        } else if (controlWagon) {
          advancePlanCursor(controlWagon);
        }
      } else if (job.consumer.status === "blocked") {
        this.activeJobs.delete(consist.key);
        this.reservations.releaseConsist(consist.key);
      }
    }

    this.signals.update(OccupancyIndex.buildFrom(this.registry), false, this.reservations);
    return events;
  }

  getSnapshot(): WorldSnapshot {
    this.syncMapIfNeeded();
    const occupancy = OccupancyIndex.buildFrom(this.registry);
    const activeRoutes: Array<{
      readonly consistKey: string;
      readonly trackIds: readonly TrackId[];
      readonly status: string;
    }> = [];

    for (const [consistKey, job] of this.activeJobs.entries()) {
      activeRoutes.push({
        consistKey,
        trackIds: extractRouteTrackIds(job.route),
        status: job.consumer.status,
      });
    }

    return {
      staticWorld: this.physical.toStaticSnapshot(
        this.signals.toStaticSnapshots(this.physical),
        this.topology.toDebugSnapshot(this.physical, this.map),
      ),
      frame: {
        simTime: this._simTime,
        tickCount: this._tickCount,
        paused: this._paused,
        wagons: buildWagonSnapshots(this.registry, this.physical),
        signals: this.signals.toFrameSnapshots(),
        activeRoutes,
        logicalDebug: this.signals.toLogicalDebugSnapshot(
          this.physical,
          occupancy,
          this.reservations,
          this.map,
        ),
      },
    };
  }

  private pruneClearedReservations(consist: ConsistView, consumer: RouteConsumer): void {
    const keepSegments = new Set<LogicalSegmentId>();
    const keepJunctions = new Set<MapNodeId>();

    // Keep segments currently occupied by the consist body
    for (const seg of consist.trail) {
      const sMin = Math.min(seg.startS, seg.endS);
      const sMax = Math.max(seg.startS, seg.endS);
      for (const id of this.signals.findOverlappingSegmentIds(seg.trackId, sMin, sMax)) {
        keepSegments.add(id);
      }
    }
    // Keep junctions currently straddled by the consist body
    for (let i = 1; i < consist.trail.length; i++) {
      const prevTrack = this.physical.getTrack(consist.trail[i - 1]!.trackId);
      const curTrack = this.physical.getTrack(consist.trail[i]!.trackId);
      if (prevTrack && curTrack) {
        const shared = findSharedNode(prevTrack.nodeA, prevTrack.nodeB, curTrack.nodeA, curTrack.nodeB);
        if (shared !== null && this.map.getIncidentPorts(shared).length >= 3) {
          keepJunctions.add(shared);
        }
      }
    }

    // Keep segments & junctions still ahead in the remaining route
    const remSpans = consumer.remainingMoveSpans();
    for (const span of remSpans) {
      const sMin = Math.min(span.startS, span.endS);
      const sMax = Math.max(span.startS, span.endS);
      for (const id of this.signals.findOverlappingSegmentIds(span.trackId, sMin, sMax)) {
        keepSegments.add(id);
      }
    }
    for (let i = 0; i < remSpans.length; i++) {
      const prevTrackId =
        i === 0 ? consist.headPoint.trackId : remSpans[i - 1]!.trackId;
      const curTrackId = remSpans[i]!.trackId;
      if (prevTrackId !== curTrackId) {
        const prevTrack = this.physical.getTrack(prevTrackId);
        const curTrack = this.physical.getTrack(curTrackId);
        if (prevTrack && curTrack) {
          const shared = findSharedNode(prevTrack.nodeA, prevTrack.nodeB, curTrack.nodeA, curTrack.nodeB);
          if (shared !== null && this.map.getIncidentPorts(shared).length >= 3) {
            keepJunctions.add(shared);
          }
        }
      }
    }

    this.reservations.retainOnly(consist.key, keepSegments, keepJunctions);
  }

  private syncMapIfNeeded(): void {
    if (this.map.revision === this.topology.revision) {
      return;
    }
    const prevScores = this.signals.exportScores();
    this.physical = PhysicalLayer.buildFrom(this.map);
    this.topology = TopologyGraph.buildFrom(this.map, this.physical);
    this.reservations.clearAll();
    this.signals = SignalSystem.buildFrom(this.map, this.physical, {
      ...(this.deadlockWindowTicks !== undefined ? { windowTicks: this.deadlockWindowTicks } : {}),
      previousScores: prevScores,
    });
    this.signals.update(OccupancyIndex.buildFrom(this.registry), false, this.reservations);
    for (const [key, job] of this.activeJobs.entries()) {
      if (job.ticket.topologyRevision !== this.topology.revision) {
        this.activeJobs.delete(key);
      }
    }
  }

  private emitErrorOnce(
    consistKey: string,
    kind: string,
    detail: string,
    events: SimEvent[],
  ): void {
    const signature = `${kind}:${detail}`;
    if (this.reportedErrors.get(consistKey) === signature) {
      return;
    }
    this.reportedErrors.set(consistKey, signature);
    events.push({ time: this._simTime, kind, detail });
  }
}

function findSharedNode(
  a1: MapNodeId,
  b1: MapNodeId,
  a2: MapNodeId,
  b2: MapNodeId,
): MapNodeId | null {
  if (a1 === a2 || a1 === b2) return a1;
  if (b1 === a2 || b1 === b2) return b1;
  return null;
}

function sameRouteTracks(a: RoutePlan, b: RoutePlan): boolean {
  const ta = extractRouteTrackIds(a);
  const tb = extractRouteTrackIds(b);
  if (ta.length !== tb.length) return false;
  for (let i = 0; i < ta.length; i++) {
    if (ta[i] !== tb[i]) return false;
  }
  return true;
}

function extractRouteTrackIds(route: RoutePlan): TrackId[] {
  const ids: TrackId[] = [];
  if (route.kind === "same-track") {
    ids.push(route.segment.trackId);
    return ids;
  }
  ids.push(route.headExit.trackId);
  for (const edge of route.graphEdges) {
    if (edge.kind === "track" && ids[ids.length - 1] !== edge.trackId) {
      ids.push(edge.trackId);
    }
  }
  if (ids[ids.length - 1] !== route.tailApproach.trackId) {
    ids.push(route.tailApproach.trackId);
  }
  return ids;
}
