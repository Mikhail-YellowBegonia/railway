import {
  advancePlanCursor,
  buildPlanStepIntent,
  identityNounResolver,
  type NounResolver,
  type RouteTicket,
} from "./dispatch/plan.js";
import { TopologicalRouteSolver, type RouteSolver } from "./dispatch/solver.js";
import { RouteConsumer } from "./motion/consumer.js";
import type { RoutePlan } from "./routing/pathfinder.js";
import { OccupancyIndex } from "./signal/occupancy.js";
import { SignalSystem } from "./signal/system.js";
import type { WorldMap } from "./track/map.js";
import { PhysicalLayer } from "./track/physical.js";
import { TopologyGraph } from "./track/topology.js";
import type {
  CommandResult,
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
} from "./wagon/consist.js";
import { WagonRegistry, type CouplerPort } from "./wagon/registry.js";

interface ActiveJob {
  readonly ticket: RouteTicket;
  readonly route: RoutePlan;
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
  private readonly deadlockWindowTicks?: number;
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
    this.signals = SignalSystem.buildFrom(
      this.map,
      this.physical,
      this.deadlockWindowTicks !== undefined ? { windowTicks: this.deadlockWindowTicks } : undefined,
    );
    this.signals.update(OccupancyIndex.buildFrom(this.registry), false);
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

    // Gate #1: Evaluate signal aspects & update O(1) deadlock stats before motion
    this.signals.update(OccupancyIndex.buildFrom(this.registry), true);
    const signalOverlay = this.signals.createRoutingOverlay();
    const signalStopCheck = (trackId: TrackId, dir: 1 | -1, fromS: number, toS: number) =>
      this.signals.findBlockingSignalS(trackId, dir, fromS, toS);

    const consists = deriveAllConsists(this.registry);
    const liveKeys = new Set(consists.map((c) => c.key));
    for (const key of this.activeJobs.keys()) {
      if (!liveKeys.has(key)) {
        this.activeJobs.delete(key);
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

        if (intent.kind === "idle") {
          continue;
        }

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
          this.reportedErrors.delete(consist.key);
          events.push({
            time: this._simTime,
            kind: "SLEPT",
            detail: `Control car ${active.id} entered SLEEP`,
          });
          continue;
        }

        if (intent.kind === "awake") {
          // Rule 5: AWAKE arms a pending wake that takes effect on the subsequent DECOUPLE.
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

          // Rule 3: offset is signed non-zero relative to active control car position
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
          advancePlanCursor(active);
          this.reportedErrors.delete(consist.key);

          // Rule 5: Apply armed AWAKE to the detached half in the SAME tick.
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

        // Step 2: RouteTicket -> RoutePlan (with oneWay signal overlay)
        const solved = this.solver.solve(intent.ticket, this.physical, this.topology, signalOverlay);
        if (!solved.ok) {
          this.emitErrorOnce(consist.key, solved.errorKind, solved.reason, events);
          continue;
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

      // Step 3: RoutePlan -> Motion consumption
      const job = this.activeJobs.get(consist.key);
      if (!job) continue;

      const stepEvents = job.consumer.step(
        dt,
        this._simTime,
        this.registry,
        this.physical,
        signalStopCheck,
      );
      events.push(...stepEvents);

      if (job.consumer.status === "arrived") {
        this.activeJobs.delete(consist.key);
        const controlWagon = this.registry.getWagon(job.ticket.controlWagonId);

        if (job.couplePort) {
          const target = job.couplePort;
          const updatedConsist = deriveConsistForWagon(this.registry, job.ticket.anchorWagonId);
          const targetConsist = deriveConsistForWagon(this.registry, target.wagonId);

          // Drop any active job on the target consist before merging
          this.activeJobs.delete(targetConsist.key);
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

          // Rule 6: Immediate non-fatal error if merged consist now has > 1 awake control car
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
      }
    }

    // Refresh aspects post-motion (without double-counting EWMA stats) so snapshots are up to date
    this.signals.update(OccupancyIndex.buildFrom(this.registry), false);
    return events;
  }

  getSnapshot(): WorldSnapshot {
    this.syncMapIfNeeded();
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
      staticWorld: this.physical.toStaticSnapshot(this.signals.toStaticSnapshots(this.physical)),
      frame: {
        simTime: this._simTime,
        tickCount: this._tickCount,
        paused: this._paused,
        wagons: buildWagonSnapshots(this.registry, this.physical),
        signals: this.signals.toFrameSnapshots(),
        activeRoutes,
      },
    };
  }

  private syncMapIfNeeded(): void {
    if (this.map.revision === this.topology.revision) {
      return;
    }
    const prevScores = this.signals.exportScores();
    this.physical = PhysicalLayer.buildFrom(this.map);
    this.topology = TopologyGraph.buildFrom(this.map, this.physical);
    this.signals = SignalSystem.buildFrom(this.map, this.physical, {
      ...(this.deadlockWindowTicks !== undefined ? { windowTicks: this.deadlockWindowTicks } : {}),
      previousScores: prevScores,
    });
    this.signals.update(OccupancyIndex.buildFrom(this.registry), false);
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
