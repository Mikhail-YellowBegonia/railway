import type { RoutePlan } from "../routing/pathfinder.js";
import type { PhysicalLayer } from "../track/physical.js";
import type { Direction, SimEvent, TrackId, WagonId } from "../types.js";
import { applyConsistTrail, deriveConsistForWagon, reverseConsist } from "../wagon/consist.js";
import type { WagonRegistry } from "../wagon/registry.js";
import { advanceTrail, type TrailSegment } from "../wagon/trail.js";

export type ConsumerStatus = "moving" | "waiting-signal" | "arrived" | "blocked";

export type SignalGateDecision =
  | { readonly action: "pass" }
  | { readonly action: "stop"; readonly stopS: number }
  | { readonly action: "reroute"; readonly route: RoutePlan };

export type SignalStopCheck = (
  trackId: TrackId,
  direction: Direction,
  fromS: number,
  toS: number,
) => SignalGateDecision;

type ExecStep =
  | {
      readonly kind: "move";
      readonly trackId: TrackId;
      readonly direction: Direction;
      currentS: number;
      readonly endS: number;
    }
  | {
      readonly kind: "reverse";
      readonly trackId: TrackId;
      readonly fromDirection: Direction;
      readonly toDirection: Direction;
    };

const EPS = 1e-9;

/**
 * Constant-speed RoutePlan consumer (decoupled from path generation).
 * Instant stop to 0 speed is allowed; later replaceable by a physics-based consumer.
 */
export class RouteConsumer {
  readonly anchorWagonId: WagonId;
  readonly speed: number;
  private steps: ExecStep[];
  private _status: ConsumerStatus;

  constructor(anchorWagonId: WagonId, route: RoutePlan, physical: PhysicalLayer, speed: number) {
    if (speed <= 0) {
      throw new Error(`Consumer speed must be > 0 (got ${speed})`);
    }
    this.anchorWagonId = anchorWagonId;
    this.speed = speed;
    this.steps = flattenRoute(route, physical);
    this._status = this.steps.length === 0 ? "arrived" : "moving";
  }

  get status(): ConsumerStatus {
    return this._status;
  }

  get currentSpeed(): number {
    return this._status === "moving" ? this.speed : 0;
  }

  remainingMoveSpans(): ReadonlyArray<{
    readonly trackId: TrackId;
    readonly direction: Direction;
    readonly startS: number;
    readonly endS: number;
  }> {
    const out: Array<{
      readonly trackId: TrackId;
      readonly direction: Direction;
      readonly startS: number;
      readonly endS: number;
    }> = [];
    for (const step of this.steps) {
      if (step.kind === "move") {
        out.push({
          trackId: step.trackId,
          direction: step.direction,
          startS: step.currentS,
          endS: step.endS,
        });
      }
    }
    return out;
  }

  replaceRoute(route: RoutePlan, physical: PhysicalLayer): void {
    this.steps = flattenRoute(route, physical);
    this._status = this.steps.length === 0 ? "arrived" : "moving";
  }

  step(
    dt: number,
    simTime: number,
    registry: WagonRegistry,
    physical: PhysicalLayer,
    signalStopCheck?: SignalStopCheck,
  ): SimEvent[] {
    const events: SimEvent[] = [];
    if ((this._status !== "moving" && this._status !== "waiting-signal") || dt <= 0) {
      return events;
    }

    let budget = this.speed * dt;
    let consist = deriveConsistForWagon(registry, this.anchorWagonId);

    while (this.steps.length > 0 && budget > EPS) {
      const next = this.steps[0]!;

      if (next.kind === "move") {
        const rem = Math.abs(next.endS - next.currentS);
        if (rem <= EPS) {
          this.steps.shift();
          continue;
        }
        const plannedAdvance = Math.min(budget, rem);
        const plannedNextS =
          next.direction === 1
            ? next.currentS + plannedAdvance
            : next.currentS - plannedAdvance;

        const decision: SignalGateDecision = signalStopCheck
          ? signalStopCheck(next.trackId, next.direction, next.currentS, plannedNextS)
          : { action: "pass" };

        if (decision.action === "stop") {
          const advance = Math.abs(decision.stopS - next.currentS);
          if (advance > EPS) {
            const appended: TrailSegment = {
              trackId: next.trackId,
              direction: next.direction,
              startS: next.currentS,
              endS: decision.stopS,
            };
            const updatedTrail = advanceTrail(consist.trail, [appended], consist.totalLength);
            applyConsistTrail(consist, updatedTrail);
            next.currentS = decision.stopS;
          }
          this._status = "waiting-signal";
          return events;
        }

        if (decision.action === "reroute") {
          this.replaceRoute(decision.route, physical);
          this._status = "moving";
          continue;
        }

        this._status = "moving";
        const appended: TrailSegment = {
          trackId: next.trackId,
          direction: next.direction,
          startS: next.currentS,
          endS: plannedNextS,
        };
        const updatedTrail = advanceTrail(consist.trail, [appended], consist.totalLength);
        applyConsistTrail(consist, updatedTrail);
        consist = deriveConsistForWagon(registry, this.anchorWagonId);

        next.currentS = plannedNextS;
        budget -= plannedAdvance;
        if (Math.abs(next.endS - next.currentS) <= EPS) {
          this.steps.shift();
        }
      } else {
        // Reversal step at a dead-end.
        // Short-term guard: emit a non-fatal error if consist exceeds this dead-end track length.
        const track = physical.getTrack(next.trackId);
        if (!track || consist.totalLength > track.length + 1e-6) {
          this._status = "blocked";
          events.push({
            time: simTime,
            kind: "REVERSAL_ERROR",
            detail: `Consist ${consist.key} (len=${consist.totalLength.toFixed(1)}m) exceeds dead-end track ${next.trackId} (len=${track?.length.toFixed(1) ?? "0"}m)`,
          });
          return events;
        }

        consist = reverseConsist(registry, this.anchorWagonId);
        this.steps.shift();
        events.push({
          time: simTime,
          kind: "REVERSED",
          detail: `Consist ${consist.key} reversed on track ${next.trackId}`,
        });

        // After logical reversal with 0m wagon displacement, the new head is already
        // `consist.totalLength` ahead of the dead-end along `toDirection`.
        this.consumeCoveredPrefix(consist.totalLength);
      }
    }

    if (this.steps.length === 0 && this._status === "moving") {
      this._status = "arrived";
      events.push({
        time: simTime,
        kind: "ARRIVED",
        detail: `Consist ${consist.key} arrived`,
      });
    }

    return events;
  }

  private consumeCoveredPrefix(distance: number): void {
    let skip = distance;
    while (skip > EPS && this.steps.length > 0) {
      const next = this.steps[0]!;
      if (next.kind !== "move") break;
      const rem = Math.abs(next.endS - next.currentS);
      if (skip >= rem - EPS) {
        skip -= rem;
        this.steps.shift();
      } else {
        next.currentS = next.direction === 1 ? next.currentS + skip : next.currentS - skip;
        skip = 0;
      }
    }
  }
}

function flattenRoute(route: RoutePlan, physical: PhysicalLayer): ExecStep[] {
  const steps: ExecStep[] = [];
  if (route.kind === "same-track") {
    if (route.segment.length > EPS) {
      steps.push({
        kind: "move",
        trackId: route.segment.trackId,
        direction: route.segment.direction,
        currentS: route.segment.startS,
        endS: route.segment.endS,
      });
    }
    return steps;
  }

  if (route.headExit.length > EPS) {
    steps.push({
      kind: "move",
      trackId: route.headExit.trackId,
      direction: route.headExit.direction,
      currentS: route.headExit.startS,
      endS: route.headExit.endS,
    });
  }

  for (const edge of route.graphEdges) {
    if (edge.kind === "track") {
      const track = physical.getTrack(edge.trackId)!;
      const startS = edge.direction === 1 ? 0 : track.length;
      const endS = edge.direction === 1 ? track.length : 0;
      steps.push({
        kind: "move",
        trackId: edge.trackId,
        direction: edge.direction,
        currentS: startS,
        endS,
      });
    } else if (edge.kind === "reversal") {
      steps.push({
        kind: "reverse",
        trackId: edge.trackId,
        fromDirection: edge.fromDirection,
        toDirection: edge.toDirection,
      });
    }
  }

  if (route.tailApproach.length > EPS) {
    steps.push({
      kind: "move",
      trackId: route.tailApproach.trackId,
      direction: route.tailApproach.direction,
      currentS: route.tailApproach.startS,
      endS: route.tailApproach.endS,
    });
  }

  return steps;
}
