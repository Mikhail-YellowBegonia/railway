/**
 * Core protocol & primitive types for @railway/core.
 * Zero DOM / browser dependencies.
 */

declare const brand: unique symbol;
export type Brand<T, Name extends string> = T & { readonly [brand]: Name };

export type TrackId = Brand<number, "TrackId">;
export type TopoNodeId = Brand<number, "TopoNodeId">;
export type TopoEdgeId = Brand<number, "TopoEdgeId">;
export type WagonId = Brand<number, "WagonId">;
export type PoiId = Brand<number, "PoiId">;
export type SignalId = Brand<number, "SignalId">;
export type PlanId = Brand<number, "PlanId">;
export type TicketId = Brand<number, "TicketId">;

export type Direction = 1 | -1;

export interface Vec3 {
  readonly x: number;
  readonly y: number;
  readonly z: number;
}

export function formatHexId(id: number): string {
  return id.toString(16).toUpperCase().padStart(4, "0");
}

/**
 * Verb + Noun/Value binary command dictionary for dispatch plans.
 * No DSL, no conditionals.
 */
export type PlanOrder =
  | { readonly verb: "GOTO"; readonly target: TopoNodeId }
  | {
      readonly verb: "COUPLE";
      readonly target: { readonly wagonId: WagonId; readonly end: "front" | "rear" };
    }
  | { readonly verb: "DECOUPLE"; readonly keepLeading: number }
  | { readonly verb: "REVERSE" }
  | { readonly verb: "WAIT_COUPLE" };

export interface StaticTrackSnapshot {
  readonly id: TrackId;
  readonly points: readonly Vec3[];
}

export interface StaticWorldSnapshot {
  readonly revision: number;
  readonly tracks: readonly StaticTrackSnapshot[];
}

export interface WagonFrameSnapshot {
  readonly id: WagonId;
  readonly position: Vec3;
  readonly heading: Vec3;
  readonly length: number;
  readonly isControlCar: boolean;
  readonly consistKey: string;
}

export interface DynamicFrameSnapshot {
  readonly simTime: number;
  readonly tickCount: number;
  readonly paused: boolean;
  readonly wagons: readonly WagonFrameSnapshot[];
  readonly activeRoutes: readonly {
    readonly consistKey: string;
    readonly trackIds: readonly TrackId[];
    readonly status: string;
  }[];
}

export interface WorldSnapshot {
  readonly staticWorld: StaticWorldSnapshot;
  readonly frame: DynamicFrameSnapshot;
}

export type SimCommand =
  | { readonly type: "NOOP" }
  | { readonly type: "SET_PAUSED"; readonly paused: boolean }
  | { readonly type: "ASSIGN_PLAN"; readonly wagonId: WagonId; readonly plan: readonly PlanOrder[] };

export interface CommandResult {
  readonly ok: boolean;
  readonly message?: string;
}

export interface SimEvent {
  readonly time: number;
  readonly kind: string;
  readonly detail: string;
}
