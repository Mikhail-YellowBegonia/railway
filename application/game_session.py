"""Window-independent runtime session orchestration.

This is the application-layer seam extracted from ``GameLoop``.  It owns the
shared simulation objects, frame order, and plan-driven consist events, while
UI and pygame-specific state remains in ``controller.game_loop``.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

from application.commands import (
    AppendPlanItem,
    ClearPlan,
    DepotStatus,
    FinalizePlan,
    MovePlanItem,
    PlanEditResult,
    RemovePlanItem,
    SpawnTrainAtDepot,
    SpawnTrainResult,
    TogglePlanRepeat,
    ToggleTrainControl,
    TrainControlResult,
)
from application.topology_service import TopologyService
from model.block import BlockManager
from model.coupling import CoupleMatch, find_couple_pair
from model.dispatch import TrainDispatcher
from model.plan_dispatch import PLAN_CRUISE_SPEED, PlanDispatcher
from model.plan import Plan, PlanCommand
from model.rail_network import RailNetwork

if TYPE_CHECKING:
    from model.poi import POITable, StationTable
    from model.signal import SignalTable
    from model.train_entity import TrainEntity
    from model.wagon import Wagon


@dataclass(frozen=True)
class TickResult:
    """Read-only result of one simulation tick for adapters and renderers."""

    just_stopped: tuple["TrainEntity", ...]
    signal_colors: dict
    decoupled: tuple["DecoupleEvent", ...] = ()
    coupled: tuple["CoupleEvent", ...] = ()


@dataclass(frozen=True)
class DecoupleEvent:
    """A plan-driven consist split completed by the session."""

    train: "TrainEntity"
    front: "TrainEntity"
    rear: "TrainEntity"
    winner: "Wagon"
    after: int


@dataclass(frozen=True)
class CoupleEvent:
    """A plan-driven automatic coupling completed by the session."""

    new_train: "TrainEntity"
    merged_head: "TrainEntity"
    merged_rear: "TrainEntity"


class GameSession:
    """Coordinate one window-independent Railway simulation session.

    The constructor receives world objects assembled by SessionPersistence or a
    test scenario.  File paths stay in the persistence adapter; pygame setup and
    editor callbacks stay in GameLoop.  All references are shared, not copied.
    """

    def __init__(
        self,
        *,
        network: RailNetwork,
        signals: "SignalTable",
        pois: "POITable",
        stations: "StationTable",
        trains: list["TrainEntity"],
        block_manager: BlockManager,
        dispatcher: TrainDispatcher,
        plan_dispatcher: PlanDispatcher,
    ) -> None:
        self.network = network
        self.signals = signals
        self.pois = pois
        self.stations = stations
        self.trains = trains
        self.block_manager = block_manager
        self.dispatcher = dispatcher
        self.plan_dispatcher = plan_dispatcher
        self.topology = TopologyService(self)

    def replace_world(
        self,
        *,
        network: RailNetwork,
        signals: "SignalTable",
        pois: "POITable",
        stations: "StationTable",
        trains: list["TrainEntity"],
    ) -> None:
        """Atomically replace the loaded world and every dependent runtime binding."""
        if any(train.network is not network for train in trains):
            raise ValueError("all replacement trains must belong to the replacement network")
        self.network = network
        self.signals = signals
        self.pois = pois
        self.stations = stations
        self.trains = trains
        self.dispatcher.replace_world(network, signals, self.block_manager)
        self.plan_dispatcher.replace_world(
            network,
            pois=pois,
            stations=stations,
            passable_fn=signals.passable_topology_only,
        )
        self.block_manager.tick_reservations(trains)
        self.signals.prune_missing(network)
        self.block_manager.rebuild(network, signals)

    def replace_trains(self, trains: list["TrainEntity"]) -> None:
        """Replace the roster without allowing stale frame actions to survive."""
        if any(train.network is not self.network for train in trains):
            raise ValueError("all replacement trains must belong to the session network")
        self.trains = trains
        self.plan_dispatcher.clear_pending_actions()
        self.block_manager.tick_reservations(trains)

    def dispatch(self, command):
        """Apply a typed application command without involving pygame state."""
        if isinstance(command, ToggleTrainControl):
            return self._toggle_train_control(command)
        if isinstance(command, AppendPlanItem):
            return self._append_plan_item(command)
        if isinstance(command, RemovePlanItem):
            return self._remove_plan_item(command)
        if isinstance(command, MovePlanItem):
            return self._move_plan_item(command)
        if isinstance(command, ClearPlan):
            return self._clear_plan(command)
        if isinstance(command, TogglePlanRepeat):
            return self._toggle_plan_repeat(command)
        if isinstance(command, FinalizePlan):
            return self._finalize_plan(command)
        if isinstance(command, SpawnTrainAtDepot):
            return self._spawn_train_at_depot(command)
        raise TypeError(f"unsupported application command: {type(command)!r}")

    def _toggle_train_control(self, command: ToggleTrainControl) -> TrainControlResult:
        train = command.train
        winner = train.state.consist.control_winner()
        has_plan = winner is not None and winner.plan is not None
        if has_plan:
            paused = not train.plan_paused
            self.plan_dispatcher.set_paused(train, paused)
            if paused:
                return TrainControlResult(
                    action="plan_paused",
                    cruise_speed=0.0,
                    message="计划自动驾驶已暂停；再次按空格继续",
                )
            return TrainControlResult(
                action="plan_resumed",
                cruise_speed=PLAN_CRUISE_SPEED,
                message="计划自动驾驶继续",
            )

        return TrainControlResult(
            action="no_plan",
            cruise_speed=0.0,
            message="当前列车没有调度计划；请先编辑计划",
        )

    def _plan_target(self, command) -> tuple["TrainEntity | None", "Wagon | None", str]:
        train = command.train
        owner = command.owner
        if not any(candidate is train for candidate in self.trains):
            return None, None, "计划编辑错误：列车不属于当前会话"
        if not any(wagon is owner for wagon in train.state.consist.wagons):
            return None, None, "计划编辑错误：控制车不属于当前编组"
        if not owner.have_control or train.state.consist.control_winner() is not owner:
            return None, None, "计划编辑错误：控制车执行权已发生变化"
        return train, owner, ""

    def _prepare_plan_mutation(self, train: "TrainEntity") -> bool:
        paused = not train.is_parked() or train.plan_execution is not None
        if paused:
            self.plan_dispatcher.set_paused(train, True)
        return paused

    @staticmethod
    def _plan_error(action: str, message: str) -> PlanEditResult:
        return PlanEditResult(False, action, message)

    def _append_plan_item(self, command: AppendPlanItem) -> PlanEditResult:
        train, owner, error = self._plan_target(command)
        if error:
            return self._plan_error("plan_append", error)
        assert train is not None and owner is not None
        problems = command.item.validate(self.network)
        if (command.item.command is PlanCommand.DECOUPLE
                and command.item.decouple_after is not None
                and command.item.decouple_after >= len(train.state.consist.wagons)):
            problems.append(
                f"解挂：无法从车头后第 {command.item.decouple_after} 位解挂"
            )
        selector = command.item.couple_selector
        if selector is not None and selector.poi_id is not None:
            if self.pois is None or self.pois.get(selector.poi_id) is None:
                problems.append(f"前往连挂：POI {selector.poi_id} 不存在")
        if selector is not None and selector.station_id is not None:
            if self.stations is None or self.stations.get(selector.station_id) is None:
                problems.append(f"前往连挂：Station {selector.station_id} 不存在")
        if problems:
            return self._plan_error("plan_append", f"计划编辑错误：{'；'.join(problems)}")
        paused = self._prepare_plan_mutation(train)
        if owner.plan is None:
            owner.plan = Plan(requires_closed_cycle=(
                True if command.requires_closed_cycle is None
                else command.requires_closed_cycle
            ))
        elif command.requires_closed_cycle is not None:
            owner.plan.requires_closed_cycle = command.requires_closed_cycle
        owner.plan.append(command.item)
        return PlanEditResult(
            True, "plan_append", "计划条目已追加", paused,
            item_count=len(owner.plan), item_index=len(owner.plan) - 1,
            item_label=command.item.label,
        )

    def _remove_plan_item(self, command: RemovePlanItem) -> PlanEditResult:
        train, owner, error = self._plan_target(command)
        if error:
            return self._plan_error("plan_remove", error)
        assert train is not None and owner is not None
        plan = owner.plan
        if plan is None or not plan.items:
            return self._plan_error("plan_remove", "计划编辑错误：没有可删除的计划条目")
        index = plan.pointer if command.index is None else command.index
        if not (0 <= index < len(plan.items)):
            return self._plan_error("plan_remove", "计划编辑错误：计划条目序号越界")
        paused = self._prepare_plan_mutation(train)
        removed = plan.remove_at(index)
        return PlanEditResult(
            True, "plan_remove", f"已删除第 {index + 1} 条计划：{removed.label}",
            paused, item_count=len(plan), item_index=index,
            item_label=removed.label,
        )

    def _move_plan_item(self, command: MovePlanItem) -> PlanEditResult:
        train, owner, error = self._plan_target(command)
        if error:
            return self._plan_error("plan_move", error)
        assert train is not None and owner is not None
        plan = owner.plan
        target = command.index + command.delta
        if (plan is None or not (0 <= command.index < len(plan.items))
                or not (0 <= target < len(plan.items))):
            return self._plan_error("plan_move", "计划编辑错误：计划条目无法继续移动")
        paused = self._prepare_plan_mutation(train)
        plan.items[command.index], plan.items[target] = (
            plan.items[target], plan.items[command.index]
        )
        if plan.pointer == command.index:
            plan.pointer = target
        elif plan.pointer == target:
            plan.pointer = command.index
        plan.loop_route = None
        plan.has_wrapped = False
        return PlanEditResult(
            True, "plan_move", "计划条目顺序已更新", paused,
            item_count=len(plan), item_index=target,
        )

    def _clear_plan(self, command: ClearPlan) -> PlanEditResult:
        train, owner, error = self._plan_target(command)
        if error:
            return self._plan_error("plan_clear", error)
        assert train is not None and owner is not None
        paused = self._prepare_plan_mutation(train)
        owner.plan = None
        return PlanEditResult(True, "plan_clear", "已清空当前控制车的计划", paused)

    def _toggle_plan_repeat(self, command: TogglePlanRepeat) -> PlanEditResult:
        train, owner, error = self._plan_target(command)
        if error:
            return self._plan_error("plan_repeat", error)
        assert train is not None and owner is not None
        if owner.plan is None:
            return self._plan_error("plan_repeat", "计划编辑错误：当前没有调度计划")
        paused = self._prepare_plan_mutation(train)
        owner.plan.repeat = not owner.plan.repeat
        owner.plan._clamped_pointer()
        return PlanEditResult(
            True, "plan_repeat",
            f"计划循环：{'开启' if owner.plan.repeat else '关闭'}", paused,
            item_count=len(owner.plan),
        )

    def _finalize_plan(self, command: FinalizePlan) -> PlanEditResult:
        train, owner, error = self._plan_target(command)
        if error:
            return self._plan_error("plan_finalize", error)
        assert train is not None and owner is not None
        if owner.plan is None or not owner.plan.items:
            return PlanEditResult(True, "plan_finalize", "计划编辑关闭：空计划")
        paused = self._prepare_plan_mutation(train)
        owner.plan.loop_route = None
        owner.plan.has_wrapped = False
        owner.plan.requires_closed_cycle = False
        owner.plan.repeat = True
        return PlanEditResult(
            True, "plan_finalize", "动态计划已确认：每条命令完成后从当前车头重新寻路",
            paused, item_count=len(owner.plan),
        )

    def depot_status(self, depot_id: str) -> DepotStatus:
        """Return the current ability to create a train at one Depot."""
        from model.depot import depot_length
        from model.poi import POIKind

        depot = self.pois.get(depot_id) if self.pois is not None else None
        if depot is None or depot.kind is not POIKind.DEPOT:
            return DepotStatus(False, "Depot 已不存在或类型无效")
        depot_edges = set(depot.member_ids)
        for train in self.trains:
            occupied = {edge_id for edge_id, _direction in train.state.occupancy.occupied}
            route = {edge_id for edge_id, _direction in train.state.occupancy.route}
            if depot_edges & (occupied | route):
                return DepotStatus(
                    False, f"Depot {depot.name} 已有列车占用",
                    depot_name=depot.name,
                )
        try:
            length_m = depot_length(depot, self.network)
        except ValueError as exc:
            return DepotStatus(False, f"Depot {depot.name} 无效：{exc}", depot.name)
        return DepotStatus(
            True, f"Depot {depot.name} 可生成列车",
            depot_name=depot.name, length_m=length_m,
        )

    def _spawn_train_at_depot(self, command: SpawnTrainAtDepot) -> SpawnTrainResult:
        from model.train_spawn import spawn_train_at_depot

        status = self.depot_status(command.depot_id)
        if not status.available:
            return SpawnTrainResult(False, f"生成失败：{status.message}")
        if not command.consist.wagons:
            return SpawnTrainResult(False, "生成失败：编组不能为空")
        depot = self.pois.get(command.depot_id)
        assert depot is not None
        try:
            train = spawn_train_at_depot(
                self.network, depot, command.consist, direction=command.direction,
            )
        except ValueError as exc:
            return SpawnTrainResult(False, f"生成失败：{exc}")
        self.trains.append(train)
        index = len(self.trains) - 1
        return SpawnTrainResult(
            True,
            f"列车 #{index + 1} 已从 Depot {depot.name} 生成，可按 P 添加计划",
            train=train,
            train_index=index,
        )

    def tick(
        self,
        dt: float,
        *,
        skip_plan_train: "TrainEntity | None" = None,
    ) -> TickResult:
        """Advance the simulation once, preserving the frozen frame contract.

        Order is intentionally identical to the former ``GameLoop.run`` body:

        ``moving_before → plan tick → movement tick → plan decouples → arrivals
        → automatic coupling → signal prune → block rebuild → reservation
        cleanup → colors``.
        """
        moving_before = {id(t) for t in self.trains if t.is_moving()}
        for train in self.trains:
            if train is not skip_plan_train:
                self.plan_dispatcher.tick(train, self.trains)
            self.dispatcher.tick(train, dt, train.v_target, self.trains)

        decoupled = tuple(self.execute_plan_decouples())

        just_stopped = tuple(
            train for train in self.trains
            if id(train) in moving_before and train.is_parked()
        )
        for train in just_stopped:
            if train in self.trains:
                self.plan_dispatcher.on_arrival(train)
        coupled: list[CoupleEvent] = []
        for train in just_stopped:
            event = self.auto_couple_on_stop(train)
            if event is not None:
                coupled.append(event)

        self.signals.prune_missing(self.network)
        self.block_manager.rebuild(self.network, self.signals)
        self.block_manager.tick_reservations(self.trains)
        signal_colors = self.block_manager.compute_colors(
            self.trains, self.network, self.signals,
        )
        return TickResult(
            just_stopped=just_stopped,
            signal_colors=signal_colors,
            decoupled=decoupled,
            coupled=tuple(coupled),
        )

    def execute_plan_decouples(self) -> list[DecoupleEvent]:
        """Apply queued plan decouples after the train iteration completes."""
        events: list[DecoupleEvent] = []
        for action in self.plan_dispatcher.take_decouple_actions():
            train = action.train
            if train not in self.trains:
                continue
            current = action.plan.current()
            if (current is not action.item
                    or train.state.consist.control_winner() is not action.winner):
                train.plan_execution = None
                continue
            try:
                front, rear = train.decouple_at(action.after - 1)
            except (RuntimeError, ValueError) as exc:
                train.plan_execution = None
                train.plan_status = f"计划解挂失败：{exc}"
                continue
            action.plan.advance()
            front.plan_execution = None
            rear.plan_execution = None
            idx = self.trains.index(train)
            self.trains[idx:idx + 1] = [front, rear]
            events.append(DecoupleEvent(
                train=train, front=front, rear=rear,
                winner=action.winner, after=action.after,
            ))
        return events

    def auto_couple_on_stop(self, stopped: "TrainEntity") -> "CoupleEvent | None":
        """Complete only an explicitly plan-selected coupling target."""
        if stopped not in self.trains:
            return None
        partner = getattr(stopped, "couple_approach_partner", None)
        if partner is None:
            return None
        if partner is stopped or partner not in self.trains:
            stopped.couple_approach_partner = None
            return None
        match = find_couple_pair(stopped, [partner])
        if match is None:
            return None
        return self._merge_couple(match)

    def _merge_couple(self, match: CoupleMatch) -> "CoupleEvent | None":
        """Merge two parked trains and notify the plan dispatcher."""
        merged_head, merged_rear = match.merged_head, match.merged_rear
        if merged_head not in self.trains or merged_rear not in self.trains:
            return None
        participant_wagon_groups = tuple(
            {wagon.wagon_id for wagon in train.state.consist.wagons}
            for train in (merged_head, merged_rear)
        )
        control_wagons = [
            wagon
            for participant in (merged_head, merged_rear)
            for wagon in participant.state.consist.wagons
            if wagon.have_control
        ]
        future_winner = min(
            control_wagons, key=lambda wagon: (-wagon.priority, wagon.wagon_id),
            default=None,
        )
        expected_target_wagon_id = next(
            (
                execution.target_wagon_id
                for participant in (merged_head, merged_rear)
                if (execution := getattr(participant, "plan_execution", None)) is not None
                and future_winner is not None
                and execution.wagon_id == future_winner.wagon_id
            ),
            None,
        )
        if match.reverse_head and not merged_head.reverse_for_coupling():
            merged_head.plan_status = "连挂失败：前段无法完成逻辑方向归一化"
            return None
        if match.reverse_rear and not merged_rear.reverse_for_coupling():
            if match.reverse_head:
                merged_head.reverse_for_coupling()
            merged_rear.plan_status = "连挂失败：后段无法完成逻辑方向归一化"
            return None
        new_train = merged_head.couple_with(merged_rear)
        self.trains.remove(merged_head)
        self.trains.remove(merged_rear)
        self.trains.append(new_train)
        self.plan_dispatcher.on_coupled(
            new_train, participant_wagon_groups, expected_target_wagon_id,
        )
        return CoupleEvent(
            new_train=new_train, merged_head=merged_head,
            merged_rear=merged_rear,
        )
