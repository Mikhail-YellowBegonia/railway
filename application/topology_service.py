"""Application boundary for topology changes and topology-reference guards.

``RailNetwork`` owns geometry, but it cannot know which trains, plans, signals,
or runtime plan snapshots refer to an edge.  This service composes those
objects into one mutation boundary without depending on pygame or editor state.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Iterator

from model.plan import Plan, PlanItem
from model.topology_guard import EdgeSplit, plans_conflict_with_signal

if TYPE_CHECKING:
    from application.game_session import GameSession
    from model.pathfinding import DirectedEdge


@dataclass(frozen=True)
class SignalPlacementResult:
    """Outcome of one signal placement attempt."""

    placed: bool
    message: str


class TopologyService:
    """Protect and rewrite every live reference affected by topology edits."""

    def __init__(self, session: "GameSession") -> None:
        # Keep the owner rather than aliases to world objects.  replace_world()
        # can then swap the complete world without another rebind path.
        self._session = session

    @property
    def network(self):
        return self._session.network

    @property
    def signals(self):
        return self._session.signals

    @property
    def trains(self):
        return self._session.trains

    def _plans(self) -> Iterator[Plan]:
        for train in self.trains:
            for wagon in train.state.consist.wagons:
                plan = getattr(wagon, "plan", None)
                if plan is not None:
                    yield plan

    def _plan_items(self) -> Iterator[PlanItem]:
        for plan in self._plans():
            yield from plan.items

    def train_locked_edges(self) -> set[int]:
        """Edges occupied by a train body or retained as its pending route."""
        locked: set[int] = set()
        for train in self.trains:
            locked.update(edge_id for edge_id, _direction in train.state.occupancy.occupied)
            locked.update(edge_id for edge_id, _direction in train.state.occupancy.route)
        return locked

    def _edge_pois(self, edge_id: int):
        from model.poi import POIMemberKind

        return tuple(
            poi for poi in self._session.pois.all()
            if poi.member_kind is POIMemberKind.EDGE and edge_id in poi.member_ids
        )

    def _node_pois(self, node_id: int):
        from model.poi import POIMemberKind

        return tuple(
            poi for poi in self._session.pois.all()
            if poi.member_kind is POIMemberKind.NODE and node_id in poi.member_ids
        )

    def split_blocked_reason(self, edge_id: int) -> str | None:
        if edge_id not in self.network.edges:
            return "轨道不存在"
        if any(
            occupied_edge_id == edge_id
            for train in self.trains
            for occupied_edge_id, _direction in train.state.occupancy.occupied
        ):
            return f"edge {edge_id} 正被列车车身占用"
        if any(signal_edge_id == edge_id for signal_edge_id, _ in self.signals.all_signals()):
            return f"edge {edge_id} 已放置信号"
        edge_pois = self._edge_pois(edge_id)
        if edge_pois:
            return f"edge {edge_id} 属于 POI {edge_pois[0].name}"
        return None

    def can_split_edge(self, edge_id: int, _t: float) -> bool:
        return self.split_blocked_reason(edge_id) is None

    @staticmethod
    def _rewrite_route(split: EdgeSplit, route) -> list[tuple[int, int]]:
        return [
            child
            for directed in route
            for child in split.replace_directed(directed)
        ]

    def _rewrite_plans(self, split: EdgeSplit) -> dict[int, PlanItem]:
        """Rewrite plan data and return old-item-id to new-item mapping."""
        rewritten_items: dict[int, PlanItem] = {}
        for plan in self._plans():
            old_items = tuple(plan.items)
            new_items = [split.rewrite_plan_item(item) for item in old_items]
            plan.items[:] = new_items
            rewritten_items.update(
                (id(old), new) for old, new in zip(old_items, new_items)
            )
            if plan.loop_route is not None:
                plan.loop_route = split.rewrite_fixed_route(plan.loop_route)
        return rewritten_items

    def _rewrite_execution(self, train, split: EdgeSplit, rewritten_items) -> None:
        execution = getattr(train, "plan_execution", None)
        if execution is None:
            return
        execution.projected_goal = split.rewrite_goal(execution.projected_goal)
        if execution.resolved_route is not None:
            execution.resolved_route = split.rewrite_fixed_route(execution.resolved_route)
        replacement_item = rewritten_items.get(execution.item_id)
        if replacement_item is not None:
            execution.item_id = id(replacement_item)
        route = execution.resolved_route
        if route is None and replacement_item is not None:
            route = replacement_item.fixed_route
        execution.route_signature = (
            (route.edges, route.start_offset, route.end_offset, execution.projected_goal)
            if route is not None else ()
        )

    def split_edge(self, edge_id: int, t: float) -> int | None:
        """Split an edge and migrate every live edge reference to its children."""
        if self.split_blocked_reason(edge_id) is not None:
            return None
        edge = self.network.edges[edge_id]
        old_edge_length = edge.length
        node_a_id, node_b_id = edge.node_a_id, edge.node_b_id
        new_node_id = self.network.split_edge_at(edge_id, t)
        if new_node_id is None:
            return None

        incident = self.network.nodes[new_node_id].incident_edge_ids
        first_edge_id = next(
            child_id
            for child_id in incident
            if self.network.edges[child_id].node_a_id == node_a_id
        )
        second_edge_id = next(
            child_id
            for child_id in incident
            if self.network.edges[child_id].node_b_id == node_b_id
        )
        split = EdgeSplit(
            old_edge_id=edge_id,
            t=t,
            old_node_a_id=node_a_id,
            old_node_b_id=node_b_id,
            first_edge_id=first_edge_id,
            second_edge_id=second_edge_id,
            old_edge_length=old_edge_length,
        )

        for train in self.trains:
            train.state.occupancy.route = self._rewrite_route(
                split, train.state.occupancy.route,
            )
            train.state.goal = split.rewrite_goal(train.state.goal)
        rewritten_items = self._rewrite_plans(split)
        for train in self.trains:
            self._rewrite_execution(train, split, rewritten_items)

        # Frame-local plan actions and block reservations may contain projections
        # made before the topology mutation.  Rebuild them from authoritative state.
        self._session.plan_dispatcher.clear_pending_actions()
        self.signals.prune_missing(self.network)
        self._session.block_manager.rebuild(self.network, self.signals)
        self._session.block_manager.tick_reservations(self.trains)
        return new_node_id

    @staticmethod
    def _item_references_edge(item: PlanItem, edge_id: int) -> bool:
        selector = item.couple_selector
        return (
            (item.goal is not None and item.goal[0] == edge_id)
            or any(anchor.exit_edge_id == edge_id for anchor in item.anchors)
            or (item.fixed_route is not None and edge_id in item.fixed_route.used_edge_ids())
            or (selector is not None and selector.edge_id == edge_id)
        )

    def _runtime_references_edge(self, edge_id: int) -> bool:
        for train in self.trains:
            if train.state.goal is not None and train.state.goal[0] == edge_id:
                return True
            execution = getattr(train, "plan_execution", None)
            if execution is None:
                continue
            if execution.projected_goal is not None and execution.projected_goal[0] == edge_id:
                return True
            if (execution.resolved_route is not None
                    and edge_id in execution.resolved_route.used_edge_ids()):
                return True
        return False

    def _plan_references_edge(self, edge_id: int) -> bool:
        if any(self._item_references_edge(item, edge_id) for item in self._plan_items()):
            return True
        return any(
            plan.loop_route is not None and edge_id in plan.loop_route.used_edge_ids()
            for plan in self._plans()
        )

    def deletion_blocked_reason(
        self,
        *,
        node_id: int | None = None,
        edge_id: int | None = None,
    ) -> str | None:
        """Return why an Editor node/edge deletion would leave live references."""
        locked = self.train_locked_edges()
        if node_id is not None:
            node = self.network.nodes.get(node_id)
            if node is not None:
                incident = set(node.incident_edge_ids)
                node_pois = self._node_pois(node_id)
                if node_pois:
                    return f"节点 {node_id} 属于 POI {node_pois[0].name}"
                incident_pois = tuple(
                    poi for candidate in incident for poi in self._edge_pois(candidate)
                )
                if incident_pois:
                    return f"节点 {node_id} 关联的轨道属于 POI {incident_pois[0].name}"
                if incident & locked:
                    return f"节点 {node_id} 关联的轨道正被列车占用或预约"
                if any(signal_edge_id in incident for signal_edge_id, _ in self.signals.all_signals()):
                    return f"节点 {node_id} 关联的轨道已放置信号"
                if any(self._runtime_references_edge(candidate) for candidate in incident):
                    return f"节点 {node_id} 关联的轨道被运行目标引用"
                for item in self._plan_items():
                    if any(anchor.node_id == node_id for anchor in item.anchors):
                        return f"节点 {node_id} 被计划锚点引用"
                    if any(self._item_references_edge(item, candidate) for candidate in incident):
                        return f"节点 {node_id} 关联的轨道被计划引用"
                if any(self._plan_references_edge(candidate) for candidate in incident):
                    return f"节点 {node_id} 关联的轨道被计划循环接缝引用"

        if edge_id is None:
            return None
        edge = self.network.edges.get(edge_id)
        if edge is not None:
            removed_endpoints = {
                node_id for node_id in (edge.node_a_id, edge.node_b_id)
                if self.network.nodes[node_id].incident_edge_ids == {edge_id}
            }
            if any(
                anchor.node_id in removed_endpoints
                for item in self._plan_items()
                for anchor in item.anchors
            ):
                return f"轨道 edge {edge_id} 的孤立端点被计划锚点引用"
            endpoint_pois = self._node_pois(edge.node_a_id) + self._node_pois(edge.node_b_id)
            if endpoint_pois:
                return f"轨道 edge {edge_id} 的端点属于 POI {endpoint_pois[0].name}"
        edge_pois = self._edge_pois(edge_id)
        if edge_pois:
            return f"轨道 edge {edge_id} 属于 POI {edge_pois[0].name}"
        if edge_id in locked:
            return f"轨道 edge {edge_id} 正被列车占用或预约"
        if any(
            signal_edge_id == edge_id
            for signal_edge_id, _direction in self.signals.all_signals()
        ):
            return f"轨道 edge {edge_id} 已放置信号"
        if self._runtime_references_edge(edge_id):
            return f"轨道 edge {edge_id} 被运行目标引用"
        if self._plan_references_edge(edge_id):
            return f"轨道 edge {edge_id} 被计划引用"
        return None

    def signal_route_blocked_reason(self, directed: "DirectedEdge") -> str | None:
        """Return why a one-way signal would invalidate an existing route."""
        if plans_conflict_with_signal(self._plans(), directed):
            return "该单向方向会封死已有固定或运行路径"
        edge_id, direction = directed
        if any(
            (edge_id, -direction) in train.state.occupancy.route
            for train in self.trains
        ):
            return "该单向方向会封死已有固定或运行路径"
        return None

    def place_signal(self, directed: "DirectedEdge") -> SignalPlacementResult:
        """Validate and place a one-way signal as one application operation."""
        edge_id, direction = directed
        if direction not in (1, -1):
            return SignalPlacementResult(False, "SIGNAL: direction 必须为 +1 或 -1")
        edge = self.network.edges.get(edge_id)
        if edge is None:
            return SignalPlacementResult(False, f"SIGNAL: 轨道 edge {edge_id} 不存在")
        node_id = edge.node_a_id if direction > 0 else edge.node_b_id
        if self.signals.has_signal(directed):
            return SignalPlacementResult(
                False,
                f"SIGNAL: 节点 {node_id} 方向 edge {edge_id} 已有信号"
                "（颜色由占用状态自动决定，不支持手动切换）",
            )
        if self.signals.is_blocked_backside(directed):
            return SignalPlacementResult(
                False,
                f"SIGNAL: 节点 {node_id} 方向 edge {edge_id} 是反向信号的背面，"
                "不能在此放置（One-Way PBS，先点另一侧删除或换方向）",
            )
        if any(
            occupied_edge_id == edge_id
            for train in self.trains
            for occupied_edge_id, _occupied_direction in train.state.occupancy.occupied
        ):
            return SignalPlacementResult(
                False, f"SIGNAL 拒绝：edge {edge_id} 正被列车车身占用",
            )
        route_reason = self.signal_route_blocked_reason(directed)
        if route_reason is not None:
            return SignalPlacementResult(False, f"SIGNAL 拒绝：{route_reason}")
        if not self.signals.place(directed):
            return SignalPlacementResult(False, "SIGNAL: 信号放置被拒绝")
        self._session.block_manager.rebuild(self.network, self.signals)
        self._session.block_manager.tick_reservations(self.trains)
        return SignalPlacementResult(
            True, f"SIGNAL: 节点 {node_id} 方向 edge {edge_id} 新建信号",
        )
