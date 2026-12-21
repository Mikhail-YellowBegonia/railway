"""P4 路网拓扑变更的纯模型改写规则。

RailNetwork 只维护几何，不知道列车、信号或计划。这里集中定义"哪些引用必须保护"和
"切边后如何机械改写"；跨领域事务由 application.TopologyService 组成，Editor 因而
不依赖计划、列车或信号。
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Iterable

from model.plan import CoupleSelector, FixedRoute, Goal, Plan, PlanItem


DirectedEdge = tuple[int, int]


@dataclass(frozen=True)
class EdgeSplit:
    """一次已提交切边的稳定描述。"""

    old_edge_id: int
    t: float
    old_node_a_id: int
    old_node_b_id: int
    first_edge_id: int       # 原 node_a → 新节点
    second_edge_id: int      # 新节点 → 原 node_b
    old_edge_length: float

    def replace_directed(self, directed: DirectedEdge) -> tuple[DirectedEdge, ...]:
        edge_id, direction = directed
        if edge_id != self.old_edge_id:
            return (directed,)
        if direction > 0:
            return ((self.first_edge_id, 1), (self.second_edge_id, 1))
        return ((self.second_edge_id, -1), (self.first_edge_id, -1))

    def rewrite_fixed_route(self, route: FixedRoute) -> FixedRoute:
        edges = list(
            child
            for directed in route.edges
            for child in self.replace_directed(directed)
        )
        start_offset = route.start_offset
        end_offset = route.end_offset

        # FixedRoute offsets are measured into the first/last listed edge.  A
        # split can put that crop wholly beyond one child, so normalize the
        # route instead of leaving an offset larger than its new boundary edge.
        if route.edges and route.edges[0][0] == self.old_edge_id:
            first_direction = route.edges[0][1]
            leading_length = self.old_edge_length * (
                self.t if first_direction > 0 else 1.0 - self.t
            )
            if start_offset >= leading_length and len(edges) > 1:
                edges.pop(0)
                start_offset -= leading_length
        if route.edges and route.edges[-1][0] == self.old_edge_id:
            last_direction = route.edges[-1][1]
            trailing_length = self.old_edge_length * (
                1.0 - self.t if last_direction > 0 else self.t
            )
            if end_offset >= trailing_length and len(edges) > 1:
                edges.pop()
                end_offset -= trailing_length
        return replace(
            route,
            edges=tuple(edges),
            start_offset=max(0.0, start_offset),
            end_offset=max(0.0, end_offset),
        )

    def rewrite_goal(self, goal: Goal | None) -> Goal | None:
        if goal is None or goal[0] != self.old_edge_id:
            return goal
        _old_edge_id, old_t, direction = goal
        # At the exact split point, retain the child from which the train
        # approaches.  This keeps FixedRoute's terminal directed edge aligned
        # with the rewritten goal after a fully cropped child is removed.
        use_first = old_t < self.t or (old_t == self.t and direction > 0)
        if use_first:
            return (self.first_edge_id, old_t / self.t, direction)
        return (
            self.second_edge_id,
            (old_t - self.t) / (1.0 - self.t),
            direction,
        )

    def rewrite_plan_item(self, item: PlanItem) -> PlanItem:
        """返回改写后的不可变条目；没有命中时原对象原样返回。"""
        fixed_route = item.fixed_route
        goal = item.goal
        anchors = item.anchors
        changed = False

        if fixed_route is not None and self.old_edge_id in fixed_route.used_edge_ids():
            fixed_route = self.rewrite_fixed_route(fixed_route)
            changed = True

        if goal is not None and goal[0] == self.old_edge_id:
            goal = self.rewrite_goal(goal)
            changed = True

        rewritten_anchors = tuple(
            replace(
                anchor,
                exit_edge_id=(
                    self.first_edge_id if anchor.node_id == self.old_node_a_id
                    else self.second_edge_id if anchor.node_id == self.old_node_b_id
                    else anchor.exit_edge_id
                ),
            ) if anchor.exit_edge_id == self.old_edge_id else anchor
            for anchor in anchors
        )
        changed = changed or rewritten_anchors != anchors

        couple_selector = item.couple_selector
        if (couple_selector is not None
                and couple_selector.edge_id is not None
                and couple_selector.edge_id == self.old_edge_id):
            couple_edge_id = (
                fixed_route.edges[-1][0]
                if fixed_route is not None and fixed_route.edges
                else self.second_edge_id
            )
            couple_selector = CoupleSelector(couple_edge_id, item.couple_selector.direction)
            changed = True

        return item if not changed else replace(
            item, fixed_route=fixed_route, goal=goal, anchors=rewritten_anchors,
            couple_selector=couple_selector,
            path_policy=item.path_policy,
        )


def fixed_routes(items: Iterable[PlanItem]) -> tuple[FixedRoute, ...]:
    return tuple(item.fixed_route for item in items if item.fixed_route is not None)


def routes_conflict_with_signal(items: Iterable[PlanItem], signal: DirectedEdge) -> bool:
    return any(route.conflicts_with_signal(signal) for route in fixed_routes(items))


def plans_conflict_with_signal(plans: Iterable[Plan], signal: DirectedEdge) -> bool:
    """计划条目及计划级循环接缝是否会被该信号从背面封死。"""
    for plan in plans:
        if routes_conflict_with_signal(plan.items, signal):
            return True
        if plan.loop_route is not None and plan.loop_route.conflicts_with_signal(signal):
            return True
    return False
