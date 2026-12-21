"""Window-independent topology transaction and reference-integrity regression."""
from application.game_session import GameSession
from model.block import BlockManager
from model.dispatch import TrainDispatcher
from model.occupancy import OccupancyState
from model.plan import Anchor, FixedRoute, Plan, PlanItem
from model.plan_dispatch import PlanDispatcher, PlanExecution
from model.poi import POIKind, POIMemberKind, POITable, StationTable
from model.rail_network import RailNetwork
from model.signal import SignalTable
from model.train_entity import TrainEntity, TrainState
from model.train_physics import SimplePhysics
from model.vec3 import Vec3
from model.wagon import Consist, create_simple_wagon


def make_session(network, signals, pois, trains):
    stations = StationTable()
    blocks = BlockManager()
    return GameSession(
        network=network,
        signals=signals,
        pois=pois,
        stations=stations,
        trains=trains,
        block_manager=blocks,
        dispatcher=TrainDispatcher(network, signals, blocks),
        plan_dispatcher=PlanDispatcher(
            network, pois=pois, stations=stations,
            passable_fn=signals.passable_topology_only,
        ),
    )


network = RailNetwork()
nodes = [network.add_node(Vec3(float(x), 0.0, 0.0)) for x in range(0, 401, 100)]
edge_ids = [
    network.add_edge(nodes[index], nodes[index + 1]).edge_id
    for index in range(len(nodes) - 1)
]
occupied_edge, split_edge, poi_edge, free_edge = edge_ids
signals = SignalTable()
pois = POITable()
train = TrainEntity(
    TrainState(
        occupancy=OccupancyState(
            occupied=[(occupied_edge, 1)], occupied_offset=80.0, s=20.0,
            route=[(split_edge, 1)],
        ),
        remaining_to_goal=25.0,
        v=0.0,
        consist=Consist(wagons=[create_simple_wagon(length=20.0, mass=30.0)]),
        goal=(split_edge, 0.25, 1),
    ),
    network,
    SimplePhysics(a_max=2.0, b_max=3.0, v_max=30.0),
)
wagon = train.state.consist.wagons[0]

fixed = FixedRoute(((split_edge, 1),), 0.0, 75.0)
item = PlanItem.goto(
    (split_edge, 0.25, 1),
    anchors=(Anchor(nodes[1].node_id, split_edge), Anchor(nodes[2].node_id, split_edge)),
    fixed_route=fixed,
)
couple = PlanItem.goto_couple(edge_id=split_edge, direction=1)
wagon.plan = Plan(
    [item, couple], pointer=0, has_wrapped=True,
    loop_route=FixedRoute(((split_edge, -1),), 0.0, 0.0),
)
train.plan_execution = PlanExecution(
    wagon_id=wagon.wagon_id,
    plan_id=id(wagon.plan),
    item_id=id(item),
    pointer=0,
    route_signature=(fixed.edges, fixed.start_offset, fixed.end_offset, item.goal),
    projected_goal=item.goal,
    resolved_route=fixed,
)
session = make_session(network, signals, pois, [train])

old_remaining = fixed.remaining_to_goal(network)
mid = session.topology.split_edge(split_edge, 0.5)
assert mid is not None
first_edge = next(
    edge_id for edge_id in network.nodes[mid].incident_edge_ids
    if network.edges[edge_id].node_a_id == nodes[1].node_id
)
second_edge = next(
    edge_id for edge_id in network.nodes[mid].incident_edge_ids
    if network.edges[edge_id].node_b_id == nodes[2].node_id
)
assert train.state.occupancy.route == [(first_edge, 1), (second_edge, 1)]
assert train.state.goal == (first_edge, 0.5, 1)
rewritten = wagon.plan.items[0]
assert rewritten.goal == (first_edge, 0.5, 1), rewritten.goal
assert rewritten.anchors == (
    Anchor(nodes[1].node_id, first_edge), Anchor(nodes[2].node_id, second_edge),
)
assert rewritten.fixed_route is not None
assert rewritten.fixed_route.edges == ((first_edge, 1),)
assert rewritten.fixed_route.end_offset == 25.0
assert rewritten.fixed_route.validate(network, goal=rewritten.goal) == []
assert rewritten.fixed_route.remaining_to_goal(network) == old_remaining
assert wagon.plan.items[1].couple_selector.edge_id == second_edge
assert wagon.plan.loop_route.edges == ((second_edge, -1), (first_edge, -1))
assert wagon.plan.pointer == 0 and wagon.plan.has_wrapped
execution = train.plan_execution
assert execution is not None
assert execution.item_id == id(rewritten)
assert execution.projected_goal == rewritten.goal
assert execution.resolved_route is not None
assert execution.resolved_route.edges == ((first_edge, 1),)
assert execution.resolved_route.validate(network, goal=execution.projected_goal) == []
assert split_edge not in {
    edge_id
    for route in (train.state.occupancy.route, execution.resolved_route.edges)
    for edge_id, _direction in route
}
print("✅ TopologyService 原子改写 route / goal / plan / loop / execution，并归一化偏移")

# Occupied edges, signal edges, and POI members are rejected without mutation.
before_edges = set(network.edges)
assert session.topology.split_edge(occupied_edge, 0.5) is None
assert set(network.edges) == before_edges
assert signals.place((free_edge, 1))
assert session.topology.split_edge(free_edge, 0.5) is None
assert set(network.edges) == before_edges
platform = pois.create(
    POIMemberKind.EDGE, (poi_edge,), kind=POIKind.PLATFORM,
    name="Protected platform", network=network,
)
assert session.topology.split_edge(poi_edge, 0.5) is None
assert platform.validate(network) == [] and set(network.edges) == before_edges
print("✅ 占用、信号和 POI 成员边的切分均无副作用地拒绝")

# Deletion protection does not depend on another train happening to hold a route.
train.state.occupancy.route = []
train.state.goal = None
train.plan_execution = None
assert session.topology.deletion_blocked_reason(edge_id=first_edge) is not None
assert session.topology.deletion_blocked_reason(edge_id=free_edge) is not None
assert "POI" in session.topology.deletion_blocked_reason(edge_id=poi_edge)
waypoint = pois.create(
    POIMemberKind.NODE, (nodes[3].node_id,), kind=POIKind.WAYPOINT,
    name="Protected waypoint", network=network,
)
assert "POI" in session.topology.deletion_blocked_reason(node_id=nodes[3].node_id)
assert waypoint.validate(network) == []
print("✅ DELETE 统一保护计划、信号、Platform 与 Waypoint 引用")

# Signal placement is one guarded operation and rejects malformed/backside/conflicting input.
before_signals = signals.all_signals()
assert not session.topology.place_signal((occupied_edge, 1)).placed
assert signals.all_signals() == before_signals
assert not session.topology.place_signal((first_edge, 0)).placed
assert signals.all_signals() == before_signals
assert not session.topology.place_signal((first_edge, -1)).placed
assert signals.all_signals() == before_signals
assert not session.topology.place_signal((free_edge, -1)).placed
assert signals.all_signals() == before_signals
print("✅ 信号准入拒绝非法方向、计划反向冲突和已有信号背面")

# Deleting an edge also removes isolated endpoints in the Editor.  An anchor
# without an explicit exit edge must still protect that endpoint.
anchor_a = network.add_node(Vec3(0.0, 100.0, 0.0))
anchor_b = network.add_node(Vec3(100.0, 100.0, 0.0))
anchor_edge = network.add_edge(anchor_a, anchor_b).edge_id
wagon.plan.items.append(PlanItem.goto(
    (first_edge, 0.5, 1), anchors=(Anchor(anchor_a.node_id),),
))
assert "锚点" in session.topology.deletion_blocked_reason(edge_id=anchor_edge)
print("✅ 删除轨道时保护将被清理的孤立端点锚点")

# The service follows the Session owner across an explicit world replacement.
topology = session.topology
replacement_network = RailNetwork()
replacement_a = replacement_network.add_node(Vec3(0.0, 0.0, 0.0))
replacement_b = replacement_network.add_node(Vec3(50.0, 0.0, 0.0))
replacement_edge = replacement_network.add_edge(replacement_a, replacement_b).edge_id
replacement_signals = SignalTable()
replacement_pois = POITable()
replacement_stations = StationTable()
session.replace_world(
    network=replacement_network,
    signals=replacement_signals,
    pois=replacement_pois,
    stations=replacement_stations,
    trains=[],
)
assert session.topology is topology
assert topology.place_signal((replacement_edge, 1)).placed
assert replacement_signals.has_signal((replacement_edge, 1))
assert topology.deletion_blocked_reason(edge_id=replacement_edge) is not None
assert signals.all_signals() == before_signals
print("✅ replace_world 后 TopologyService 只操作新世界")

print("\n全部通过")
