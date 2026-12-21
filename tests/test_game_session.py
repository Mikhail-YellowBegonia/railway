"""Window-independent application session smoke and command/tick contracts."""
from application.commands import ToggleTrainControl
from application.game_session import GameSession
from model.block import BlockManager
from model.dispatch import TrainDispatcher
from model.plan_dispatch import PlanDispatcher
from model.poi import POITable, StationTable
from model.rail_network import RailNetwork
from model.signal import SignalTable
from model.vec3 import Vec3
from model.train_entity import TrainEntity, TrainState
from model.occupancy import OccupancyState
from model.train_physics import SimplePhysics
from model.wagon import Consist, create_simple_wagon


network = RailNetwork()
left = network.add_node(Vec3(0.0, 0.0, 0.0))
right = network.add_node(Vec3(20.0, 0.0, 0.0))
edge = network.add_edge(left, right)
signals = SignalTable()
pois = POITable()
stations = StationTable()
blocks = BlockManager()
dispatcher = TrainDispatcher(network, signals, blocks)
plan_dispatcher = PlanDispatcher(network, pois=pois, stations=stations)
train = TrainEntity(
    TrainState(
        occupancy=OccupancyState(
            occupied=[(edge.edge_id, 1)], occupied_offset=0.0, s=0.0, route=[]
        ),
        remaining_to_goal=0.0,
        v=0.0,
        consist=Consist(wagons=[create_simple_wagon(length=5.0, mass=30.0)]),
    ),
    network,
    SimplePhysics(a_max=2.0, b_max=3.0, v_max=30.0),
)

session = GameSession(
    network=network,
    signals=signals,
    pois=pois,
    stations=stations,
    trains=[train],
    block_manager=blocks,
    dispatcher=dispatcher,
    plan_dispatcher=plan_dispatcher,
)
result = session.tick(1.0 / 60.0)
assert result.just_stopped == (), "parked trains must not emit arrival events"
assert train in session.trains
assert isinstance(result.signal_colors, dict)
assert dispatcher.network is network
assert plan_dispatcher.network is network
print("✅ GameSession 无窗口构造与 parked tick 通过")

# Runtime owners must move together. A roster/world replacement cannot leave
# dispatchers pointing at old objects or carry frame-local actions across it.
replacement_network = RailNetwork()
replacement_left = replacement_network.add_node(Vec3(0.0, 0.0, 0.0))
replacement_right = replacement_network.add_node(Vec3(30.0, 0.0, 0.0))
replacement_network.add_edge(replacement_left, replacement_right)
replacement_signals = SignalTable()
replacement_pois = POITable()
replacement_stations = StationTable()
plan_dispatcher._decouple_actions = [object()]
plan_dispatcher._pending_resolved_route = object()
session.replace_world(
    network=replacement_network,
    signals=replacement_signals,
    pois=replacement_pois,
    stations=replacement_stations,
    trains=[],
)
assert session.network is replacement_network and session.trains == []
assert dispatcher.network is replacement_network
assert dispatcher.signals is replacement_signals
assert plan_dispatcher.network is replacement_network
assert plan_dispatcher.pois is replacement_pois
assert plan_dispatcher.stations is replacement_stations
assert plan_dispatcher.take_decouple_actions() == []
assert plan_dispatcher._pending_resolved_route is None
try:
    session.replace_trains([train])
except ValueError:
    pass
else:
    raise AssertionError("a train from the previous network must be rejected")
print("✅ GameSession 世界替换同步依赖、清理瞬态动作并拒绝跨路网列车")


class _SpyTrain:
    def __init__(self, name: str, moving: bool) -> None:
        self.name = name
        self.moving = moving
        self.v_target = 7.0

    def is_moving(self) -> bool:
        return self.moving

    def is_parked(self) -> bool:
        return not self.moving


class _SpyPlanDispatcher:
    def __init__(self, events: list[str]) -> None:
        self.events = events

    def tick(self, train: _SpyTrain, trains: list[_SpyTrain]) -> None:
        self.events.append(f"plan:{train.name}")

    def on_arrival(self, train: _SpyTrain) -> None:
        self.events.append(f"arrival:{train.name}")

    def take_decouple_actions(self) -> list:
        self.events.append("plan.decouple")
        return []


class _SpyDispatcher:
    def __init__(self, events: list[str]) -> None:
        self.events = events
        self.network = None
        self.signals = None
        self.block_manager = None

    def tick(
        self,
        train: _SpyTrain,
        dt: float,
        v_target: float,
        trains: list[_SpyTrain],
    ) -> None:
        self.events.append(f"dispatch:{train.name}")
        if train.name == "moving":
            train.moving = False


class _SpySignals:
    def __init__(self, events: list[str]) -> None:
        self.events = events

    def prune_missing(self, network) -> None:
        self.events.append("signals.prune")


class _SpyBlocks:
    def __init__(self, events: list[str]) -> None:
        self.events = events

    def rebuild(self, network, signals) -> None:
        self.events.append("blocks.rebuild")

    def tick_reservations(self, trains) -> None:
        self.events.append("blocks.reservations")

    def compute_colors(self, trains, network, signals) -> dict:
        self.events.append("blocks.colors")
        return {}


events: list[str] = []
moving = _SpyTrain("moving", moving=True)
edited = _SpyTrain("edited", moving=True)
spy_signals = _SpySignals(events)
spy_blocks = _SpyBlocks(events)
spy_session = GameSession(
    network=object(),
    signals=spy_signals,
    pois=object(),
    stations=object(),
    trains=[moving, edited],
    block_manager=spy_blocks,
    dispatcher=_SpyDispatcher(events),
    plan_dispatcher=_SpyPlanDispatcher(events),
)

result = spy_session.tick(
    1.0 / 60.0,
    skip_plan_train=edited,
)
assert events == [
    "plan:moving",
    "dispatch:moving",
    "dispatch:edited",
    "plan.decouple",
    "arrival:moving",
    "signals.prune",
    "blocks.rebuild",
    "blocks.reservations",
    "blocks.colors",
], events
assert result.just_stopped == (moving,)
print("✅ GameSession tick 顺序、编辑态跳过计划与 just-stopped 契约通过")


class _FakeConsist:
    def __init__(self, plan=None) -> None:
        self.plan = plan

    def control_winner(self):
        return self


class _FakeControlTrain:
    def __init__(self, plan=None) -> None:
        self.state = type("State", (), {"consist": _FakeConsist(plan)})()
        self.plan_paused = False
        self.control_authority = None
        self.emergency_stops = 0

    def emergency_stop(self) -> None:
        self.emergency_stops += 1


class _FakePlanDispatcher:
    def __init__(self) -> None:
        self.calls = []

    def set_paused(self, train, paused: bool) -> None:
        self.calls.append((train, paused))
        train.plan_paused = paused


command_plan_dispatcher = _FakePlanDispatcher()
command_session = GameSession(
    network=network,
    signals=signals,
    pois=pois,
    stations=stations,
    trains=[],
    block_manager=blocks,
    dispatcher=dispatcher,
    plan_dispatcher=command_plan_dispatcher,
)
planned_train = _FakeControlTrain(plan=object())
paused_result = command_session.dispatch(ToggleTrainControl(planned_train))
assert paused_result.action == "plan_paused"
assert paused_result.cruise_speed == 0.0
assert planned_train.plan_paused
assert command_plan_dispatcher.calls[-1] == (planned_train, True)
resumed_result = command_session.dispatch(ToggleTrainControl(planned_train))
assert resumed_result.action == "plan_resumed"
assert resumed_result.cruise_speed > 0.0
assert not planned_train.plan_paused
assert command_plan_dispatcher.calls[-1] == (planned_train, False)

manual_train = _FakeControlTrain(plan=None)
no_plan_result = command_session.dispatch(ToggleTrainControl(manual_train))
assert no_plan_result.action == "no_plan"
assert no_plan_result.cruise_speed == 0.0
assert manual_train.emergency_stops == 0
assert not manual_train.plan_paused
assert command_plan_dispatcher.calls == [(planned_train, True), (planned_train, False)]
print("✅ GameSession 控制命令：计划暂停/继续与无计划非变更契约通过")
