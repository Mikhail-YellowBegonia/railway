"""P5：最小计划编辑器的门禁、冻结和错误反馈。"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from controller.plan_editor import PlanEditor
from application.game_session import GameSession
from application.commands import MovePlanItem, TogglePlanRepeat
from model.block import BlockManager
from model.dispatch import TrainDispatcher
from model.occupancy import OccupancyState
from model.rail_network import RailNetwork
from model.train_entity import TrainEntity, TrainState
from model.train_physics import SimplePhysics
from model.vec3 import Vec3
from model.wagon import Consist, create_simple_car
from model.plan import Plan, PlanCommand, PlanItem
from model.plan_dispatch import PlanDispatcher
from model.poi import POIKind, POIMemberKind, POITable, StationTable
from model.signal import SignalTable


network = RailNetwork()
a = network.add_node(Vec3(0.0, 0.0, 0.0))
b = network.add_node(Vec3(10.0, 0.0, 0.0))
c = network.add_node(Vec3(20.0, 0.0, 0.0))
x = network.add_node(Vec3(0.0, 20.0, 0.0))
y = network.add_node(Vec3(10.0, 20.0, 0.0))
e0 = network.add_edge(a, b).edge_id
e1 = network.add_edge(b, c).edge_id
isolated = network.add_edge(x, y).edge_id
wagon = create_simple_car(length=5.0, mass=30.0, P_rated=1000.0, have_control=True)
train = TrainEntity(
    TrainState(OccupancyState([(e0, 1)], 0.0, 0.0, []), 0.0, 0.0, Consist([wagon])),
    network,
    SimplePhysics(),
)
pois = POITable()
pois.create(
    POIMemberKind.EDGE, [e1], kind=POIKind.PLATFORM,
    name="Platform 1", poi_id="platform-1", network=network,
)
stations = StationTable()


def make_session(trains, *, passable_fn=None):
    signals = SignalTable()
    blocks = BlockManager()
    plans = PlanDispatcher(
        network, pois=pois, stations=stations, passable_fn=passable_fn,
    )
    return GameSession(
        network=network, signals=signals, pois=pois, stations=stations,
        trains=trains, block_manager=blocks,
        dispatcher=TrainDispatcher(network, signals, blocks),
        plan_dispatcher=plans,
    )


session = make_session([train])
editor = PlanEditor(network, command_dispatch=session.dispatch)

# ① 只有停放且有控制车的列车能进入。
train.assign_route([(e1, 1)], 20.0, (e1, 1.0, 1))
ok, message = editor.enter(train)
assert not ok and "完全停放" in message
train.emergency_stop()
ok, message = editor.enter(train)
assert ok and editor.owner is wagon
print("✅ ① 计划编辑门禁明确拒绝行驶中列车")

# ② 不可达必须保留失败原因，Enter 不得静默创建条目。
message = editor.click_edge(isolated, 0.5)
assert "计划解析失败" in message and editor.draft.failure
ok, message = editor.confirm()
assert not ok and "计划确认失败" in message and wagon.plan is None
print("✅ ② 不可达草稿标红所需原因完整，确认被拒绝")

# ③ 设置可达终点；第二条以上一条终点为编辑预览起点，但计划本身保持动态。
assert "计划终点" in editor.click_edge(e1, 1.0)
ok, message = editor.confirm()
assert ok and wagon.plan is not None and len(wagon.plan) == 1
assert wagon.plan.requires_closed_cycle
assert wagon.plan.validate_cycle(network) == []
first = wagon.plan.items[0]
assert first.fixed_route is None
assert "计划终点" in editor.click_edge(e0, 0.0)
ok, message = editor.confirm()
assert ok and len(wagon.plan) == 2
second = wagon.plan.items[1]
assert second.fixed_route is None
ok, message = editor.finalize_cycle()
assert ok, message
assert wagon.plan.loop_route is None
assert not wagon.plan.requires_closed_cycle
print("✅ ③ 连续确认两条动态计划，不冻结路线或循环接缝")

# ④ 回退顺序先终点、后锚点；取消清空草稿但保留已确认计划。
assert "锚点" in editor.click_node(b.node_id)
assert "终点" in editor.click_edge(e1, 0.5)
assert "终点" in editor.backspace()
assert editor.draft.goal is None and len(editor.draft.anchors) == 1
assert "锚点" in editor.backspace()
editor.cancel()
assert not editor.active and len(wagon.plan) == 2
print("✅ ④ Backspace 分层回退，Esc 语义只丢草稿")

# ⑤ 动态计划不再要求编辑期可证明 n→1 固定接缝；运行时从实际车头解析。
one_way_wagon = create_simple_car(
    length=5.0, mass=30.0, P_rated=1000.0, have_control=True,
)
one_way_train = TrainEntity(
    TrainState(OccupancyState([(e0, 1)], 0.0, 0.0, []), 0.0, 0.0,
               Consist([one_way_wagon])),
    network,
    SimplePhysics(),
)
one_way_passable = lambda _edge, direction: direction > 0
one_way_session = make_session([one_way_train], passable_fn=one_way_passable)
one_way_editor = PlanEditor(
    network, passable_fn=one_way_passable,
    command_dispatch=one_way_session.dispatch,
)
assert one_way_editor.enter(one_way_train)[0]
assert "计划终点" in one_way_editor.click_edge(e0, 0.5)
assert one_way_editor.confirm()[0]
assert "计划终点" in one_way_editor.click_edge(e1, 1.0)
assert one_way_editor.confirm()[0]
ok, message = one_way_editor.finalize_cycle()
assert ok and "动态计划" in message
assert one_way_editor.active and one_way_wagon.plan.loop_route is None
print("✅ ⑤ 动态计划不冻结 n→1 接缝，折返时从实际车头重新寻路")

# ⑥ P7 最小入口：K 冻结驶向目标后钩，W 直接追加零速等待。
wagon.plan = None
ok, _message = editor.enter(train)
assert ok
target_wagon = create_simple_car(length=5.0, mass=30.0, P_rated=None)
target = TrainEntity(
    TrainState(OccupancyState([(e1, 1)], 0.0, 5.0, []), 0.0, 0.0,
               Consist([target_wagon])),
    network,
    SimplePhysics(),
)
ok, message = editor.append_goto_couple(target, "head")
assert ok and wagon.plan is not None and len(wagon.plan) == 1
couple_item = wagon.plan.items[0]
assert couple_item.command is PlanCommand.GOTO_COUPLE
assert couple_item.train_ref is None
assert couple_item.couple_selector is not None
assert couple_item.couple_selector.edge_id == e1
assert couple_item.fixed_route is None
assert couple_item.couple_selector.direction is None
ok, message = editor.append_wait_couple()
assert ok and len(wagon.plan) == 2
assert wagon.plan.items[1].command is PlanCommand.WAIT_COUPLE
ok, message = editor.finalize_cycle()
assert ok and "动态计划" in message
assert wagon.plan.repeat and not wagon.plan.requires_closed_cycle
assert wagon.plan.loop_route is None
wagon.plan.advance()
wagon.plan.advance()
assert not wagon.plan.is_complete and wagon.plan.current() is couple_item
print("✅ ⑥ 编辑态 K/W 创建动态 edge 连挂链，计划可回绕")

# P7c：允许用本编组暴露端头所在 edge 预建未来 selector，不绑定本车厢。
wagon.plan = None
editor.cancel()
ok, _message = editor.enter(train)
assert ok
ok, message = editor.append_goto_couple(train, "head")
assert ok, message
assert wagon.plan is not None and len(wagon.plan) == 1
own_selector = wagon.plan.items[0].couple_selector
assert own_selector is not None
assert wagon.plan.items[0].train_ref is None
assert own_selector.direction is None
print("✅ ⑥b 本编组暴露端可用于预建 selector，计划不绑定当前车厢")

# P7c UX：不依赖受保护的本车端头，直接在目标 edge 上按 K 预建 selector。
wagon.plan = None
ok, message = editor.append_goto_couple_edge(e1, target_t=0.5)
assert ok, message
edge_selector = wagon.plan.items[0].couple_selector
assert edge_selector is not None and edge_selector.edge_id == e1
assert edge_selector.direction is None
print("✅ ⑥c 直接选择 edge 创建 selector，支持目标仍在本编组时的 headshunt")

# P10：POI selector 保存声明式意图，不要求编辑期冻结唯一 edge/path。
wagon.plan = None
ok, message = editor.append_goto_couple_poi("platform-1")
assert ok, message
poi_item = wagon.plan.items[-1]
assert poi_item.couple_selector is not None
assert poi_item.couple_selector.poi_id == "platform-1"
assert poi_item.fixed_route is None
print("✅ ⑥d POI 连挂 selector 保存声明式意图，不冻结唯一路径")

before_count = len(wagon.plan)
ok, message = editor.append_goto_couple_poi("missing-poi")
assert not ok and "不存在" in message
assert len(wagon.plan) == before_count
print("✅ ⑥e 失效 POI selector 在应用边界拒绝，不污染正式计划")

# ⑦ 最小管理能力：编辑态可删除当前条目或清空计划；不在数据层隐式重算路线。
wagon.plan = Plan([PlanItem.wait_couple(), PlanItem.wait_couple()], repeat=False)
ok, message = editor.remove_current()
assert ok and "已删除第 1 条" in message and len(wagon.plan) == 1
ok, message = editor.clear_plan()
assert ok and wagon.plan is None
print("✅ ⑦ 编辑态 Delete / Ctrl+Delete 所需的删除当前条目和清空计划能力")

# ⑧ 调度面板与编辑器共用同一命令边界：修改活动租约前先暂停，重排时保持当前条目。
first_wait = PlanItem.wait_couple()
second_reverse = PlanItem.reverse()
wagon.plan = Plan([first_wait, second_reverse])
wagon.plan.pointer = 0
train.plan_execution = object()
move_result = session.dispatch(MovePlanItem(train, wagon, 0, 1))
assert move_result.ok and move_result.paused and move_result.item_index == 1
assert train.plan_paused and train.plan_execution is None
assert wagon.plan.items == [second_reverse, first_wait]
assert wagon.plan.pointer == 1 and wagon.plan.current() is first_wait
repeat_result = session.dispatch(TogglePlanRepeat(train, wagon))
assert repeat_result.ok and not wagon.plan.repeat
print("✅ ⑧ 应用命令统一计划重排/循环切换，并在活动租约修改前安全暂停")

stale_owner = create_simple_car(
    length=5.0, mass=30.0, P_rated=1000.0, have_control=True,
)
rejected = session.dispatch(TogglePlanRepeat(train, stale_owner))
assert not rejected.ok and "不属于当前编组" in rejected.message
assert not wagon.plan.repeat
print("✅ ⑨ 过期控制车引用被应用边界拒绝")

print("\n全部通过")
