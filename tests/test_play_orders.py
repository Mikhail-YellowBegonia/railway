"""PLAY 控制边界：计划编辑是列车运行指令的唯一入口。"""
import os
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
import sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import pygame
pygame.init()

import tempfile
import controller.game_loop as gl_module
from model.vec3 import Vec3
from model.rail_network import RailNetwork
from model.geojson_writer import write_geojson
from model.wagon import Consist, create_simple_wagon
from model.occupancy import OccupancyState
from model.train_entity import TrainEntity, TrainState
from model.train_physics import RealisticElectric
from model.plan import FixedRoute, Plan, PlanItem

DT = 1.0 / 60.0

# 自建直线网络：0..240 每 60m（e0..e3），写临时 geojson 供 GameLoop 加载。
net = RailNetwork()
ns = [net.add_node(Vec3(i * 60.0, 0.0, 0.0)) for i in range(5)]
edges = [net.add_edge(ns[i], ns[i + 1]) for i in range(4)]

_tmp = os.path.join(tempfile.gettempdir(), "play_orders_net.geojson")
if os.path.exists(_tmp):
    os.remove(_tmp)
write_geojson(net, _tmp)

_backup = gl_module.SAVE_PATH
try:
    gl_module.SAVE_PATH = _tmp  # 指向自建存档 → GameLoop 加载它
    from controller.game_loop import GameLoop
    gl = GameLoop(_tmp)
    e0, e2 = edges[0], edges[2]

    # 默认三车编组的执行权必须显式且可配置，不能依赖 UUID 平手。
    gl.editor.set_mode(gl_module.EditMode.PLAY)
    gl._play_left_click(net.nodes[0].position)
    gl._play_left_click(net.nodes[1].position)
    default_train = gl.active_train
    assert default_train is not None
    default_wagons = default_train.state.consist.wagons
    assert [wagon.have_control for wagon in default_wagons] == [True, False, False]
    assert default_train.state.consist.control_winner() is default_wagons[0]
    gl.inspect_train = default_train
    assert gl._handle_inspect_control_key(
        pygame.event.Event(pygame.KEYDOWN, key=pygame.K_2),
    )
    assert gl._handle_inspect_control_key(
        pygame.event.Event(pygame.KEYDOWN, key=pygame.K_c),
    )
    assert default_wagons[1].have_control
    assert gl._handle_inspect_control_key(
        pygame.event.Event(pygame.KEYDOWN, key=pygame.K_RIGHTBRACKET),
    )
    assert default_wagons[1].priority == 1
    assert default_train.state.consist.control_winner() is default_wagons[1]
    default_train.assign_route([(e0.edge_id, 1)], 10.0, (e0.edge_id, 0.5, 1))
    before_priority = default_wagons[1].priority
    gl._handle_inspect_control_key(
        pygame.event.Event(pygame.KEYDOWN, key=pygame.K_RIGHTBRACKET),
    )
    assert default_wagons[1].priority == before_priority
    default_train.emergency_stop()
    gl.trains.clear()
    gl.active_train = None
    gl.inspect_train = None
    print("✅ 控制车：默认执行权显式，I 面板只允许停放时调整")

    def place(eid, head_s, direction=1):
        wagons = [create_simple_wagon(length=20.0, mass=50.0, P_rated=3000.0)]
        occ = OccupancyState(occupied=[(eid, direction)], occupied_offset=0.0,
                             s=head_s, route=[])
        t = TrainEntity(TrainState(occupancy=occ, remaining_to_goal=0.0, v=0.0,
                                   consist=Consist(wagons=wagons)), gl.network,
                        RealisticElectric())
        t.kinematics = t._build_kinematics()
        return t

    # PLAY 右键是空操作，不得改变 route、goal 或速度。
    t_boundary = place(e0.edge_id, head_s=20.0)
    gl.replace_trains([t_boundary])
    gl.active_train = t_boundary
    gl.editor.set_mode(gl_module.EditMode.PLAY)
    before_state = (
        list(t_boundary.state.occupancy.route), t_boundary.state.goal,
        t_boundary.state.remaining_to_goal, t_boundary.v_target,
    )
    before_consist = t_boundary.state.consist
    before_wagons = tuple(before_consist.wagons)
    before_partner = t_boundary.couple_approach_partner
    before_train_count = len(gl.trains)
    gl._handle_mouse_down(pygame.event.Event(
        pygame.MOUSEBUTTONDOWN, button=3, pos=(512, 384),
    ))
    after_state = (
        list(t_boundary.state.occupancy.route), t_boundary.state.goal,
        t_boundary.state.remaining_to_goal, t_boundary.v_target,
    )
    assert after_state == before_state
    print("✅ PLAY 右键不改变列车运行状态")

    # 旧手动驾驶/连挂/折返键在普通 PLAY 中不再控制列车；计划编辑器内的
    # K/Enter/R 语义由 plan_editor.active 单独持有。
    for key in (pygame.K_k, pygame.K_RETURN, pygame.K_r):
        gl._handle_keydown(pygame.event.Event(pygame.KEYDOWN, key=key))
        assert (
            list(t_boundary.state.occupancy.route), t_boundary.state.goal,
            t_boundary.state.remaining_to_goal, t_boundary.v_target,
        ) == before_state
        assert t_boundary.state.consist is before_consist
        assert tuple(t_boundary.state.consist.wagons) == before_wagons
        assert t_boundary.couple_approach_partner is before_partner
        assert len(gl.trains) == before_train_count
    print("✅ PLAY 的 K/Enter/R 不改变运行状态或编组")

    # ---- 场景 D：空格显式暂停计划自动驾驶；调度器不得下一帧重新抢回控制。
    tD = place(e0.edge_id, head_s=20.0)
    driver = tD.state.consist.control_winner()
    assert driver is not None
    driver.plan = Plan([PlanItem.goto(
        (e2.edge_id, 0.5, 1),
        fixed_route=FixedRoute(
            ((e0.edge_id, 1), (edges[1].edge_id, 1), (e2.edge_id, 1)),
            20.0, 30.0,
        ),
    )])
    gl.replace_trains([tD])
    gl.active_train = tD
    gl.train_v_target = 12.0
    gl.plan_dispatcher.tick(tD, gl.trains)
    assert tD.plan_execution is not None and tD.controller is not None
    gl._handle_keydown(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_SPACE))
    assert tD.plan_paused and tD.is_parked()
    assert not tD.state.occupancy.route and tD.plan_execution is None
    for _ in range(3):
        gl.plan_dispatcher.tick(tD, gl.trains)
    assert tD.is_parked() and not tD.state.occupancy.route, \
        "计划暂停后调度器不得自动重新投影路线"
    gl._handle_keydown(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_SPACE))
    assert not tD.plan_paused
    gl.plan_dispatcher.tick(tD, gl.trains)
    assert tD.plan_execution is not None and tD.controller is not None
    print("✅ 计划空格暂停：彻底停车并锁住调度；再次空格后从冻结路线继续")

    # 基础调度计划选单入口：O 开关，Esc 优先关闭选单。
    gl._handle_keydown(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_o))
    assert gl.plan_menu_open
    gl._handle_keydown(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_ESCAPE))
    assert not gl.plan_menu_open and gl.active_train is tD
    print("✅ 基础调度计划选单：O 打开，Esc 关闭且不丢失焦点列车")

    gl.running = False
finally:
    gl_module.SAVE_PATH = _backup
    if os.path.exists(_tmp):
        os.remove(_tmp)
    pygame.quit()

print("\n✅ PLAY 计划控制边界回归通过")
