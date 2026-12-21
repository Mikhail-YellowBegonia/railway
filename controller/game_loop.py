from __future__ import annotations

import sys
import os

import pygame

from model.rail_network import RailNetwork
from model.vec3 import Vec3
from model.save_service import SaveError
from application.session_persistence import SessionPersistence
from view.camera import Camera
from view.gui_layer import GameGUI
from view.renderer import Renderer
from controller.editor import Editor, EditMode, BuildState
from controller.ui_state import (
    FeedbackCenter,
    FeedbackLevel,
    UIContext,
    action_hints,
)
from controller.action_router import action_for_key
from application.commands import (
    ClearPlan,
    MovePlanItem,
    RemovePlanItem,
    SpawnTrainAtDepot,
    TogglePlanRepeat,
    ToggleTrainControl,
)
from application.game_session import GameSession

WINDOW_W = 1024
WINDOW_H = 768

SAVE_PATH = "manual_track.geojson"

PAN_BUTTONS_IDLE = {1, 2, 3}
PAN_BUTTONS_OTHER = {2}

class GameLoop:
    @property
    def session(self) -> GameSession:
        return self._session

    @property
    def network(self):
        session = getattr(self, "_session", None)
        return session.network if session is not None else self._network

    @network.setter
    def network(self, value) -> None:
        if getattr(self, "_session", None) is not None:
            raise AttributeError("network is owned by GameSession; use replace_world()")
        self._network = value

    @property
    def signals(self):
        session = getattr(self, "_session", None)
        return session.signals if session is not None else self._signals

    @signals.setter
    def signals(self, value) -> None:
        if getattr(self, "_session", None) is not None:
            raise AttributeError("signals are owned by GameSession; use replace_world()")
        self._signals = value

    @property
    def pois(self):
        session = getattr(self, "_session", None)
        return session.pois if session is not None else self._pois

    @pois.setter
    def pois(self, value) -> None:
        if getattr(self, "_session", None) is not None:
            raise AttributeError("POIs are owned by GameSession; use replace_world()")
        self._pois = value

    @property
    def stations(self):
        session = getattr(self, "_session", None)
        return session.stations if session is not None else self._stations

    @stations.setter
    def stations(self, value) -> None:
        if getattr(self, "_session", None) is not None:
            raise AttributeError("stations are owned by GameSession; use replace_world()")
        self._stations = value

    @property
    def trains(self):
        session = getattr(self, "_session", None)
        return session.trains if session is not None else self._trains

    @trains.setter
    def trains(self, value) -> None:
        if getattr(self, "_session", None) is not None:
            raise AttributeError("trains are owned by GameSession; use replace_trains()")
        self._trains = value

    @property
    def save_service(self):
        return self.persistence.save_service

    @property
    def save_name(self) -> str:
        return self.persistence.save_name

    def __init__(self, geo_path: str) -> None:
        pygame.init()
        self.surface = pygame.display.set_mode((WINDOW_W, WINDOW_H), pygame.RESIZABLE)
        pygame.display.set_caption("Railway")
        self.clock = pygame.time.Clock()
        self.camera = Camera()
        self.renderer = Renderer(self.surface, self.camera)
        self.gui = GameGUI(self.surface.get_size())
        self.feedback = FeedbackCenter()
        # A0.1: keep the legacy default path, but route all writes through the
        # named-save/atomic-write boundary.  Tests may still override SAVE_PATH.
        save_path = os.path.abspath(SAVE_PATH)
        self.persistence = SessionPersistence(save_path)
        loaded_world = self.persistence.load(geo_path)
        self.network = loaded_world.network
        self.signals = loaded_world.signals
        self.pois = loaded_world.pois
        self.stations = loaded_world.stations
        if os.path.exists(SAVE_PATH):
            print(f"已加载存档 {SAVE_PATH}（{len(self.network.edges)} 条边）")
        self.editor = Editor(
            self.network,
            self._split_edge_with_guard,
            self._can_split_edge_with_guard,
        )
        self.running = True

        # Step 3：固定闭塞管理（block 划分 + 占用推导信号颜色，每帧 rebuild，
        # 见 model/block.py 顶部关于重算频率的说明）
        from model.block import BlockManager
        self.block_manager = BlockManager()

        # Step 6：信号-运动调度（授权边界 + 预约推进 + 信号前停车等待），
        # 见 model/dispatch.py。每帧对每列车 tick 一次。
        from model.dispatch import TrainDispatcher
        self.dispatcher = TrainDispatcher(self.network, self.signals, self.block_manager)
        from model.plan_dispatch import PlanDispatcher
        self.plan_dispatcher = PlanDispatcher(
            self.network, pois=self.pois, stations=self.stations,
            passable_fn=self.signals.passable_topology_only,
        )
        from controller.plan_editor import PlanEditor
        self.plan_editor = PlanEditor(
            self.network, self.signals.passable_topology_only,
        )
        from controller.poi_editor import POIEditor
        self.poi_editor = POIEditor(self.network, self.pois, self.stations)
        self.poi_name_editing = False

        # 平移状态（受模式影响触发集）
        self._pan_button: int | None = None  # 当前正在按的平移按钮（None 表示未平移）
        self._pan_last_mouse: pygame.Vector2 = pygame.Vector2(0, 0)
        # 用于区分"按下=平移"还是"按下未拖动=点击"（仅 IDLE 模式相关，其它模式无歧义）
        self._pan_button_down_pos: pygame.Vector2 = pygame.Vector2(0, 0)
        self._pan_moved: bool = False

        # 空间索引可视化开关（I 键切换）
        self.debug_show_tiles = False
        self.debug_show_ids = False

        # PLAY 模式状态
        self.train_path = None                     # 当前可视化路径（焦点列车）

        # 放置列车的两步流程
        self.train_placement_node_id = None        # 第一步：选中的放置节点
        self.train_placement_consist = None        # 待放置的车组
        self.train_placement_depot_id: str | None = None
        self.train_placement_direction: int = 1
        self.consist_builder = None

        # 列车列表 + 焦点（E 阶段）
        # All restored objects share the network assembled by SessionPersistence.
        self.trains: list["TrainEntity"] = loaded_world.trains
        if self.trains:
            print(f"已还原 {len(self.trains)} 列列车")
        self._session = GameSession(
            network=self.network,
            signals=self.signals,
            pois=self.pois,
            stations=self.stations,
            trains=self.trains,
            block_manager=self.block_manager,
            dispatcher=self.dispatcher,
            plan_dispatcher=self.plan_dispatcher,
        )
        self.plan_editor.bind_dispatch(self.session.dispatch)
        self.active_train: "TrainEntity | None" = None
        self.train_v_target: float = 0.0           # 焦点列车的巡航速度（m/s）
        self.inspect_train: "TrainEntity | None" = None  # 编组面板目标（I 键切换）
        self.inspect_wagon_index: int = 0
        # 基础调度计划选单骨架：O 键开关。当前只读，后续交互在此入口扩展。
        self.plan_menu_open: bool = False
        self.schedule_selected_index: int = 0
        # 车钩悬停状态（docs/consist_ui.md F 阶段完整 UI）：
        # None = 未悬停；否则 (列车, kind, key)——
        #   kind='internal', key=int(i)  → 第 i 个节间车钩（decouple_at(i) 的解挂点）
        #   kind='end',      key='head'/'tail' → 端头车钩（连挂点，见 coupling.py）
        self._hovered_coupler: tuple["TrainEntity", str, int | str] | None = None
        # self.signals（DirectedEdge -> SignalState 旁挂表）已在上方加载
        # 网络时同步初始化/还原，不在这里重复创建。

    def replace_world(self, network, signals, pois, stations, trains) -> None:
        """Install a loaded world and synchronize all adapter references once."""
        self.session.replace_world(
            network=network,
            signals=signals,
            pois=pois,
            stations=stations,
            trains=trains,
        )
        self.plan_editor.cancel()
        self.poi_editor.reset_draft()
        self.editor.network = network
        self.plan_editor.network = network
        self.plan_editor.passable_fn = signals.passable_topology_only
        self.poi_editor.network = network
        self.poi_editor.pois = pois
        self.poi_editor.stations = stations
        self.active_train = None
        self.inspect_train = None
        self._hovered_coupler = None
        self.train_path = None

    def replace_trains(self, trains) -> None:
        """Install a roster and clear UI references that no longer belong to it."""
        self.session.replace_trains(trains)
        if self.active_train not in trains:
            self.active_train = None
        if self.inspect_train not in trains:
            self.inspect_train = None
        if self._hovered_coupler is not None and self._hovered_coupler[0] not in trains:
            self._hovered_coupler = None

    def save_session(self, name: str | None = None) -> str:
        """Save the complete current session atomically and return its path."""
        return self.persistence.save(self.session, name)

    def save_session_as(self, name: str) -> str:
        """Save under a new slot without changing the world; select that slot."""
        return self.save_session(name)

    def run(self) -> None:
        while self.running:
            for event in pygame.event.get():
                self._handle_event(event)

            # 每帧同步键盘修饰键状态到 Editor（force_straight 等）
            self._sync_modifiers()

            # 更新列车（Step 6：由调度器做授权+预约推进+物理积分；停放列车
            # 在 tick 内直接 no-op，信号前等待的列车也在 tick 内尝试续约恢复）
            dt = self.clock.get_time() / 1000.0

            tick_result = self.session.tick(
                dt,
                skip_plan_train=(self.plan_editor.train
                                  if self.plan_editor.active else None),
            )
            self._apply_session_events(tick_result)
            signal_colors = tick_result.signal_colors

            # 相机跟随列车
            if self.camera.follow_enabled and self.active_train is not None:
                wagon_poses = self.active_train.kinematics.get_all_wagon_poses(self.active_train.state.s)
                if wagon_poses:
                    lead_pose = wagon_poses[0]
                    self.camera.set_center_smooth(lead_pose.position.x, lead_pose.position.y)

            mouse_world = self._mouse_world_pos()
            self.editor.update_hover(mouse_world)

            self.renderer.clear()
            self.renderer.draw_grid()
            # 空间索引可视化（I 键切换，在 draw_network 之前绘制，避免遮挡轨道）
            if self.debug_show_tiles:
                from view.renderer import draw_spatial_index_debug
                draw_spatial_index_debug(
                    self.renderer.surface,
                    self.camera,
                    self.network,
                    cursor_world_pos=mouse_world,
                    query_radius=30.0,  # 可调整，匹配吸附阈值
                )
            self.renderer.draw_pois(
                self.network, self.pois,
                self.poi_editor if self.editor.mode == EditMode.POI else None,
                self.stations,
            )
            self.renderer.draw_network(self.network, self.editor)
            from model import route_debug
            if self.debug_show_ids or route_debug.is_enabled():
                from view.renderer import draw_network_ids
                draw_network_ids(self.renderer.surface, self.camera, self.network, self.renderer._font)
            self.renderer.draw_overlay(
                self.network, self.editor, mouse_world, self.signals, signal_colors,
            )
            if self.plan_editor.active:
                from view.renderer import draw_plan_editor_overlay
                draw_plan_editor_overlay(
                    self.renderer.surface, self.camera, self.network,
                    self.renderer._font, self.plan_editor,
                )
            elif self.plan_menu_open and self.active_train is not None:
                from view.renderer import draw_plan_schedule_preview
                draw_plan_schedule_preview(
                    self.renderer.surface, self.camera, self.network,
                    self.renderer._font, self.active_train,
                    self.schedule_selected_index,
                )
            # PLAY 模式可视化：路径预览按需从 occupancy+route 现拼，不缓存
            if (self.editor.mode == EditMode.PLAY and self.active_train is not None
                    and self.active_train.state.occupancy.route):
                from view.renderer import draw_pathfinding_debug
                from model.pathfinding import Path as _Path
                occ = self.active_train.state.occupancy
                preview_path = _Path(
                    edges=list(occ.occupied) + list(occ.route),
                    total_cost=sum(self.network.edges[e[0]].length
                                  for e in occ.occupied + occ.route),
                )
                draw_pathfinding_debug(
                    self.renderer.surface, self.camera, self.network,
                    self.renderer._font, None, None, preview_path,
                )
            # 放置虚影：显示所有可能方向的列车预览（半透明灰色）
            if self.train_placement_node_id is not None and self.train_placement_consist is not None:
                from view.renderer import draw_debug_train
                from model.rigid_kinematics import RigidWagonKinematics
                from model.pathfinding import Path, _directed_from

                placement_node = self.network.nodes[self.train_placement_node_id]
                for eid in placement_node.incident_edge_ids:
                    # 为每条关联边创建临时路径和运动学
                    park_directed = _directed_from(self.network, eid, self.train_placement_node_id)
                    temp_path = Path(edges=[park_directed], total_cost=self.network.edges[eid].length)

                    try:
                        temp_kin = RigidWagonKinematics(
                            self.network, temp_path, self.train_placement_consist
                        )
                        # 绘制半透明虚影（灰色，occupied=False 会用橙色，这里需要自定义颜色）
                        # 暂时用橙色表示虚影，后续可以添加颜色参数
                        draw_debug_train(
                            self.renderer.surface,
                            self.camera,
                            temp_kin,
                            0.0,
                            occupied=False,  # 橙色虚影
                        )
                    except Exception:
                        # 如果路径太短无法容纳列车，跳过
                        pass

            # 非焦点列车（蓝色线框）
            from view.renderer import draw_debug_train as _draw_train
            COLOR_INACTIVE = (80, 140, 220)
            for t in self.trains:
                if t is not self.active_train:
                    _draw_train(self.renderer.surface, self.camera,
                                t.kinematics, t.state.s, color=COLOR_INACTIVE)

            if self.active_train is not None:
                from view.renderer import draw_debug_train, draw_train_hud
                # 焦点列车（红色）
                draw_debug_train(
                    self.renderer.surface,
                    self.camera,
                    self.active_train.kinematics,
                    self.active_train.state.s,
                    occupied=True,
                )
                # 制动区判断（HUD 显示用）
                _v = self.active_train.state.v
                _a_b = abs(self.active_train.physics.compute_acceleration(
                    _v, 0.0, 1.0, self.active_train.state.consist))
                _in_braking = False
                if self.active_train.controller is not None:
                    _d_stop = (_v ** 2) / max(1e-6, 2 * _a_b) \
                              * self.active_train.controller.safety_margin
                    _in_braking = (self.active_train.kinematics.total_length
                                   - self.active_train.state.s) <= _d_stop
                draw_train_hud(
                    self.renderer.surface,
                    self.renderer._font,
                    self.active_train.state.s,
                    self.active_train.state.v,
                    self.active_train.last_a,
                    self.active_train.kinematics.total_length,
                    self.train_v_target,
                    braking=_in_braking,
                )
                from view.renderer import draw_plan_hud
                draw_plan_hud(
                    self.renderer.surface, self.renderer._font,
                    self.active_train, self.plan_editor.active,
                )
            from view.renderer import (draw_train_tooltip, draw_consist_panel,
                                       draw_coupler_highlight,
                                       draw_end_coupler_highlight, draw_text_tooltip)
            if self.editor.mode == EditMode.POI or self.plan_editor.active:
                self._update_hovered_poi(mouse_world)
                hovered_poi = self.pois.get(self.poi_editor.hovered_poi_id or "")
                if hovered_poi is not None:
                    mx, my = pygame.mouse.get_pos()
                    action = (
                        "K 创建声明式连挂 selector"
                        if self.plan_editor.active and hovered_poi.member_kind.value == "edge"
                        else "Delete 删除"
                    )
                    draw_text_tooltip(
                        self.renderer.surface, self.renderer._font, (mx, my),
                        f"{hovered_poi.name} · {hovered_poi.kind.value} · "
                        f"{len(hovered_poi.member_ids)} {hovered_poi.member_kind.value}(s) · {action}",
                    )
            # Plan editing uses coupler hover to author couple/decouple actions.
            if self.editor.mode == EditMode.PLAY and self.plan_editor.active:
                self._hovered_coupler = self._hit_test_coupler(mouse_world)
                if self._hovered_coupler is not None:
                    train, kind, key = self._hovered_coupler
                    w_s = self.renderer.surface.get_width()
                    h_s = self.renderer.surface.get_height()
                    mx, my = pygame.mouse.get_pos()
                    if kind == "internal":
                        couplers = train.kinematics.get_coupler_positions(train.state.s)
                        cp_idx = int(key)
                        if cp_idx < len(couplers):
                            draw_coupler_highlight(
                                self.renderer.surface, self.camera,
                                couplers[cp_idx], w_s, h_s,
                            )
                        # Preview the consist split represented by this plan action.
                        n1 = cp_idx + 1
                        n2 = len(train.state.consist.wagons) - n1
                        txt = f"计划解挂 → {n1}+{n2} 节 · K 添加动作"
                        draw_text_tooltip(
                            self.renderer.surface, self.renderer._font,
                            (mx, my), txt,
                        )
                    else:  # kind == "end"
                        head_data, tail_data = \
                            train.kinematics.get_end_coupler_data(train.state.s)
                        pos = head_data[0] if key == "head" else tail_data[0]
                        draw_end_coupler_highlight(
                            self.renderer.surface, self.camera, pos, w_s, h_s,
                        )
                        # Plan couple targets may be this train's endpoint or another train.
                        other_idx = self.trains.index(train) + 1
                        which = "车头" if key == "head" else "车尾"
                        if train is self.active_train:
                            txt = f"计划连挂 edge 目标（本车{which}）· K 创建 selector"
                        else:
                            txt = f"计划连挂目标 #{other_idx}（{which}）· K 创建动作"
                        draw_text_tooltip(
                            self.renderer.surface, self.renderer._font,
                            (mx, my), txt,
                        )
                else:
                    hovered = self._hit_test_train(mouse_world)
                    if hovered is not None:
                        idx = self.trains.index(hovered) + 1
                        mx, my = pygame.mouse.get_pos()
                        draw_train_tooltip(
                            self.renderer.surface, self.renderer._font,
                            (mx, my), idx, hovered.state.v,
                        )
            # 编组面板（I 键触发）
            if self.inspect_train is not None and self.inspect_train in self.trains:
                if self.gui.overlay_visible is None:
                    idx = self.trains.index(self.inspect_train) + 1
                    draw_consist_panel(
                        self.renderer.surface, self.renderer._font,
                        idx, self.inspect_train, self.inspect_wagon_index,
                    )
            if self.plan_menu_open and self.active_train in self.trains:
                if self.gui.overlay_visible is None:
                    from view.renderer import draw_schedule_menu
                    draw_schedule_menu(
                        self.renderer.surface, self.renderer._font,
                        self.trains.index(self.active_train) + 1, self.active_train,
                    )
            from view.ui_overlay import draw_context_bar, draw_feedback
            now_ms = pygame.time.get_ticks()
            draw_context_bar(
                self.renderer.surface,
                self.renderer._font,
                action_hints(self._ui_context()),
            )
            draw_feedback(
                self.renderer.surface,
                self.renderer._font,
                self.feedback.current(now_ms),
            )
            self.gui.set_active_mode(self.editor.mode)
            self.gui.update(dt)
            self.gui.draw(self.renderer.surface)
            if self.consist_builder is not None:
                self.gui.draw_consist_preview(self.renderer.surface, self.consist_builder)
            if self.plan_menu_open and self.active_train in self.trains:
                self.gui.draw_schedule_overlay(
                    self.renderer.surface, self.renderer._font,
                    self._schedule_lines(self.active_train),
                    self.schedule_selected_index,
                )
            pygame.display.flip()
            self.clock.tick(60)

        pygame.quit()
        sys.exit()

    # ===== 输入事件分发 =====

    def _ui_context(self) -> UIContext:
        """Return the single context that owns help and focused input."""
        if self.consist_builder is not None:
            return UIContext.CONSIST_BUILDER
        if self.plan_menu_open:
            return UIContext.SCHEDULE_MENU
        if self.inspect_train is not None and self.editor.mode == EditMode.PLAY:
            return UIContext.CONSIST_PANEL
        if getattr(getattr(self, "plan_editor", None), "active", False):
            return UIContext.PLAN_EDIT
        if self.editor.mode == EditMode.BUILD:
            return (
                UIContext.BUILD_ACTIVE
                if self.editor.build_state == BuildState.ACTIVE
                else UIContext.BUILD_READY
            )
        return {
            EditMode.IDLE: UIContext.IDLE,
            EditMode.DELETE: UIContext.DELETE,
            EditMode.SIGNAL: UIContext.SIGNAL,
            EditMode.POI: UIContext.POI,
            EditMode.PLAY: UIContext.PLAY,
        }.get(self.editor.mode, UIContext.IDLE)

    def _notify(
        self,
        message: str,
        level: FeedbackLevel = FeedbackLevel.INFO,
    ) -> None:
        """Keep terminal output and add a concise player-facing message."""
        print(message)
        self.feedback.post(message, pygame.time.get_ticks(), level)

    def _notify_result(self, ok: bool, message: str) -> None:
        self._notify(
            message,
            FeedbackLevel.SUCCESS if ok else FeedbackLevel.WARNING,
        )

    def _change_mode(self, mode: EditMode) -> bool:
        """Central workspace transition with cleanup for mode-owned UI state."""
        if self.plan_editor.active and mode != EditMode.PLAY:
            self._notify(
                "请先用 P 或 Esc 完成计划编辑，再切换工作模式",
                FeedbackLevel.WARNING,
            )
            return False
        if self.editor.mode == EditMode.POI and mode != EditMode.POI:
            self.poi_editor.reset_draft()
            if self.poi_name_editing:
                self.poi_name_editing = False
                pygame.key.stop_text_input()
        if mode != EditMode.PLAY:
            self.plan_menu_open = False
            self.inspect_train = None
            self.train_placement_depot_id = None
            self.consist_builder = None
            self.gui.hide_consist_builder()
            self.gui.hide_overlays()
        self.editor.set_mode(mode)
        return True

    def _handle_ui_action(self, action_id: str) -> None:
        if action_id == "debug.route.toggle":
            self._toggle_route_debug()
            return
        if action_id.startswith("consist."):
            self._handle_consist_builder_action(action_id)
            return
        if action_id == "overlay.close":
            self._close_play_overlay()
            return
        if action_id == "schedule.open":
            self._open_schedule_overlay()
            return
        if action_id == "schedule.close":
            self._close_play_overlay()
            return
        if action_id == "schedule.priority.down":
            self._adjust_schedule_priority(-1)
            return
        if action_id == "schedule.priority.up":
            self._adjust_schedule_priority(1)
            return
        if action_id.startswith("schedule.select."):
            row = int(action_id.rsplit(".", 1)[1])
            # Header/metadata occupy the first four rows; remaining rows are commands.
            if self.active_train is not None:
                winner = self.active_train.state.consist.control_winner()
                if winner is not None and winner.plan is not None:
                    index = row - 4
                    if 0 <= index < len(winner.plan.items):
                        self.schedule_selected_index = index
                        self._refresh_schedule_overlay()
            return
        if action_id == "schedule.move.up":
            self._move_schedule_item(-1)
            return
        if action_id == "schedule.move.down":
            self._move_schedule_item(1)
            return
        if action_id == "schedule.delete.item":
            self._delete_schedule_item()
            return
        if action_id == "schedule.toggle.repeat":
            self._toggle_schedule_repeat()
            return
        if action_id == "schedule.delete.plan":
            self._delete_schedule()
            return
        if action_id == "schedule.edit":
            self._close_play_overlay()
            self._enter_plan_editor_from_active()
            return
        if action_id.startswith("plan."):
            self._handle_plan_edit_action(action_id)
            return
        if action_id.startswith("poi.") or action_id.startswith("station."):
            self._handle_poi_action(action_id)
            return
        if getattr(self, "consist_builder", None) is not None:
            return
        if getattr(getattr(self, "gui", None), "overlay_visible", None) is not None:
            return
        mode_by_action = {
            "mode.idle": EditMode.IDLE,
            "mode.build": EditMode.BUILD,
            "mode.delete": EditMode.DELETE,
            "mode.signal": EditMode.SIGNAL,
            "mode.poi": EditMode.POI,
            "mode.play": EditMode.PLAY,
        }
        mode = mode_by_action.get(action_id)
        if mode is None:
            return
        if mode == self.editor.mode:
            if mode not in (EditMode.PLAY, EditMode.SIGNAL, EditMode.POI):
                return
            mode = EditMode.IDLE
        if mode == EditMode.POI:
            self.poi_editor.reset_draft()
        if self._change_mode(mode):
            labels = {
                EditMode.IDLE: "选择模式",
                EditMode.BUILD: "BUILD 模式",
                EditMode.DELETE: "DELETE 模式",
                EditMode.SIGNAL: "SIGNAL 模式",
                EditMode.POI: "POI 模式",
                EditMode.PLAY: "PLAY 模式",
            }
            self._notify(f"已切换到{labels[mode]}")

    def _handle_plan_edit_action(self, action_id: str) -> None:
        """Consume plan-editor keyboard actions after routing has chosen them."""
        if not self.plan_editor.active:
            return
        if action_id == "plan.finish":
            ok, message = self.plan_editor.finalize_cycle()
            self._notify_result(ok, message)
            if ok:
                self.plan_editor.cancel()
            return
        if action_id == "plan.undo":
            self._notify(self.plan_editor.backspace())
            return
        if action_id == "plan.delete.item":
            self._notify_result(*self.plan_editor.remove_current())
            return
        if action_id == "plan.clear":
            self._notify_result(*self.plan_editor.clear_plan())
            return
        if action_id == "plan.add.wait_couple":
            self._notify_result(*self.plan_editor.append_wait_couple())
            return
        if action_id == "plan.add.reverse":
            self._notify_result(*self.plan_editor.append_reverse())
            return
        if action_id == "plan.confirm":
            self._notify_result(*self.plan_editor.confirm())
            return
        if action_id == "plan.add.couple":
            self._handle_plan_couple_action()

    def _handle_plan_couple_action(self) -> None:
        """Preserve the existing hover/edge/POI couple authoring semantics."""
        if self._hovered_coupler is None:
            mouse_world = self._mouse_world_pos()
            self._update_hovered_poi(mouse_world)
            hovered_poi = self.pois.get(self.poi_editor.hovered_poi_id or "")
            if hovered_poi is not None and hovered_poi.member_kind.value == "edge":
                self._notify_result(*self.plan_editor.append_goto_couple_poi(hovered_poi.poi_id))
                return
            snap = self.editor._snap(mouse_world)
            if snap.snapped_edge_id is None:
                self._notify("计划编辑错误：请悬停端头或轨道 edge 后按 K", FeedbackLevel.WARNING)
            else:
                self._notify_result(*self.plan_editor.append_goto_couple_edge(
                    snap.snapped_edge_id,
                    target_t=(snap.snapped_edge_t if snap.snapped_edge_t is not None else 0.5),
                ))
            return
        target, kind, end = self._hovered_coupler
        if kind == "internal":
            self._notify_result(*self.plan_editor.append_decouple(int(end) + 1))
        elif target is self.active_train:
            from model.coupling import end_coupler_pos
            _position, edge_id, target_t = end_coupler_pos(
                target, "head" if end == "head" else "tail",
            )
            self._notify_result(*self.plan_editor.append_goto_couple_edge(
                edge_id, target_t=target_t,
            ))
        else:
            self._notify_result(*self.plan_editor.append_goto_couple(target, str(end)))

    def _handle_poi_action(self, action_id: str) -> None:
        """Apply one routed POI draft action without leaking into global keys."""
        if self.editor.mode != EditMode.POI:
            return
        if action_id == "poi.undo":
            self._notify(
                self.poi_editor.backspace_name()
                if self.poi_name_editing else self.poi_editor.backspace()
            )
        elif action_id == "poi.delete.hovered":
            poi, message = self.poi_editor.delete_hovered()
            self._notify_result(poi is not None, message)
        elif action_id == "station.toggle":
            self._notify(
                self.poi_editor.cancel_station()
                if self.poi_editor.station_mode else self.poi_editor.begin_station()
            )
        elif action_id == "poi.type.depot":
            self._notify(self.poi_editor.begin_depot())
        elif action_id == "poi.name.start":
            self.poi_name_editing = True
            pygame.key.start_text_input()
            self._notify("POI 名称编辑：输入文字，Enter 结束")
        elif action_id == "poi.confirm":
            if self.poi_name_editing:
                self.poi_name_editing = False
                pygame.key.stop_text_input()
                self._notify("POI 名称编辑：结束")
            elif self.poi_editor.station_mode:
                station, message = self.poi_editor.confirm_station()
                self._notify_result(station is not None, message)
            else:
                poi, message = self.poi_editor.confirm()
                self._notify_result(poi is not None, message)

    def _close_play_overlay(self) -> None:
        self.gui.hide_overlays()
        self.inspect_train = None
        self.plan_menu_open = False

    def _train_info_lines(self, train) -> tuple[str, ...]:
        idx = self.trains.index(train) + 1
        consist = train.state.consist
        winner = consist.control_winner()
        return (
            f"Train #{idx}",
            f"Cars: {len(consist.wagons)}",
            f"Length: {consist.total_length:.0f} m",
            f"Speed: {train.state.v:.1f} m/s",
            f"State: {'moving' if train.is_moving() else 'parked'}",
            f"Control car: {winner.wagon_id[:8] if winner is not None else 'none'}",
            f"Schedule: {'assigned' if winner is not None and winner.plan is not None else 'none'}",
            "Use P to open dispatch schedule",
        )

    def _schedule_lines(self, train) -> tuple[str, ...]:
        idx = self.trains.index(train) + 1
        winner = train.state.consist.control_winner()
        lines = [f"Train #{idx} Dispatch Schedule"]
        if winner is None:
            return tuple(lines + ["No control car", "Add a control car before scheduling"])
        lines.append(f"Control car: {winner.wagon_id[:8]}")
        lines.append(f"Priority: {winner.priority:+d}")
        lines.append(f"Mode: {'loop' if winner.plan is not None and winner.plan.repeat else 'one-shot'}")
        if winner.plan is not None:
            for number, item in enumerate(winner.plan.items):
                marker = "*" if number == winner.plan.pointer else " "
                lines.append(f"{marker} {number + 1:02d}. {item.display_label}")
        lines.extend(("[/] or +/- change priority", "Select a command, then use arrows"))
        return tuple(lines)

    def _open_train_info_overlay(self) -> None:
        if self.editor.mode != EditMode.PLAY or self.active_train is None:
            return
        self.inspect_train = self.active_train
        self.plan_menu_open = False
        self.gui.show_train_info(self._train_info_lines(self.active_train))

    def _open_schedule_overlay(self) -> None:
        if self.editor.mode != EditMode.PLAY or self.active_train is None:
            return
        self.inspect_train = None
        self.plan_menu_open = True
        self.schedule_selected_index = 0
        self.gui.show_schedule(self._schedule_lines(self.active_train))

    def _refresh_schedule_overlay(self) -> None:
        if self.active_train is not None and self.gui.overlay_visible == "schedule":
            self.gui.show_schedule(self._schedule_lines(self.active_train))

    def _selected_plan(self):
        train = self.active_train
        if train is None:
            return None, None
        winner = train.state.consist.control_winner()
        if winner is None or winner.plan is None or not winner.plan.items:
            return winner, None
        self.schedule_selected_index = min(self.schedule_selected_index, len(winner.plan.items) - 1)
        return winner, winner.plan.items[self.schedule_selected_index]

    def _dispatch_schedule_command(self, command):
        """Dispatch one schedule mutation and project pause feedback to the UI."""
        result = self.session.dispatch(command)
        if result.paused:
            self.train_v_target = 0.0
            self._notify("计划已暂停，可安全修改调度计划")
        if not result.ok:
            self._notify(result.message, FeedbackLevel.WARNING)
        return result

    def _move_schedule_item(self, delta: int) -> None:
        train = self.active_train
        winner, item = self._selected_plan()
        if winner is None or winner.plan is None or item is None:
            self._notify("没有可重排的计划条目", FeedbackLevel.WARNING)
            return
        old = self.schedule_selected_index
        new = old + delta
        if not (0 <= new < len(winner.plan.items)):
            return
        result = self._dispatch_schedule_command(
            MovePlanItem(train, winner, old, delta),
        )
        if not result.ok:
            return
        self.schedule_selected_index = result.item_index or 0
        self._refresh_schedule_overlay()

    def _delete_schedule_item(self) -> None:
        train = self.active_train
        winner, item = self._selected_plan()
        if winner is None or winner.plan is None or item is None:
            self._notify("没有可删除的计划条目", FeedbackLevel.WARNING)
            return
        result = self._dispatch_schedule_command(
            RemovePlanItem(train, winner, self.schedule_selected_index),
        )
        if not result.ok:
            return
        self.schedule_selected_index = max(0, self.schedule_selected_index - 1)
        self._refresh_schedule_overlay()

    def _toggle_schedule_repeat(self) -> None:
        train = self.active_train
        winner, _ = self._selected_plan()
        if winner is None or winner.plan is None:
            self._notify("当前没有调度计划", FeedbackLevel.WARNING)
            return
        result = self._dispatch_schedule_command(TogglePlanRepeat(train, winner))
        if not result.ok:
            return
        self._refresh_schedule_overlay()

    def _delete_schedule(self) -> None:
        train = self.active_train
        winner, _ = self._selected_plan()
        if winner is None or winner.plan is None:
            self._notify("当前没有调度计划", FeedbackLevel.WARNING)
            return
        result = self._dispatch_schedule_command(ClearPlan(train, winner))
        if not result.ok:
            return
        self.schedule_selected_index = 0
        self._refresh_schedule_overlay()

    def _adjust_schedule_priority(self, delta: int) -> None:
        train = self.active_train
        if train is None:
            return
        winner = train.state.consist.control_winner()
        if winner is None or not train.is_parked() or self.plan_editor.active:
            self._notify("Priority changes require a parked train and no active plan edit",
                          FeedbackLevel.WARNING)
            return
        winner.set_control_config(priority=winner.priority + delta)
        self.gui.show_schedule(self._schedule_lines(train))

    def _enter_plan_editor_from_active(self) -> None:
        if self.active_train is None:
            return
        ok, message = self.plan_editor.enter(self.active_train)
        self._notify_result(ok, message)

    def _handle_event(self, event: pygame.event.Event) -> None:
        if event.type == pygame.QUIT:
            self.running = False
            return

        # Diagnostics remain available even when a GUI overlay consumes keys.
        if action_for_key(event, "global") == "debug.route.toggle":
            self._handle_ui_action("debug.route.toggle")
            return

        resize_events = {pygame.VIDEORESIZE}
        if hasattr(pygame, "WINDOWRESIZED"):
            resize_events.add(pygame.WINDOWRESIZED)
        if event.type in resize_events:
            if hasattr(event, "size"):
                resolution = tuple(event.size)
            elif hasattr(event, "x") and hasattr(event, "y"):
                resolution = (int(event.x), int(event.y))
            else:
                resolution = self.surface.get_size()
            self.gui.set_resolution(resolution)

        if event.type == pygame.TEXTINPUT and self.poi_name_editing:
            self._notify(self.poi_editor.append_name_text(event.text))
            return

        action_id, consumed = self.gui.process_event(event)
        if action_id is not None:
            self._handle_ui_action(action_id)
            return
        if self.consist_builder is not None:
            pointer_action = self.gui.consist_builder_pointer_action(event, self.consist_builder)
            if pointer_action is not None:
                self._handle_ui_action(pointer_action)
                return
        if self.plan_menu_open:
            if event.type == pygame.KEYDOWN:
                action_id = action_for_key(event, "schedule")
                if action_id is not None:
                    self._handle_ui_action(action_id)
                    return
            pointer_action = self.gui.schedule_pointer_action(
                event, self._schedule_lines(self.active_train)
                if self.active_train is not None else (),
            )
            if pointer_action is not None:
                if pointer_action != "schedule.refresh":
                    self._handle_ui_action(pointer_action)
                return
        if consumed:
            return

        # The consist builder is a modal overlay.  Once open, clicks outside the
        # panel must not pick world objects or trigger PLAY tools.
        if (getattr(self, "consist_builder", None) is not None
                or (self.gui.overlay_visible is not None
                    and not self.plan_menu_open)):
            return

        if event.type == pygame.KEYDOWN:
            self._handle_keydown(event)
            return

        if event.type == pygame.MOUSEBUTTONDOWN:
            self._handle_mouse_down(event)
            return

        if event.type == pygame.MOUSEBUTTONUP:
            self._handle_mouse_up(event)
            return

        if event.type == pygame.MOUSEMOTION:
            self._handle_mouse_motion(event)
            return

    def _handle_inspect_control_key(self, event: pygame.event.Event) -> bool:
        """处理 I 面板里的控制车配置；行驶中不允许改变执行权。"""
        train = self.inspect_train
        if train is None or self.editor.mode != EditMode.PLAY:
            return False
        selection_keys = (
            pygame.K_1, pygame.K_2, pygame.K_3, pygame.K_4, pygame.K_5,
            pygame.K_6, pygame.K_7, pygame.K_8, pygame.K_9,
        )
        if event.key in selection_keys:
            requested = selection_keys.index(event.key)
            if requested < len(train.state.consist.wagons):
                self.inspect_wagon_index = requested
                self._notify(f"编组面板：已选择第 {requested + 1} 节车厢")
            else:
                self._notify(
                    f"编组面板：本编组没有第 {requested + 1} 节车厢",
                    FeedbackLevel.WARNING,
                )
            return True
        if event.key not in (pygame.K_LEFTBRACKET, pygame.K_RIGHTBRACKET, pygame.K_c):
            return False
        if self.plan_editor.active or not train.is_parked():
            self._notify(
                "编组配置拒绝：请先退出计划编辑并让列车完全停放",
                FeedbackLevel.WARNING,
            )
            return True
        wagons = train.state.consist.wagons
        self.inspect_wagon_index = min(max(self.inspect_wagon_index, 0), len(wagons) - 1)
        wagon = wagons[self.inspect_wagon_index]
        if event.key == pygame.K_LEFTBRACKET:
            wagon.set_control_config(priority=wagon.priority - 1)
            self._notify(
                f"编组配置：第 {self.inspect_wagon_index + 1} 节优先级 = {wagon.priority}"
            )
        elif event.key == pygame.K_RIGHTBRACKET:
            wagon.set_control_config(priority=wagon.priority + 1)
            self._notify(
                f"编组配置：第 {self.inspect_wagon_index + 1} 节优先级 = {wagon.priority}"
            )
        else:
            wagon.set_control_config(have_control=not wagon.have_control)
            status = "控制车" if wagon.have_control else "非控制车"
            self._notify(f"编组配置：第 {self.inspect_wagon_index + 1} 节设为{status}")
        return True

    def _toggle_route_debug(self) -> None:
        from model import route_debug
        enabled = not route_debug.is_enabled()
        try:
            log_path = route_debug.set_enabled(enabled)
        except OSError as exc:
            self._notify(f"寻路调试日志无法创建：{exc}", FeedbackLevel.WARNING)
            return
        if enabled:
            # Include already-active routes when tracing starts mid-scenario.
            for train in self.trains:
                route_debug.emit("train.initial", snapshot=route_debug.train_snapshot(train))
            print(f"[ROUTE_DEBUG] 日志文件：{log_path}")
        self._notify(f"F3 寻路调试：{'开启（日志路径见终端）' if enabled else '关闭'}")

    def _handle_keydown(self, event: pygame.event.Event) -> None:
        if action_for_key(event, "global") == "debug.route.toggle":
            self._handle_ui_action("debug.route.toggle")
            return
        # Keep builder shortcuts isolated from all workspace/global shortcuts.
        # GUI buttons arrive through _handle_event above; only the six builder
        # operations are allowed to reach the keyboard path here.
        if getattr(self, "consist_builder", None) is not None:
            action_id = action_for_key(event, "consist_builder")
            if action_id is not None:
                self._handle_ui_action(action_id)
            return
        overlay = getattr(getattr(self, "gui", None), "overlay_visible", None)
        if overlay == "train_info":
            action_id = action_for_key(event, "train_info")
            if action_id is not None:
                self._handle_ui_action(action_id)
            return
        if overlay == "schedule":
            action_id = action_for_key(event, "schedule")
            if action_id is not None:
                self._handle_ui_action(action_id)
            return
        if getattr(getattr(self, "plan_editor", None), "active", False):
            action_id = action_for_key(event, "plan_edit")
            if action_id is not None:
                self._handle_ui_action(action_id)
            return
        if getattr(getattr(self, "editor", None), "mode", None) == EditMode.POI:
            action_id = action_for_key(event, "poi")
            if action_id is not None:
                self._handle_ui_action(action_id)
                return
        if self._handle_inspect_control_key(event):
            return
        if event.key == pygame.K_p and event.mod & pygame.KMOD_CTRL:
            if self.editor.mode != EditMode.BUILD:
                self._notify("平行吸附只在 BUILD 模式可用", FeedbackLevel.WARNING)
            else:
                self.editor.parallel_snap_enabled = not self.editor.parallel_snap_enabled
                status = "开启" if self.editor.parallel_snap_enabled else "关闭"
                self._notify(f"平行吸附：{status}")
            return
        if event.key == pygame.K_v and self.editor.mode == EditMode.BUILD:
            self.debug_show_ids = not self.debug_show_ids
            self._notify(f"Node/Edge ID 显示：{'开启' if self.debug_show_ids else '关闭'}")
            return
        workspace_context = (
            "workspace_play" if self.editor.mode == EditMode.PLAY else "workspace"
        )
        action_id = action_for_key(event, workspace_context)
        if action_id is not None:
            self._handle_ui_action(action_id)
            return
        if event.key == pygame.K_ESCAPE:
            if self.consist_builder is not None:
                self._cancel_consist_builder()
                return
            if self.poi_name_editing:
                self.poi_name_editing = False
                pygame.key.stop_text_input()
                self._notify("POI 名称编辑：结束")
                return
            if self.plan_menu_open:
                self.plan_menu_open = False
                return
            if self.plan_editor.active:
                ok, message = self.plan_editor.finalize_cycle()
                self._notify_result(ok, message)
                if ok:
                    self.plan_editor.cancel()
                return
            if self.editor.mode == EditMode.PLAY:
                if (self.active_train is not None
                        or self.train_placement_node_id is not None
                        or self.train_placement_depot_id is not None):
                    # 先取消焦点/放置流程
                    self.active_train = None
                    self.train_placement_node_id = None
                    self.train_placement_consist = None
                    self.train_placement_depot_id = None
                    self.train_path = None
                else:
                    # 再按一次退出 PLAY
                    self._change_mode(EditMode.IDLE)
            else:
                if self.editor.mode == EditMode.BUILD and self.editor.build_state == BuildState.ACTIVE:
                    self.editor.handle_cancel()
                else:
                    self._change_mode(EditMode.IDLE)
        elif event.key == pygame.K_p and self.editor.mode == EditMode.PLAY:
            if self.plan_editor.active:
                ok, message = self.plan_editor.finalize_cycle()
                self._notify_result(ok, message)
                if ok:
                    self.plan_editor.cancel()
            elif self.active_train is None:
                self._notify("计划编辑拒绝：请先选中列车", FeedbackLevel.WARNING)
            else:
                if self.gui.overlay_visible == "schedule":
                    self._close_play_overlay()
                self._enter_plan_editor_from_active()
        elif event.key == pygame.K_o:
            if self.editor.mode != EditMode.PLAY:
                self._notify("调度计划选单只在 PLAY 模式可用", FeedbackLevel.WARNING)
            elif self.active_train is None:
                self._notify("调度计划选单：请先选中列车", FeedbackLevel.WARNING)
            else:
                if self.gui.overlay_visible == "schedule":
                    self._close_play_overlay()
                else:
                    self._open_schedule_overlay()
        elif event.key == pygame.K_BACKSPACE and self.plan_editor.active:
            self._notify(self.plan_editor.backspace())
        elif event.key == pygame.K_BACKSPACE and self.editor.mode == EditMode.POI:
            if self.poi_name_editing:
                self._notify(self.poi_editor.backspace_name())
            else:
                self._notify(self.poi_editor.backspace())
        elif event.key == pygame.K_x and self.plan_editor.active:
            if event.mod & pygame.KMOD_CTRL:
                _ok, message = self.plan_editor.clear_plan()
            else:
                _ok, message = self.plan_editor.remove_current()
            self._notify_result(_ok, message)
        elif event.key == pygame.K_x and self.editor.mode == EditMode.POI:
            poi, message = self.poi_editor.delete_hovered()
            self._notify_result(poi is not None, message)
        elif event.key == pygame.K_w and self.plan_editor.active:
            ok, message = self.plan_editor.append_wait_couple()
            self._notify_result(ok, message)
        elif event.key == pygame.K_k and self.plan_editor.active:
            if self._hovered_coupler is None:
                # P7c 的声明式入口不要求当前已经存在外部目标：在轨道 edge
                # 上按 K 即可预建 selector，供 headshunt 在解挂后重新解析。
                mouse_world = self._mouse_world_pos()
                self._update_hovered_poi(mouse_world)
                hovered_poi = self.pois.get(self.poi_editor.hovered_poi_id or "")
                if hovered_poi is not None and hovered_poi.member_kind.value == "edge":
                    ok, message = self.plan_editor.append_goto_couple_poi(
                        hovered_poi.poi_id,
                    )
                    self._notify_result(ok, message)
                    return
                snap = self.editor._snap(mouse_world)
                if snap.snapped_edge_id is None:
                    self._notify(
                        "计划编辑错误：请悬停端头或轨道 edge 后按 K",
                        FeedbackLevel.WARNING,
                    )
                else:
                    ok, message = self.plan_editor.append_goto_couple_edge(
                        snap.snapped_edge_id,
                        target_t=(snap.snapped_edge_t
                                  if snap.snapped_edge_t is not None else 0.5),
                    )
                    self._notify_result(ok, message)
            else:
                target, kind, end = self._hovered_coupler
                if kind == "internal":
                    ok, message = self.plan_editor.append_decouple(int(end) + 1)
                    self._notify_result(ok, message)
                elif target is self.active_train:
                    # 计划编辑中只取本车端头所在 edge（以及编辑器推导出的
                    # 进入方向），不绑定当前车厢。
                    from model.coupling import end_coupler_pos
                    _position, edge_id, target_t = end_coupler_pos(
                        target, "head" if end == "head" else "tail",
                    )
                    ok, message = self.plan_editor.append_goto_couple_edge(
                        edge_id, target_t=target_t,
                    )
                    self._notify_result(ok, message)
                else:
                    ok, message = self.plan_editor.append_goto_couple(target, str(end))
                    self._notify_result(ok, message)
        elif event.key == pygame.K_r and self.plan_editor.active:
            ok, message = self.plan_editor.append_reverse()
            self._notify_result(ok, message)
        elif event.key in (pygame.K_RETURN, pygame.K_KP_ENTER) and self.plan_editor.active:
            ok, message = self.plan_editor.confirm()
            self._notify_result(ok, message)
        elif (event.key in (pygame.K_RETURN, pygame.K_KP_ENTER)
              and self.editor.mode == EditMode.POI):
            if self.poi_name_editing:
                self.poi_name_editing = False
                pygame.key.stop_text_input()
                self._notify("POI 名称编辑：结束")
            elif self.poi_editor.station_mode:
                station, message = self.poi_editor.confirm_station()
                self._notify_result(station is not None, message)
            else:
                poi, message = self.poi_editor.confirm()
                self._notify_result(poi is not None, message)
        elif event.key == pygame.K_p or event.key == pygame.K_f:
            # P（正式）/ F（兼容旧习惯）切换 PLAY 模式
            if self.editor.mode == EditMode.PLAY:
                if self._change_mode(EditMode.IDLE):
                    self.train_path = None
                    self._notify("PLAY 模式：关闭")
            else:
                if self._change_mode(EditMode.PLAY):
                    self._notify("PLAY 模式：开启（左键选中列车/放置，P 编辑调度计划）")
        elif event.key == pygame.K_b:
            self._change_mode(EditMode.BUILD)
        elif event.key == pygame.K_d:
            self._change_mode(EditMode.DELETE)
        elif event.key == pygame.K_h:
            # H 键：SIGNAL 模式（信号机放置/切换，纯手动，Step 2）
            if self.editor.mode == EditMode.SIGNAL:
                self._change_mode(EditMode.IDLE)
                self._notify("SIGNAL 模式：关闭")
            else:
                if self._change_mode(EditMode.SIGNAL):
                    self._notify("SIGNAL 模式：开启（左键点节点附近某条边的方向放置/切换信号）")
        elif event.key == pygame.K_j:
            if self.editor.mode == EditMode.POI:
                self._change_mode(EditMode.IDLE)
                self._notify("POI 模式：关闭")
            else:
                self.poi_editor.reset_draft()
                if self._change_mode(EditMode.POI):
                    self._notify("POI 模式：开启（左键选择同类 node/edge，Enter 创建，X 删除悬停 POI）")
        elif event.key == pygame.K_t and self.editor.mode == EditMode.POI:
            if self.poi_editor.station_mode:
                self._notify(self.poi_editor.cancel_station())
            else:
                self._notify(self.poi_editor.begin_station())
        elif event.key == pygame.K_v and self.editor.mode == EditMode.POI:
            self._notify(self.poi_editor.begin_depot())
        elif event.key == pygame.K_n and self.editor.mode == EditMode.POI:
            self.poi_name_editing = True
            pygame.key.start_text_input()
            self._notify("POI 名称编辑：输入文字，Enter 结束")
        elif event.key == pygame.K_q:
            self.running = False
        elif event.key == pygame.K_g:
            # G 键切换格点吸附（见 docs/snapping.md）
            # 与 L/A 互斥:开启格点时关闭长度/角度
            self.editor.grid_snap_enabled = not self.editor.grid_snap_enabled
            if self.editor.grid_snap_enabled:
                self.editor.length_snap_enabled = False
                self.editor.angle_snap_enabled = False
        elif event.key == pygame.K_l:
            # L 键切换长度吸附(所有直线建造)；与 A/G 互斥
            self.editor.length_snap_enabled = not self.editor.length_snap_enabled
            if self.editor.length_snap_enabled:
                self.editor.angle_snap_enabled = False
                self.editor.grid_snap_enabled = False
        elif event.key == pygame.K_a:
            # A 键切换角度吸附(仅单弧建造)；与 L/G 互斥
            self.editor.angle_snap_enabled = not self.editor.angle_snap_enabled
            if self.editor.angle_snap_enabled:
                self.editor.length_snap_enabled = False
                self.editor.grid_snap_enabled = False
        elif event.key == pygame.K_s:
            # S 键保存当前路网 + 信号 + 列车到固定存档（启动时会优先加载它）。
            # roadmap #2 会话持久化：列车状态（位置/速度/编组/route/goal/v_target）
            # 一并落盘，见 docs/session_persistence.md。
            try:
                saved_path = self.save_session()
            except SaveError as exc:
                self._notify(f"保存失败：{exc}", FeedbackLevel.ERROR)
                return
            print(f"已保存 {len(self.editor.network.edges)} 条边 + "
                  f"{len(self.signals.all_signals())} 个信号 + "
                  f"{len(self.trains)} 列列车 + {len(self.pois)} 个 POI + "
                  f"{len(self.stations)} 个车站到 {saved_path}")
        elif event.key == pygame.K_i:
            if self.editor.mode == EditMode.PLAY:
                if self.active_train is not None:
                    if self.gui.overlay_visible == "train_info":
                        self._close_play_overlay()
                    else:
                        self._open_train_info_overlay()
            else:
                # 其他模式：I 键切换空间索引可视化（debug 用）
                self.debug_show_tiles = not self.debug_show_tiles
                status = "开启" if self.debug_show_tiles else "关闭"
                print(f"空间索引可视化: {status}")
        elif event.key == pygame.K_c:
            # C 键切换相机跟随（A1）
            self.camera.follow_enabled = not self.camera.follow_enabled
            status = "开启" if self.camera.follow_enabled else "关闭"
            print(f"相机跟随: {status}")
        elif event.key == pygame.K_SPACE:
            # Space only toggles the selected train's schedule control state.
            if self.active_train is not None:
                train = self.active_train
                result = self.session.dispatch(ToggleTrainControl(train))
                self.train_v_target = result.cruise_speed
                print(result.message)
    def _handle_mouse_down(self, event: pygame.event.Event) -> None:
        # 滚轮先处理（不参与平移逻辑）
        if event.button in (4, 5):
            self.camera.handle_event(event)
            return

        # 右键在 BUILD_ACTIVE 中等同于 Esc（取消当前建造），不参与平移。
        if (
            event.button == 3
            and self.editor.mode == EditMode.BUILD
            and self.editor.build_state == BuildState.ACTIVE
        ):
            self.editor.handle_cancel()
            return

        # PLAY 模式：左键=选择/放置。计划编辑期间左键选择计划目标。
        if self.editor.mode == EditMode.PLAY:
            if event.button == 1:
                if self.plan_editor.active:
                    self._plan_editor_click(self._mouse_world_pos())
                    return
                self._play_left_click(self._mouse_world_pos())
                return

        # SIGNAL 模式：左键=放置/切换信号，不触发平移
        if self.editor.mode == EditMode.SIGNAL:
            if event.button == 1:
                self._signal_left_click(self._mouse_world_pos())
                return

        if self.editor.mode == EditMode.POI and event.button == 1:
            self._poi_left_click(self._mouse_world_pos())
            return

        # DELETE 模式：左键优先删除命中的列车（2026-09 用户要求，测试需要清理
        # 错放的列车）；未命中列车才交编辑器删轨道。不触发平移。
        if self.editor.mode == EditMode.DELETE and event.button == 1:
            world_pos = self._mouse_world_pos()
            hit = self._hit_test_train(world_pos)
            if hit is not None:
                self._delete_train(hit)
                return
            # 拒绝删除被列车占用/预约的轨道（2026-09 用户报"删有列车的轨道
            # 崩溃"；TF2/OpenTTD 同样拒绝删除有车/有进路的区段）。列车
            # occupied/route 里的 edge_id 一旦被删即成悬空引用，下一帧
            # dispatcher.tick / kinematics 直接 KeyError 崩溃。
            reason = self._rail_delete_blocked_reason()
            if reason is not None:
                print(f"DELETE 拒绝：{reason}（先把列车开走或删除列车）")
                return
            # 未命中列车、轨道也没被占用 → 落到编辑器删轨道（下方 handle_click）

        pan_buttons = self._pan_buttons_for_mode()
        if event.button in pan_buttons:
            # 进入"待定平移"状态：先记录按下，移动后才算真正平移
            self._pan_button = event.button
            self._pan_last_mouse = pygame.Vector2(event.pos)
            self._pan_button_down_pos = pygame.Vector2(event.pos)
            self._pan_moved = False
            return

        # 非平移按钮：交给编辑器（左键 in BUILD/DELETE）
        if event.button == 1:
            world_pos = self._mouse_world_pos()
            self.editor.handle_click(world_pos)

    def _handle_mouse_up(self, event: pygame.event.Event) -> None:
        if self._pan_button is not None and event.button == self._pan_button:
            self._pan_button = None
            self._pan_moved = False

    def _handle_mouse_motion(self, event: pygame.event.Event) -> None:
        if self._pan_button is None:
            return
        # 跟踪是否已发生拖动（用于"按下未拖动"的潜在 click 判定）
        current = pygame.Vector2(event.pos)
        if (current - self._pan_button_down_pos).length() > 2:
            self._pan_moved = True
        delta = current - self._pan_last_mouse
        self.camera.pan_x += delta.x / self.camera.scale
        self.camera.pan_y -= delta.y / self.camera.scale
        self._pan_last_mouse = current

    # ===== 辅助 =====

    def _pan_buttons_for_mode(self) -> set[int]:
        """根据当前编辑模式决定哪些鼠标按钮触发平移。"""
        if self.editor.mode == EditMode.IDLE:
            return PAN_BUTTONS_IDLE
        return PAN_BUTTONS_OTHER

    def _poi_left_click(self, world_pos: Vec3) -> None:
        from model.poi import POIMemberKind

        if self.poi_editor.station_mode:
            self._update_hovered_poi(world_pos)
            self._notify(
                self.poi_editor.toggle_station_platform(self.poi_editor.hovered_poi_id)
            )
            return
        snap = self.editor._snap(world_pos)
        if snap.snapped_node_id is not None:
            self._notify(self.poi_editor.toggle_member(POIMemberKind.NODE, snap.snapped_node_id))
        elif snap.snapped_edge_id is not None:
            self._notify(self.poi_editor.toggle_member(POIMemberKind.EDGE, snap.snapped_edge_id))
        else:
            self._notify("POI：请点击 node 或 edge", FeedbackLevel.WARNING)

    def _update_hovered_poi(self, world_pos: Vec3) -> None:
        from model.poi import poi_world_bounds

        padding = 12.0 / max(self.camera.scale, 1e-6)
        candidates = []
        for poi in self.pois.all():
            bounds = poi_world_bounds(poi, self.network)
            if bounds is None:
                continue
            min_x, min_y, max_x, max_y = bounds
            if (min_x - padding <= world_pos.x <= max_x + padding
                    and min_y - padding <= world_pos.y <= max_y + padding):
                area = max(max_x - min_x, 0.0) * max(max_y - min_y, 0.0)
                candidates.append((area, poi.poi_id))
        candidates.sort()
        self.poi_editor.hovered_poi_id = candidates[0][1] if candidates else None

    def _sync_modifiers(self) -> None:
        """每帧把键盘修饰状态同步到 Editor。"""
        keys = pygame.key.get_pressed()
        # 强制直线：按住 LSHIFT 时，Case 2 改走 Case 1
        self.editor.force_straight = bool(keys[pygame.K_LSHIFT])
        # 强制 Case 2T（§10.5）：按住 LALT 时，M2 路径吸附直边 → 单切线弧
        # LSHIFT 优先（force_straight 的判定在 _compute_plan 中早于 case2t）
        self.editor.force_case2t = bool(keys[pygame.K_LALT])
        # 同步缩放：吸附阈值以屏幕像素为基准，需按当前 scale 换算世界阈值
        self.editor.pixel_scale = self.camera.scale

    def _mouse_world_pos(self) -> Vec3:
        mx, my = pygame.mouse.get_pos()
        wx, wy = self.camera.screen_to_world(
            mx, my,
            self.surface.get_width(),
            self.surface.get_height(),
        )
        return Vec3(wx, wy, 0.0)

    # ===== PLAY 模式（P 键叠加态）=====

    def _plan_editor_click(self, world_pos: Vec3) -> None:
        snap = self.editor._snap(world_pos)
        if snap.snapped_node_id is not None:
            self._notify(self.plan_editor.click_node(snap.snapped_node_id))
            return
        if snap.snapped_edge_id is not None and snap.snapped_edge_t is not None:
            self._notify(self.plan_editor.click_edge(snap.snapped_edge_id, snap.snapped_edge_t))
            return
        self._notify("计划编辑错误：请点击节点或轨道", FeedbackLevel.WARNING)

    def _apply_session_events(self, tick_result) -> None:
        """Apply UI-only consequences of session-owned consist events."""
        for event in tick_result.decoupled:
            if self.active_train is event.train:
                self.active_train = (
                    event.front
                    if event.winner in event.front.state.consist.wagons
                    else event.rear
                )
            print(
                f"计划解挂：从车头后第 {event.after} 位切开，"
                f"{len(event.front.state.consist.wagons)}+"
                f"{len(event.rear.state.consist.wagons)} 节"
            )
        for event in tick_result.coupled:
            self.active_train = event.new_train
            self.train_path = None
            self.inspect_train = None
            self._hovered_coupler = None
            n = len(event.new_train.state.consist.wagons)
            print(f"PLAY: Couple 自动 → {n} 节")

    def _hit_test_train(self, world_pos: Vec3) -> "TrainEntity | None":
        """返回点击命中的列车，未命中返回 None。判定：任意 wagon 中心 < 5m。"""
        HIT_RADIUS = 5.0
        for train in self.trains:
            poses = train.kinematics.get_all_wagon_poses(train.state.s)
            for pose in poses:
                if (pose.position - world_pos).length() < HIT_RADIUS:
                    return train
        return None

    def _delete_train(self, train: "TrainEntity") -> None:
        """DELETE 模式点击列车 → 删除该列车（2026-09 用户要求，测试清理用）。

        列车从 trains 列表移除；其预约由 tick_reservations 下一帧按"不在列表"
        自动清理，split_sibling 伙伴的互指引用随对象一起释放（豁免自然失效）。
        若删除的是焦点列车，清空焦点/悬停/编组面板状态。
        """
        idx = self.trains.index(train) + 1
        self.trains.remove(train)
        if self.active_train is train:
            self.active_train = None
            self.train_path = None
        if self.inspect_train is train:
            self.inspect_train = None
        if self._hovered_coupler is not None and self._hovered_coupler[0] is train:
            self._hovered_coupler = None
        print(f"PLAY: 已删除列车 #{idx}")

    def _split_edge_blocked_reason(self, edge_id: int) -> str | None:
        """UI compatibility wrapper around the session-owned topology guard."""
        return self.session.topology.split_blocked_reason(edge_id)

    def _can_split_edge_with_guard(self, edge_id: int, _t: float) -> bool:
        """供 Editor 在整次 BUILD 写入前调用的 P4 只读预检。"""
        reason = self._split_edge_blocked_reason(edge_id)
        if reason is None:
            return True
        print(f"切分拒绝：{reason}")
        return False

    def _split_edge_with_guard(self, edge_id: int, t: float) -> int | None:
        """Editor adapter for the session-owned topology transaction."""
        if not self._can_split_edge_with_guard(edge_id, t):
            return None
        return self.session.topology.split_edge(edge_id, t)

    def _rail_delete_blocked_reason(self) -> str | None:
        """Pass Editor hover identity into the window-independent guard."""
        return self.session.topology.deletion_blocked_reason(
            node_id=self.editor.hovered_node_id,
            edge_id=self.editor.hovered_edge_id,
        )

    def _hit_test_coupler(self, _world_pos: Vec3,
                          screen_pos: tuple[int, int] | None = None) \
            -> tuple["TrainEntity", str, int | str] | None:
        """返回鼠标命中的车钩 (列车, kind, key)，未命中返回 None。

        docs/consist_ui.md §2/§6：命中半径改**屏幕像素基准**（COUPLER_HIT_PX），
        缩放看全局时车钩仍可点——不再用世界米数 1.5 m（缩小时会点不中）。
        - kind='internal'：key=int(coupler_idx)，节间车钩，解挂点（decouple_at(i)）
        - kind='end'：key='head'/'tail'，端头车钩，连挂目标
        同一屏幕位置同时命中多个候选时按屏幕距离取最近。

        screen_pos：测试用显式屏幕坐标（None = 当前鼠标位置）。
        """
        COUPLER_HIT_PX = 14.0
        mx, my = screen_pos if screen_pos is not None else pygame.mouse.get_pos()
        w_s = self.renderer.surface.get_width()
        h_s = self.renderer.surface.get_height()

        best: tuple[float, "TrainEntity", str, int | str] | None = None

        for train in self.trains:
            # 内部车钩（N-1 个节间点）
            for i, cp in enumerate(train.kinematics.get_coupler_positions(train.state.s)):
                sx, sy = self.camera.world_to_screen(cp.x, cp.y, w_s, h_s)
                d = ((sx - mx) ** 2 + (sy - my) ** 2) ** 0.5
                if d < COUPLER_HIT_PX and (best is None or d < best[0]):
                    best = (d, train, "internal", i)
            # 端头车钩（head/tail）
            head_data, tail_data = train.kinematics.get_end_coupler_data(train.state.s)
            for key, data in (("head", head_data), ("tail", tail_data)):
                cp = data[0]
                sx, sy = self.camera.world_to_screen(cp.x, cp.y, w_s, h_s)
                d = ((sx - mx) ** 2 + (sy - my) ** 2) ** 0.5
                if d < COUPLER_HIT_PX and (best is None or d < best[0]):
                    best = (d, train, "end", key)

        if best is None:
            return None
        return (best[1], best[2], best[3])

    def _play_left_click(self, world_pos: Vec3) -> None:
        """左键：切换焦点列车 / 放置新列车（两步流程）。"""
        from model.pathfinding import Path, _directed_from
        from model.train_physics import DEFAULT_PHYSICS
        from model.wagon import create_simple_wagon, Consist
        from model.train_entity import TrainEntity, TrainState

        # 优先：命中已有列车 → 切换焦点
        hit = self._hit_test_train(world_pos)
        if hit is not None:
            if self.active_train is not hit:
                self.active_train = hit
                self.train_v_target = hit.v_target
                self.train_path = None
                idx = self.trains.index(hit) + 1
                print(f"PLAY: 选中列车 #{idx}")
            return

        # New depot workflow: click a Depot POI to open the minimal consist
        # builder. The legacy node placement path remains available for tests
        # and quick debugging until the dedicated UI replaces it.
        self._update_hovered_poi(world_pos)
        hovered_poi = self.pois.get(self.poi_editor.hovered_poi_id or "")
        if hovered_poi is not None:
            from model.poi import POIKind
            if hovered_poi.kind == POIKind.DEPOT:
                self._begin_depot_placement(hovered_poi)
                return

        # 放置流程第一步：选节点
        if self.train_placement_node_id is None:
            node_id = self._snap_node_at(world_pos)
            if node_id is None:
                print("PLAY: 左键点选节点放置新列车，P 编辑调度计划")
                return
            node = self.network.nodes.get(node_id)
            if not node or not node.incident_edge_ids:
                print(f"PLAY: 节点 {node_id} 无关联边，无法放置")
                return
            # 默认编组：三节都有动力，但只首节是控制车。这样解挂后的无控制段
            # 会按 Q6 停放，执行权也不会依赖不可见的 UUID 平手裁决。
            wagon1 = create_simple_wagon(
                length=20.0, mass=50.0, P_rated=3000.0, have_control=True,
            )
            wagon2 = create_simple_wagon(
                length=20.0, mass=50.0, P_rated=3000.0, have_control=False,
            )
            wagon3 = create_simple_wagon(
                length=20.0, mass=50.0, P_rated=3000.0, have_control=False,
            )
            self.train_placement_consist = Consist(wagons=[wagon1, wagon2, wagon3])
            self.train_placement_node_id = node_id
            print(f"PLAY: 节点 {node_id} 已选，左键点相邻节点指定朝向")
            return

        # 放置流程第二步：选朝向
        target_node_id = self._snap_node_at(world_pos)
        if target_node_id is None:
            print("PLAY: 请点选相邻节点指定朝向")
            return
        placement_node = self.network.nodes[self.train_placement_node_id]
        edge_id = None
        for eid in placement_node.incident_edge_ids:
            edge = self.network.edges[eid]
            if edge.node_a_id == target_node_id or edge.node_b_id == target_node_id:
                edge_id = eid
                break
        if edge_id is None:
            print(f"PLAY: 节点 {target_node_id} 与放置节点不相邻")
            return
        from model.occupancy import OccupancyState
        park_directed = _directed_from(self.network, edge_id, self.train_placement_node_id)
        park_occ = OccupancyState(occupied=[park_directed], occupied_offset=0.0, s=0.0, route=[])
        state = TrainState(occupancy=park_occ, remaining_to_goal=0.0, v=0.0,
                           consist=self.train_placement_consist)
        new_train = TrainEntity(state, self.network, DEFAULT_PHYSICS)
        self.trains.append(new_train)
        self.active_train = new_train
        self.train_v_target = 0.0
        self.camera.follow_enabled = True
        self.train_placement_node_id = None
        self.train_placement_consist = None
        idx = self.trains.index(new_train) + 1
        print(f"PLAY: 列车 #{idx} 已放置，按 P 编辑调度计划")

    def _begin_depot_placement(self, depot) -> None:
        """Open the minimal Depot consist builder with one control locomotive."""
        from controller.consist_builder import ConsistBuilder
        status = self.session.depot_status(depot.poi_id)
        if not status.available:
            self._notify(status.message, FeedbackLevel.WARNING)
            return
        self.consist_builder = ConsistBuilder.start(
            depot.poi_id, depot.name, status.length_m,
        )
        self._sync_consist_builder_state()
        self.active_train = None
        self.gui.show_consist_builder(self.consist_builder)
        self._notify(
            f"Depot {depot.name}: consist builder opened"
        )

    def _handle_depot_builder_key(self, event: pygame.event.Event) -> None:
        builder = self.consist_builder
        if builder is None:
            return
        if event.key == pygame.K_l:
            from controller.consist_builder import WagonPreset
            builder.select_preset(WagonPreset.POWERED_CONTROL)
            builder.add_wagon()
            self._notify("Consist: powered control car added")
        elif event.key == pygame.K_c:
            from controller.consist_builder import WagonPreset
            builder.select_preset(WagonPreset.COACH)
            builder.add_wagon()
            self._notify("Consist: ordinary coach added")
        elif event.key == pygame.K_BACKSPACE:
            if not builder.delete_selected():
                self._notify("A consist must contain at least one car", FeedbackLevel.WARNING)
                return
            self._notify("Consist: selected car deleted")
        elif event.key == pygame.K_r:
            builder.reverse()
            self._notify("Consist: direction reversed")
        else:
            self._spawn_from_selected_depot()
            return
        self._sync_consist_builder_state()
        self.gui.refresh_consist_builder(builder)

    def _handle_consist_builder_action(self, action_id: str) -> None:
        builder = self.consist_builder
        if builder is None:
            return
        from controller.consist_builder import WagonPreset

        if action_id == "consist.add.powered_control":
            builder.select_preset(WagonPreset.POWERED_CONTROL)
            builder.add_wagon()
            self._notify("Consist: powered control car added")
        elif action_id == "consist.add.coach":
            builder.select_preset(WagonPreset.COACH)
            builder.add_wagon()
            self._notify("Consist: ordinary coach added")
        elif action_id == "consist.catalog.powered_control":
            builder.select_preset(WagonPreset.POWERED_CONTROL)
        elif action_id == "consist.catalog.coach":
            builder.select_preset(WagonPreset.COACH)
        elif action_id.startswith("consist.select."):
            builder.select_wagon(int(action_id.rsplit(".", 1)[1]))
        elif action_id == "consist.add":
            builder.add_wagon()
            self._notify("Consist: selected car added")
        elif action_id == "consist.delete":
            if not builder.delete_selected():
                self._notify("A consist must contain at least one car", FeedbackLevel.WARNING)
        elif action_id == "consist.move.left":
            builder.move_selected(-1)
        elif action_id == "consist.move.right":
            builder.move_selected(1)
        elif action_id == "consist.reverse":
            builder.reverse()
        elif action_id == "consist.flip":
            if builder.flip_selected():
                self._notify("Consist: selected car orientation reversed")
        elif action_id == "consist.add.double":
            builder.select_preset(WagonPreset.POWERED_CONTROL)
            builder.add_wagon()
            builder.select_preset(WagonPreset.COACH)
            builder.add_wagon()
            self._notify("Consist: powered control car + coach added")
        elif action_id == "consist.preview.scroll":
            return
        elif action_id == "consist.cancel":
            self._cancel_consist_builder()
            return
        elif action_id == "consist.complete":
            self._spawn_from_selected_depot()
            return
        self._sync_consist_builder_state()
        self.gui.refresh_consist_builder(builder)

    def _sync_consist_builder_state(self) -> None:
        builder = self.consist_builder
        if builder is None:
            return
        self.train_placement_depot_id = builder.depot_id
        self.train_placement_consist = builder.consist
        self.train_placement_direction = builder.direction

    def _cancel_consist_builder(self) -> None:
        self.consist_builder = None
        self.train_placement_depot_id = None
        self.train_placement_consist = None
        self.gui.hide_consist_builder()
        self._notify("Consist builder cancelled")

    def _spawn_from_selected_depot(self) -> None:
        builder = self.consist_builder
        consist = builder.consist if builder is not None else self.train_placement_consist
        depot_id = self.train_placement_depot_id
        if depot_id is None or consist is None:
            self._notify("生成失败：Depot 或编组已不存在", FeedbackLevel.WARNING)
            return
        result = self.session.dispatch(SpawnTrainAtDepot(
            depot_id, consist, direction=self.train_placement_direction,
        ))
        if not result.ok or result.train is None:
            self._notify(result.message, FeedbackLevel.WARNING)
            return
        self.active_train = result.train
        self.train_v_target = 0.0
        self.camera.follow_enabled = True
        self.train_placement_depot_id = None
        self.train_placement_consist = None
        self.consist_builder = None
        self.gui.hide_consist_builder()
        self._notify(result.message)

    def _signal_left_click(self, world_pos: Vec3) -> None:
        """SIGNAL 模式左键：在最近节点上放置一个方向的信号。

        点击落在 Edge 中途时先 split_edge_at（新节点度数恒为 2，见
        CLAUDE.md「图拓扑只因基础设施变化而改变」——放置信号本身就是
        基础设施变化，允许分割）；否则吸附到最近节点。槛位消解交给
        RailNetwork.resolve_directed_edge_by_click（纯几何，不依赖
        view/controller）。

        Step 3：颜色改为由闭塞占用自动推导（BlockManager），玩家不再
        能手动切换红绿——点击已存在的信号槛位只打印提示，不做任何
        状态改动（Step 2 的 toggle 交互已废弃，见 model/signal.py 顶部
        说明）。放置信号会改变闭塞划分；TopologyService 在提交后立即重建
        保护包络，Session tick 仍会按帧重算。
        """
        node_id = self._snap_node_at(world_pos)
        if node_id is None:
            edge_hit = self._snap_edge_at(world_pos)
            if edge_hit is None:
                print("SIGNAL: 请靠近节点或轨道点击")
                return
            edge_id, t = edge_hit
            # 中途点击的退化槛位固定选择新节点作为 node_a 的子边正向（见
            # resolve_directed_edge_by_click）。旧边反向固定路线会被该信号从背面
            # 永久封死，必须在切边前整次拒绝，不能留下"轨道已切、信号未放"。
            prospective_signal = (edge_id, 1)
            reason = self.session.topology.signal_route_blocked_reason(
                prospective_signal,
            )
            if reason is not None:
                print(f"SIGNAL 拒绝：{reason}")
                return
            node_id = self._split_edge_with_guard(edge_id, t)
            if node_id is None:
                print("SIGNAL: 该位置无法放置信号（截断被拓扑保护拒绝）")
                return

        best_edge_id = self.network.resolve_directed_edge_by_click(node_id, world_pos)
        if best_edge_id is None:
            print(f"SIGNAL: 节点 {node_id} 没有可用方向")
            return

        from model.pathfinding import _directed_from
        directed = _directed_from(self.network, best_edge_id, node_id)
        result = self.session.topology.place_signal(directed)
        print(result.message)

    def _snap_node_at(self, world_pos: Vec3) -> int | None:
        """返回点击命中的节点 ID，未命中返回 None。"""
        snap = self.editor._snap(world_pos)
        return snap.snapped_node_id

    def _snap_edge_at(self, world_pos: Vec3) -> tuple[int, float] | None:
        """返回点击命中的 (edge_id, t) ∈ [0,1]，未命中返回 None。"""
        snap = self.editor._snap(world_pos)
        if snap.snapped_edge_id is not None and snap.snapped_edge_t is not None:
            return snap.snapped_edge_id, snap.snapped_edge_t
        return None

    def _train_mode_click(self, world_pos: Vec3) -> None:
        pass  # Legacy compatibility hook; PLAY selection is handled by _play_left_click.



def run_game(geo_path: str) -> None:
    GameLoop(geo_path).run()
