# Demo 冻结后的维护与架构整顿计划

> 状态：当前执行计划
>
> 基线日期：2026-10-09
>
> 配套架构说明见 [`architecture/current.md`](architecture/current.md)。

## 0. 冻结基线

阶段 0 已完成：当前版本适合作为 Demo 基线冻结。

冻结基线包括：

- 常规游玩流程人工全量验收通过；
- 建造、信号、寻路、编组、列车生成、计划、连挂、解挂、折返、POI 和存档可用；
- `./tools/run_tests.sh` 当前 39 个回归脚本全部通过；
- 已知限制被接受，不把“没有完整货运/经济/3D/多人”误报为当前缺陷；
- 后续重构不得改变 Demo 的既有玩法语义，除非单独记录决策并补充验收。

冻结不是宣称代码完美，而是建立一个可比较、可回退、可验证的起点。

## 1. 阶段一：建立新权威文档

目标：停止继续依赖边做边改的旧 roadmap。

工作项：

1. 以本文件和 `docs/architecture/current.md` 作为当前维护入口；
2. 将旧进度快照、原型 roadmap、研讨稿和历史修复稿明确标成历史参考；
3. 修正活动入口中的断链和过期数字；
4. 新架构决策只写 ADR 或当前架构文档，不再追加到超长历史台账；
5. 每次重构结束时更新“当前状态、已知风险、下一步”，不追溯重写全部 Git 历史。

完成标准：新贡献者只读当前入口，就能知道代码边界、测试入口和近期计划。

## 2. 阶段二：抽出 `GameSession`

### 2.0 第一切片状态：已完成（2026-10-09）

已新增窗口无关的 `application/game_session.py`。第一切片只承接共享运行时对象
和模拟 tick 编排，`GameLoop` 仍负责 pygame、输入、编辑器、UI、相机和渲染。

已完成内容：

- `GameSession` 持有 network、signals、POI/stations、trains、block manager、
  train dispatcher 和 plan dispatcher；
- 保持原有 tick 顺序：计划 tick → 运动调度 → 计划解挂回调 → 刚停车事件 →
  信号清理 → block 重建 → 预约清理 → signal colors；
- 通过 `skip_plan_train` 保留计划编辑时跳过当前列车的语义；
- 通过解挂和自动连挂回调暂时保留 UI/列车焦点相关逻辑；
- `GameLoop` 每帧在委托前重新绑定共享引用，兼容旧测试直接替换 `network`、
  `trains`、signals 等字段的行为；
- 新增无窗口 `tests/test_game_session.py` smoke；完整回归从 36 个脚本增至 37 个，
  全部通过。
- `GameLoop` 不再重复执行信号清理、block 重建、预约清理和颜色计算；这些步骤
  由 `GameSession.tick()` 单一负责，并由无窗口 spy 契约测试锁定顺序。
- 新增 `ToggleTrainControl` 应用命令：空格键现在只负责构造命令，计划暂停/继续
与无计划非变更反馈由 `GameSession.dispatch()` 执行；无窗口契约测试覆盖两条分支。

本切片明确没有移动：输入、渲染、Editor、PlanEditor、POIEditor、拓扑保护、
寻路命令、手动/计划连挂实现、存档格式和 `model/plan_dispatch.py` 的内部依赖。
这些边界继续作为后续独立切片，避免把多个高风险变更混在一起。

目标：把 pygame 外壳与模拟运行时分开。当前已完成 tick 和第一条控制命令边界，
后续继续按命令类型逐条迁移，不把寻路、连挂和拓扑修改混在同一切片。

第一步不拆所有模块，只抽出一个应用层会话对象，暂定包含：

```text
network / trains / signals / pois / stations
dispatcher / plan_dispatcher / topology services

dispatch(command)
tick(dt)
snapshot()
```

`GameLoop` 逐步只保留：

- pygame 事件收集；
- action 到命令的转换；
- 调用 `GameSession`；
- 调用渲染器和反馈显示。

完成标准：不创建真实窗口也可以构造会话、发出命令、推进 tick、检查列车状态。

当前完成的是“构造会话并推进核心 tick”。“发出统一领域命令”属于下一切片，
不能把当前 smoke 误认为命令层已经完成。

### 2.1 移除临时手动驾驶入口（已完成，2026-10-10）

本切片将玩家控制边界收紧为编辑调度计划，以及用空格暂停/继续计划。移除 PLAY
右键手动寻路、手动 K 连挂/解挂、PLAY `R` 原地折返和普通停车触发的自动连挂；
`MANUAL_TAKEOVER` 不再是运行时控制权状态。计划中的 `goto`、`goto_couple`、
`wait_couple`、`decouple`、`reverse` 以及计划驱动的自动连挂/解挂继续保留；
模型层 `couple_with`、`decouple_at` 和 `reverse_in_place` 也继续保留，因为计划
执行仍依赖它们。

删除的是临时 UI/输入入口，不是连挂、解挂或折返领域能力。已完成输入/UI 收紧、
控制权三态收敛、计划自动连挂约束和测试契约迁移。随后清理切片将路线接入契约改为
通过 `PlanDispatcher` 激活计划路线，并删除不再有正式调用方的 `GameLoop` 远场寻路、
路线应用和手动目标下达 helper。PLAY 右键与 K/Enter/R 的无副作用边界由回归测试锁定；
计划编辑状态下的 K/Enter/R 仍保留各自编辑语义。当前完整回归为 37/37 个测试脚本通过。

本切片的稳定边界：PLAY 只允许左键选择/放置和进入计划编辑；右键、普通 K/Enter/R
不下达运行命令，空格仅暂停/继续已有计划。普通停车不扫描附近列车，只有计划运行时
明确的 `couple_approach_partner` 才触发自动连挂。路线契约测试已改为通过计划调度构造，
旧 `GameLoop` 手动寻路 helper 不再作为兼容入口保留。

### 2.2 运行期编组编排归属 `GameSession`（已完成，2026-10-21）

本切片继续保持 Demo 行为，但收拢计划解挂和计划自动连挂的运行期流程：

- `GameSession.tick()` 统一执行计划解挂、到达通知和明确伙伴的自动连挂；
- `TickResult` 返回解挂/连挂事件，`GameLoop` 只投影焦点、悬停和反馈等 UI 状态；
- 连挂几何判定迁入 `model/coupling.py`，模型与应用不再反向依赖 `controller`；
- 解挂动作由 Session 消费一次，替换共享 `trains` 列表；连挂成功后由 Session
  通知 `PlanDispatcher` 推进胜出计划；
- 无窗口测试直接验证 Session 的事件、编组替换和计划指针，GUI 回归验证 UI 投影。

本切片明确不改变 `TrainEntity.decouple_at`、`couple_with`、计划语义或保存格式，
也不恢复任何 PLAY 手动控制入口。旧的控制器连挂模块和 GameLoop 业务兼容包装已清理；
历史归档中的旧模块路径只作历史记录，不是当前入口。

下一切片优先收拢共享对象的替换/重绑定边界，明确世界载入和测试替换对象时的所有权；
计划编辑、Depot 生成和拓扑修改仍分开迁移，避免一次扩大多个领域的变更范围。

### 2.3 Session 运行时所有权（已完成，2026-10-21）

`GameSession` 现在是 network、signals、POI/stations 和 trains 的运行时单一所有者。
此前 `GameLoop.run()` 每帧调用 `rebind()`，会把控制器字段重新复制给 Session；这种
做法能掩盖测试或未来载入流程产生的引用分叉，却不能保证 Editor、Dispatcher 和
PlanDispatcher 同时指向同一个世界。

本切片完成：

- 删除逐帧 `rebind()`；普通 tick 不再承担修补对象图的隐式副作用；
- `GameLoop` 的世界/列车属性在 Session 建立后成为只读代理，直接重新赋值会被拒绝；
- 新增显式 `replace_world()`，一次同步 Session、两个 dispatcher、三个 editor、
  block 预约和 UI 焦点；
- 新增 `replace_trains()`，替换 roster 时清除旧帧解挂动作、释放离场列车预约并清理
  已失效的 UI 引用；
- 替换 roster 时拒绝来自另一 `RailNetwork` 对象的列车，避免仅因 edge ID 恰好相同
  而让运动学与调度使用不同路网；
- 测试不再通过直接赋值制造两个事实来源，并新增所有权守门断言。

该切片不改变存档格式、帧顺序、计划语义或玩家入口。人工回归按当前决定延后到阶段二
基本完成后统一执行；每个切片仍运行针对性和完整自动回归。

下一切片转向计划编辑应用边界：先把编辑操作表达为 Session 命令，保留现有
`PlanEditor` 作为草稿/预览适配器，不同时迁移 Depot 或拓扑修改。

### 2.4 计划编辑应用边界（已完成，2026-10-21）

正式 `Plan` 的修改已统一经过 `GameSession.dispatch()`：

- `AppendPlanItem`、`RemovePlanItem`、`MovePlanItem`、`ClearPlan`、
  `TogglePlanRepeat` 和 `FinalizePlan` 是稳定的应用命令；
- `PlanEditor` 只持有编辑态、点击草稿和路径预览，确认时提交命令，不再直接修改计划；
- 调度面板的重排、删除、循环切换和整份删除使用同一命令入口，不保留第二条写路径；
- Session 在修改前验证列车属于当前 roster、控制车仍在编组且仍是胜出者；
- 运行中或仍持有计划租约的列车会先安全暂停，再执行修改；
- 条目引用重新按当前 network/POI/station 校验，非法解挂位次、失效 POI 和过期
  控制车引用不会进入正式计划。

无窗口测试直接调用这些命令，覆盖暂停、当前条目保持、失效引用拒绝和循环切换。
人工回归继续按约定延后；本切片不改变计划编辑按键、UI 主流程或计划数据格式。

下一切片应先盘点阶段二剩余的高价值边界。当前候选是 Depot 生成命令或拓扑修改服务；
两者风险不同，不应在同一切片迁移。优先选择 Depot，因为它的输入和输出边界更窄。

### 2.5 Depot 生成应用边界（已完成，2026-10-21）

Depot 列车生成已迁入 `GameSession`：

- `depot_status()` 统一检查 Depot 存在性、类型、有限路径、长度与当前占用；
- `SpawnTrainAtDepot` 在执行时重新检查状态，调用模型生成原语并原子加入 roster；
- 失败结果不改变 roster，覆盖失效 Depot、空编组、超长编组和 occupied/route 冲突；
- `ConsistBuilder` 继续作为 UI 草稿，只在完成时把编组和方向提交给 Session；
- `GameLoop` 不再复制 Depot 占用判定，也不再直接调用生成工厂或追加列车。

旧节点两步放置仍是兼容/调试入口，已记录在 transitional surface audit；它不属于 Depot
正式工作流，本切片没有顺带删除或迁移。下一切片是高风险的拓扑修改服务，应先做边界
审计再决定最小迁移范围；持久化与拓扑修改不应同时移动。

### 2.6 拓扑事务服务（已完成，2026-10-21）

跨领域拓扑规则已从 `GameLoop` 迁入窗口无关的 `application/topology_service.py`：

- `GameSession` 持有唯一 `TopologyService`；服务引用 Session 所有者而非缓存世界别名，
  因此 `replace_world()` 后不会继续修改旧路网；
- 受保护切边在一个入口内改写列车 route/goal、计划条目、锚点出口、固定连挂 selector、
  循环接缝和 `PlanExecution` 运行时快照，并清除旧帧动作、重建 block/预约；
- 固定路线首尾偏移会随子边归一化，切点恰好为终点时按到达方向选择子边，保证
  `FixedRoute.validate()` 继续成立且剩余距离不变；
- DELETE 准入统一检查 occupied/route、运行目标、计划引用、信号与 POI；修复旧逻辑
  在没有 locked edge 时提前返回、从而漏掉信号和计划引用的问题；
- Platform/Depot 的 edge 成员和 Waypoint 的 node 成员暂不做自动拓扑迁移，相关切分、
  删除或节点合并会明确拒绝，避免产生失效设施；
- 单向信号准入统一检查方向、车身占用、背面、固定计划和运行 route，成功后立即重建
  block 保护包络。

`GameLoop` 只保留 Editor 回调、悬停 ID 和玩家反馈；Editor 的几何建造/合并算法、存档
格式和玩家操作不在本切片改写。新增无窗口服务回归，人工回归仍延后到阶段二基本完成后。

验证结果：`./tools/run_tests.sh` 的 38/38 个回归脚本通过，相关 Python 模块语法检查
和 `git diff --check` 通过；本切片尚未进行人工回归，按维护约定留待阶段二基本完成后
统一执行。

下一切片转为存档边界和兼容入口盘点，不再继续扩大本拓扑切片。

遗留风险：低层 `RailNetwork.split_edge_at()` 在子边构造抛出 `ValueError` 的异常路径
尚不能恢复原边。本切片统一了准入与引用迁移，但不宣称具备完整的失败事务回滚；
后续拓扑健壮性工作需单独覆盖此异常路径。

## 3. 阶段三：统一命令和领域服务

将稳定 action id 收敛成领域命令，例如：

```text
StartPlan / PausePlan
AddPlanItem / RemovePlanItem
CoupleTrain / DecoupleTrain / ReverseTrain
CreateTrain
SaveSession
```

UI 不直接修改领域对象；领域操作由应用服务执行。迁移状态：

1. 计划暂停/继续和计划执行反馈：已完成；
2. 计划编辑：正式计划变更已完成，草稿/预览保留在 adapter；
3. 计划连挂/解挂/折返；
4. Depot 生成：已完成；
5. 拓扑修改：已完成；存档边界：已完成。

### 2.7 存档边界（已完成，2026-10-22）

完整会话的加载与保存已迁入窗口无关的 `application/session_persistence.py`：

- `SessionPersistence.load()` 统一处理默认槽位、几何回退、信号/POI/Station/列车加载，
  并在加载后重建运行时的 split sibling 与连挂接近伙伴；
- `SessionPersistence.save()` 统一把当前 `GameSession` 写入既有 GeoJSON 文档，继续使用
  `SaveService` 的命名和原子写入能力，不改变存档格式或默认 `manual_track.geojson` 槽位；
  另存为成功后当前槽位切换到新名称，后续普通保存继续写入该槽位；
- `GameLoop` 不再自行拼装加载/保存流程，也不再保留重复的 `_load_saved_trains()` 兼容路径；
  它只保留输入、UI 反馈和调用适配；
- 新增无窗口回归覆盖几何回退、默认槽位、完整会话保存和命名保存。

验证结果：针对性存档回归通过，完整回归为 39/39；语法检查和 `git diff --check` 通过。
人工回归仍延后到阶段二基本完成后统一执行。本切片未迁移存档格式、计划 DTO 或地图持久化 ID。

完成标准：同一领域命令既能由 GUI 触发，也能由无窗口测试触发。

## 4. 阶段四：隔离兼容路径

建立兼容清单，将入口分为：

- 当前玩家功能；
- 调试工具；
- 旧输入兼容；
- 旧存档兼容；
- 测试专用入口；
- 可删除代码。

优先隔离而非删除。确认替代路径和测试都稳定后，再删除：

- 旧的节点放置入口；
- `F` 等旧快捷键；
- 临时计划入口；
- 固定路径主执行分支中不再需要的兼容逻辑。

删除任何入口前，必须在当前文档中写明替代路径，并保留一条针对性回归。

## 5. 阶段五：整理持久化边界

保持现有 GeoJSON 兼容，不在本阶段强行换格式。新增清晰的 DTO/映射边界：

```text
runtime objects ↔ session DTO ↔ SaveRepository ↔ file format
```

后续若需要计划跨会话保存、地图编辑或稳定拓扑迁移，再引入持久化 Node/Edge ID。
在此之前不把坐标反查机制扩散到新的业务模块。

## 6. 阶段六：建立分层测试

当前测试继续保留，逐步归类为四层：

### 6.1 纯模型测试

几何、寻路、计划指针、制动、编组变换、预约冲突、拓扑映射。

### 6.2 领域场景测试

建立轻量 `Scenario` 辅助层，表达：

```python
scenario.spawn_train(...)
scenario.issue_plan(...)
scenario.tick_until(...)
scenario.assert_train_at(...)
```

逐步拆分目前过大的计划和连挂脚本，避免继续堆成长脚本。

### 6.3 无窗口端到端测试

覆盖 Depot 生成、计划运行、信号等待、连挂解挂、保存加载和拓扑保护。

### 6.4 GUI 冒烟测试

只验证 overlay、键盘隔离、鼠标/滚轮归属和关键进入/退出流程；不把像素级截图
测试当作主要质量指标。

长期重点是不变量，而不是覆盖率数字：route 连续、占用合法、预约不冲突、编组
变换保持物理连续、计划租约失效后不继续使用旧目标、保存加载核心状态等价。

## 7. 每个重构切片的验收门槛

每个切片必须同时满足：

1. 变更前后的 Demo 玩法语义明确；
2. 相关回归通过，最后再跑完整 `tools/run_tests.sh`；
3. 至少有一条可解释的人工或无窗口场景验证；
4. 新增状态有明确所有者、生命周期和持久化策略；
5. 文档和兼容清单同步更新；
6. 不把无关格式化、重命名和架构迁移混在一起。

## 8. 暂停新增功能的条件

在以下条件满足前，暂停大型新功能：

- `GameSession` 已能独立推进核心模拟；
- 当前架构文档和测试入口成为唯一活动入口；
- 兼容/调试路径已隔离并有删除判断；
- 计划、预约、拓扑和存档的状态所有权已写清；
- 核心场景不依赖真实窗口即可验证；
- 完整回归仍保持通过。

## 9. 长期防复发规则

- 新字段必须说明属于领域状态、运行时租约、UI 状态还是存档 DTO；
- 跨边界决策写 ADR，不把新结论埋进历史台账；
- `model` 不依赖 pygame，`view` 不持有领域规则；
- 不为未来 3D、多人、货运预先增加抽象层；
- 每个修复都补一个不变量或最小复现场景；
- 功能完成后先更新当前文档，再进入下一个功能；
- 任何“临时”代码都必须有删除条件或转正条件。
