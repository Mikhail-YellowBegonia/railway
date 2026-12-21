# 当前架构基线与目标架构

> 状态：权威文档
>
> 基线日期：2026-10-09
>
> 本文描述 Demo 冻结后的真实架构、主要风险和目标形态。它取代旧的
> `docs/progress_snapshot.md` 作为架构判断入口；旧文档只保留历史决策和
> 研讨记录，不再作为当前状态依据。

## 1. 基线结论

Railway 的 Demo 功能已经满足当前需求。常规人工游玩流程已完成全量验收，
已知的恶性问题基本得到处理；当前工作区的 39 个回归脚本全部通过。

因此，本项目现在不是“继续证明功能存在”的阶段，而是“冻结可玩版本，降低
架构和演进风险”的阶段。

风险判断如下：

| 领域 | 当前判断 | 说明 |
|---|---|---|
| Demo 功能 | 已达标 | 建造、寻路、信号、编组、调度、连挂、解挂、折返、POI、存档均可用 |
| 已知行为稳定性 | 较好 | 有人工全量测试和 39 个回归脚本支撑 |
| 未知边界风险 | 中高 | 复杂状态组合和长期运行覆盖仍有限 |
| 架构可维护性 | 高风险 | `GameLoop`、计划执行、UI 和兼容路径耦合较重 |
| 文档一致性 | 高风险 | 历史方案、当前规格和过渡说明混在一起，存在过期引用 |
| 新功能回归风险 | 高风险 | 小改动可能穿过路径、预约、控制权和存档多个边界 |

“风险高”不等于“当前 Demo 不可靠”。它表示下一次改动的失败概率和定位成本
偏高，尤其是跨越多个状态所有权的改动。

## 2. 当前真实结构

项目是一个 Python/pygame 模块化单体：

```text
pygame 事件 / GUI / 文件系统
                ↓
controller.GameLoop（当前的应用编排和过渡边界）
                ↓
model：轨道、列车、编组、计划、寻路、信号、预约、POI、存档
                ↓
view：pygame 渲染和屏幕空间控件
```

核心能力已经有相对清晰的领域对象：

- `RailNetwork`：节点、边和拓扑变化；
- `TrainEntity`：列车物理状态、车头位置和运行 route；
- `Consist` / `Wagon`：编组结构和车厢级元数据；
- `Plan`：长期计划意图和指针；
- `PlanExecution`：计划当前运行时解析的租约；
- `OccupancyState` / `BlockManager`：车身占用和区间预约；
- `TrainDispatcher`：信号授权、预约推进和物理推进协调；
- `PlanDispatcher`：控制车遴选、计划解析和到达事件；
- `SessionPersistence` / `SaveService` / `session`：存档边界、原子文件操作和运行时状态重建。

阶段二已新增 `application.GameSession`，目前负责共享运行时对象、tick 编排、
`ToggleTrainControl` 应用命令，以及计划解挂/明确伙伴自动连挂的运行期编排；
`GameLoop` 是兼容外壳和输入适配器，将编组事件投影到 UI；完整存档加载/保存由
`SessionPersistence` 负责。连挂几何判定位于
`model/coupling.py`，避免 model/application 反向依赖 controller。共享对象替换也已
收敛为 Session 的显式生命周期操作；正式计划变更与拓扑事务也已有窗口无关的应用
边界。后续仍需迁移持久化命令和渲染快照，
但不再把编组变更业务放回 GameLoop。

问题在于这些对象目前仍与 `GameLoop` 直接串接。`GameLoop` 仍约 2000 行，
仍负责输入、模式、UI、计划编辑草稿、Editor 几何手势和存档；模拟 tick 和计划
编组变更已委托给 Session。GameLoop 的 network/signals/POI/stations/trains 属性是
Session 状态的只读代理，不是第二套可替换引用。
`view/renderer.py` 还反向依赖 `controller.editor`。这使得功能虽然能运行，
但模块边界并不稳定。

### 2.1 当前控制权边界

临时手动驾驶入口已决定移除：PLAY 右键寻路、手动 K 连挂/解挂以及 PLAY `R`
原地折返不再是玩家操作路径。列车的唯一运行入口是编辑调度计划；空格只负责
暂停/继续计划。无计划列车收到空格时只返回提示，不改变列车状态。

`TrainControlAuthority` 只表达 `none`、`plan` 和 `plan_paused` 三态。计划执行
仍可使用 `goto`、`goto_couple`、`wait_couple`、`decouple`、`reverse`，并调用
模型层的连挂、解挂和折返原语；删除的是控制器/UI 入口，不是这些领域能力。普通
停车不再扫描附近列车自动连挂，只有计划明确建立的连挂目标才允许进入自动连挂流程。

### 2.2 运行时对象所有权

`GameSession` 拥有当前世界对象和列车 roster。常规代码可以修改这些对象内部的领域
状态，但不能分别替换 GameLoop 与 Session 上的引用。完整世界载入必须调用
`GameLoop.replace_world()`，仅替换列车集合必须调用 `replace_trains()`。

显式替换世界时同步更新：

```text
GameSession
  -> TrainDispatcher / PlanDispatcher
  -> BlockManager reservations and protection envelopes
  -> Editor / PlanEditor / POIEditor
  -> GameLoop UI focus and hover references
```

列车必须引用当前 Session 的同一个 `RailNetwork` 对象；“edge ID 相同”不足以证明它
属于当前世界。帧循环不再自动修补引用，因此所有权错误会在替换入口立即暴露。

### 2.3 计划编辑边界

`PlanEditor` 是输入适配器：保存尚未确认的锚点、终点和路径预览。正式 `Plan` 属于
车厢领域状态，只允许由 `GameSession` 的计划命令修改。调度面板与地图计划编辑器
共用这一入口，因此暂停、控制车校验、引用校验和指针保持规则只有一份实现。

```text
keyboard / schedule widget / map click
              -> PlanEditor draft (optional)
              -> application plan command
              -> GameSession validation and mutation
              -> Wagon.plan
```

拓扑改写对计划引用的原子重写属于 `TopologyService`，不是玩家计划编辑入口，也不会
绕过计划命令开放第二条玩家编辑路径。

### 2.4 Depot 生成边界

`ConsistBuilder` 是 UI 草稿；Depot 的可用性与生成由 Session 决定。生成命令在同一个
应用事务中检查设施引用、占用/未来 route、编组长度和方向，成功后才把新列车加入
Session roster。模型层 `spawn_train_at_depot()` 仍是无全局状态的列车构造原语。

### 2.5 拓扑事务边界

`TopologyService` 由 `GameSession` 持有，负责需要同时观察路网、列车、计划、信号、
POI 和 block 的准入与引用迁移：

```text
Editor hit / signal click
          -> TopologyService guard + transaction
          -> RailNetwork geometry primitive
          -> route / goal / Plan / PlanExecution rewrite
          -> block + reservation rebuild
```

Editor 继续拥有建造预览、吸附和节点合并几何；`GameLoop` 只把命中 ID 传给服务并显示
反馈。低层 `RailNetwork.split_edge_at()` 不得成为游戏流程入口。Platform/Depot 和
Waypoint 暂无稳定的自动迁移语义，因此命中其成员的破坏性拓扑操作会被拒绝，而不是
留下悬空 ID。固定路线切分必须同时保持方向顺序、首尾偏移、终点一致性和剩余距离。
这里的事务边界指统一编排，尚不保证底层几何异常的完整回滚：`split_edge_at()` 在
子边构造失败时仍可能丢失原边，应作为独立的拓扑健壮性问题处理。

## 3. 目标架构

目标不是微服务、ECS、事件溯源或换引擎，而是一个分层的模块化单体：

```text
pygame adapter / file adapter
                ↓
application：命令、会话、流程编排、反馈
                ↓
domain：轨道、列车、计划、寻路、预约、信号、连挂
                ↓
pure data / algorithms

application/domain → RenderSnapshot → view renderer
```

目标职责：

| 层 | 职责 |
|---|---|
| `model` / domain | 领域状态、不变量、纯算法和领域服务；不依赖 pygame |
| `application` | `GameSession`、命令、tick 顺序、跨领域流程 |
| `controller` adapter | 将键盘、鼠标和 GUI action 转为应用命令 |
| `persistence` adapter | DTO、版本迁移、存档读写和运行时重建 |
| `view` | 只读取渲染快照，不持有领域规则 |

理想的单帧顺序：

```text
接收命令
  → 应用命令
  → 激活或刷新计划执行租约
  → 处理信号与预约
  → 推进列车物理
  → 处理到达、折返、连挂、解挂事件
  → 生成反馈和渲染快照
```

## 4. 必须守住的边界

- `model` 不依赖 pygame、`view` 或具体输入事件。
- `view` 不直接修改列车、计划、占用或拓扑。
- `controller` 不复制领域规则；它只负责输入、命令和流程编排。
- 计划意图、运行时解析快照、route、预约和物理占用必须区分。
- UI 选中状态、运行时引用和存档 DTO 不能互相冒充。
- 所有拓扑修改必须经过统一保护和引用改写边界。
- 动态计划是当前默认语义；固定路径只作为历史兼容/明确高级模式。
- 调试入口和旧兼容入口必须显式标记，不能悄悄成为新业务依赖。

## 5. 当前不做的事情

在架构整顿完成前，不做以下扩张：

- 货物、经济、多人、完整 3D 和大规模视觉重做；
- 为未来 transport 类型提前引入 ECS 或通用车辆框架；
- 一次性重写 `GameLoop`、渲染器或全部存档格式；
- 追求测试覆盖率数字而牺牲可读场景和不变量。

重构应优先保护已经验收的 Demo 行为，而不是制造新的行为。
