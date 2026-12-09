---
name: MyEDA-schematic
description: >-
  MyEDA 原理图模块（与 PCB 模块物理分离）。当前阶段聚焦 L1 执行底座加固：
  稳定连接嘉立创EDA专业版客户端（默认可见窗口，允许最小化与自由缩放）、
  基于 SCH_Source* API 的器件摆放与连线、原生保存（SCH_Document.save）+
  双屏障落盘校验 + 严格后置的一致性反读与高清截图导出。
---

# MyEDA 原理图模块（L1 底座 + L2 硬约束 + L3 分阶段软引导）

本模块专门负责 **原理图（Schematic）** 的全流程设计、硬约束拦截、原生保存与分块视觉热修，与后续 PCB 模块物理分离。

## L3 分阶段软引导（按当前阶段按需读取，避免上下文稀释）

执行原理图任务时，**不要一次性把全部细节塞进脑子**，请严格按当前所处阶段读取对应的精简提示卡（每份仅 ~35 行），或运行 `python schematic/scripts/sch_stage_guide.py --stage <stage>`：

| 阶段 | 提示卡 | 触发时机 |
|---|---|---|
| **1. 构图规划期** | [prompts/01_planning.md](prompts/01_planning.md) | 拆功能模块、跑脉冲 1 拉真相与自动选图纸（A4~A1）、排满铺方框与框内就近布局前 |
| **2. 连线扇出期** | [prompts/02_wiring.md](prompts/02_wiring.md) | 编写 `wires`/`netFlags`/`netLabels`/`noConnect` 前 |
| **3. 同步保存期** | [prompts/03_sync_save.md](prompts/03_sync_save.md) | 离线 L2 校验绿灯后准备落盘、原生保存与 DRC/网表终审前 |
| **4. 视觉复核与热修期** | [prompts/04_visual_review.md](prompts/04_visual_review.md) | 保存完成后逐块截高清 PNG 复核，并对单区块精准热修时 |

## 核心铁律（必须严格遵守）

0. **运行模式要求（实测结论）**：
   - 本地 `.eprj3` 工程**必须运行在 `HALF_OFFLINE`（半离线）或 `OFFLINE`（全离线）模式**。
   - 实机验证已证实：`ONLINE`（在线云端）模式下 `waitForPersistReady` 返回 `notApplicable: true`，关闭会话后 `SCH_SourcePrimitiveWire.add` 写入的导线存在未上传云端而丢失的风险；半离线模式下 `.eprj3` 磁盘落盘与跨会话重开 100% 一致。
1. **窗口模式与交互**：
   - 默认以 **可见窗口模式（`--headless false`）** 启动，最贴近人工原生操作。
   - 用户可随时最小化窗口或在画布内自由缩放/平移，不影响 `Source API` 绝对坐标写入与保存。
   - 严禁关闭或中断 `origin: "user"` 的用户自开窗口；**`sch_pipeline.py` 默认 `keep_open=True`，保存验收完毕后保留当前可见窗口方便用户直接缩放审阅**（仅批量自动化测试时传 `--close-after` 销毁）。
2. **统一通过零依赖 Python 封装调用 CLI**：
   - 所有命令通过 `schematic/scripts/eda_client.py` 执行（纯 Python 标准库，绕开 Windows PowerShell 丢 stdout 问题，所有 JS 自动走 `--code-file` 规避 32KB 命令行限制）。
3. **强制内层 `ok` 校验**：
   - 每次 `SCH_Source*` 写入都必须校验返回对象的 `res.ok`，失败立即中止并抛错。
4. **保存 → 落盘核验 → 后置验收与截图（严格单向顺序）**：
   - **禁止在保存完成之前执行截图或验收！**
5. **网络文字零重复 & 同模块共用地线（L2 硬/软约束）**：
   - `SCH_SourcePrimitiveWire.add` 传 `net` 会在每段导线上渲染可见网络名文字！因此：**只要同一物理连通导线团上已接电源/地符号（`netFlag`）或显式网标（`netLabel`），导线本身禁止再传 `net`**，避免多个重复网络名文字叠在一起（L2 硬拦截 `REDUNDANT_NET_TEXT_ON_WIRE` / `DUPLICATE_NET_LABEL_ON_SAME_ISLAND`）。
   - 同一紧凑功能模块（如 LDO/DCDC 电源模块）内，优先拉一条干净的底部水平公共地线汇流到 **1 个** `GND` 符号，避免满屏零碎重复地符号（L2 告警 `FRAGMENTED_GROUND_FLAGS`）。
6. **功能分块边框、右下角标注与防隐形叠字（L2 硬约束）**：
   - **先拆功能模块，再紧凑布局，再匹配最小合适图纸，最后微调方框满铺**：未指定纸张时默认 `auto`（先按紧凑原则排好各模块电路，按实际包络自动匹配能容纳的最小 **A4 / A3 / A2 / A1** 并于 Pulse 2 自动替换为对应官方图框，严禁为了撑满大纸而拉散器件或拉长导线；若用户指定 `sheetSize` / `--sheet` 则强制锁定该纸张）。在所选图纸内图框扣除右下角标题栏后的 L 型剩余区域内，用黑色细线无填充矩形（`blocks`）行列对齐铺满，**相邻方框间隙保持紧凑（建议 `8~12` 单位，即 80~120mil）**。
   - **单器件支路居中、去耦电容贴片与框内居中（硬约束）**：直连两节点/母线的单电阻/单电容/单二极管必须居中摆放（`UNBALANCED_SINGLE_ELEMENT_BRANCH`）；非主母线单段导线 ≤ 260、支路单边引腿 ≤ 160（`EXCESSIVE_WIRE_LENGTH`）；多引脚芯片（≥4 脚）的去耦/滤波电容必须直接通过导线挂在芯片电源引脚节点旁且距芯片 ≤ 140 单位，严禁另起“独立电容岛”（`DETACHED_DECOUPLING_CAP`）；模块内全部电路必须在有效方框中心居中整齐，偏移 > 16% 时自动拦截并给出 5 栅格平移量（`BLOCK_CONTENT_OFF_CENTER`）。
   - **右下角黑字模块名 + 左下角空白区统一设计说明（硬约束）**：每个方框内部**仅保留右下角黑色右对齐模块名（`title`）**，禁止在方框内塞入 `block.notes`（`BLOCK_INTERNAL_NOTES_DISALLOWED`）；保持标题栏左侧的**左下角空白区**不放电路方框，将各模块注意事项按需要统一写在顶层 `spec.sheetNotes` 中自动整齐排入该空白区。
   - **全文字真实碰撞体积（硬约束）**：不仅方框标题与红字注释有碰撞体积，**所有网络标签（`netLabel`）和器件位号/型号文字同样拥有真实碰撞体积**——任何器件的位号/型号文字严禁压到其它器件符号/引脚（`COMPONENT_TEXT_OVERLAPS_COMPONENT`）或其它器件文字（`COMPONENT_TEXT_OVERLAPS_TEXT`）；网络标签允许紧贴在自身宿主水平导线上方，但严禁撞入器件本体/引脚编号区（`NETLABEL_OVERLAPS_COMPONENT`）、严禁压到其它导线（`NETLABEL_OVERLAPS_WIRE`）、严禁网标互相重叠（`NETLABEL_OVERLAPS_TEXT`）；导线严禁穿过器件位号或型号文字区（`WIRE_OVERLAPS_COMPONENT_TEXT`）。
   - **双重防隐形叠层**：保存后必须反读画布全部矩形和文本，严禁出现“表面看是一个字/框、拖动发现多层重合叠加”的问题（`DUPLICATE_STACKED_TEXT_ON_CANVAS` / `DUPLICATE_STACKED_RECT_ON_CANVAS`）。
7. **电气完整性、引脚扇出与栅格铁律（L2 硬约束）**：
   - **未接引脚必打绿叉 `×`**：每个器件的未用引脚必须在 `spec.noConnect` 中显式声明，由 `SCH_SourcePin.setNoConnect` 自动打上绿色 No-Connect 标记（`UNCONNECTED_PIN_WITHOUT_NC`）。
   - **单片机/排针引脚扇出规范**：一律采用**紧凑短线（40~90 单位，严禁拉得过长 >120）+ 普通蓝色 `NetLabel`（贴于短线上方）**，**同侧所有扇出末端与 `NetLabel` 必须严格对齐同一基准线（`UNALIGNED_PIN_FANOUT`）**，禁止随意使用双向/单向端口符号（`NetPort`）。
   - **电源朝上、地朝下 & 严禁异网电源短路**：`Power` 符号禁止倒立（`rotation!=180`），`Ground` 符号一律朝下（`rotation==0`）；严禁不同电源轨或电源与地同岛短接（`POWER_RAIL_SHORT`）。
   - **单端网络防拼写错误**：除电源/地及 `spec.externalNets` 显式声明的外引信号外，单端网络直接硬阻断（`SINGLE_ENDED_NET`）。
   - **栅格对齐 & 禁止导线穿器件体**：所有坐标对齐 5 单位（50mil）栅格（`OFF_GRID_COORDINATE`），严禁导线穿过任何器件本体内部（`WIRE_CROSSES_COMPONENT_BODY`）；器件位号/型号文字盒亦须留在所属方框安全区内（`COMPONENT_TEXT_OUTSIDE_BLOCK`）。
8. **脉冲 3：分区块视觉复核与单区块精准热修（省 Token 铁律）**：
   - 全图保存后，通过 `sch_block_inspect.py capture` 按 `blocks` 坐标逐块导出完整高清 PNG（含四周边框与红黑文字）做细节视觉复核；
   - 发现单个区块存在视觉或布线问题时，**严禁整张重画**，统一使用 `sch_block_inspect.py patch --block <id>` 仅清空并重绘目标区块、原生保存并仅重截该区块确认；编译层自动对 T 型交点拆段以保证标准红点、消除 `SHOWDANDLING`。
   - 必须按以下顺序执行（已固化在 `sch_save_verify.py:save_verify_and_screenshot`）：
     1. `SCH_SourceDocument.waitForPersistReady`（排空源数据写入队列）
     2. `openDocument(pageUuid)` + `waitForDocumentReady(tabId)` + `waitForAllDocsConsistent`
     3. **`SCH_Document.save()`（原生保存，等同人工点击保存）**
     4. 再次 `waitForPersistReady` + **本地 `.eprj3` 磁盘文件实体核验**
     5. **后置验收**：`waitForAllDocsConsistent` → 逐件 `SCH_SourcePrimitiveComponent.get` 反读 + 画布图元数量对账
     6. **后置截图**：优先 `SCH_ManufactureData.getPngFile`（离屏导出，最小化窗口亦可出图），失败时自动回退 `SCH_Document.renderRegion`

## 模块文件清单

| 文件 | 职责 |
|---|---|
| `scripts/eda_client.py` | L1：CLI 自动探测、`doctor`/`mode query` 健康检查、可见窗口会话生命周期管理、`--code-file` 安全注入 |
| `scripts/sch_ops.py` | L1：原理图身份三元组解析、立创库查件（`getByLcscIds` / `search`）、批量摆件/读引脚几何/画导线/放电源地与网络标签 |
| `scripts/sch_save_verify.py` | L1：原生保存 + 双屏障 + `.eprj3` 磁盘核验 + 后置一致性对账 + 后置离屏 PNG 截图导出 |
| `scripts/sch_truth_pull.py` | **脉冲 1**：批量拉取本板器件的真实库信息与 `LIB_Symbol.getGeometry`（包围盒 + 引脚相对坐标）缓存至 `truth_cache.json` |
| `scripts/sch_lint_forward.py` | **L2 正向预检**：纯 Python 毫秒级写前硬拦截（器件包围盒重合、斜线、导线共线重叠、误踩异网引脚、位号重复、悬空网络告警） |
| `scripts/sch_drc_audit.py` | **L2 反向终审**：保存后执行 `SCH_Netlist.getNetlist('JLCEDA')` 逐脚网表对账（含断路/异网短路检测）+ `SCH_Drc.check` 原生 DRC |
| `scripts/sch_block_inspect.py` | **脉冲 3 分块复核与热修**：按 `blocks` 坐标导出单区块完整高清 PNG（`capture`），以及仅清空重绘单个问题区块（`patch --block <id>`） |
| `scripts/sch_stage_guide.py` | **L3 分阶段软引导**：按阶段输出轻量提示卡（`prompts/01~04`），并与 L2 报错码联动输出精准修复指引 |
| `scripts/sch_pipeline.py` | **端到端总控入口**：一键串联 `脉冲 1 → L2 离线正向硬拦截(+L3指引) → 脉冲 2 写入原生保存 → 反向网表对账 + 原生 DRC → 后置截图`（默认保留可见窗口） |
| `scripts/sch_smoke_test.py` | L1 基础连通性冒烟测试脚本 |

## 推荐标准工作流（脉冲式同步）

```bash
# 1. 仅拉真相 + 纯离线 L2 正向预检（毫秒级迭代，零写盘）
python schematic/scripts/sch_pipeline.py --spec board_spec.json --out ./out --lint-only

# 2. 离线 100% 绿灯后，执行完整脉冲 2 写入 + 原生保存 + 反向网表对账 + 官方 DRC + 后置截图
python schematic/scripts/sch_pipeline.py --spec board_spec.json --out ./out --create-project MyBoard --keep-open
```

## 快速调用示例

```python
from pathlib import Path
from eda_client import EdaCliClient
from sch_ops import ensure_schematic_identity, search_device, apply_schematic_ops
from sch_save_verify import save_verify_and_screenshot

client = EdaCliClient()
health = client.health_check()

with client.session(project_path="D:/work/demo.eprj3", headless=False, keep_open=False) as sess:
    sid = sess["sessionId"]
    identity = ensure_schematic_identity(client, sid)
    r_dev = search_device(client, sid, lcsc_id="C25804")[0]
    batch = apply_schematic_ops(client, sid, identity, [
        {"op": "add_component", "ref": "r1", "libraryUuid": r_dev["libraryUuid"], "name": r_dev["name"], "x": 100, "y": 100, "designator": "R1"},
        {"op": "add_wire", "line": [{"pinRef": {"ref": "r1", "pin": "1"}}, {"pinRef": {"ref": "r1", "pin": "1"}, "dx": -60, "dy": 0}], "net": "VCC"},
        {"op": "add_net_flag", "type": "Power", "net": "VCC", "point": {"pinRef": {"ref": "r1", "pin": "1"}, "dx": -60, "dy": 0}},
    ])
    report = save_verify_and_screenshot(
        client=client,
        session_id=sid,
        identity=identity,
        project_path="D:/work/demo.eprj3",
        expected_components=batch["created"]["components"],
        expected_min_wires=1,
        expected_min_net_flags=1,
        screenshot_path="D:/work/demo_post_save.png",
    )
```
