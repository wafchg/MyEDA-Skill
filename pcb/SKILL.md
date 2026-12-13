---
name: myeda-pcb
description: MyEDA PCB 模块（源头强绑定原生同步 + 物理分区紧凑布局 + 布局 L2 硬门禁 + 45° 双层布线/GND 铺铜/补孔 + 零重叠丝印整理 + 原生 DRC 与视觉复核）。
---

# MyEDA PCB 模块（L1 + L2 + L3）

本模块覆盖 **PCB 布局、布线/铺铜与丝印整理全流程**，直接复用 `schematic/scripts/eda_client.py` 的跨进程并发锁与会话复用机制。

## 核心铁律（必须严格遵守）

1. **源头强绑定（红线）**：
   - PCB 必须由已保存的原理图通过官方原生 `pcb_Document.importChanges()` 转入。
   - **严禁**私自添加原理图里不存在的器件或手造假封装；L2 门禁强校验 `布局器件集合 == 原理图转入的真实 PCB 器件集合`。
2. **层数原则（够用优先）**：
   - 用户指定层数（2/4/6 层）时强制锁定；未指定时默认 **2 层板**，两层能实现绝不上四层。
3. **单面贴片铁律**：
   - 除非用户显式要求双面摆放（`allowDoubleSided: true`），所有器件一律摆在 **顶层（TopLayer）**。
4. **先紧凑布局 → 再自适应板框（3mm 圆角 + 四角 M3 定位孔）**：
   - 用户指定板框尺寸时强制锁定；未指定时先按功能模块紧凑摆好器件，脚本自动推导最小 5mm 对齐的 **3mm 圆角矩形板框**。
   - 若原理图未画定位孔器件（如 `H1~H4`），脚本默认自动在四角生成 **4 个原生 M3 非金属化机械孔（NPTH 3.2mm）**，不污染 BOM、重跑 `importChanges` 不报错；若原理图已画定位孔器件，则直接摆放它们、不重复打孔。
5. **双重防重合与五大工程布局硬约束（L2 全部 ERROR 阻断）**：
   - **写前（`pcb_lint_layout.py`）**：
     - 物理碰撞与空间：真实 `getPrimitivesBBox()` 防重叠与装配间隙 ≥ 0.35mm、超板框、撞四角 M3 定位孔（6.4mm 禁布区）、防虚胖（自动板框利用率 ≥ 30%）；
     - **R1 接口与人机靠边（`EDGE_PLACEMENT_VIOLATION`）**：主排针/排母（≥6P）须靠板边且平行于板边；非复位按键/拨动开关须靠板边（复位键自动豁免）；
     - **R2 接口插口朝外（`CONNECTOR_FACING_INWARD`）**：Type-C/端子等基于信号焊盘质心与 `facing` 双重校验，严禁插口朝里装反；
     - **R3 晶振紧贴 MCU（`CRYSTAL_TOO_FAR_FROM_MCU`）**：晶振焊盘距 MCU `XTAL` 焊盘 ≤ 10.5mm，起振电容距晶振 ≤ 5mm；
     - **R4 模块化分区（`MODULE_LAYOUT_VIOLATION`）**：电源模块（`group: "power"`）集中于板子一侧，滤波电容紧贴稳压芯片 ≤ 4.5mm；
     - **R5 2.5D 立体干涉（`MECHANICAL_INTERFERENCE`）**：直插屏幕/子板通过 `mechanicalKeepouts` 声明覆盖方式（`over_board` / `overhang_out` / `flush_embedded`）与净空高度，拦住压死下方高器件；
     - **R6/R7/R8 美学与先大后小（`ASYMMETRIC_MAIN_HEADERS` / `SCATTERED_USER_KEYS` / `FILTER_CAP_ORDER_REVERSED`）**：对边主排针居中对称、非复位用户按键成组并排、并联滤波电容严格“大容在外、小容最贴芯片引脚”。
   - **写后**：原生保存 → 嘉立创原生 `pcb_Drc.checkDetailed()`（过滤未布线项，聚焦物理碰撞）→ 高清 2D 布局图视觉复核。

## 标准执行步骤（两步闭环）

1. **脉冲 1（原生转 PCB + 拉真实封装外框与飞线）**：
   ```bash
   python pcb/scripts/pcb_pipeline.py sync --project <xxx.eprj3> --out <out_dir>
   ```
   读 `<out_dir>/pcb_truth.json` 拿到每个器件的真实物理尺寸（`width × height` mm）与焊盘网络。
2. **按需读布局提示卡** [prompts/01_layout.md](prompts/01_layout.md)，编写纯数据文件 `pcb_layout_spec.json`（单位一律 **mm**）。
3. **离线 L2 布局门禁迭代（毫秒级，0 error 放行）**：
   ```bash
   python pcb/scripts/pcb_pipeline.py layout --project <xxx.eprj3> --spec pcb_layout_spec.json --out <out_dir> --lint-only
   ```
4. **脉冲 2（落盘布局 + 原生保存 + 布局 DRC + 高清截图）**：
   ```bash
   python pcb/scripts/pcb_pipeline.py layout --project <xxx.eprj3> --spec pcb_layout_spec.json --out <out_dir>
   ```
   用 `read_file` 查看 `<out_dir>/*_pcb_layout.png` 做布局视觉复核。
5. **Step 2~5（自研 45° 双层布线 + 共线电源母线 + 顶/底层 GND 铺铜 + 残余 GND 补孔 + 缝合过孔 + 终审 DRC）**：
   ```bash
   python pcb/scripts/pcb_pipeline.py route --project <xxx.eprj3> --out <out_dir> [--route-spec pcb_route_spec.json]
   ```
   用 `read_file` 查看 `<out_dir>/*_pcb_routed.png` 与 `pcb_route_report.json` 复核最终走线、铺铜与 DRC 结果。
6. **Step 6（零重叠丝印位号整理，绝不移动封装位置）**：
   ```bash
   python pcb/scripts/pcb_pipeline.py silkscreen --project <xxx.eprj3> --out <out_dir>
   ```
   用 `read_file` 查看 `<out_dir>/*_pcb_silkscreen.png` 与 `pcb_silkscreen_report.json` 复核位号对齐与归属。
