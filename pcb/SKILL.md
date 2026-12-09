---
name: myeda-pcb
description: MyEDA PCB 模块（当前阶段：源头强绑定原生同步 + 物理分区紧凑布局 + 布局 L2 硬门禁与视觉复核；布线功能待布局验证后接入）。
---

# MyEDA PCB 布局模块（L1 + L2 + L3）

本模块专注于 **PCB 物理布局阶段**（布线与铺铜暂缓），直接复用 `schematic/scripts/eda_client.py` 的跨进程并发锁与会话复用机制。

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
5. **双重防重合保障**：
   - 写前：`pcb_lint_layout.py` 基于嘉立创真实 `getPrimitivesBBox()` 拦截封装物理碰撞、装配间隙不足（< 0.35mm）、超板框、撞四角 M3 定位孔（6.4mm 螺丝帽禁布区）。
   - 写后：原生保存 → 嘉立创原生 `pcb_Drc.checkDetailed()`（过滤未布线项，聚焦物理碰撞）→ 高清 2D 布局图视觉复核。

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
   用 `read_file` 查看 `<out_dir>/*_pcb_layout.png` 做最终视觉复核。
