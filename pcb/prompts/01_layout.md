# PCB 阶段 1：物理分区与紧凑布局指南（Layout）

> 本阶段目标：**按功能分区紧凑摆放 → 接口靠板边 → 去耦/晶振紧贴芯片 → 0 物理重合 → 自动收敛出最小合适 3mm 圆角板框**（全部坐标单位为 **mm**）。

## `pcb_layout_spec.json` 极简结构
```json
{
  "layers": 2,
  "allowDoubleSided": false,
  "autoMountingHoles": true,
  "boardOutline": { "cornerRadius": 3.0 },
  "mechanicalKeepouts": [
    {
      "owner": "J_OLED",
      "mountStyle": "over_board",
      "bbox": { "minX": 10.0, "minY": 10.0, "maxX": 37.0, "maxY": 37.0 },
      "maxAllowedHeightMm": 2.0
    }
  ],
  "placements": [
    { "designator": "USB1", "x": 4.0, "y": 25.0, "rotation": 270, "layer": "TOP", "edgeConnector": true, "facing": "left", "group": "power" },
    { "designator": "U2", "x": 30.0, "y": 20.0, "rotation": 0, "layer": "TOP", "group": "mcu" }
  ]
}
```
> 若用户未指定板框宽高，**不要写 `width`/`height`**，让引擎自动按你的紧凑布局推导最小 5mm 整规板框；若用户指定了尺寸（如 `60×40mm`），则写入 `"width": 60, "height": 40`。若无直插屏幕/子板等立体覆盖件，`mechanicalKeepouts` 可省略。

## 布局必守硬规范（L2 全部硬拦截）
1. **R1 排针/排母与非复位按键靠板边（`EDGE_PLACEMENT_VIOLATION`）**：
   - 主排针/排母（≥6P）外框距最近板边 ≤ `3.5mm` 且长边平行于该板边（≤4P 内部调试排针可标 `"internalHeader": true` 放宽）；
   - 拨动开关距板边 ≤ `2.5mm`，用户按键距板边 ≤ `4.5mm`（连到 `RST/NRST` 的复位按键自动豁免，可放 MCU 附近）。
2. **R2 物理接口必须插口朝外并允许合理探出板边（`CONNECTOR_FACING_INWARD`）**：
   - Type-C、Micro-USB、接线端子等必须紧贴板边且**插口朝外、信号焊盘朝板内**，并标注 `"edgeConnector": true, "facing": "left|right|top|bottom"`；
   - **外壳前缘允许探出板边 `0.5~1.5mm`（上限 `2.0mm`）方便插线**，同时保证所有铜皮焊盘严格在板内距板边 ≥ `0.35mm`。
3. **R3 晶振电路紧贴 MCU 晶振管脚（`CRYSTAL_TOO_FAR_FROM_MCU`）**：
   - 晶振焊盘距 MCU `XTAL/OSC` 焊盘 ≤ `10.5mm`，起振电容紧贴晶振 ≤ `5.0mm`。
4. **R4/R8 模块化分区、先大后小与紧凑不虚胖（`MODULE_LAYOUT_VIOLATION` / `FILTER_CAP_ORDER_REVERSED` / `BOARD_LAYOUT_TOO_SPARSE`）**：
   - 给器件标注 `group`（`power` / `mcu` / `comm` / `io`）；**电源模块集中在板子一侧**（滤波电容距稳压芯片 ≤ `4.5mm`），方便走粗线与铺铜；
   - **并联滤波电容“先大后小”**：同一芯片电源脚的大容（如 `10uF`）放外侧迎流、小容（如 `100nF`）放内侧最贴芯片电源焊盘（`d_small <= d_big + 0.5mm`）；
   - 自动板框时单面封装利用率须 **≥ 30%**（建议 **40%~55%**），严禁拉散留大片黑边。
5. **R5 立体装配干涉防碰撞（`MECHANICAL_INTERFERENCE`）**：
   - 遇到直插屏幕、无线子板或散热片，先确认装配方式（`over_board` 覆盖板面 / `overhang_out` 朝外伸出 / `flush_embedded` 贴板嵌入），并在 `mechanicalKeepouts` 声明投影区与净空高度，杜绝压死下方按键、排针或高电容。
6. **R6/R7 工业级对称与成组美学（`ASYMMETRIC_MAIN_HEADERS` / `SCATTERED_USER_KEYS`）**：
   - **对边双排主排针居中对称**：如上下两条 16P 主排针须主轴严格对齐（≤0.6mm）并居中于板子对称轴（偏差 ≤12%）；
   - **用户按键成组并排**：≥2 个非复位用户按键必须并排紧邻摆放（中心距 ≤12mm、横/纵对齐、同向旋转），严禁分散扔在不同角落；
   - **调试/串口排针方向统一不突兀**：优先靠板边且与所在边/同侧排针方向一致，绝不横插在芯片与排针腹地里。
