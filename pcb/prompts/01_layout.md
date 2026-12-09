# PCB 阶段 1：物理分区与紧凑布局指南（Layout）

> 本阶段目标：**按功能分区紧凑摆放 → 接口靠板边 → 去耦/晶振紧贴芯片 → 0 物理重合 → 自动收敛出最小合适 3mm 圆角板框**（全部坐标单位为 **mm**）。

## `pcb_layout_spec.json` 极简结构
```json
{
  "layers": 2,
  "allowDoubleSided": false,
  "autoMountingHoles": true,
  "boardOutline": { "cornerRadius": 3.0 },
  "placements": [
    { "designator": "J1", "x": 5.0, "y": 25.0, "rotation": 0, "layer": "TOP", "edgeConnector": true },
    { "designator": "U1", "x": 30.0, "y": 25.0, "rotation": 0, "layer": "TOP" }
  ]
}
```
> 若用户未指定板框宽高，**不要写 `width`/`height`**，让引擎自动按你的紧凑布局推导最小 5mm 整规板框；若用户指定了尺寸（如 `60×40mm`），则写入 `"width": 60, "height": 40`。

## 布局必守规范
1. **先定结构件与对外接口**：
   - USB 接口、接线端子、调试排针、按键、指示 LED 优先摆在**板边**且接口朝外（标记 `"edgeConnector": true`），避开四角 M3 定位孔（孔心距板边 4.5mm，周围 3.2mm 半径禁布）。
2. **按功能模块就近紧凑分区**：
   - 电源输入 → 降压/稳压 → 主控 MCU → 传感器/通信接口 按能量与信号流向顺次排布，避免飞线来回跨板交叉。
3. **高频/去耦器件必须紧贴芯片**：
   - 晶振 + 起振电容紧贴 MCU 晶振引脚；每颗去耦电容紧贴对应 IC 电源引脚（物理距离 ≤ 8~10mm）。
4. **单面整齐与安全装配间距**：
   - 全部放 `TOP` 层；同排阻容/排针尽量水平或垂直对齐、旋转方向一致；相邻器件真实外框间距 ≥ 0.5mm（L2 硬底线 0.35mm）。
