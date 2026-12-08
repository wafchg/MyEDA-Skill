# 阶段 4：分块视觉复核与精准热修期（Visual Review & Patch）

> 本阶段目标：**按功能方框逐块看高清大图，哪块有问题只热修哪块，严禁整张重画浪费 Token**。

## 标准闭环动作
1. **导出单区块完整高清 PNG（严格在保存之后）**：
   ```bash
   python schematic/scripts/sch_block_inspect.py capture --project <proj.eprj3> --spec <spec.json> --out <blocks_png_dir> --width 1400 --pad 12
   ```
   - 自动复用已打开的工程窗口，不新弹窗；每张图完整包含黑色四周边框、顶部红字注释、右下角黑字模块标题与框内全部电路。
2. **逐块目视 5 项核查清单**：
   - [ ] **文字净空**：器件位号/型号、`NetLabel`、`VCC/GND` 文字、红字注释与右下角标题之间无任何贴边、压线或遮挡；
   - [ ] **节点红点**：所有 T 型交点均为标准红色圆点，无异常灰色悬空点；
   - [ ] **器件与极性**：LED 阴/阳极方向、LDO 输入/输出脚、去耦电容位置与数值清晰正确；
   - [ ] **走线简洁度**：无绕远冗余线、无无故拉长的扇出短线；
   - [ ] **防隐形叠层**：`postSaveConsistency` 确认 `canvasRects`、`canvasTexts` 精确匹配、0 隐形叠字叠框。
3. **单区块精准热修（脉冲 3）**：
   - 若某区块存在瑕疵，仅修改 `spec.json` 中对应区块坐标/连线，执行：
     ```bash
     python schematic/scripts/sch_block_inspect.py patch --project <proj.eprj3> --spec <spec.json> --truth-cache <truth_cache.json> --block <block_id> --out <out_dir>
     ```
   - 仅清空并重绘目标区块、原生保存、全板网表/DRC 复核，并仅重截该区块 PNG 确认！
