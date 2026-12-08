# 阶段 3：同步与原生保存期（Sync & Save）

> 本阶段目标：**离线 L2 100% 绿灯后再碰 EDA；严格执行半离线原生保存与双屏障落盘核验**。

## 必守执行顺序（禁止跳步）
1. **先跑纯离线 L2 正向预检（零写盘、毫秒级）**：
   ```bash
   python schematic/scripts/sch_pipeline.py --spec <spec.json> --out <out_dir> --truth-cache <truth_cache.json> --lint-only --strict
   ```
   - 只要 `errorCount > 0`，立刻根据结构化报错与附带的 L3 指引修改 `spec.json` 并重跑，**绝不带错写盘**。
2. **确认运行模式为 `HALF_OFFLINE` / `OFFLINE`**：
   - 在线模式（`ONLINE`）下 `waitForPersistReady` 返回 `notApplicable`，存在关会话丢线风险；`sch_pipeline.py` 默认已自动拦截 `ONLINE` 模式。
3. **执行脉冲 2 写入 + 原生保存 + 后置质检**：
   ```bash
   python schematic/scripts/sch_pipeline.py --spec <spec.json> --out <out_dir> --truth-cache <truth_cache.json> --create-project <ProjectName>
   ```
   - 流水线自动固化单向铁律：`脉冲 2 写入（含绿叉 NC 与纯黑方框/红黑文字） → 原生 SCH_Document.save() → 双落盘屏障 + 本地 P1.esch2 实体核验 → 画布防隐形叠层反读 → 反向网表逐脚对账 + 原生原理图 DRC → 保存后高清截图`。
4. **保留可见窗口**：
   - 默认 `keep_open=True`，保存验收完毕后将工程留在可见窗口中方便用户直接缩放审阅（仅批量自动化测试时传 `--close-after`）。
