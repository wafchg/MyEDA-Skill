"""
MyEDA Schematic L3 - Progressive Stage Guide & Error-to-Hint Mapper (sch_stage_guide.py)
轻量按需阶段软引导器（零第三方依赖）：
1. CLI 按当前阶段只输出对应的一份精简提示卡（30~40行），避免上下文膨胀稀释注意力：
     python sch_stage_guide.py --stage planning|wiring|sync|review
2. 与 L2 硬约束联动：当 sch_lint_forward.py 拦截到错误码时，自动附加对应阶段的一句话修复指引，
   让轻量/低成本模型（DeepSeek / Flash / MiniMax 等）一击修准、少走弯路。
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Dict, List

PROMPTS_DIR = Path(__file__).resolve().parents[1] / "prompts"

STAGE_FILES: Dict[str, str] = {
    "planning": "01_planning.md",
    "wiring": "02_wiring.md",
    "sync": "03_sync_save.md",
    "review": "04_visual_review.md",
}

ERROR_HINTS: Dict[str, Dict[str, str]] = {
    "MISSING_TRUTH": {
        "stage": "planning",
        "hint": "先运行 sch_truth_pull.py（脉冲 1）按 LCSC C 编号拉取真实器件几何至 truth_cache.json，绝不盲猜引脚。",
    },
    "COMPONENT_BODY_OVERLAP": {
        "stage": "planning",
        "hint": "拉开冲突器件坐标，参考 truth_cache.json 中的 bodyBBox 留足 ≥20 单位间距。",
    },
    "COMPONENT_TEXT_OVERLAPS_COMPONENT": {
        "stage": "planning",
        "hint": "器件位号/型号文字压到相邻器件符号！并排竖放阻容/二极管右侧文字宽达 45~65 单位，请将水平间距拉大至 ≥80~100 单位。",
    },
    "COMPONENT_TEXT_OVERLAPS_TEXT": {
        "stage": "planning",
        "hint": "两个器件的位号/型号文字重叠，请拉开它们之间的水平或垂直间距。",
    },
    "UNBALANCED_SINGLE_ELEMENT_BRANCH": {
        "stage": "planning",
        "hint": "单电阻/单电容/单二极管支路偏在一头！请按报错提示将器件平移至上下/左右两节点中点居中。",
    },
    "EXCESSIVE_WIRE_LENGTH": {
        "stage": "wiring",
        "hint": "存在无意义的超长走线或超长引腿（>260 / >160）！请拉近关联器件或将公共电源/地母线向器件收紧。",
    },
    "DETACHED_DECOUPLING_CAP": {
        "stage": "planning",
        "hint": "去耦/滤波电容脱离了芯片电源引脚！严禁另起一排“独立电容岛”，必须直接通过导线挂在该芯片电源引脚节点上，且距芯片外框 ≤ 140 单位。",
    },
    "BLOCK_CONTENT_OFF_CENTER": {
        "stage": "planning",
        "hint": "模块内部电路偏在一侧未居中！请按报错给出的 5 栅格平移量 (dx, dy) 将该框内全部器件、导线、网符和网标整体平移至有效内部中心。",
    },
    "OVERSIZED_SHEET_FOR_LAYOUT": {
        "stage": "planning",
        "hint": "当前图纸偏大、留白过多！请先按紧凑原则排好模块，收缩至更小的标准纸张（如 A3），再微调方框满铺。",
    },
    "UNALIGNED_PIN_FANOUT": {
        "stage": "wiring",
        "hint": "同一器件同侧的扇出短线长短不一！请按报错提示将该侧全部扇出末端和 NetLabel 对齐到同一 x（或 y）基准线。",
    },
    "BLOCK_INTERNAL_NOTES_DISALLOWED": {
        "stage": "planning",
        "hint": "模块方框内部只保留右下角黑字模块名！请删除 block.notes，把各模块注意点统一写进顶层 spec.sheetNotes（自动排在左下角空白区）。",
    },
    "SHEET_NOTE_OUT_OF_AREA": {
        "stage": "planning",
        "hint": "spec.sheetNotes 超出左下角空白区或撞到标题栏/上方方框，请缩短/精简说明文字并保持左下角留空。",
    },
    "BLOCK_OUT_OF_SHEET": {
        "stage": "planning",
        "hint": "方框超出当前所选图纸（A4/A3/A2/A1）内框，请收缩至报告中 innerBBox 范围内，或在未锁定纸张时升级至更大标准纸张。",
    },
    "BLOCK_OVERLAPS_TITLE_BLOCK": {
        "stage": "planning",
        "hint": "避开当前图纸右下角标题栏禁区（详见报告中 sheet.titleBlockBBox）。",
    },
    "BLOCK_GUTTER_TOO_WIDE": {
        "stage": "planning",
        "hint": "将相邻功能方框间隙收紧至 8~12 单位（80~120mil），版面更紧凑规整。",
    },
    "COMPONENT_OUTSIDE_BLOCK": {
        "stage": "planning",
        "hint": "将越界器件移回所属方框内安全区（距四边框 ≥10 单位）。",
    },
    "COMPONENT_TEXT_OUTSIDE_BLOCK": {
        "stage": "planning",
        "hint": "器件位号/型号文字快贴到方框边线，将该器件向框内微移 10~20 单位留足呼吸空间。",
    },
    "NON_ORTHOGONAL_WIRE": {
        "stage": "wiring",
        "hint": "将斜线拆为水平+垂直正交折线（L 型或 Z 型）。",
    },
    "WIRE_COLLINEAR_OVERLAP": {
        "stage": "wiring",
        "hint": "错开共线重叠的两条导线，或在交点处合并为同一连通网络。",
    },
    "WIRE_CROSSES_COMPONENT_BODY": {
        "stage": "wiring",
        "hint": "绕开器件本体包围盒外部走线，禁止绿线穿过芯片/阻容身体内部。",
    },
    "REDUNDANT_NET_TEXT_ON_WIRE": {
        "stage": "wiring",
        "hint": "去掉导线上的 net 字段！只要该连通岛已接电源/地符号或网标，导线本身不要再传 net。",
    },
    "NETLABEL_OVERLAPS_COMPONENT": {
        "stage": "wiring",
        "hint": "将 NetLabel 锚点移至远离器件引脚编号区的短线空白段（距器件 fullBBox 留足文字宽度）。",
    },
    "NETLABEL_OVERLAPS_WIRE": {
        "stage": "wiring",
        "hint": "将 NetLabel 移离交叉竖线或相邻线，确保文字区（y+1.5 ~ y+8.5）净空。",
    },
    "WIRE_OVERLAPS_COMPONENT_TEXT": {
        "stage": "wiring",
        "hint": "绕开器件顶部 Designator 或底部型号文字区（例如开关桥接线抬高至位号上方）。",
    },
    "NETFLAG_OVERLAPS_TEXT_OR_CIRCUIT": {
        "stage": "wiring",
        "hint": "将电源/地符号移至净空处（Power 上方留 22 单位、Ground 下方留 24 单位），避开网标与导线。",
    },
    "NETFLAG_ORIENTATION_INVALID": {
        "stage": "wiring",
        "hint": "正电源符号禁止倒立（rotation!=180），地符号一律朝下（rotation=0）。",
    },
    "UNCONNECTED_PIN_WITHOUT_NC": {
        "stage": "wiring",
        "hint": "给该引脚连线，若确实不用则显式加入 spec.noConnect（如 [\"U2.3\"]）自动打绿叉。",
    },
    "SINGLE_ENDED_NET": {
        "stage": "wiring",
        "hint": "检查网标拼写是否一致（如 UART_TX vs UART_TXD）；若确为单端外引信号请列入 spec.externalNets。",
    },
    "POWER_RAIL_SHORT": {
        "stage": "wiring",
        "hint": "严重电气短路！排查该物理连通岛上误连在一起的不同电源/地网络并断开。",
    },
    "OFF_GRID_COORDINATE": {
        "stage": "wiring",
        "hint": "将所有坐标对齐至 5 单位（50mil）标准栅格整数倍。",
    },
    "FANOUT_STUB_TOO_LONG": {
        "stage": "wiring",
        "hint": "缩短单引脚 NetLabel 扇出短线至 40~90 单位，保持紧凑美观。",
    },
    "FOUR_WAY_JUNCTION": {
        "stage": "wiring",
        "hint": "将 4 线十字交点错开 10~20 单位拆成两个清晰 T 型节点。",
    },
}


def load_stage_prompt(stage: str) -> str:
    key = stage.strip().lower()
    if key not in STAGE_FILES:
        raise ValueError(f"Unknown stage '{stage}'. Choose from: {list(STAGE_FILES.keys())}")
    path = PROMPTS_DIR / STAGE_FILES[key]
    return path.read_text(encoding="utf-8")


def get_hints_for_lint(lint_result: Dict[str, Any]) -> List[Dict[str, str]]:
    """Return deduplicated L3 soft-guidance hints matching the error/warning codes found by L2 lint."""
    seen_codes: set[str] = set()
    hints: List[Dict[str, str]] = []
    for item in (lint_result.get("errors") or []) + (lint_result.get("warnings") or []):
        code = str(item.get("code") or "")
        if code and code not in seen_codes and code in ERROR_HINTS:
            seen_codes.add(code)
            info = ERROR_HINTS[code]
            hints.append({
                "code": code,
                "stage": info["stage"],
                "promptFile": f"schematic/prompts/{STAGE_FILES[info['stage']]}",
                "hint": info["hint"],
            })
    return hints


def main() -> int:
    parser = argparse.ArgumentParser(description="MyEDA L3 Progressive Stage Soft-Guidance Reader")
    parser.add_argument("--stage", choices=list(STAGE_FILES.keys()), required=True, help="Target workflow stage")
    parser.add_argument("--json", action="store_true", help="Output as JSON")
    args = parser.parse_args()

    text = load_stage_prompt(args.stage)
    if args.json:
        print(json.dumps({"stage": args.stage, "file": STAGE_FILES[args.stage], "content": text}, ensure_ascii=False, indent=2))
    else:
        print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
