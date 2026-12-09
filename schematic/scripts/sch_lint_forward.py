"""
MyEDA Schematic L2 - Offline Forward Linter (sch_lint_forward.py)
L2 正向预检（纯 Python 毫秒级离线硬拦截，不碰渲染/不写盘）：
结合 schematic_spec.json 与 truth_cache.json（脉冲 1 拉取的真实包围盒与引脚坐标），
在写入嘉立创EDA 之前完成数学级硬拦截：

ERROR（硬阻断，只要 >0 即禁止写盘）：
  - MISSING_TRUTH            器件未在 truth_cache.json 中命中真实库几何
  - DUPLICATE_DESIGNATOR     位号重复
  - INVALID_PIN_REF          导线/网符/网标引用了不存在的器件或引脚
  - NON_ORTHOGONAL_WIRE      斜线（非水平/非垂直导线）
  - ZERO_LENGTH_WIRE         零长度退化导线
  - COMPONENT_BODY_OVERLAP   两器件本体包围盒（bodyBBox）重合碰撞
  - WIRE_COLLINEAR_OVERLAP   两条导线共线重叠（隐蔽短接/幽灵连线风险）
  - WIRE_HITS_FOREIGN_PIN    导线穿过或踩中非目标网络/非端点器件引脚热点
  - REDUNDANT_NET_TEXT_ON_WIRE 同一物理连通导线团上，导线自带 net 与电源/地符号、网标或其它导线 net 重复（会导致嘉立创渲染多个重叠网络文字）
  - DUPLICATE_NET_LABEL_ON_SAME_ISLAND 同一物理连通导线团上存在重复的同名网标或“电源/地符号 + 同名网标”双标
  - BLOCK_OUT_OF_SHEET       功能方框超出默认 A4 内图框边界
  - BLOCK_OVERLAPS_TITLE_BLOCK 功能方框与右下角标题栏重叠
  - BLOCK_OVERLAP            任意两个功能方框互相重叠
  - COMPONENT_OUTSIDE_BLOCK  器件超出其所属功能方框内安全区或压住方框边线
  - COMPONENT_TEXT_OUTSIDE_BLOCK 器件位号/型号文字盒贴近或压住所属功能方框边线
  - WIRE_HITS_BLOCK_BORDER   导线压住或穿过功能方框边线
  - CIRCUIT_OVERLAPS_BLOCK_TEXT 器件、导线、网符/网标侵入方框右下角标题文字或红字注释包围盒
  - DUPLICATE_BLOCK_OR_TEXT  写前拦截同坐标/重叠的重复方框或重复文本
  - NETLABEL_OVERLAPS_COMPONENT 网络标签文字碰撞盒侵入器件本体或引脚编号区（fullBBox）
  - NETLABEL_OVERLAPS_WIRE   网络标签文字碰撞盒压到非宿主导线（如竖线或上方平行线）
  - NETLABEL_OVERLAPS_TEXT   两个网络标签文字碰撞盒互相重叠
  - WIRE_OVERLAPS_COMPONENT_TEXT 导线穿过器件位号（Designator）或型号/值文字碰撞区
  - NETFLAG_OVERLAPS_TEXT_OR_CIRCUIT 电源/地符号图形或其文字碰撞盒与网标、器件、导线或其它电源/地符号重叠
  - UNCONNECTED_PIN_WITHOUT_NC 器件存在未连接引脚且未在 noConnect 中显式标记绿叉（×）
  - NETFLAG_ORIENTATION_INVALID 电源符号倒立朝下（rotation=180）或地符号未朝下（rotation!=0）
  - POWER_RAIL_SHORT         同一物理连通导线岛连接了多个不同电源/地网络（如 VCC 短 GND 或 5V 短 3.3V）
  - WIRE_CROSSES_COMPONENT_BODY 导线直接穿过器件本体内部（bodyBBox）
  - OFF_GRID_COORDINATE      坐标未对齐标准 5 单位（50mil）栅格
  - SINGLE_ENDED_NET         非电源单端网络未在 externalNets 中声明（高概率拼写错误/悬空断路）
  - COMPONENT_TEXT_OVERLAPS_COMPONENT 器件位号/型号文字压到其它器件符号/引脚
  - COMPONENT_TEXT_OVERLAPS_TEXT 两个器件位号/型号文字互相重叠
  - UNBALANCED_SINGLE_ELEMENT_BRANCH 单电阻/单电容/单二极管直连支路偏在一头未居中
  - EXCESSIVE_WIRE_LENGTH    非主母线单段导线或单器件引腿过长
  - DETACHED_DECOUPLING_CAP  多引脚芯片模块的去耦/滤波电容脱离芯片电源引脚节点（独立电容岛或距芯片 > 140）
  - BLOCK_CONTENT_OFF_CENTER 模块内电路整体在有效方框内部偏移过大（留白 ≥ 80 且偏移 > 16%），未居中对齐

WARNING（提示；传 --strict 时升级为阻断）：
  - TIGHT_COMPONENT_CLEARANCE 器件本体间距小于最小安全裕量
  - TITLE_BLOCK_PROXIMITY    未分块时器件落入默认 A4 图框标题栏区域附近
  - FRAGMENTED_GROUND_FLAGS  同一局部模块内存在多个邻近的分散地符号，建议共用地线汇流减少地符号数量
  - BLOCK_SPACE_UNDERUTILIZED 定义了功能方框但总铺框面积占扣除标题栏可用面积比例偏低
  - BLOCK_GUTTER_TOO_WIDE    相邻功能方框之间的间隙过大（建议 6~12 单位，更紧凑规整）
  - FANOUT_STUB_TOO_LONG     单引脚扇出短线过长（>120 单位），建议保持紧凑短线 + 普通 NetLabel 扇出
  - FOUR_WAY_JUNCTION        4 条及以上导线汇于同一十字红点，建议错开为两个 T 型节点
  - MISSING_FOOTPRINT        器件缺少绑定的 PCB 封装信息
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from sch_sheets import (
    SHEET_ORDER,
    SHEET_PROFILES,
    resolve_sheet_for_spec,
    resolve_sheet_notes,
    sheet_usable_area,
    smallest_sheet_for_extent,
)
from sch_truth_pull import _part_cache_key

EPS = 1e-6

# Default JLCEDA Pro A4 Drawing-Symbol_A4 inner usable bounds & lower-right title block (10mil units)
A4_INNER_BBOX = SHEET_PROFILES["A4"]["innerBBox"]
A4_TITLE_BLOCK_BBOX = SHEET_PROFILES["A4"]["titleBlockBBox"]


def estimate_text_bbox(
    text: str,
    x: float,
    y: float,
    font_size: float = 12.0,
    align_mode: int = 1,
) -> Dict[str, float]:
    """
    Conservative axis-aligned bounding box for schematic text (10mil units).
    CJK characters count as ~1.1 * font_size wide; ASCII as ~0.65 * font_size.
    align_mode follows ESCH_PrimitiveTextAlignMode:
      1=LEFT_TOP, 2=LEFT_MIDDLE, 3=LEFT_BOTTOM,
      4=CENTER_TOP, 5=CENTER, 6=CENTER_BOTTOM,
      7=RIGHT_TOP, 8=RIGHT_MIDDLE, 9=RIGHT_BOTTOM
    """
    lines = str(text or "").splitlines() or [""]
    max_w = 0.0
    for ln in lines:
        w = 0.0
        for ch in ln:
            w += font_size * (1.15 if ord(ch) > 127 else 0.68)
        max_w = max(max_w, w)
    width = max(max_w, font_size)
    height = max(font_size * 1.25 * len(lines), font_size * 1.2)

    # Horizontal alignment
    if align_mode in (7, 8, 9):  # RIGHT_*
        min_x, max_x = x - width, x
    elif align_mode in (4, 5, 6):  # CENTER_*
        min_x, max_x = x - width / 2.0, x + width / 2.0
    else:  # LEFT_*
        min_x, max_x = x, x + width

    # Vertical alignment (Y-up)
    if align_mode in (1, 4, 7):  # *_TOP
        min_y, max_y = y - height, y
    elif align_mode in (2, 5, 8):  # *_MIDDLE
        min_y, max_y = y - height / 2.0, y + height / 2.0
    else:  # *_BOTTOM (3, 6, 9)
        min_y, max_y = y, y + height

    return {
        "minX": round(min_x, 2),
        "minY": round(min_y, 2),
        "maxX": round(max_x, 2),
        "maxY": round(max_y, 2),
    }


def _segment_intersects_bbox(
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    box: Dict[str, float],
) -> bool:
    """True if an orthogonal segment intersects or lies inside box."""
    smin_x, smax_x = min(x1, x2), max(x1, x2)
    smin_y, smax_y = min(y1, y2), max(y1, y2)
    return (
        smax_x >= box["minX"] - EPS
        and smin_x <= box["maxX"] + EPS
        and smax_y >= box["minY"] - EPS
        and smin_y <= box["maxY"] + EPS
    )


def _is_on_grid(val: float, grid_step: float = 5.0) -> bool:
    rem = abs(val % grid_step)
    return rem < 1e-4 or abs(rem - grid_step) < 1e-4


def _segment_crosses_body_interior(
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    box: Dict[str, float],
    inset: float = 1.5,
) -> bool:
    """True if an orthogonal segment cuts strictly through the interior of a component bodyBBox."""
    ix1, ix2 = box["minX"] + inset, box["maxX"] - inset
    iy1, iy2 = box["minY"] + inset, box["maxY"] - inset
    if ix1 >= ix2 or iy1 >= iy2:
        return False
    smin_x, smax_x = min(x1, x2), max(x1, x2)
    smin_y, smax_y = min(y1, y2), max(y1, y2)
    if abs(y1 - y2) < EPS:  # Horizontal segment
        return iy1 < y1 < iy2 and smax_x > ix1 and smin_x < ix2
    if abs(x1 - x2) < EPS:  # Vertical segment
        return ix1 < x1 < ix2 and smax_y > iy1 and smin_y < iy2
    return False


def _segment_hits_box_border(
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    box: Dict[str, float],
    margin: float = 5.0,
) -> bool:
    """True if an orthogonal segment touches/crosses the 4 border edges (within margin) of a block."""
    # Check if segment stays strictly inside inner box [minX+margin, maxX-margin] x [minY+margin, maxY-margin]
    # or strictly outside outer box [minX-margin, maxX+margin] x [minY-margin, maxY+margin]
    smin_x, smax_x = min(x1, x2), max(x1, x2)
    smin_y, smax_y = min(y1, y2), max(y1, y2)
    strictly_inside = (
        smin_x >= box["minX"] + margin - EPS
        and smax_x <= box["maxX"] - margin + EPS
        and smin_y >= box["minY"] + margin - EPS
        and smax_y <= box["maxY"] - margin + EPS
    )
    strictly_outside = (
        smax_x <= box["minX"] - margin + EPS
        or smin_x >= box["maxX"] + margin - EPS
        or smax_y <= box["minY"] - margin + EPS
        or smin_y >= box["maxY"] + margin - EPS
    )
    return not (strictly_inside or strictly_outside)


def _transform_point(
    lx: float,
    ly: float,
    tx: float,
    ty: float,
    rotation_deg: float = 0.0,
    mirror: bool = False,
) -> Tuple[float, float]:
    """
    Transform a local symbol coordinate (lx, ly) into schematic world coordinates.
    EasyEDA schematic coordinates: Y-up, counter-clockwise rotation (degrees), horizontal mirror (x -> -x).
    """
    x = -lx if mirror else lx
    y = ly
    rad = math.radians(rotation_deg % 360)
    c = round(math.cos(rad), 12)
    s = round(math.sin(rad), 12)
    rx = x * c - y * s
    ry = x * s + y * c
    return (round(rx + tx, 4), round(ry + ty, 4))


def _transform_bbox(
    bbox: Dict[str, Any],
    tx: float,
    ty: float,
    rotation_deg: float = 0.0,
    mirror: bool = False,
) -> Dict[str, float]:
    corners = [
        (float(bbox["minX"]), float(bbox["minY"])),
        (float(bbox["minX"]), float(bbox["maxY"])),
        (float(bbox["maxX"]), float(bbox["minY"])),
        (float(bbox["maxX"]), float(bbox["maxY"])),
    ]
    pts = [_transform_point(cx, cy, tx, ty, rotation_deg, mirror) for cx, cy in corners]
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return {"minX": min(xs), "minY": min(ys), "maxX": max(xs), "maxY": max(ys)}


def _bbox_overlap(a: Dict[str, float], b: Dict[str, float]) -> bool:
    """True if two axis-aligned boxes have positive-area overlap."""
    return (
        a["minX"] < b["maxX"] - EPS
        and a["maxX"] > b["minX"] + EPS
        and a["minY"] < b["maxY"] - EPS
        and a["maxY"] > b["minY"] + EPS
    )


def _bbox_distance(a: Dict[str, float], b: Dict[str, float]) -> float:
    dx = max(0.0, max(a["minX"] - b["maxX"], b["minX"] - a["maxX"]))
    dy = max(0.0, max(a["minY"] - b["maxY"], b["minY"] - a["maxY"]))
    return math.hypot(dx, dy)


def _point_on_ortho_segment(
    px: float,
    py: float,
    x1: float,
    y1: float,
    x2: float,
    y2: float,
) -> Tuple[bool, bool]:
    """
    Return (on_segment, is_endpoint) for an orthogonal segment (x1,y1)-(x2,y2).
    """
    is_end = (abs(px - x1) < EPS and abs(py - y1) < EPS) or (abs(px - x2) < EPS and abs(py - y2) < EPS)
    if abs(y1 - y2) < EPS:
        lo, hi = min(x1, x2), max(x1, x2)
        if abs(py - y1) < EPS and lo - EPS <= px <= hi + EPS:
            return (True, is_end)
    elif abs(x1 - x2) < EPS:
        lo, hi = min(y1, y2), max(y1, y2)
        if abs(px - x1) < EPS and lo - EPS <= py <= hi + EPS:
            return (True, is_end)
    return (False, False)


def _segments_collinear_overlap(
    s1: Tuple[float, float, float, float],
    s2: Tuple[float, float, float, float],
) -> bool:
    """True if two orthogonal segments are collinear and share positive length overlap."""
    x1, y1, x2, y2 = s1
    x3, y3, x4, y4 = s2
    h1 = abs(y1 - y2) < EPS
    h2 = abs(y3 - y4) < EPS
    v1 = abs(x1 - x2) < EPS
    v2 = abs(x3 - x4) < EPS
    if h1 and h2 and abs(y1 - y3) < EPS:
        a1, a2 = min(x1, x2), max(x1, x2)
        b1, b2 = min(x3, x4), max(x3, x4)
        return min(a2, b2) - max(a1, b1) > EPS
    if v1 and v2 and abs(x1 - x3) < EPS:
        a1, a2 = min(y1, y2), max(y1, y2)
        b1, b2 = min(y3, y4), max(y3, y4)
        return min(a2, b2) - max(a1, b1) > EPS
    return False


def lint_schematic_spec(
    spec: Dict[str, Any],
    truth_cache: Dict[str, Any],
    min_clearance: float = 20.0,
    strict: bool = False,
    sheet: Optional[str] = None,
) -> Dict[str, Any]:
    errors: List[Dict[str, Any]] = []
    warnings: List[Dict[str, Any]] = []

    sheet_info = resolve_sheet_for_spec(spec, truth_cache=truth_cache, sheet_override=sheet)
    sheet_size = sheet_info["size"]
    sheet_profile = sheet_info["profile"]
    sheet_inner_bbox = sheet_profile["innerBBox"]
    sheet_title_block_bbox = sheet_profile["titleBlockBBox"]

    truth_parts: Dict[str, Any] = truth_cache.get("parts") or {}
    resolved_comps: Dict[str, Dict[str, Any]] = {}
    designators_seen: Dict[str, str] = {}

    # 1. Resolve components & transform real bodyBBox / pins
    for idx, comp in enumerate(spec.get("components") or []):
        ref = str(comp.get("ref") or comp.get("designator") or f"comp_{idx}")
        des = str(comp.get("designator") or "")
        if des:
            if des in designators_seen:
                errors.append({
                    "code": "DUPLICATE_DESIGNATOR",
                    "message": f"Duplicate designator '{des}' on refs '{designators_seen[des]}' and '{ref}'",
                    "refs": [designators_seen[des], ref],
                })
            else:
                designators_seen[des] = ref

        pkey = _part_cache_key(comp)
        t_entry = truth_parts.get(pkey)
        if not t_entry or not t_entry.get("device"):
            errors.append({
                "code": "MISSING_TRUTH",
                "message": f"Component '{ref}' ({pkey}) not found in truth_cache.json; run Pulse 1 first.",
                "ref": ref,
                "partKey": pkey,
            })
            continue

        x = float(comp["x"])
        y = float(comp["y"])
        if not (_is_on_grid(x) and _is_on_grid(y)):
            errors.append({
                "code": "OFF_GRID_COORDINATE",
                "message": f"Component '{ref}' ({des}) anchor ({x},{y}) is off the 5-unit grid.",
                "ref": ref,
            })
        if (
            "footprintUuid" in t_entry["device"]
            and not t_entry["device"].get("footprintUuid")
            and not t_entry["device"].get("supplierId")
        ):
            warnings.append({
                "code": "MISSING_FOOTPRINT",
                "message": f"Component '{ref}' ({des}, {pkey}) has no bound PCB footprint.",
                "ref": ref,
            })
        rot = float(comp.get("rotation", 0))
        mir = bool(comp.get("mirror", False))
        geom = t_entry.get("geometry") or {}

        body_bbox = None
        if geom.get("bodyBBox"):
            body_bbox = _transform_bbox(geom["bodyBBox"], x, y, rot, mir)
        elif geom.get("fullBBox"):
            body_bbox = _transform_bbox(geom["fullBBox"], x, y, rot, mir)

        full_bbox = None
        if geom.get("fullBBox"):
            full_bbox = _transform_bbox(geom["fullBBox"], x, y, rot, mir)
        else:
            full_bbox = body_bbox

        # Derive realistic collision boxes for component Designator & Name/Value text
        comp_text_boxes: List[Dict[str, Any]] = []
        if body_bbox:
            def _text_width(s: str, char_w: float = 5.8, cjk_w: float = 10.5) -> float:
                total = 0.0
                for ch in s:
                    total += cjk_w if ord(ch) > 127 else char_w
                return max(16.0, total)

            des_str = des or ref
            des_w = _text_width(des_str, char_w=6.2, cjk_w=10.5)
            val_str = str(comp.get("value") or t_entry["device"].get("name") or "").strip()
            val_disp = val_str[:20]
            val_w = max(24.0, _text_width(val_disp, char_w=5.8, cjk_w=10.5))

            rot_norm = int(round(rot)) % 360
            body_w = body_bbox["maxX"] - body_bbox["minX"]
            body_h = body_bbox["maxY"] - body_bbox["minY"]
            is_vertical_2pin = (
                len(geom.get("pins") or []) <= 2
                and (rot_norm in (90, 270) or (body_w <= 26.0 and body_h >= body_w * 1.15))
            )
            if is_vertical_2pin:
                # Vertical passive/diode/cap: both Designator and Value render on the right side in JLCEDA
                right_w = max(des_w, val_w)
                comp_text_boxes.append({
                    "kind": "designator_value_right",
                    "label": f"{des_str} {val_disp}".strip(),
                    "bbox": {
                        "minX": round(body_bbox["maxX"] + 2.0, 2),
                        "maxX": round(body_bbox["maxX"] + 2.0 + right_w, 2),
                        "minY": round(body_bbox["minY"] - 4.0, 2),
                        "maxY": round(body_bbox["maxY"] + 4.0, 2),
                    },
                })
            else:
                # Standard horizontal IC / switch / passive: Designator above top edge, Value/Name below bottom edge
                comp_text_boxes.append({
                    "kind": "designator",
                    "label": des_str,
                    "bbox": {
                        "minX": round(body_bbox["minX"], 2),
                        "maxX": round(body_bbox["minX"] + des_w, 2),
                        "minY": round(body_bbox["maxY"] + 1.5, 2),
                        "maxY": round(body_bbox["maxY"] + 12.5, 2),
                    },
                })
                bottom_ref_y = min(body_bbox["minY"], full_bbox["minY"]) if full_bbox else body_bbox["minY"]
                comp_text_boxes.append({
                    "kind": "value_or_name",
                    "label": val_disp,
                    "bbox": {
                        "minX": round(body_bbox["minX"], 2),
                        "maxX": round(body_bbox["minX"] + val_w, 2),
                        "minY": round(bottom_ref_y - 12.5, 2),
                        "maxY": round(bottom_ref_y - 1.5, 2),
                    },
                })

        world_pins: List[Dict[str, Any]] = []
        for pin in geom.get("pins") or []:
            wx, wy = _transform_point(float(pin["x"]), float(pin["y"]), x, y, rot, mir)
            world_pins.append({
                "pinNumber": str(pin.get("pinNumber", "")),
                "pinName": str(pin.get("pinName", "")),
                "x": wx,
                "y": wy,
                "side": pin.get("side", ""),
                "direction": pin.get("direction", ""),
            })

        resolved_comps[ref] = {
            "ref": ref,
            "designator": des,
            "partKey": pkey,
            "device": t_entry["device"],
            "x": x,
            "y": y,
            "rotation": rot,
            "mirror": mir,
            "bodyBBox": body_bbox,
            "fullBBox": full_bbox,
            "textBoxes": comp_text_boxes,
            "pins": world_pins,
        }

        # Title-block proximity warning (only when blocks are not explicitly defined)
        if not (spec.get("blocks") or []) and body_bbox and _bbox_overlap(body_bbox, sheet_title_block_bbox):
            warnings.append({
                "code": "TITLE_BLOCK_PROXIMITY",
                "message": f"Component '{ref}' ({des}) bbox {body_bbox} overlaps {sheet_size} title block area {sheet_title_block_bbox}.",
                "ref": ref,
                "sheetSize": sheet_size,
            })

    # 2. Component body overlap & clearance check
    comp_list = list(resolved_comps.values())
    for i in range(len(comp_list)):
        for j in range(i + 1, len(comp_list)):
            a, b = comp_list[i], comp_list[j]
            if not a["bodyBBox"] or not b["bodyBBox"]:
                continue
            if _bbox_overlap(a["bodyBBox"], b["bodyBBox"]):
                errors.append({
                    "code": "COMPONENT_BODY_OVERLAP",
                    "message": f"Components '{a['ref']}' ({a['designator']}) and '{b['ref']}' ({b['designator']}) bodyBBox overlap!",
                    "refs": [a["ref"], b["ref"]],
                    "bboxA": a["bodyBBox"],
                    "bboxB": b["bodyBBox"],
                })
            else:
                dist = _bbox_distance(a["bodyBBox"], b["bodyBBox"])
                if dist < min_clearance:
                    warnings.append({
                        "code": "TIGHT_COMPONENT_CLEARANCE",
                        "message": f"Components '{a['ref']}' and '{b['ref']}' clearance is {dist:.1f} (< {min_clearance}).",
                        "refs": [a["ref"], b["ref"]],
                        "clearance": round(dist, 2),
                    })

            # Hard gate: component A text must NEVER collide with component B symbol/body or component B text
            b_sym_box = b["fullBBox"] or b["bodyBBox"]
            a_sym_box = a["fullBBox"] or a["bodyBBox"]
            for tb_a in a.get("textBoxes") or []:
                if b_sym_box and _bbox_overlap(tb_a["bbox"], b_sym_box):
                    errors.append({
                        "code": "COMPONENT_TEXT_OVERLAPS_COMPONENT",
                        "message": (
                            f"Component '{a['ref']}' ({a['designator']}) text '{tb_a['label']}' "
                            f"overlaps component '{b['ref']}' ({b['designator']}) symbol! "
                            f"Increase spacing between '{a['ref']}' and '{b['ref']}'."
                        ),
                        "refs": [a["ref"], b["ref"]],
                        "textOwner": a["ref"],
                        "textBBox": tb_a["bbox"],
                        "targetBBox": b_sym_box,
                    })
                for tb_b in b.get("textBoxes") or []:
                    if _bbox_overlap(tb_a["bbox"], tb_b["bbox"]):
                        errors.append({
                            "code": "COMPONENT_TEXT_OVERLAPS_TEXT",
                            "message": (
                                f"Component '{a['ref']}' text '{tb_a['label']}' overlaps "
                                f"component '{b['ref']}' text '{tb_b['label']}'!"
                            ),
                            "refs": [a["ref"], b["ref"]],
                        })
            for tb_b in b.get("textBoxes") or []:
                if a_sym_box and _bbox_overlap(tb_b["bbox"], a_sym_box):
                    errors.append({
                        "code": "COMPONENT_TEXT_OVERLAPS_COMPONENT",
                        "message": (
                            f"Component '{b['ref']}' ({b['designator']}) text '{tb_b['label']}' "
                            f"overlaps component '{a['ref']}' ({a['designator']}) symbol! "
                            f"Increase spacing between '{b['ref']}' and '{a['ref']}'."
                        ),
                        "refs": [b["ref"], a["ref"]],
                        "textOwner": b["ref"],
                        "textBBox": tb_b["bbox"],
                        "targetBBox": a_sym_box,
                    })

    # Helper to resolve spec point (either [x, y] or {"pinRef": {"ref", "pin"}, "dx", "dy"})
    def resolve_pt(pt: Any, ctx: str) -> Tuple[Optional[Tuple[float, float]], Optional[Tuple[str, str]]]:
        if isinstance(pt, (list, tuple)) and len(pt) == 2:
            return ((float(pt[0]), float(pt[1])), None)
        if isinstance(pt, dict) and "pinRef" in pt:
            pr = pt["pinRef"]
            ref = str(pr.get("ref", ""))
            pin_q = str(pr.get("pin", ""))
            comp = resolved_comps.get(ref)
            if not comp:
                errors.append({
                    "code": "INVALID_PIN_REF",
                    "message": f"{ctx}: unknown component ref '{ref}'",
                })
                return (None, None)
            match = next(
                (p for p in comp["pins"] if p["pinNumber"] == pin_q or p["pinName"] == pin_q),
                None,
            )
            if not match:
                avail = [f"{p['pinNumber']}:{p['pinName']}" for p in comp["pins"]]
                errors.append({
                    "code": "INVALID_PIN_REF",
                    "message": f"{ctx}: pin '{pin_q}' not found on '{ref}' (available={avail})",
                })
                return (None, None)
            dx = float(pt.get("dx", 0.0))
            dy = float(pt.get("dy", 0.0))
            exact_pin = (ref, match["pinNumber"]) if (abs(dx) < EPS and abs(dy) < EPS) else None
            return ((round(match["x"] + dx, 4), round(match["y"] + dy, 4)), exact_pin)
        errors.append({
            "code": "INVALID_POINT_SPEC",
            "message": f"{ctx}: invalid point spec {pt!r}",
        })
        return (None, None)

    # 3. Resolve wires & validate orthogonality, collinearity, and foreign-pin hits
    all_segments: List[Dict[str, Any]] = []
    net_occurrences: Dict[str, int] = {}

    for w_idx, wire in enumerate(spec.get("wires") or []):
        line_raw = wire.get("line") or []
        net = wire.get("net")
        if len(line_raw) < 2:
            errors.append({
                "code": "ZERO_LENGTH_WIRE",
                "message": f"wire[{w_idx}] has fewer than 2 points",
            })
            continue
        pts: List[Tuple[float, float]] = []
        endpoint_pins: set[Tuple[str, str]] = set()
        valid_wire = True
        for p_idx, raw_pt in enumerate(line_raw):
            pt, ep = resolve_pt(raw_pt, f"wire[{w_idx}].line[{p_idx}]")
            if pt is None:
                valid_wire = False
                break
            pts.append(pt)
            if ep is not None:
                endpoint_pins.add(ep)
        if not valid_wire:
            continue

        for s_idx in range(len(pts) - 1):
            x1, y1 = pts[s_idx]
            x2, y2 = pts[s_idx + 1]
            if abs(x1 - x2) < EPS and abs(y1 - y2) < EPS:
                errors.append({
                    "code": "ZERO_LENGTH_WIRE",
                    "message": f"wire[{w_idx}] segment {s_idx} has zero length at ({x1}, {y1})",
                })
                continue
            if abs(x1 - x2) >= EPS and abs(y1 - y2) >= EPS:
                errors.append({
                    "code": "NON_ORTHOGONAL_WIRE",
                    "message": f"wire[{w_idx}] segment {s_idx} from ({x1},{y1}) to ({x2},{y2}) is diagonal (must be horizontal or vertical)",
                    "wireIndex": w_idx,
                    "segment": [[x1, y1], [x2, y2]],
                })
                continue
            all_segments.append({
                "wireIndex": w_idx,
                "segIndex": s_idx,
                "net": net,
                "coords": (x1, y1, x2, y2),
                "endpointPins": endpoint_pins,
            })

    # Collinear overlap check across all wire segments
    for i in range(len(all_segments)):
        for j in range(i + 1, len(all_segments)):
            s1, s2 = all_segments[i], all_segments[j]
            if _segments_collinear_overlap(s1["coords"], s2["coords"]):
                errors.append({
                    "code": "WIRE_COLLINEAR_OVERLAP",
                    "message": f"wire[{s1['wireIndex']}] and wire[{s2['wireIndex']}] have collinear overlapping segments!",
                    "wireA": s1["wireIndex"],
                    "wireB": s2["wireIndex"],
                    "segA": list(s1["coords"]),
                    "segB": list(s2["coords"]),
                })

    # Check if any wire passes through a pin that is NOT an endpoint of that wire (foreign/mid-span pin hit)
    for seg in all_segments:
        x1, y1, x2, y2 = seg["coords"]
        for comp in comp_list:
            for pin in comp["pins"]:
                on_seg, is_end = _point_on_ortho_segment(pin["x"], pin["y"], x1, y1, x2, y2)
                if on_seg and not is_end:
                    errors.append({
                        "code": "WIRE_HITS_FOREIGN_PIN",
                        "message": f"wire[{seg['wireIndex']}] (net={seg['net']}) passes through pin {comp['ref']}.{pin['pinNumber']} ({pin['pinName']}) at ({pin['x']},{pin['y']})!",
                        "wireIndex": seg["wireIndex"],
                        "ref": comp["ref"],
                        "pin": pin["pinNumber"],
                    })

    # 4. Validate netFlags & netLabels + build physical connected islands (Union-Find)
    resolved_flags: List[Dict[str, Any]] = []
    resolved_labels: List[Dict[str, Any]] = []

    for f_idx, nf in enumerate(spec.get("netFlags") or []):
        pt = None
        if "point" in nf:
            pt, _ = resolve_pt(nf["point"], f"netFlags[{f_idx}]")
        elif "x" in nf and "y" in nf:
            pt = (round(float(nf["x"]), 4), round(float(nf["y"]), 4))
        net = str(nf.get("net") or "").strip()
        f_type = str(nf.get("type") or "")
        f_rot = int(round(float(nf.get("rotation", 0)))) % 360
        if pt is not None:
            if not (_is_on_grid(pt[0]) and _is_on_grid(pt[1])):
                errors.append({
                    "code": "OFF_GRID_COORDINATE",
                    "message": f"NetFlag '{net}' at ({pt[0]},{pt[1]}) is off the 5-unit grid.",
                })
            if f_type.lower() == "power" and f_rot == 180:
                errors.append({
                    "code": "NETFLAG_ORIENTATION_INVALID",
                    "message": f"Power netFlag '{net}' at ({pt[0]},{pt[1]}) has rotation=180 (pointing downward); Power flags must point upward or outward.",
                })
            if f_type.lower() in {"ground", "analogground", "protectground"} and f_rot != 0:
                errors.append({
                    "code": "NETFLAG_ORIENTATION_INVALID",
                    "message": f"Ground netFlag '{net}' at ({pt[0]},{pt[1]}) has rotation={f_rot}; Ground flags must point downward (rotation=0).",
                })
            # Compute real symbol + text collision box for Power/Ground netFlag
            half_w = max(12.0, len(net) * 3.5)
            if f_type.lower() == "power":
                if f_rot == 90:
                    fl_bbox = {"minX": round(pt[0] - 20.0, 2), "maxX": round(pt[0] - 2.0, 2), "minY": round(pt[1] - half_w, 2), "maxY": round(pt[1] + half_w, 2)}
                elif f_rot == 270:
                    fl_bbox = {"minX": round(pt[0] + 2.0, 2), "maxX": round(pt[0] + 20.0, 2), "minY": round(pt[1] - half_w, 2), "maxY": round(pt[1] + half_w, 2)}
                else:  # rot=0: T-bar + text above (x, y)
                    fl_bbox = {"minX": round(pt[0] - half_w, 2), "maxX": round(pt[0] + half_w, 2), "minY": round(pt[1] + 2.0, 2), "maxY": round(pt[1] + 22.0, 2)}
            else:  # Ground symbol + text below (x, y)
                fl_bbox = {"minX": round(pt[0] - 14.0, 2), "maxX": round(pt[0] + 14.0, 2), "minY": round(pt[1] - 24.0, 2), "maxY": round(pt[1] - 2.0, 2)}
            resolved_flags.append({
                "index": f_idx,
                "type": f_type,
                "net": net,
                "x": pt[0],
                "y": pt[1],
                "rotation": f_rot,
                "bbox": fl_bbox,
            })

    for l_idx, nl in enumerate(spec.get("netLabels") or []):
        pt = None
        if "point" in nl:
            pt, _ = resolve_pt(nl["point"], f"netLabels[{l_idx}]")
        elif "x" in nl and "y" in nl:
            pt = (round(float(nl["x"]), 4), round(float(nl["y"]), 4))
        net = str(nl.get("net") or "").strip()
        if pt is not None:
            l_rot = int(round(float(nl.get("rotation", 0)))) % 360
            l_mir = bool(nl.get("mirror", False))
            # EasyEDA netLabel sits right ABOVE the horizontal host wire (y + 1.5 .. y + 11.5)
            # and grows rightward for rot=0 (leftward if mirrored or rot=180)
            est_w = max(14.0, len(net) * 6.5)
            est_h = 7.0
            if l_rot == 180 or l_mir:
                lb_bbox = {
                    "minX": round(pt[0] - est_w, 2),
                    "maxX": round(pt[0], 2),
                    "minY": round(pt[1] + 1.5, 2),
                    "maxY": round(pt[1] + 1.5 + est_h, 2),
                }
            elif l_rot == 90:
                lb_bbox = {
                    "minX": round(pt[0] - 1.5 - est_h, 2),
                    "maxX": round(pt[0] - 1.5, 2),
                    "minY": round(pt[1], 2),
                    "maxY": round(pt[1] + est_w, 2),
                }
            elif l_rot == 270:
                lb_bbox = {
                    "minX": round(pt[0] + 1.5, 2),
                    "maxX": round(pt[0] + 1.5 + est_h, 2),
                    "minY": round(pt[1] - est_w, 2),
                    "maxY": round(pt[1], 2),
                }
            else:
                lb_bbox = {
                    "minX": round(pt[0], 2),
                    "maxX": round(pt[0] + est_w, 2),
                    "minY": round(pt[1] + 1.5, 2),
                    "maxY": round(pt[1] + 1.5 + est_h, 2),
                }
            resolved_labels.append({
                "index": l_idx,
                "net": net,
                "x": pt[0],
                "y": pt[1],
                "rotation": l_rot,
                "mirror": l_mir,
                "bbox": lb_bbox,
            })

    # Union-Find over all wire segments + netFlags + netLabels by exact coordinate touch
    # (Two orthogonal segments touch if an endpoint of one lies on the other.)
    node_count = len(all_segments) + len(resolved_flags) + len(resolved_labels)
    parent = list(range(node_count))

    def uf_find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def uf_union(a: int, b: int) -> None:
        ra, rb = uf_find(a), uf_find(b)
        if ra != rb:
            parent[rb] = ra

    seg_offset = 0
    flag_offset = len(all_segments)
    label_offset = flag_offset + len(resolved_flags)

    for i in range(len(all_segments)):
        x1, y1, x2, y2 = all_segments[i]["coords"]
        for j in range(i + 1, len(all_segments)):
            x3, y3, x4, y4 = all_segments[j]["coords"]
            if (
                _point_on_ortho_segment(x1, y1, x3, y3, x4, y4)[0]
                or _point_on_ortho_segment(x2, y2, x3, y3, x4, y4)[0]
                or _point_on_ortho_segment(x3, y3, x1, y1, x2, y2)[0]
                or _point_on_ortho_segment(x4, y4, x1, y1, x2, y2)[0]
            ):
                uf_union(seg_offset + i, seg_offset + j)

    for f_i, fl in enumerate(resolved_flags):
        for s_i, seg in enumerate(all_segments):
            if _point_on_ortho_segment(fl["x"], fl["y"], *seg["coords"])[0]:
                uf_union(flag_offset + f_i, seg_offset + s_i)

    for l_i, lb in enumerate(resolved_labels):
        for s_i, seg in enumerate(all_segments):
            if _point_on_ortho_segment(lb["x"], lb["y"], *seg["coords"])[0]:
                uf_union(label_offset + l_i, seg_offset + s_i)
        for f_i, fl in enumerate(resolved_flags):
            if abs(lb["x"] - fl["x"]) < EPS and abs(lb["y"] - fl["y"]) < EPS:
                uf_union(label_offset + l_i, flag_offset + f_i)

    # Group visible text producers per physical connected island
    islands: Dict[int, Dict[str, List[Any]]] = {}
    for s_i, seg in enumerate(all_segments):
        r = uf_find(seg_offset + s_i)
        isl = islands.setdefault(r, {"wireNets": [], "flags": [], "labels": []})
        if seg.get("net"):
            isl["wireNets"].append({"wireIndex": seg["wireIndex"], "net": str(seg["net"]).strip()})
    for f_i, fl in enumerate(resolved_flags):
        r = uf_find(flag_offset + f_i)
        isl = islands.setdefault(r, {"wireNets": [], "flags": [], "labels": []})
        isl["flags"].append(fl)
    for l_i, lb in enumerate(resolved_labels):
        r = uf_find(label_offset + l_i)
        isl = islands.setdefault(r, {"wireNets": [], "flags": [], "labels": []})
        isl["labels"].append(lb)

    for r_id, isl in islands.items():
        # Deduplicate wireNets by wireIndex (a multi-segment wire produces 1 wire net text in EasyEDA)
        unique_wire_nets = []
        seen_widx = set()
        for wn in isl["wireNets"]:
            if wn["wireIndex"] not in seen_widx:
                seen_widx.add(wn["wireIndex"])
                unique_wire_nets.append(wn)

        has_flag = len(isl["flags"]) > 0
        has_label = len(isl["labels"]) > 0

        # Rule A: If island already has a netFlag or netLabel, NO wire in this island may carry `net`
        # (because SCH_SourcePrimitiveWire.add renders visible text for every wire.net!)
        if unique_wire_nets and (has_flag or has_label or len(unique_wire_nets) > 1):
            errors.append({
                "code": "REDUNDANT_NET_TEXT_ON_WIRE",
                "message": (
                    f"Connected wire island has redundant visible wire.net text(s) "
                    f"({[w['net'] for w in unique_wire_nets]}) alongside "
                    f"{len(isl['flags'])} netFlag(s) and {len(isl['labels'])} netLabel(s). "
                    f"Omit `net` on wires and let a single netFlag or netLabel name the island."
                ),
                "wireIndices": [w["wireIndex"] for w in unique_wire_nets],
            })

        # Rule B: On a single connected island, never place >1 netLabel or a netLabel duplicating a netFlag
        if len(isl["labels"]) > 1:
            errors.append({
                "code": "DUPLICATE_NET_LABEL_ON_SAME_ISLAND",
                "message": f"Connected island has {len(isl['labels'])} netLabels ({[l['net'] for l in isl['labels']]}); keep at most 1 per physical wire island.",
                "labelIndices": [l["index"] for l in isl["labels"]],
            })
        elif has_flag and has_label:
            flag_nets = {f["net"] for f in isl["flags"]}
            dup_labels = [l for l in isl["labels"] if l["net"] in flag_nets]
            if dup_labels:
                errors.append({
                    "code": "DUPLICATE_NET_LABEL_ON_SAME_ISLAND",
                    "message": f"Connected island already has netFlag ({sorted(flag_nets)}); do not also place duplicate netLabel ({[l['net'] for l in dup_labels]}).",
                    "labelIndices": [l["index"] for l in dup_labels],
                })

    # Rule C (Warning): Detect multiple fragmented Ground flags within a local module (distance < 300)
    gnd_flags = [
        f for f in resolved_flags
        if f["type"].lower() in {"ground", "analogground", "protectground"} or f["net"].upper() in {"GND", "AGND", "PGND"}
    ]
    if len(gnd_flags) >= 3:
        xs = [f["x"] for f in gnd_flags]
        ys = [f["y"] for f in gnd_flags]
        span = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        if span <= 600.0:
            warnings.append({
                "code": "FRAGMENTED_GROUND_FLAGS",
                "message": (
                    f"Detected {len(gnd_flags)} separate Ground flags within a compact module span ({span:.0f}). "
                    f"Consider routing a shared horizontal GND bus to 1-2 Ground symbols for a cleaner schematic."
                ),
                "groundCount": len(gnd_flags),
            })

    # Warn/Error on single-ended named nets (unless declared in externalNets or standard power/ground rails)
    external_nets = {str(n).strip() for n in (spec.get("externalNets") or []) if str(n).strip()}
    power_gnd_rails = {"GND", "AGND", "PGND", "VCC", "VDD", "3V3", "5V", "VCC_3V3", "VCC_5V", "+3V3", "+5V", "3.3V", "VBUS"}
    label_flag_counts: Dict[str, int] = {}
    for item in (spec.get("netFlags") or []) + (spec.get("netLabels") or []):
        n = str(item.get("net") or "").strip()
        if n:
            label_flag_counts[n] = label_flag_counts.get(n, 0) + 1
    for n, cnt in label_flag_counts.items():
        if cnt == 1 and n.upper() not in power_gnd_rails and n not in external_nets:
            errors.append({
                "code": "SINGLE_ENDED_NET",
                "message": f"Net label/flag '{n}' appears only once and is not declared in spec.externalNets (high risk of typo or open net).",
                "net": n,
            })

    # Power-rail short detection on each physical connected wire island
    for r_id, isl in islands.items():
        rail_names = {f["net"] for f in isl["flags"] if f.get("net")}
        if len(rail_names) > 1:
            errors.append({
                "code": "POWER_RAIL_SHORT",
                "message": f"Physical wire island shorts multiple power/ground rails together: {sorted(rail_names)}!",
                "rails": sorted(rail_names),
            })

    # Fanout stub length check (keep single-pin NetLabel fanout stubs crisp & compact, <= 120 units)
    island_segs: Dict[int, List[Dict[str, Any]]] = {}
    for s_i, seg in enumerate(all_segments):
        island_segs.setdefault(uf_find(seg_offset + s_i), []).append(seg)
    for r_id, isl in islands.items():
        segs_in_isl = island_segs.get(r_id, [])
        if len(segs_in_isl) == 1 and len(isl["labels"]) == 1 and len(isl["flags"]) == 0:
            x1, y1, x2, y2 = segs_in_isl[0]["coords"]
            seg_len = math.hypot(x2 - x1, y2 - y1)
            if seg_len > 120.0:
                warnings.append({
                    "code": "FANOUT_STUB_TOO_LONG",
                    "message": f"Single-pin NetLabel fanout stub '{isl['labels'][0]['net']}' is {seg_len:.0f} units long (>120). Keep fanout stubs compact (40~90 units).",
                    "net": isl["labels"][0]["net"],
                    "length": round(seg_len, 1),
                })

    # 4-way cross junction check & wire-crosses-component-body check & off-grid wire check
    endpoint_degree: Dict[Tuple[float, float], int] = {}
    for seg in all_segments:
        x1, y1, x2, y2 = seg["coords"]
        p1 = (round(x1, 2), round(y1, 2))
        p2 = (round(x2, 2), round(y2, 2))
        endpoint_degree[p1] = endpoint_degree.get(p1, 0) + 1
        endpoint_degree[p2] = endpoint_degree.get(p2, 0) + 1
        if not (_is_on_grid(x1) and _is_on_grid(y1) and _is_on_grid(x2) and _is_on_grid(y2)):
            errors.append({
                "code": "OFF_GRID_COORDINATE",
                "message": f"wire[{seg['wireIndex']}] ({x1},{y1})->({x2},{y2}) has off-grid vertex (must align to 5-unit grid).",
                "wireIndex": seg["wireIndex"],
            })
        for comp in comp_list:
            if comp["bodyBBox"] and _segment_crosses_body_interior(x1, y1, x2, y2, comp["bodyBBox"]):
                errors.append({
                    "code": "WIRE_CROSSES_COMPONENT_BODY",
                    "message": f"wire[{seg['wireIndex']}] ({x1},{y1})->({x2},{y2}) cuts through component '{comp['ref']}' ({comp['designator']}) bodyBBox {comp['bodyBBox']}.",
                    "wireIndex": seg["wireIndex"],
                    "ref": comp["ref"],
                })
    for pt, deg in endpoint_degree.items():
        if deg >= 4:
            warnings.append({
                "code": "FOUR_WAY_JUNCTION",
                "message": f"{deg} wire segments meet at 4-way cross point {pt}; consider staggering into two T-junctions.",
                "point": list(pt),
                "degree": deg,
            })

    # Unconnected pin check: every pin must be wired OR touched by netFlag/netLabel OR listed in spec.noConnect
    nc_set: set[Tuple[str, str]] = set()
    des_to_ref_map = {c["designator"]: c["ref"] for c in comp_list if c["designator"]}
    for nc in spec.get("noConnect") or []:
        if isinstance(nc, str) and "." in nc:
            head, pstr = nc.split(".", 1)
            r = head if head in resolved_comps else des_to_ref_map.get(head, head)
            nc_set.add((r, pstr.strip()))
        elif isinstance(nc, dict) and nc.get("ref") and nc.get("pin"):
            nc_set.add((str(nc["ref"]), str(nc["pin"]).strip()))

    for comp in comp_list:
        for pin in comp["pins"]:
            px, py = pin["x"], pin["y"]
            pnum = pin["pinNumber"]
            pname = pin["pinName"]
            if (comp["ref"], pnum) in nc_set or (comp["ref"], pname) in nc_set:
                continue
            touched = any(
                _point_on_ortho_segment(px, py, *seg["coords"])[0]
                for seg in all_segments
            ) or any(
                abs(px - fl["x"]) < EPS and abs(py - fl["y"]) < EPS
                for fl in resolved_flags
            ) or any(
                abs(px - lb["x"]) < EPS and abs(py - lb["y"]) < EPS
                for lb in resolved_labels
            )
            if not touched:
                errors.append({
                    "code": "UNCONNECTED_PIN_WITHOUT_NC",
                    "message": f"Pin {comp['designator'] or comp['ref']}.{pnum} ({pname}) is unconnected and not declared in spec.noConnect (add green X No-Connect or wire it).",
                    "ref": comp["ref"],
                    "pin": pnum,
                })

    # 4B. Text collision volume checks (netLabels vs components/wires/other netLabels, wires vs component texts)
    for lb in resolved_labels:
        lbox = lb["bbox"]
        # NetLabel vs component fullBBox (includes pin number region!)
        for comp in comp_list:
            fbox = comp.get("fullBBox") or comp.get("bodyBBox")
            if fbox and _bbox_overlap(lbox, fbox):
                errors.append({
                    "code": "NETLABEL_OVERLAPS_COMPONENT",
                    "message": f"NetLabel '{lb['net']}' at ({lb['x']},{lb['y']}) text box {lbox} overlaps component '{comp['ref']}' ({comp['designator']}) fullBBox {fbox}. Place netLabel further away from component body/pins.",
                    "labelIndex": lb["index"],
                    "ref": comp["ref"],
                })
        # NetLabel vs non-host wires (lbox.minY = y + 1.5 naturally clears the horizontal host wire directly beneath it!)
        for seg in all_segments:
            x1, y1, x2, y2 = seg["coords"]
            if _segment_intersects_bbox(x1, y1, x2, y2, lbox):
                errors.append({
                    "code": "NETLABEL_OVERLAPS_WIRE",
                    "message": f"NetLabel '{lb['net']}' at ({lb['x']},{lb['y']}) text box {lbox} overlaps wire[{seg['wireIndex']}] ({x1},{y1})->({x2},{y2}).",
                    "labelIndex": lb["index"],
                    "wireIndex": seg["wireIndex"],
                })

    # NetLabel vs NetLabel overlap
    for i in range(len(resolved_labels)):
        for j in range(i + 1, len(resolved_labels)):
            la, lb = resolved_labels[i], resolved_labels[j]
            if _bbox_overlap(la["bbox"], lb["bbox"]):
                errors.append({
                    "code": "NETLABEL_OVERLAPS_TEXT",
                    "message": f"NetLabels '{la['net']}' ({la['x']},{la['y']}) and '{lb['net']}' ({lb['x']},{lb['y']}) overlap!",
                    "labelIndices": [la["index"], lb["index"]],
                })

    # NetFlag symbol+text collision volume vs NetLabels, other NetFlags, components, and wires
    for i, fl in enumerate(resolved_flags):
        fbox = fl["bbox"]
        for lb in resolved_labels:
            if _bbox_overlap(fbox, lb["bbox"]):
                errors.append({
                    "code": "NETFLAG_OVERLAPS_TEXT_OR_CIRCUIT",
                    "message": f"NetFlag '{fl['net']}' at ({fl['x']},{fl['y']}) box {fbox} overlaps NetLabel '{lb['net']}' at ({lb['x']},{lb['y']}) box {lb['bbox']}.",
                    "flagIndex": fl["index"],
                    "labelIndex": lb["index"],
                })
        for j in range(i + 1, len(resolved_flags)):
            fl2 = resolved_flags[j]
            if _bbox_overlap(fbox, fl2["bbox"]):
                errors.append({
                    "code": "NETFLAG_OVERLAPS_TEXT_OR_CIRCUIT",
                    "message": f"NetFlag '{fl['net']}' ({fl['x']},{fl['y']}) overlaps NetFlag '{fl2['net']}' ({fl2['x']},{fl2['y']}).",
                    "flagIndices": [fl["index"], fl2["index"]],
                })
        for comp in comp_list:
            cbox = comp.get("fullBBox") or comp.get("bodyBBox")
            if cbox and _bbox_overlap(fbox, cbox):
                errors.append({
                    "code": "NETFLAG_OVERLAPS_TEXT_OR_CIRCUIT",
                    "message": f"NetFlag '{fl['net']}' ({fl['x']},{fl['y']}) box {fbox} overlaps component '{comp['ref']}' ({comp['designator']}) fullBBox {cbox}.",
                    "flagIndex": fl["index"],
                    "ref": comp["ref"],
                })
        for seg in all_segments:
            x1, y1, x2, y2 = seg["coords"]
            if _segment_intersects_bbox(x1, y1, x2, y2, fbox):
                errors.append({
                    "code": "NETFLAG_OVERLAPS_TEXT_OR_CIRCUIT",
                    "message": f"NetFlag '{fl['net']}' ({fl['x']},{fl['y']}) box {fbox} overlaps wire[{seg['wireIndex']}] ({x1},{y1})->({x2},{y2}).",
                    "flagIndex": fl["index"],
                    "wireIndex": seg["wireIndex"],
                })

    # Wire vs Component Designator / Name text collision boxes
    for seg in all_segments:
        x1, y1, x2, y2 = seg["coords"]
        for comp in comp_list:
            for tbox_entry in comp.get("textBoxes") or []:
                tbox = tbox_entry["bbox"]
                if _segment_intersects_bbox(x1, y1, x2, y2, tbox):
                    # Allow a straight wire directly leaving a pin on the same side if it starts at that pin
                    is_own_pin_lead = any(
                        (abs(p["x"] - x1) < EPS and abs(p["y"] - y1) < EPS)
                        or (abs(p["x"] - x2) < EPS and abs(p["y"] - y2) < EPS)
                        for p in comp["pins"]
                    )
                    # Even if connected to a pin, a wire crossing horizontally across the top/bottom text band is forbidden!
                    is_horiz = abs(y1 - y2) < EPS
                    if (not is_own_pin_lead) or (is_horiz and tbox_entry["kind"] in ("designator", "value_or_name")):
                        errors.append({
                            "code": "WIRE_OVERLAPS_COMPONENT_TEXT",
                            "message": f"wire[{seg['wireIndex']}] ({x1},{y1})->({x2},{y2}) overlaps component '{comp['ref']}' ({comp['designator']}) {tbox_entry['kind']} text '{tbox_entry['label']}' box {tbox}.",
                            "wireIndex": seg["wireIndex"],
                            "ref": comp["ref"],
                            "textKind": tbox_entry["kind"],
                        })

    # 5. Validate functional block frames, bottom-right titles, red notes, and anti-duplicate rules
    blocks_raw = spec.get("blocks") or []
    resolved_blocks: List[Dict[str, Any]] = []
    all_block_texts: List[Dict[str, Any]] = []
    block_margin = 10.0  # Keep circuit >= 100mil away from block border

    for b_idx, blk in enumerate(blocks_raw):
        bid = str(blk.get("id") or f"block_{b_idx}")
        bx = float(blk["x"])
        by = float(blk["y"])
        bw = float(blk["width"])
        bh = float(blk["height"])
        bbox = {"minX": bx, "minY": by, "maxX": bx + bw, "maxY": by + bh}
        title = str(blk.get("title") or "").strip()
        title_size = float(blk.get("titleFontSize", 12.0))
        title_x = float(blk.get("titleX", bbox["maxX"] - 10.0))
        title_y = float(blk.get("titleY", bbox["minY"] + 8.0))
        title_bbox = estimate_text_bbox(title, title_x, title_y, font_size=title_size, align_mode=9) if title else None

        # Active sheet inner bounds check (auto-fitted or explicitly locked A4/A3/A2/A1)
        if (
            bbox["minX"] < sheet_inner_bbox["minX"] - EPS
            or bbox["minY"] < sheet_inner_bbox["minY"] - EPS
            or bbox["maxX"] > sheet_inner_bbox["maxX"] + EPS
            or bbox["maxY"] > sheet_inner_bbox["maxY"] + EPS
        ):
            errors.append({
                "code": "BLOCK_OUT_OF_SHEET",
                "message": f"Block '{bid}' ({title}) bbox {bbox} exceeds {sheet_size} inner sheet {sheet_inner_bbox}.",
                "blockId": bid,
                "sheetSize": sheet_size,
            })

        # Title-block collision check
        if _bbox_overlap(bbox, sheet_title_block_bbox):
            errors.append({
                "code": "BLOCK_OVERLAPS_TITLE_BLOCK",
                "message": f"Block '{bid}' ({title}) bbox {bbox} overlaps {sheet_size} lower-right title block {sheet_title_block_bbox}.",
                "blockId": bid,
                "sheetSize": sheet_size,
            })

        if title and title_bbox:
            all_block_texts.append({
                "blockId": bid,
                "kind": "title",
                "text": title,
                "x": title_x,
                "y": title_y,
                "bbox": title_bbox,
            })

        note_bboxes: List[Dict[str, float]] = []
        raw_blk_notes = [n for n in (blk.get("notes") or []) if str((n or {}).get("text") or "").strip()]
        if raw_blk_notes:
            errors.append({
                "code": "BLOCK_INTERNAL_NOTES_DISALLOWED",
                "message": (
                    f"Block '{bid}' ({title}) contains {len(raw_blk_notes)} internal note(s). "
                    f"Keep only the bottom-right module title inside each block frame, and move all design notes "
                    f"to top-level spec['sheetNotes'] (rendered cleanly in the lower-left blank area {sheet_profile['notesAreaBBox']})."
                ),
                "blockId": bid,
            })
        for n_idx, note in enumerate(raw_blk_notes):
            ntext = str(note.get("text") or "").strip()
            nx = float(note["x"])
            ny = float(note["y"])
            nsize = float(note.get("fontSize", 11.0))
            nalign = int(note.get("alignMode", 1))
            nbbox = estimate_text_bbox(ntext, nx, ny, font_size=nsize, align_mode=nalign)
            note_bboxes.append(nbbox)
            all_block_texts.append({
                "blockId": bid,
                "kind": f"note[{n_idx}]",
                "text": ntext,
                "x": nx,
                "y": ny,
                "bbox": nbbox,
            })

        resolved_blocks.append({
            "id": bid,
            "title": title,
            "bbox": bbox,
            "members": [str(m) for m in (blk.get("members") or [])],
            "titleBBox": title_bbox,
            "noteBBoxes": note_bboxes,
        })

    # Block-to-block overlap & duplicate block check
    for i in range(len(resolved_blocks)):
        for j in range(i + 1, len(resolved_blocks)):
            ba, bb = resolved_blocks[i], resolved_blocks[j]
            if (
                abs(ba["bbox"]["minX"] - bb["bbox"]["minX"]) < 5.0
                and abs(ba["bbox"]["minY"] - bb["bbox"]["minY"]) < 5.0
                and abs(ba["bbox"]["maxX"] - bb["bbox"]["maxX"]) < 5.0
                and abs(ba["bbox"]["maxY"] - bb["bbox"]["maxY"]) < 5.0
            ):
                errors.append({
                    "code": "DUPLICATE_BLOCK_OR_TEXT",
                    "message": f"Duplicate/coincident block frames '{ba['id']}' and '{bb['id']}'!",
                    "blocks": [ba["id"], bb["id"]],
                })
            elif _bbox_overlap(ba["bbox"], bb["bbox"]):
                errors.append({
                    "code": "BLOCK_OVERLAP",
                    "message": f"Blocks '{ba['id']}' ({ba['title']}) and '{bb['id']}' ({bb['title']}) overlap!",
                    "blocks": [ba["id"], bb["id"]],
                })
            else:
                # Check if two adjacent blocks sharing horizontal or vertical span have too wide a gutter (> 14 units)
                y_overlap = min(ba["bbox"]["maxY"], bb["bbox"]["maxY"]) - max(ba["bbox"]["minY"], bb["bbox"]["minY"]) > 20.0
                x_overlap = min(ba["bbox"]["maxX"], bb["bbox"]["maxX"]) - max(ba["bbox"]["minX"], bb["bbox"]["minX"]) > 20.0
                if y_overlap:
                    xgap = max(ba["bbox"]["minX"] - bb["bbox"]["maxX"], bb["bbox"]["minX"] - ba["bbox"]["maxX"])
                    if 14.0 < xgap < 60.0:
                        warnings.append({
                            "code": "BLOCK_GUTTER_TOO_WIDE",
                            "message": f"Horizontal gutter between blocks '{ba['id']}' and '{bb['id']}' is {xgap:.0f} (>14). Tighten to ~8-12 for a cleaner compact grid.",
                            "blocks": [ba["id"], bb["id"]],
                            "gutter": round(xgap, 1),
                        })
                if x_overlap:
                    ygap = max(ba["bbox"]["minY"] - bb["bbox"]["maxY"], bb["bbox"]["minY"] - ba["bbox"]["maxY"])
                    if 14.0 < ygap < 60.0:
                        warnings.append({
                            "code": "BLOCK_GUTTER_TOO_WIDE",
                            "message": f"Vertical gutter between blocks '{ba['id']}' and '{bb['id']}' is {ygap:.0f} (>14). Tighten to ~8-12 for a cleaner compact grid.",
                            "blocks": [ba["id"], bb["id"]],
                            "gutter": round(ygap, 1),
                        })

    # Duplicate / overlapping block texts check
    for i in range(len(all_block_texts)):
        for j in range(i + 1, len(all_block_texts)):
            ta, tb = all_block_texts[i], all_block_texts[j]
            if _bbox_overlap(ta["bbox"], tb["bbox"]):
                errors.append({
                    "code": "DUPLICATE_BLOCK_OR_TEXT",
                    "message": f"Block texts overlap: '{ta['text']}' ({ta['blockId']}.{ta['kind']}) vs '{tb['text']}' ({tb['blockId']}.{tb['kind']}).",
                })

    # Component containment inside assigned block & text clearance
    for blk in resolved_blocks:
        bb = blk["bbox"]
        for mref in blk["members"]:
            comp = resolved_comps.get(mref)
            if not comp or not comp["bodyBBox"]:
                continue
            cb = comp["bodyBBox"]
            if (
                cb["minX"] < bb["minX"] + block_margin - EPS
                or cb["minY"] < bb["minY"] + block_margin - EPS
                or cb["maxX"] > bb["maxX"] - block_margin + EPS
                or cb["maxY"] > bb["maxY"] - block_margin + EPS
            ):
                errors.append({
                    "code": "COMPONENT_OUTSIDE_BLOCK",
                    "message": f"Component '{mref}' ({comp['designator']}) bbox {cb} violates safe inner area of block '{blk['id']}' ({bb}, margin={block_margin}).",
                    "ref": mref,
                    "blockId": blk["id"],
                })
            # Also ensure component Designator / Value text boxes stay safely inside the block border!
            text_margin = 6.0
            for tbox_entry in comp.get("textBoxes") or []:
                tb = tbox_entry["bbox"]
                if (
                    tb["minX"] < bb["minX"] + text_margin - EPS
                    or tb["minY"] < bb["minY"] + text_margin - EPS
                    or tb["maxX"] > bb["maxX"] - text_margin + EPS
                    or tb["maxY"] > bb["maxY"] - text_margin + EPS
                ):
                    errors.append({
                        "code": "COMPONENT_TEXT_OUTSIDE_BLOCK",
                        "message": f"Component '{mref}' ({comp['designator']}) {tbox_entry['kind']} text '{tbox_entry['label']}' box {tb} is too close to/outside block '{blk['id']}' border {bb} (margin={text_margin}).",
                        "ref": mref,
                        "blockId": blk["id"],
                        "textKind": tbox_entry["kind"],
                    })

    # Wires must not hit/cross block borders or overlap block titles/notes
    for seg in all_segments:
        x1, y1, x2, y2 = seg["coords"]
        for blk in resolved_blocks:
            if _segment_hits_box_border(x1, y1, x2, y2, blk["bbox"], margin=5.0):
                errors.append({
                    "code": "WIRE_HITS_BLOCK_BORDER",
                    "message": f"wire[{seg['wireIndex']}] hits/crosses border of block '{blk['id']}' ({blk['title']}).",
                    "wireIndex": seg["wireIndex"],
                    "blockId": blk["id"],
                })
        for bt in all_block_texts:
            if _segment_intersects_bbox(x1, y1, x2, y2, bt["bbox"]):
                errors.append({
                    "code": "CIRCUIT_OVERLAPS_BLOCK_TEXT",
                    "message": f"wire[{seg['wireIndex']}] overlaps block text '{bt['text']}' ({bt['blockId']}.{bt['kind']}).",
                    "wireIndex": seg["wireIndex"],
                    "blockId": bt["blockId"],
                })

    # Components & netFlags/netLabels must not overlap any block title or red note text
    for bt in all_block_texts:
        tb = bt["bbox"]
        for comp in comp_list:
            if comp["bodyBBox"] and _bbox_overlap(comp["bodyBBox"], tb):
                errors.append({
                    "code": "CIRCUIT_OVERLAPS_BLOCK_TEXT",
                    "message": f"Component '{comp['ref']}' ({comp['designator']}) overlaps block text '{bt['text']}' ({bt['blockId']}.{bt['kind']}).",
                    "ref": comp["ref"],
                    "blockId": bt["blockId"],
                })
        for fl in resolved_flags:
            fb = {"minX": fl["x"] - 10, "minY": fl["y"] - 10, "maxX": fl["x"] + 10, "maxY": fl["y"] + 10}
            if _bbox_overlap(fb, tb):
                errors.append({
                    "code": "CIRCUIT_OVERLAPS_BLOCK_TEXT",
                    "message": f"NetFlag '{fl['net']}' at ({fl['x']},{fl['y']}) overlaps block text '{bt['text']}' ({bt['blockId']}.{bt['kind']}).",
                    "blockId": bt["blockId"],
                })
        for lb in resolved_labels:
            lb_box = estimate_text_bbox(lb["net"], lb["x"], lb["y"], font_size=10.0, align_mode=3)
            if _bbox_overlap(lb_box, tb):
                errors.append({
                    "code": "CIRCUIT_OVERLAPS_BLOCK_TEXT",
                    "message": f"NetLabel '{lb['net']}' at ({lb['x']},{lb['y']}) overlaps block text '{bt['text']}' ({bt['blockId']}.{bt['kind']}).",
                    "blockId": bt["blockId"],
                })

    # 6. Hard Gate: Excessive non-bus wire length & single-element branch centering
    def _seg_len(s: Dict[str, Any]) -> float:
        x1, y1, x2, y2 = s["coords"]
        return math.hypot(x2 - x1, y2 - y1)

    def _seg_is_horizontal(s: Dict[str, Any]) -> bool:
        x1, y1, x2, y2 = s["coords"]
        return abs(y1 - y2) <= EPS and abs(x1 - x2) > EPS

    def _seg_is_vertical(s: Dict[str, Any]) -> bool:
        x1, y1, x2, y2 = s["coords"]
        return abs(x1 - x2) <= EPS and abs(y1 - y2) > EPS

    # Count how many orthogonal/branch taps attach along each segment to distinguish shared power/GND rails from long legs
    seg_branch_taps: List[int] = [0] * len(all_segments)
    for si, sa in enumerate(all_segments):
        ax1, ay1, ax2, ay2 = sa["coords"]
        taps = set()
        for sj, sb in enumerate(all_segments):
            if si == sj:
                continue
            bx1, by1, bx2, by2 = sb["coords"]
            for px, py in ((bx1, by1), (bx2, by2)):
                if _point_on_ortho_segment(px, py, ax1, ay1, ax2, ay2)[0]:
                    # Count taps from orthogonal segments
                    if _seg_is_horizontal(sa) != _seg_is_horizontal(sb):
                        taps.add((round(px, 1), round(py, 1)))
        seg_branch_taps[si] = len(taps)

    MAX_NON_BUS_WIRE_LEN = 260.0
    for si, seg in enumerate(all_segments):
        slen = _seg_len(seg)
        if slen > MAX_NON_BUS_WIRE_LEN and seg_branch_taps[si] < 3:
            sx1, sy1, sx2, sy2 = seg["coords"]
            errors.append({
                "code": "EXCESSIVE_WIRE_LENGTH",
                "message": (
                    f"Non-bus wire[{seg['wireIndex']}] segment ({sx1},{sy1})->({sx2},{sy2}) "
                    f"is {slen:.0f} units long (> {MAX_NON_BUS_WIRE_LEN:.0f}). Move connected parts closer or tighten the rail height."
                ),
                "wireIndex": seg["wireIndex"],
                "length": round(slen, 1),
            })

    # Single-element 2-pin branch centering & excessive leg check
    flag_pts = {(round(float(f["x"]), 1), round(float(f["y"]), 1)) for f in resolved_flags}
    for comp in comp_list:
        pins = comp.get("pins") or []
        if len(pins) != 2:
            continue
        p1, p2 = pins[0], pins[1]
        is_vert = abs(p1["x"] - p2["x"]) <= 1.0 and abs(p1["y"] - p2["y"]) > 1.0
        is_horiz = abs(p1["y"] - p2["y"]) <= 1.0 and abs(p1["x"] - p2["x"]) > 1.0
        if not (is_vert or is_horiz):
            continue

        def _measure_axial_leg(px: float, py: float, vertical: bool) -> Optional[Tuple[float, float, float]]:
            """If pin connects to a single straight axial segment ending at a node/bus/flag, return (len, end_x, end_y)."""
            attached = []
            for seg in all_segments:
                sx1, sy1, sx2, sy2 = seg["coords"]
                at_start = math.hypot(sx1 - px, sy1 - py) <= 1.0
                at_end = math.hypot(sx2 - px, sy2 - py) <= 1.0
                if at_start or at_end:
                    ex, ey = (sx2, sy2) if at_start else (sx1, sy1)
                    attached.append((seg, ex, ey))
            if len(attached) != 1:
                return None
            seg, ex, ey = attached[0]
            if vertical and not _seg_is_vertical(seg):
                return None
            if (not vertical) and not _seg_is_horizontal(seg):
                return None
            # Check endpoint terminates at a rail/T-junction, netFlag, or another pin (not a floating stub)
            end_key = (round(ex, 1), round(ey, 1))
            hits_other = end_key in flag_pts
            if not hits_other:
                for other_seg in all_segments:
                    if other_seg is seg:
                        continue
                    ox1, oy1, ox2, oy2 = other_seg["coords"]
                    if _point_on_ortho_segment(ex, ey, ox1, oy1, ox2, oy2)[0]:
                        hits_other = True
                        break
            if not hits_other:
                return None
            return (_seg_len(seg), ex, ey)

        leg1 = _measure_axial_leg(p1["x"], p1["y"], is_vert)
        leg2 = _measure_axial_leg(p2["x"], p2["y"], is_vert)
        if leg1 is None or leg2 is None:
            continue
        l1, e1x, e1y = leg1
        l2, e2x, e2y = leg2
        l_sum = l1 + l2
        if max(l1, l2) > 160.0:
            errors.append({
                "code": "EXCESSIVE_WIRE_LENGTH",
                "message": (
                    f"Single-component branch '{comp['ref']}' ({comp['designator']}) has an overly long lead "
                    f"(legs={l1:.0f}, {l2:.0f} > 160). Pull the power/GND rail closer to '{comp['ref']}'."
                ),
                "ref": comp["ref"],
                "leg1": round(l1, 1),
                "leg2": round(l2, 1),
            })
        if l_sum >= 80.0 and abs(l1 - l2) / l_sum > 0.35:
            mid_x = (e1x + e2x) / 2.0
            mid_y = (e1y + e2y) / 2.0
            cur_x = (p1["x"] + p2["x"]) / 2.0
            cur_y = (p1["y"] + p2["y"]) / 2.0
            shift_hint = (
                f"shift Y by {round(mid_y - cur_y, 1):+.0f}"
                if is_vert
                else f"shift X by {round(mid_x - cur_x, 1):+.0f}"
            )
            errors.append({
                "code": "UNBALANCED_SINGLE_ELEMENT_BRANCH",
                "message": (
                    f"Single-component branch '{comp['ref']}' ({comp['designator']}) is off-center "
                    f"(leg1={l1:.0f}, leg2={l2:.0f}, imbalance={abs(l1 - l2) / l_sum * 100:.0f}% > 35%). "
                    f"Center '{comp['ref']}' between its two branch nodes ({shift_hint})."
                ),
                "ref": comp["ref"],
                "leg1": round(l1, 1),
                "leg2": round(l2, 1),
            })

    # 7. Hard Gate: Decoupling/filter capacitors must attach directly beside IC power pins (<= 140 units)
    _GND_NAMES = {"GND", "AGND", "PGND", "DGND", "VSS", "AVSS", "DVSS", "GND_ISO", "PE"}
    _NON_IC_PREFIXES = {"J", "JP", "P", "H", "CN", "CON", "SW", "KEY", "BTN", "TP", "MH", "FID", "LED", "D", "R", "RN", "RP", "C", "EC", "L"}

    def _island_nets(isl: Dict[str, List[Any]]) -> List[str]:
        nets: List[str] = []
        for f in isl["flags"]:
            if f.get("net"):
                nets.append(str(f["net"]).strip())
        for lb in isl["labels"]:
            if lb.get("net"):
                nets.append(str(lb["net"]).strip())
        for wn in isl["wireNets"]:
            if wn.get("net"):
                nets.append(str(wn["net"]).strip())
        return nets

    def _is_gnd_island(isl: Dict[str, List[Any]]) -> Optional[str]:
        for f in isl["flags"]:
            if f["type"].lower() in {"ground", "analogground", "protectground"}:
                return f["net"] or "GND"
        for n in _island_nets(isl):
            if n.upper() in _GND_NAMES:
                return n
        return None

    def _is_power_island(isl: Dict[str, List[Any]]) -> Optional[str]:
        if _is_gnd_island(isl) is not None:
            return None
        for f in isl["flags"]:
            if f["type"].lower() == "power" and f.get("net"):
                return f["net"]
        for n in _island_nets(isl):
            nu = n.upper()
            if nu.startswith(("VCC", "VDD", "AVDD", "DVDD", "VDDIO", "VBUS", "VIN", "VOUT", "VBAT", "VSYS", "+")):
                return n
            if re.match(r"^(?:\d+(?:\.\d+)?V\d*|V\d+(?:\.\d+)?)$", nu) or "_3V3" in nu or "_5V" in nu:
                return n
        return None

    def _is_ic_comp(comp: Dict[str, Any]) -> bool:
        if len(comp.get("pins") or []) < 4:
            return False
        des_u = str(comp.get("designator") or "").strip().upper()
        if not des_u:
            return True
        m = re.match(r"^([A-Z]+)", des_u)
        return (m.group(1) not in _NON_IC_PREFIXES) if m else True

    def _is_cap_comp(comp: Dict[str, Any]) -> bool:
        if len(comp.get("pins") or []) != 2:
            return False
        des_u = str(comp.get("designator") or "").strip().upper()
        if des_u:
            return bool(re.match(r"^(?:E?C)(?:\d+|_|$)", des_u))
        ref_l = str(comp.get("ref") or "").strip().lower()
        dev_name = str((comp.get("device") or {}).get("name") or "").lower()
        return bool(re.match(r"^c\d+", ref_l) or "cap" in dev_name or "电容" in dev_name)

    def _pin_island_id(px: float, py: float) -> Optional[int]:
        for s_i, seg in enumerate(all_segments):
            if _point_on_ortho_segment(px, py, *seg["coords"])[0]:
                return uf_find(seg_offset + s_i)
        for f_i, fl in enumerate(resolved_flags):
            if abs(px - fl["x"]) < EPS and abs(py - fl["y"]) < EPS:
                return uf_find(flag_offset + f_i)
        for l_i, lb in enumerate(resolved_labels):
            if abs(px - lb["x"]) < EPS and abs(py - lb["y"]) < EPS:
                return uf_find(label_offset + l_i)
        return None

    decoupling_groups: List[Tuple[Optional[str], List[Dict[str, Any]]]] = []
    if resolved_blocks:
        for blk in resolved_blocks:
            members = [resolved_comps[m] for m in blk["members"] if m in resolved_comps]
            decoupling_groups.append((blk["id"], members))
    else:
        decoupling_groups.append((None, comp_list))

    MAX_DECOUPLING_CAP_DIST = 140.0
    for grp_id, grp_members in decoupling_groups:
        ics = [c for c in grp_members if _is_ic_comp(c)]
        if not ics:
            continue
        ic_island_map: Dict[str, set[int]] = {}
        ic_power_nets_map: Dict[str, set[str]] = {}
        for ic in ics:
            ic_isls: set[int] = set()
            ic_pnets: set[str] = set()
            for pin in ic.get("pins") or []:
                rid = _pin_island_id(pin["x"], pin["y"])
                if rid is not None:
                    ic_isls.add(rid)
                    isl_obj = islands.get(rid)
                    if isl_obj:
                        pnet = _is_power_island(isl_obj)
                        if pnet:
                            ic_pnets.add(pnet.upper())
            ic_island_map[ic["ref"]] = ic_isls
            ic_power_nets_map[ic["ref"]] = ic_pnets

        for cap in grp_members:
            if not _is_cap_comp(cap):
                continue
            pins = cap.get("pins") or []
            r0 = _pin_island_id(pins[0]["x"], pins[0]["y"])
            r1 = _pin_island_id(pins[1]["x"], pins[1]["y"])
            if r0 is None or r1 is None or r0 == r1:
                continue
            isl0, isl1 = islands.get(r0), islands.get(r1)
            if not isl0 or not isl1:
                continue
            p0, g1 = _is_power_island(isl0), _is_gnd_island(isl1)
            p1, g0 = _is_power_island(isl1), _is_gnd_island(isl0)
            if p0 and g1:
                p_isl_id, p_net = r0, p0
            elif p1 and g0:
                p_isl_id, p_net = r1, p1
            else:
                continue

            cap_box = cap.get("bodyBBox") or cap.get("fullBBox")
            if not cap_box:
                continue
            wired_ics = [ic for ic in ics if p_isl_id in ic_island_map[ic["ref"]]]
            if wired_ics:
                best_ic = min(
                    wired_ics,
                    key=lambda ic: _bbox_distance(cap_box, ic.get("bodyBBox") or ic.get("fullBBox") or cap_box),
                )
                ic_box = best_ic.get("bodyBBox") or best_ic.get("fullBBox")
                dist = _bbox_distance(cap_box, ic_box) if ic_box else 0.0
                if dist > MAX_DECOUPLING_CAP_DIST:
                    errors.append({
                        "code": "DETACHED_DECOUPLING_CAP",
                        "message": (
                            f"Decoupling/filter capacitor '{cap['ref']}' ({cap['designator']}) on '{p_net}' "
                            f"is {dist:.0f} units away from IC '{best_ic['ref']}' ({best_ic['designator']}) "
                            f"(> {MAX_DECOUPLING_CAP_DIST:.0f}). Move '{cap['ref']}' directly beside the IC power pin."
                        ),
                        "ref": cap["ref"],
                        "icRef": best_ic["ref"],
                        "net": p_net,
                        "distance": round(dist, 1),
                        **({"blockId": grp_id} if grp_id else {}),
                    })
            else:
                same_rail_ics = [ic for ic in ics if p_net.upper() in ic_power_nets_map[ic["ref"]]]
                if same_rail_ics:
                    best_ic = min(
                        same_rail_ics,
                        key=lambda ic: _bbox_distance(cap_box, ic.get("bodyBBox") or ic.get("fullBBox") or cap_box),
                    )
                    errors.append({
                        "code": "DETACHED_DECOUPLING_CAP",
                        "message": (
                            f"Decoupling/filter capacitor '{cap['ref']}' ({cap['designator']}) on '{p_net}' "
                            f"forms a detached capacitor island instead of wiring directly onto IC "
                            f"'{best_ic['ref']}' ({best_ic['designator']}) power pin node! "
                            f"Connect it directly by wire to '{best_ic['ref']}' power pin within {MAX_DECOUPLING_CAP_DIST:.0f} units."
                        ),
                        "ref": cap["ref"],
                        "icRef": best_ic["ref"],
                        "net": p_net,
                        **({"blockId": grp_id} if grp_id else {}),
                    })

    # 8. Hard Gate: Module circuit content must be reasonably centered inside its block frame
    for blk in resolved_blocks:
        bb = blk["bbox"]
        eff_min_x = bb["minX"] + block_margin
        eff_max_x = bb["maxX"] - block_margin
        eff_min_y = bb["minY"] + block_margin
        eff_max_y = bb["maxY"] - block_margin
        if blk.get("titleBBox"):
            eff_min_y = max(eff_min_y, blk["titleBBox"]["maxY"] + 6.0)
        blk_mid_y = (bb["minY"] + bb["maxY"]) / 2.0
        for nb in blk.get("noteBBoxes") or []:
            nb_mid_y = (nb["minY"] + nb["maxY"]) / 2.0
            if nb_mid_y >= blk_mid_y:
                eff_max_y = min(eff_max_y, nb["minY"] - 6.0)
            else:
                eff_min_y = max(eff_min_y, nb["maxY"] + 6.0)
        eff_w = eff_max_x - eff_min_x
        eff_h = eff_max_y - eff_min_y
        if eff_w <= 20.0 or eff_h <= 20.0:
            continue

        content_boxes: List[Dict[str, float]] = []
        for mref in blk["members"]:
            comp = resolved_comps.get(mref)
            if not comp:
                continue
            cbox = comp.get("fullBBox") or comp.get("bodyBBox")
            if cbox:
                content_boxes.append(cbox)
            for tb in comp.get("textBoxes") or []:
                content_boxes.append(tb["bbox"])

        for seg in all_segments:
            x1, y1, x2, y2 = seg["coords"]
            mx, my = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            if bb["minX"] <= mx <= bb["maxX"] and bb["minY"] <= my <= bb["maxY"]:
                content_boxes.append({
                    "minX": min(x1, x2),
                    "maxX": max(x1, x2),
                    "minY": min(y1, y2),
                    "maxY": max(y1, y2),
                })

        for fl in resolved_flags:
            if bb["minX"] <= fl["x"] <= bb["maxX"] and bb["minY"] <= fl["y"] <= bb["maxY"]:
                fb = fl["bbox"]
                content_boxes.append({
                    "minX": min(fb["minX"], fl["x"]),
                    "maxX": max(fb["maxX"], fl["x"]),
                    "minY": min(fb["minY"], fl["y"]),
                    "maxY": max(fb["maxY"], fl["y"]),
                })

        for lb in resolved_labels:
            if bb["minX"] <= lb["x"] <= bb["maxX"] and bb["minY"] <= lb["y"] <= bb["maxY"]:
                lbb = lb["bbox"]
                content_boxes.append({
                    "minX": min(lbb["minX"], lb["x"]),
                    "maxX": max(lbb["maxX"], lb["x"]),
                    "minY": min(lbb["minY"], lb["y"]),
                    "maxY": max(lbb["maxY"], lb["y"]),
                })

        if not content_boxes:
            continue

        c_min_x = min(b["minX"] for b in content_boxes)
        c_max_x = max(b["maxX"] for b in content_boxes)
        c_min_y = min(b["minY"] for b in content_boxes)
        c_max_y = max(b["maxY"] for b in content_boxes)
        slack_x = eff_w - (c_max_x - c_min_x)
        slack_y = eff_h - (c_max_y - c_min_y)
        eff_cx = (eff_min_x + eff_max_x) / 2.0
        eff_cy = (eff_min_y + eff_max_y) / 2.0
        c_cx = (c_min_x + c_max_x) / 2.0
        c_cy = (c_min_y + c_max_y) / 2.0
        ratio_x = abs(c_cx - eff_cx) / eff_w
        ratio_y = abs(c_cy - eff_cy) / eff_h

        off_x = slack_x >= 80.0 and ratio_x > 0.16
        off_y = slack_y >= 80.0 and ratio_y > 0.16
        if off_x or off_y:
            shift_dx = round((eff_cx - c_cx) / 5.0) * 5.0 if slack_x >= 20.0 else 0.0
            shift_dy = round((eff_cy - c_cy) / 5.0) * 5.0 if slack_y >= 20.0 else 0.0
            errors.append({
                "code": "BLOCK_CONTENT_OFF_CENTER",
                "message": (
                    f"Circuit inside block '{blk['id']}' ({blk['title']}) is off-center "
                    f"(offsetX={ratio_x * 100:.0f}%, offsetY={ratio_y * 100:.0f}%, > 16% limit with "
                    f"slack={slack_x:.0f}x{slack_y:.0f}). Translate all block members/wires/flags/labels "
                    f"by (dx={shift_dx:+.0f}, dy={shift_dy:+.0f}) on the 5-unit grid to center cleanly."
                ),
                "blockId": blk["id"],
                "offsetXRatio": round(ratio_x, 3),
                "offsetYRatio": round(ratio_y, 3),
                "suggestedShift": {"dx": shift_dx, "dy": shift_dy},
            })

    # 9. Hard Gate: Pin fanout alignment on each side of a multi-pin component (UNALIGNED_PIN_FANOUT)
    for comp in comp_list:
        pins = comp.get("pins") or []
        if len(pins) < 3:
            continue
        cbox = comp.get("bodyBBox") or comp.get("fullBBox")
        side_fanouts: Dict[str, List[Dict[str, Any]]] = {"left": [], "right": [], "top": [], "bottom": []}
        for pin in pins:
            px, py = float(pin["x"]), float(pin["y"])
            # Find segments directly attached to this pin
            attached = []
            for seg in all_segments:
                sx1, sy1, sx2, sy2 = seg["coords"]
                at_s = math.hypot(sx1 - px, sy1 - py) <= 1.0
                at_e = math.hypot(sx2 - px, sy2 - py) <= 1.0
                if at_s or at_e:
                    ex, ey = (sx2, sy2) if at_s else (sx1, sy1)
                    attached.append((seg, ex, ey))
            if len(attached) != 1:
                continue
            seg, ex, ey = attached[0]
            dx_seg, dy_seg = ex - px, ey - py
            if abs(dy_seg) <= 1.0 and abs(dx_seg) > 1.0:
                side = "right" if dx_seg > 0 else "left"
            elif abs(dx_seg) <= 1.0 and abs(dy_seg) > 1.0:
                side = "top" if dy_seg > 0 else "bottom"
            else:
                continue

            # Only treat as a pure fanout stub if the far end does NOT continue into another wire or another component pin
            continues_wire = False
            for other in all_segments:
                if other is seg:
                    continue
                ox1, oy1, ox2, oy2 = other["coords"]
                if _point_on_ortho_segment(ex, ey, ox1, oy1, ox2, oy2)[0]:
                    continues_wire = True
                    break
            if continues_wire:
                continue

            # Must carry a NetLabel (or NetFlag) on this stub to be classified as a fanout stub
            stub_labels = [
                lb for lb in resolved_labels
                if _point_on_ortho_segment(lb["x"], lb["y"], *seg["coords"])[0]
                or math.hypot(lb["x"] - ex, lb["y"] - ey) <= 1.5
            ]
            if not stub_labels:
                continue

            end_axis = ex if side in ("left", "right") else ey
            lbl_axis = stub_labels[0]["x"] if side in ("left", "right") else stub_labels[0]["y"]
            side_fanouts[side].append({
                "pin": pin["pinNumber"],
                "pinName": pin.get("pinName", ""),
                "endAxis": round(end_axis, 1),
                "labelAxis": round(lbl_axis, 1),
                "net": stub_labels[0]["net"],
            })

        for side, items in side_fanouts.items():
            if len(items) < 2:
                continue
            end_vals = [it["endAxis"] for it in items]
            lbl_vals = [it["labelAxis"] for it in items]
            axis_name = "x" if side in ("left", "right") else "y"
            end_spread = max(end_vals) - min(end_vals)
            lbl_spread = max(lbl_vals) - min(lbl_vals)
            if end_spread > 1.0 or lbl_spread > 1.0:
                # Recommend aligning to the most frequent (mode) or median endpoint coordinate on 5-grid
                counts: Dict[float, int] = {}
                for v in end_vals:
                    counts[v] = counts.get(v, 0) + 1
                target_axis = max(counts.items(), key=lambda kv: (kv[1], -abs(kv[0])))[0]
                target_axis = round(target_axis / 5.0) * 5.0
                offenders = [
                    f"pin {it['pin']}({it['net']}): end_{axis_name}={it['endAxis']}, label_{axis_name}={it['labelAxis']}"
                    for it in items
                    if abs(it["endAxis"] - target_axis) > 1.0 or abs(it["labelAxis"] - target_axis) > 1.0
                ]
                errors.append({
                    "code": "UNALIGNED_PIN_FANOUT",
                    "message": (
                        f"Component '{comp['ref']}' ({comp['designator']}) {side}-side pin fanouts are not aligned "
                        f"(end_{axis_name} spread={end_spread:.0f}, label_{axis_name} spread={lbl_spread:.0f}). "
                        f"Align all {side}-side fanout wire endpoints & NetLabels to {axis_name}={target_axis:.0f}. "
                        f"Mismatched: {'; '.join(offenders[:6])}."
                    ),
                    "ref": comp["ref"],
                    "side": side,
                    "targetAxis": target_axis,
                })

    # 10. Validate global lower-left sheetNotes (must stay inside notesAreaBBox and not collide with blocks/title block)
    resolved_sheet_notes = resolve_sheet_notes(spec, sheet_profile)
    notes_area = sheet_profile["notesAreaBBox"]
    sheet_note_boxes: List[Dict[str, Any]] = []
    for sn in resolved_sheet_notes:
        snb = estimate_text_bbox(sn["text"], sn["x"], sn["y"], font_size=sn["fontSize"], align_mode=sn["alignMode"])
        if (
            snb["minX"] < notes_area["minX"] - EPS
            or snb["minY"] < notes_area["minY"] - EPS
            or snb["maxX"] > notes_area["maxX"] + EPS
            or snb["maxY"] > notes_area["maxY"] + EPS
        ):
            errors.append({
                "code": "SHEET_NOTE_OUT_OF_AREA",
                "message": (
                    f"sheetNotes[{sn['index']}] ('{sn['text'][:30]}') bbox {snb} exceeds lower-left "
                    f"notes area {notes_area}. Shorten or wrap the note within the lower-left blank zone."
                ),
                "noteIndex": sn["index"],
            })
        if _bbox_overlap(snb, sheet_title_block_bbox):
            errors.append({
                "code": "SHEET_NOTE_OUT_OF_AREA",
                "message": f"sheetNotes[{sn['index']}] overlaps lower-right title block {sheet_title_block_bbox}.",
                "noteIndex": sn["index"],
            })
        for blk in resolved_blocks:
            if _bbox_overlap(snb, blk["bbox"]):
                errors.append({
                    "code": "SHEET_NOTE_OUT_OF_AREA",
                    "message": f"sheetNotes[{sn['index']}] overlaps block '{blk['id']}' ({blk['title']}). Keep lower-left blank zone clear for sheetNotes.",
                    "noteIndex": sn["index"],
                    "blockId": blk["id"],
                })
        sheet_note_boxes.append({"index": sn["index"], "text": sn["text"], "bbox": snb})

    # Space utilization & oversized-sheet detection when blocks are used
    if resolved_blocks:
        # If all blocks sit cleanly above the lower-left blank zone (y >= titleBlock.maxY),
        # evaluate coverage against the upper main blocks area so leaving lower-left blank for sheetNotes is rewarded!
        all_above_notes = all(b["bbox"]["minY"] >= sheet_title_block_bbox["maxY"] - EPS for b in resolved_blocks)
        usable_area = sheet_profile["mainBlocksArea"] if all_above_notes else sheet_usable_area(sheet_profile)
        blocks_area = sum(
            (b["bbox"]["maxX"] - b["bbox"]["minX"]) * (b["bbox"]["maxY"] - b["bbox"]["minY"])
            for b in resolved_blocks
        )
        ratio = blocks_area / max(usable_area, 1.0)
        if ratio < 0.70:
            warnings.append({
                "code": "BLOCK_SPACE_UNDERUTILIZED",
                "message": f"Functional blocks cover only {ratio * 100:.1f}% of usable {sheet_size} area (<70%). Expand blocks to cleanly tile the {sheet_size} sheet.",
                "coverageRatio": round(ratio, 3),
                "sheetSize": sheet_size,
            })

        # In auto mode, warn if actual compact circuit fits comfortably in a smaller standard sheet
        if sheet_info["mode"] == "auto" and comp_list and sheet_size != "A4":
            c_boxes = [c["fullBBox"] or c["bodyBBox"] for c in comp_list if (c["fullBBox"] or c["bodyBBox"])]
            if c_boxes:
                c_min_x = min(b["minX"] for b in c_boxes)
                c_max_x = max(b["maxX"] for b in c_boxes)
                c_min_y = min(b["minY"] for b in c_boxes)
                c_max_y = max(b["maxY"] for b in c_boxes)
                comp_area_sum = sum(
                    max(0.0, b["maxX"] - b["minX"]) * max(0.0, b["maxY"] - b["minY"])
                    for b in c_boxes
                )
                compact_sheet = smallest_sheet_for_extent(c_max_x - c_min_x, c_max_y - c_min_y, pad=120.0)
                if SHEET_ORDER.index(compact_sheet) < SHEET_ORDER.index(sheet_size):
                    warnings.append({
                        "code": "OVERSIZED_SHEET_FOR_LAYOUT",
                        "message": (
                            f"Auto-matched {sheet_size} due to large block frames, but actual components "
                            f"(span {c_max_x - c_min_x:.0f}x{c_max_y - c_min_y:.0f}, symbol area {comp_area_sum:.0f}) "
                            f"fit inside smaller sheet {compact_sheet}. Layout compactly first, fit {compact_sheet}, then adjust block frames."
                        ),
                        "currentSheet": sheet_size,
                        "suggestedSheet": compact_sheet,
                    })

    ok = len(errors) == 0
    strict_ok = ok and len(warnings) == 0
    return {
        "ok": strict_ok if strict else ok,
        "strict": strict,
        "sheet": {
            "size": sheet_size,
            "mode": sheet_info["mode"],
            "symbolName": sheet_profile["symbolName"],
            "innerBBox": sheet_inner_bbox,
            "titleBlockBBox": sheet_title_block_bbox,
            "notesAreaBBox": sheet_profile["notesAreaBBox"],
            "mainBlocksAreaBBox": sheet_profile["mainBlocksAreaBBox"],
            "reason": sheet_info["reason"],
        },
        "errorCount": len(errors),
        "warningCount": len(warnings),
        "errors": errors,
        "warnings": warnings,
        "summary": {
            "sheetSize": sheet_size,
            "components": len(resolved_comps),
            "wireSegments": len(all_segments),
            "netFlags": len(spec.get("netFlags") or []),
            "netLabels": len(spec.get("netLabels") or []),
            "blocks": len(resolved_blocks),
            "blockTexts": len(all_block_texts),
            "sheetNotes": len(resolved_sheet_notes),
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="MyEDA L2 Offline Forward Schematic Linter")
    parser.add_argument("--spec", required=True, help="Path to schematic_spec.json")
    parser.add_argument("--truth", required=True, help="Path to truth_cache.json")
    parser.add_argument("--sheet", default=None, help="Sheet size override (auto|A4|A3|A2|A1); defaults to spec.sheetSize or auto")
    parser.add_argument("--min-clearance", type=float, default=20.0, help="Min component clearance in 10mil units")
    parser.add_argument("--strict", action="store_true", help="Treat warnings as blocking errors")
    args = parser.parse_args()

    spec = json.loads(Path(args.spec).read_text(encoding="utf-8"))
    truth = json.loads(Path(args.truth).read_text(encoding="utf-8"))
    res = lint_schematic_spec(spec, truth, min_clearance=args.min_clearance, strict=args.strict, sheet=args.sheet)
    print(json.dumps(res, ensure_ascii=False, indent=2))
    return 0 if res["ok"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
