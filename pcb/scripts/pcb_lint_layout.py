"""
MyEDA PCB L2 - Offline Layout Linter, Layer Decision & Compact Board-Outline Solver (pcb_lint_layout.py)
零第三方依赖（仅 Python 标准库），在写入嘉立创 PCB 前实现毫秒级布局硬拦截：
1. 层数智能决策：两层够用绝不上四层；用户指定则强制锁定
2. 源头强绑定核验：布局器件集合必须 100% 等于原理图原生转入的 PCB 器件集合
3. 默认单面（TopLayer）铁律：除非显式 allowDoubleSided=true，禁止放 BottomLayer
4. 真实封装物理防碰撞：按目标 (x, y, rotation) 变换官方 getPrimitivesBBox 精确检测重叠与装配间距
5. 紧凑自适应板框（默认 3mm 圆角）+ 自动四角 M3 NPTH 定位孔（含 6.4mm 螺丝帽禁布区碰撞拦截）
6. 去耦电容物理贴近 IC 电源脚校验 + 飞线总长与板面利用率评估
"""

from __future__ import annotations

import argparse
import json
import math
import re
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

EPS = 1e-4
_GND_NETS = {"GND", "AGND", "DGND", "PGND", "VSS", "GND_REF", "GNDA", "GNDD"}
_HIGH_SPEED_PAT = re.compile(r"(?:DDR|HDMI|MIPI|RGMII|RMII|ETH_|USB_D[PN]|PCIE|LVDS|SDIO)", re.I)
_RST_NET_PAT = re.compile(r"^(?:N?RST|RESET|N?RESET|MCU_RST|SYS_RST)$", re.I)
_XTAL_NET_PAT = re.compile(r"(?:XTAL|OSC|HSE|LSE|XIN|XOUT)", re.I)
_EDGE_CONN_PAT = re.compile(r"(?:TYPE-?C|USB|MICRO-?USB|MINI-?USB|KF301|TERMINAL|DC-?JACK|RJ45|SD_?CARD|TF_?CARD|HDMI)", re.I)
_HEADER_PAT = re.compile(r"(?:HDR-|HEADER|PINHEADER|FEMALE-?HEADER|排针|排母)", re.I)
_SWITCH_PAT = re.compile(r"(?:SW-|SWITCH|TACT|KEY|BUTTON|SS-)", re.I)
_SLIDE_SW_PAT = re.compile(r"(?:SS-|SLIDE|TOGGLE|MSK|拨动)", re.I)
_CRYSTAL_PAT = re.compile(r"(?:CRYSTAL|XTAL|OSC|HC-?49|SMD-?3225|SMD-?5032)", re.I)


def decide_layer_count(
    pcb_truth: Dict[str, Any],
    requested_layers: Optional[int] = None,
) -> Dict[str, Any]:
    """
    Decide copper layer count:
    - If user explicitly requested (2/4/6...), lock it.
    - Otherwise follow '2-layer whenever sufficient': default 2, upgrade to 4 only for dense/high-speed boards.
    """
    if requested_layers is not None:
        n = int(requested_layers)
        if n < 2 or n > 32 or n % 2 != 0:
            raise ValueError(f"Unsupported layer count: {n}. Must be even integer in [2, 32].")
        return {"layers": n, "mode": "explicit", "reason": f"Explicitly locked to {n}-layer board by user/spec."}

    comps = pcb_truth.get("components") or []
    nets = pcb_truth.get("nets") or []
    comp_count = len(comps)
    max_pads = max((int(c.get("padCount") or len(c.get("pads") or [])) for c in comps), default=0)
    has_bga = any("bga" in str(c.get("footprintName") or "").lower() for c in comps)
    high_speed_hits = [n for n in nets if _HIGH_SPEED_PAT.search(str(n))]

    if has_bga or max_pads >= 100 or comp_count > 110 or len(high_speed_hits) >= 6:
        return {
            "layers": 4,
            "mode": "auto",
            "reason": (
                f"Auto-selected 4-layer board (comps={comp_count}, maxPads={max_pads}, "
                f"bga={has_bga}, highSpeedNets={len(high_speed_hits)})."
            ),
        }
    return {
        "layers": 2,
        "mode": "auto",
        "reason": f"Auto-selected 2-layer board (sufficient for {comp_count} components, max {max_pads} pads).",
    }


def _rotate_point(lx: float, ly: float, deg: float) -> Tuple[float, float]:
    rad = math.radians(deg)
    c, s = math.cos(rad), math.sin(rad)
    return (lx * c - ly * s, lx * s + ly * c)


def _transform_component_bbox(
    truth_comp: Dict[str, Any],
    target_x: float,
    target_y: float,
    target_rot: float,
) -> Dict[str, float]:
    """Transform the component's real local bbox from truth rotation to target (x, y, rotation) in mm."""
    bb = truth_comp.get("bbox")
    if not bb:
        # Conservative fallback 3mm x 3mm if bbox unavailable
        return {
            "minX": round(target_x - 1.5, 4),
            "minY": round(target_y - 1.5, 4),
            "maxX": round(target_x + 1.5, 4),
            "maxY": round(target_y + 1.5, 4),
        }
    orig_rot = float(truth_comp.get("rotation") or 0.0)
    delta_rot = float(target_rot) - orig_rot
    corners = [
        (float(bb["localMinX"]), float(bb["localMinY"])),
        (float(bb["localMaxX"]), float(bb["localMinY"])),
        (float(bb["localMaxX"]), float(bb["localMaxY"])),
        (float(bb["localMinX"]), float(bb["localMaxY"])),
    ]
    xs, ys = [], []
    for lx, ly in corners:
        rx, ry = _rotate_point(lx, ly, delta_rot)
        xs.append(target_x + rx)
        ys.append(target_y + ry)
    return {
        "minX": round(min(xs), 4),
        "minY": round(min(ys), 4),
        "maxX": round(max(xs), 4),
        "maxY": round(max(ys), 4),
    }


def _transform_component_pads(
    truth_comp: Dict[str, Any],
    target_x: float,
    target_y: float,
    target_rot: float,
) -> List[Dict[str, Any]]:
    """Transform each pad's local coordinate from truth rotation to target (x, y, rotation) in mm."""
    orig_rot = float(truth_comp.get("rotation") or 0.0)
    delta_rot = float(target_rot) - orig_rot
    out: List[Dict[str, Any]] = []
    for p in truth_comp.get("pads") or []:
        lx = float(p.get("localX", 0.0))
        ly = float(p.get("localY", 0.0))
        rx, ry = _rotate_point(lx, ly, delta_rot)
        out.append({
            "padNumber": str(p.get("padNumber") or ""),
            "net": str(p.get("net") or "").strip(),
            "layer": int(p.get("layer") or 1),
            "x": round(target_x + rx, 4),
            "y": round(target_y + ry, 4),
        })
    return out


def _estimate_component_height_mm(item: Dict[str, Any]) -> float:
    """Conservative component height estimate (mm) for 2.5D mechanical keepout interference checks."""
    if item.get("heightMm") is not None:
        return float(item["heightMm"])
    fp = f"{item.get('footprintName', '')} {item.get('name', '')}".upper()
    des = str(item.get("designator") or "").upper()
    if item.get("isThroughHole") or _HEADER_PAT.search(fp) or re.match(r"^(?:H|J|P)\d+", des):
        return 8.5
    if _SLIDE_SW_PAT.search(fp):
        return 5.0
    if _SWITCH_PAT.search(fp) or re.match(r"^(?:SW|KEY)\d+", des):
        return 4.3
    if _EDGE_CONN_PAT.search(fp) or des.startswith("USB"):
        return 3.5
    if "ELECTRO" in fp or "CAP-TH" in fp or "SMD_D" in fp:
        return 8.0
    if _CRYSTAL_PAT.search(fp) or re.match(r"^(?:Y|X)\d+", des):
        return 3.5
    if "SOT-223" in fp or "TO-252" in fp:
        return 1.8
    if "LQFP" in fp or "QFN" in fp or "SOIC" in fp or "SOP" in fp or "TSSOP" in fp:
        return 1.6
    if "LED" in fp or des.startswith("LED"):
        return 1.1
    return 1.0  # Standard 0402/0603/0805/1206 SMD passives


def _nearest_board_edge(
    bbox: Dict[str, float],
    b_min_x: float,
    b_max_x: float,
    b_min_y: float,
    b_max_y: float,
) -> Tuple[str, float]:
    dists = {
        "left": max(0.0, bbox["minX"] - b_min_x),
        "right": max(0.0, b_max_x - bbox["maxX"]),
        "bottom": max(0.0, bbox["minY"] - b_min_y),
        "top": max(0.0, b_max_y - bbox["maxY"]),
    }
    edge = min(dists, key=lambda k: dists[k])
    return edge, round(dists[edge], 3)


def _bbox_overlap(a: Dict[str, float], b: Dict[str, float], margin: float = 0.0) -> bool:
    return (
        a["minX"] < b["maxX"] + margin - EPS
        and a["maxX"] > b["minX"] - margin + EPS
        and a["minY"] < b["maxY"] + margin - EPS
        and a["maxY"] > b["minY"] - margin + EPS
    )


def _bbox_distance(a: Dict[str, float], b: Dict[str, float]) -> float:
    dx = max(0.0, max(a["minX"] - b["maxX"], b["minX"] - a["maxX"]))
    dy = max(0.0, max(a["minY"] - b["maxY"], b["minY"] - a["maxY"]))
    return math.hypot(dx, dy)


def _rect_circle_distance(box: Dict[str, float], cx: float, cy: float) -> float:
    nearest_x = min(max(cx, box["minX"]), box["maxX"])
    nearest_y = min(max(cy, box["minY"]), box["maxY"])
    return math.hypot(cx - nearest_x, cy - nearest_y)


def _is_power_net(net: str) -> bool:
    nu = net.strip().upper()
    if not nu or nu in _GND_NETS:
        return False
    return (
        nu.startswith(("VCC", "VDD", "AVDD", "DVDD", "VBUS", "VIN", "VOUT", "VBAT", "VSYS", "+"))
        or bool(re.match(r"^(?:\d+(?:\.\d+)?V\d*|V\d+(?:\.\d+)?)$", nu))
    )


def _parse_capacitance_pf(text: str) -> Optional[float]:
    """Parse capacitance value string (e.g. '10uF', '100nF', '4.7uF', '47pF', '0.1uF') into picofarads (pF)."""
    if not text:
        return None
    m = re.search(r"(\d+(?:\.\d+)?)\s*(p|n|u|µ|μ|m)?\s*f\b", str(text), re.I)
    if not m:
        return None
    val = float(m.group(1))
    unit = (m.group(2) or "").lower()
    mult = {
        "p": 1.0,
        "n": 1e3,
        "u": 1e6,
        "µ": 1e6,
        "μ": 1e6,
        "m": 1e9,
        "": 1e12,
    }.get(unit, 1.0)
    return val * mult


def resolve_board_and_holes(
    spec: Dict[str, Any],
    pcb_truth: Dict[str, Any],
    placed_boxes: List[Dict[str, float]],
    board_override: Optional[Tuple[float, float]] = None,
) -> Tuple[Dict[str, Any], List[Dict[str, Any]]]:
    """
    Resolve board outline (mm, default 3mm corner radius) and corner M3 NPTH mounting holes:
    - Explicit size (board_override or spec['boardOutline']) -> locked.
    - Auto -> derive tightest 5mm-aligned rectangle around placed components + safe margin for corner M3 holes.
    - If schematic already contains mounting hole components (H1~H4), do NOT add duplicate NPTH holes.
    """
    corner_r = float((spec.get("boardOutline") or {}).get("cornerRadius", 3.0))
    auto_holes_enabled = bool(spec.get("autoMountingHoles", True)) and not bool(
        pcb_truth.get("hasSchematicMountingHoles", False)
    )
    hole_dia = float(spec.get("mountingHoleDiameter", 3.2))
    hole_edge_inset = float(spec.get("mountingHoleInset", 4.5))  # center 4.5mm from edges (>= 4mm safe for M3)

    explicit_bo = spec.get("boardOutline")
    if board_override is not None:
        bw, bh = float(board_override[0]), float(board_override[1])
        bx = float((explicit_bo or {}).get("x", 0.0))
        by = float((explicit_bo or {}).get("y", 0.0))
        board = {
            "x": round(bx, 3),
            "y": round(by, 3),
            "width": round(bw, 3),
            "height": round(bh, 3),
            "cornerRadius": corner_r,
            "mode": "explicit",
        }
    elif isinstance(explicit_bo, dict) and explicit_bo.get("width") and explicit_bo.get("height"):
        board = {
            "x": round(float(explicit_bo.get("x", 0.0)), 3),
            "y": round(float(explicit_bo.get("y", 0.0)), 3),
            "width": round(float(explicit_bo["width"]), 3),
            "height": round(float(explicit_bo["height"]), 3),
            "cornerRadius": corner_r,
            "mode": "explicit",
        }
    else:
        # Auto compact board outline derived from actual placed component envelope
        if placed_boxes:
            min_x = min(b["minX"] for b in placed_boxes)
            max_x = max(b["maxX"] for b in placed_boxes)
            min_y = min(b["minY"] for b in placed_boxes)
            max_y = max(b["maxY"] for b in placed_boxes)
        else:
            min_x, max_x, min_y, max_y = 0.0, 40.0, 0.0, 30.0

        # Leave clean edge margin (extra margin if auto corner M3 holes are placed)
        pad = 6.5 if auto_holes_enabled else 3.0
        raw_w = max(25.0, (max_x - min_x) + 2.0 * pad)
        raw_h = max(20.0, (max_y - min_y) + 2.0 * pad)
        # Snap to clean 5mm increments for tidy manufacturing dimensions
        w = math.ceil(raw_w / 5.0) * 5.0
        h = math.ceil(raw_h / 5.0) * 5.0
        cx = (min_x + max_x) / 2.0
        cy = (min_y + max_y) / 2.0
        board = {
            "x": round(cx - w / 2.0, 3),
            "y": round(cy - h / 2.0, 3),
            "width": round(w, 3),
            "height": round(h, 3),
            "cornerRadius": corner_r,
            "mode": "auto",
        }

    holes: List[Dict[str, Any]] = []
    if auto_holes_enabled:
        bx, by, bw, bh = board["x"], board["y"], board["width"], board["height"]
        if bw >= 20.0 and bh >= 20.0:
            coords = [
                (bx + hole_edge_inset, by + hole_edge_inset),
                (bx + bw - hole_edge_inset, by + hole_edge_inset),
                (bx + hole_edge_inset, by + bh - hole_edge_inset),
                (bx + bw - hole_edge_inset, by + bh - hole_edge_inset),
            ]
            for idx, (hx, hy) in enumerate(coords):
                holes.append({
                    "id": f"MYEDA_MH{idx + 1}",
                    "x": round(hx, 3),
                    "y": round(hy, 3),
                    "holeDiameter": hole_dia,
                    "padDiameter": hole_dia,
                    "keepoutRadius": round(hole_dia / 2.0 + 1.6, 3),  # ~3.2mm radius (6.4mm screw-head keepout)
                })
    return board, holes


def lint_pcb_layout(
    spec: Dict[str, Any],
    pcb_truth: Dict[str, Any],
    min_clearance_mm: float = 0.35,
    board_override: Optional[Tuple[float, float]] = None,
    layer_override: Optional[int] = None,
) -> Dict[str, Any]:
    """Run full L2 offline PCB layout checks (zero rendering needed)."""
    errors: List[Dict[str, Any]] = []
    warnings: List[Dict[str, Any]] = []

    req_layers = layer_override if layer_override is not None else spec.get("layers")
    layer_info = decide_layer_count(pcb_truth, requested_layers=req_layers)
    allow_double_sided = bool(spec.get("allowDoubleSided", False))

    truth_by_des: Dict[str, Dict[str, Any]] = {}
    for c in pcb_truth.get("components") or []:
        des = str(c.get("designator") or "").strip()
        if des:
            truth_by_des[des] = c

    placements = spec.get("placements") or []
    placed_map: Dict[str, Dict[str, Any]] = {}
    resolved: List[Dict[str, Any]] = []

    for pl in placements:
        des = str(pl.get("designator") or "").strip()
        if not des:
            errors.append({"code": "INVALID_PLACEMENT", "message": "Placement entry missing 'designator'."})
            continue
        if des in placed_map:
            errors.append({"code": "DUPLICATE_PLACEMENT", "message": f"Duplicate placement for '{des}'."})
            continue
        if des not in truth_by_des:
            errors.append({
                "code": "UNKNOWN_COMPONENT_IN_LAYOUT",
                "message": (
                    f"Component '{des}' does not exist in native schematic-imported PCB truth! "
                    "Never fabricate parts outside the schematic."
                ),
                "designator": des,
            })
            continue

        t_comp = truth_by_des[des]
        x = float(pl["x"])
        y = float(pl["y"])
        rot = float(pl.get("rotation", 0.0))
        layer_str = str(pl.get("layer") or "TOP").strip().upper()
        layer_id = 2 if layer_str in ("BOTTOM", "2", "BOT") else 1
        if layer_id == 2 and not allow_double_sided:
            errors.append({
                "code": "BOTTOM_LAYER_DISALLOWED",
                "message": (
                    f"Component '{des}' placed on BOTTOM layer, but single-sided TopLayer placement is enforced "
                    "(set allowDoubleSided=true only when user explicitly requests double-sided SMT)."
                ),
                "designator": des,
            })

        bbox = _transform_component_bbox(t_comp, x, y, rot)
        world_pads = _transform_component_pads(t_comp, x, y, rot)
        item = {
            "designator": des,
            "primitiveId": t_comp.get("primitiveId"),
            "name": t_comp.get("name", ""),
            "value": str(pl.get("value") or t_comp.get("value") or t_comp.get("name") or "").strip(),
            "footprintName": t_comp.get("footprintName", ""),
            "x": x,
            "y": y,
            "rotation": rot,
            "layer": layer_id,
            "isThroughHole": bool(t_comp.get("isThroughHole", False)),
            "edgeConnector": bool(pl.get("edgeConnector", False)),
            "internalHeader": bool(pl.get("internalHeader", False)),
            "isResetKey": bool(pl.get("isResetKey", False)),
            "facing": str(pl.get("facing") or "").strip().lower() or None,
            "group": str(pl.get("group") or "").strip().lower() or None,
            "heightMm": pl.get("heightMm"),
            "bbox": bbox,
            "pads": world_pads,
        }
        placed_map[des] = item
        resolved.append(item)

    # Check every schematic-imported component is accounted for
    for des in truth_by_des:
        if des not in placed_map:
            errors.append({
                "code": "MISSING_COMPONENT_IN_LAYOUT",
                "message": f"Schematic-imported PCB component '{des}' is missing from pcb_layout_spec.json.",
                "designator": des,
            })

    board, holes = resolve_board_and_holes(
        spec,
        pcb_truth,
        [r["bbox"] for r in resolved],
        board_override=board_override,
    )

    # 1. Board outline containment check (supports controlled overhang on outward edge of external connectors)
    b_min_x, b_max_x = board["x"], board["x"] + board["width"]
    b_min_y, b_max_y = board["y"], board["y"] + board["height"]
    for r in resolved:
        bb = r["bbox"]
        fp_text = f"{r['footprintName']} {r['name']}"
        is_ext_conn = bool(_EDGE_CONN_PAT.search(fp_text) or r["designator"].upper().startswith("USB"))
        facing = r.get("facing")

        if r["edgeConnector"] and is_ext_conn and facing in ("left", "right", "top", "bottom"):
            # Outward socket edge may overhang up to 2.0mm beyond board outline,
            # while ALL copper pads must remain strictly inside the board (>= 0.35mm from board edge)!
            max_overhang = 2.0
            min_x_lim = b_min_x - max_overhang if facing == "left" else b_min_x + 0.35
            max_x_lim = b_max_x + max_overhang if facing == "right" else b_max_x - 0.35
            min_y_lim = b_min_y - max_overhang if facing == "bottom" else b_min_y + 0.35
            max_y_lim = b_max_y + max_overhang if facing == "top" else b_max_y - 0.35
            if (
                bb["minX"] < min_x_lim - EPS
                or bb["maxX"] > max_x_lim + EPS
                or bb["minY"] < min_y_lim - EPS
                or bb["maxY"] > max_y_lim + EPS
            ):
                errors.append({
                    "code": "COMPONENT_OUT_OF_BOARD",
                    "message": (
                        f"Connector '{r['designator']}' bbox {bb} exceeds allowed board outline / "
                        f"{max_overhang}mm outward overhang on '{facing}' edge."
                    ),
                    "designator": r["designator"],
                })
            # Verify every copper pad stays safely inside board (>= 0.35mm) so DRC Safe Spacing never fails
            for p in r["pads"]:
                if (
                    p["x"] < b_min_x + 0.35 - EPS
                    or p["x"] > b_max_x - 0.35 + EPS
                    or p["y"] < b_min_y + 0.35 - EPS
                    or p["y"] > b_max_y - 0.35 + EPS
                ):
                    errors.append({
                        "code": "COMPONENT_OUT_OF_BOARD",
                        "message": (
                            f"Connector '{r['designator']}' pad {p['padNumber']} at ({p['x']},{p['y']}) "
                            f"is too close to / outside board edge (keep pads >= 0.35mm inside board)."
                        ),
                        "designator": r["designator"],
                    })
                    break
        else:
            edge_margin = 0.35 if r["edgeConnector"] else 1.0
            if (
                bb["minX"] < b_min_x + edge_margin - EPS
                or bb["maxX"] > b_max_x - edge_margin + EPS
                or bb["minY"] < b_min_y + edge_margin - EPS
                or bb["maxY"] > b_max_y - edge_margin + EPS
            ):
                errors.append({
                    "code": "COMPONENT_OUT_OF_BOARD",
                    "message": (
                        f"Component '{r['designator']}' bbox {bb} violates board outline "
                        f"[{b_min_x},{b_max_x}]x[{b_min_y},{b_max_y}] (edge margin {edge_margin}mm)."
                    ),
                    "designator": r["designator"],
                })

    # 2. Component-to-component physical collision & clearance check
    for i in range(len(resolved)):
        for j in range(i + 1, len(resolved)):
            a, b = resolved[i], resolved[j]
            same_side_or_tht = (a["layer"] == b["layer"]) or a["isThroughHole"] or b["isThroughHole"]
            if not same_side_or_tht:
                continue
            if _bbox_overlap(a["bbox"], b["bbox"], margin=0.0):
                errors.append({
                    "code": "COMPONENT_OVERLAP",
                    "message": (
                        f"Physical footprint collision between '{a['designator']}' ({a['footprintName']}) "
                        f"and '{b['designator']}' ({b['footprintName']})!"
                    ),
                    "designators": [a["designator"], b["designator"]],
                })
            else:
                dist = _bbox_distance(a["bbox"], b["bbox"])
                if dist < min_clearance_mm:
                    errors.append({
                        "code": "COMPONENT_CLEARANCE_TOO_TIGHT",
                        "message": (
                            f"Assembly clearance between '{a['designator']}' and '{b['designator']}' "
                            f"is {dist:.2f}mm (< {min_clearance_mm}mm minimum)."
                        ),
                        "designators": [a["designator"], b["designator"]],
                        "clearanceMm": round(dist, 3),
                    })

    # 3. Corner M3 mounting hole keepout collision check (penetrates both layers)
    for r in resolved:
        for mh in holes:
            d = _rect_circle_distance(r["bbox"], mh["x"], mh["y"])
            if d < mh["keepoutRadius"] - EPS:
                errors.append({
                    "code": "COMPONENT_HITS_MOUNTING_HOLE",
                    "message": (
                        f"Component '{r['designator']}' intrudes into mounting hole {mh['id']} "
                        f"keepout (dist={d:.2f}mm < {mh['keepoutRadius']}mm at ({mh['x']},{mh['y']}))."
                    ),
                    "designator": r["designator"],
                    "holeId": mh["id"],
                })

    # 4. Decoupling capacitor proximity to IC power pin (<= 10mm)
    ics = [
        r for r in resolved
        if len(r["pads"]) >= 4 and not re.match(r"^(?:J|P|H|SW|KEY|LED|CN)\d*", r["designator"], re.I)
    ]
    ic_power_nets = {
        ic["designator"]: {str(p.get("net") or "").strip().upper() for p in ic["pads"] if _is_power_net(str(p.get("net") or ""))}
        for ic in ics
    }
    for r in resolved:
        if len(r["pads"]) != 2 or not re.match(r"^E?C\d+", r["designator"], re.I):
            continue
        p_nets = [str(p.get("net") or "").strip().upper() for p in r["pads"]]
        has_gnd = any(n in _GND_NETS for n in p_nets)
        pwr = next((n for n in p_nets if _is_power_net(n)), None)
        if not (has_gnd and pwr):
            continue
        matching_ics = [ic for ic in ics if pwr in ic_power_nets[ic["designator"]]]
        if not matching_ics:
            continue
        nearest_ic = min(matching_ics, key=lambda ic: _bbox_distance(r["bbox"], ic["bbox"]))
        dist_ic = _bbox_distance(r["bbox"], nearest_ic["bbox"])
        if dist_ic > 12.0:
            warnings.append({
                "code": "DECOUPLING_CAP_FAR_FROM_IC",
                "message": (
                    f"Decoupling cap '{r['designator']}' on '{pwr}' is {dist_ic:.1f}mm from "
                    f"'{nearest_ic['designator']}' (> 12mm). Pull it closer to the IC power pin."
                ),
                "designator": r["designator"],
                "icDesignator": nearest_ic["designator"],
                "distanceMm": round(dist_ic, 2),
            })

    # R1 & R2. Edge placement (headers, non-reset keys/switches, external connectors) & outward facing check
    for r in resolved:
        des = r["designator"]
        fp_text = f"{r['footprintName']} {r['name']}"
        bb = r["bbox"]
        bw = bb["maxX"] - bb["minX"]
        bh = bb["maxY"] - bb["minY"]
        near_edge, edge_dist = _nearest_board_edge(bb, b_min_x, b_max_x, b_min_y, b_max_y)
        pad_nets = [p["net"] for p in r["pads"] if p["net"]]

        is_ext_conn = bool(_EDGE_CONN_PAT.search(fp_text) or des.upper().startswith("USB"))
        is_header = bool((_HEADER_PAT.search(fp_text) or re.match(r"^(?:H|J|P)\d+", des, re.I)) and not is_ext_conn)
        is_switch = bool(_SWITCH_PAT.search(fp_text) or re.match(r"^(?:SW|KEY)\d+", des, re.I))
        is_reset_key = is_switch and (r["isResetKey"] or any(_RST_NET_PAT.match(n) for n in pad_nets))
        is_slide_sw = is_switch and bool(_SLIDE_SW_PAT.search(fp_text) or len(r["pads"]) >= 5)

        if is_ext_conn:
            if edge_dist > 1.5:
                errors.append({
                    "code": "EDGE_PLACEMENT_VIOLATION",
                    "message": (
                        f"External connector '{des}' ({r['footprintName']}) is {edge_dist:.2f}mm from nearest "
                        f"board edge '{near_edge}' (> 1.5mm). Place external connectors flush along the board edge."
                    ),
                    "designator": des,
                    "nearestEdge": near_edge,
                    "edgeDistMm": edge_dist,
                })
            # Outward facing check via signal-pad centroid vs footprint center (pads sit inboard, opening faces out)
            if r["facing"] and r["facing"] != near_edge:
                errors.append({
                    "code": "CONNECTOR_FACING_INWARD",
                    "message": (
                        f"Connector '{des}' declares facing='{r['facing']}', but its nearest board edge is '{near_edge}'."
                    ),
                    "designator": des,
                })
            sig_pads = [p for p in r["pads"] if p["net"] and p["net"].upper() not in _GND_NETS]
            if len(sig_pads) >= 2:
                pad_cx = sum(p["x"] for p in sig_pads) / len(sig_pads)
                pad_cy = sum(p["y"] for p in sig_pads) / len(sig_pads)
                box_cx = (bb["minX"] + bb["maxX"]) / 2.0
                box_cy = (bb["minY"] + bb["maxY"]) / 2.0
                inward_ok = True
                if near_edge == "left" and (pad_cx - box_cx) < -0.4:
                    inward_ok = False
                elif near_edge == "right" and (pad_cx - box_cx) > 0.4:
                    inward_ok = False
                elif near_edge == "bottom" and (pad_cy - box_cy) < -0.4:
                    inward_ok = False
                elif near_edge == "top" and (pad_cy - box_cy) > 0.4:
                    inward_ok = False
                if not inward_ok:
                    errors.append({
                        "code": "CONNECTOR_FACING_INWARD",
                        "message": (
                            f"Connector '{des}' ({r['footprintName']}) on '{near_edge}' edge appears rotated inward "
                            f"(signal pads sit closer to board edge than body center). Rotate '{des}' by 180 deg so the socket faces outward!"
                        ),
                        "designator": des,
                        "nearestEdge": near_edge,
                    })

        elif is_switch and not is_reset_key:
            max_sw_dist = 2.5 if is_slide_sw else 4.5
            if edge_dist > max_sw_dist:
                errors.append({
                    "code": "EDGE_PLACEMENT_VIOLATION",
                    "message": (
                        f"User switch/key '{des}' is {edge_dist:.2f}mm from nearest edge '{near_edge}' "
                        f"(> {max_sw_dist}mm). Place non-reset switches/keys near the board edge for easy access."
                    ),
                    "designator": des,
                    "nearestEdge": near_edge,
                    "edgeDistMm": edge_dist,
                })

        elif is_header and not r["internalHeader"] and len(r["pads"]) >= 6:
            if edge_dist > 3.5:
                errors.append({
                    "code": "EDGE_PLACEMENT_VIOLATION",
                    "message": (
                        f"Main pin header '{des}' ({len(r['pads'])}P) is {edge_dist:.2f}mm from nearest edge "
                        f"'{near_edge}' (> 3.5mm). Place main headers along the outer board edge."
                    ),
                    "designator": des,
                    "nearestEdge": near_edge,
                    "edgeDistMm": edge_dist,
                })
            # Main header long axis should run parallel to at least one adjacent board edge (within 3.5mm)
            adj_edges = {
                "left": max(0.0, bb["minX"] - b_min_x),
                "right": max(0.0, b_max_x - bb["maxX"]),
                "bottom": max(0.0, bb["minY"] - b_min_y),
                "top": max(0.0, b_max_y - bb["maxY"]),
            }
            parallel_ok = any(
                d <= 3.5 and ((e in ("top", "bottom") and bw >= bh) or (e in ("left", "right") and bh >= bw))
                for e, d in adj_edges.items()
            )
            if not parallel_ok:
                errors.append({
                    "code": "EDGE_PLACEMENT_VIOLATION",
                    "message": (
                        f"Main pin header '{des}' ({bw:.1f}x{bh:.1f}mm) is perpendicular to its nearest edge '{near_edge}'. "
                        f"Rotate '{des}' so its long axis runs parallel to the '{near_edge}' edge."
                    ),
                    "designator": des,
                    "nearestEdge": near_edge,
                })

    # R3. Crystal & load capacitors must sit tight against MCU XTAL/OSC pins (topology-based, works even with anonymous $1N* nets!)
    xtal_comps = [
        r for r in resolved
        if (_CRYSTAL_PAT.search(f"{r['footprintName']} {r['name']}") or re.match(r"^(?:Y|X)\d+", r["designator"], re.I))
        and any(p["net"] and p["net"].upper() not in _GND_NETS for p in r["pads"])
    ]
    for xt in xtal_comps:
        xt_pads = [p for p in xt["pads"] if p["net"] and p["net"].upper() not in _GND_NETS]
        xt_nets = {p["net"].upper() for p in xt_pads}
        # Find MCU sharing XTAL nets
        target_mcus = [
            ic for ic in ics
            if len(ic["pads"]) >= 8
            and any(p["net"].upper() in xt_nets for p in ic["pads"] if p["net"])
        ]
        if target_mcus:
            mcu = target_mcus[0]
            pair_dists = []
            for xp in xt_pads:
                m_pads = [mp for mp in mcu["pads"] if mp["net"].upper() == xp["net"].upper()]
                if m_pads:
                    pair_dists.append(min(math.hypot(xp["x"] - mp["x"], xp["y"] - mp["y"]) for mp in m_pads))
            if pair_dists:
                max_pad_dist = max(pair_dists)
                if max_pad_dist > 10.5:
                    errors.append({
                        "code": "CRYSTAL_TOO_FAR_FROM_MCU",
                        "message": (
                            f"Crystal '{xt['designator']}' pad-to-MCU XTAL pin distance is {max_pad_dist:.1f}mm "
                            f"(> 10.5mm limit from '{mcu['designator']}'). Place crystal directly beside MCU XTAL pins."
                        ),
                        "designator": xt["designator"],
                        "mcuDesignator": mcu["designator"],
                        "distanceMm": round(max_pad_dist, 2),
                    })
        # Check load capacitors on the same XTAL nets
        for r in resolved:
            if r is xt or len(r["pads"]) != 2 or not re.match(r"^E?C\d+", r["designator"], re.I):
                continue
            r_nets = {p["net"].upper() for p in r["pads"] if p["net"]}
            if r_nets & xt_nets:
                d_cap = _bbox_distance(r["bbox"], xt["bbox"])
                if d_cap > 5.0:
                    errors.append({
                        "code": "CRYSTAL_TOO_FAR_FROM_MCU",
                        "message": (
                            f"Crystal load cap '{r['designator']}' is {d_cap:.1f}mm from crystal '{xt['designator']}' "
                            f"(> 5.0mm). Move '{r['designator']}' right next to '{xt['designator']}'."
                        ),
                        "designator": r["designator"],
                        "crystalDesignator": xt["designator"],
                        "distanceMm": round(d_cap, 2),
                    })

    # R4. Modular power-section clustering check (when placements carry group='power')
    power_members = [r for r in resolved if r.get("group") == "power"]
    if len(power_members) >= 3:
        p_min_x = min(r["bbox"]["minX"] for r in power_members)
        p_max_x = max(r["bbox"]["maxX"] for r in power_members)
        p_min_y = min(r["bbox"]["minY"] for r in power_members)
        p_max_y = max(r["bbox"]["maxY"] for r in power_members)
        if (p_max_x - p_min_x) > board["width"] * 0.72 and (p_max_y - p_min_y) > board["height"] * 0.72:
            errors.append({
                "code": "MODULE_LAYOUT_VIOLATION",
                "message": (
                    f"Power module spans {p_max_x - p_min_x:.1f}x{p_max_y - p_min_y:.1f}mm across >72% of board "
                    f"({board['width']}x{board['height']}mm). Cluster power parts cleanly on one side of the board."
                ),
                "group": "power",
            })
        power_ics = [r for r in power_members if re.match(r"^U\d+", r["designator"], re.I)]
        if power_ics:
            for r in power_members:
                if len(r["pads"]) == 2 and re.match(r"^E?C\d+", r["designator"], re.I):
                    d_pic = min(_bbox_distance(r["bbox"], pic["bbox"]) for pic in power_ics)
                    if d_pic > 4.5:
                        errors.append({
                            "code": "MODULE_LAYOUT_VIOLATION",
                            "message": (
                                f"Power filter cap '{r['designator']}' is {d_pic:.1f}mm from power IC "
                                f"'{power_ics[0]['designator']}' (> 4.5mm). Place LDO/DCDC input & output caps tightly beside the regulator pins."
                            ),
                            "designator": r["designator"],
                            "group": "power",
                        })

    # R6. Aesthetic symmetry: matching opposite-edge main headers must align & stay centered
    main_headers_by_edge: Dict[str, List[Dict[str, Any]]] = {"top": [], "bottom": [], "left": [], "right": []}
    user_tact_keys: List[Dict[str, Any]] = []
    for r in resolved:
        des = r["designator"]
        fp_text = f"{r['footprintName']} {r['name']}"
        pad_nets = [p["net"] for p in r["pads"] if p["net"]]
        is_ext_conn = bool(_EDGE_CONN_PAT.search(fp_text) or des.upper().startswith("USB"))
        is_header = bool((_HEADER_PAT.search(fp_text) or re.match(r"^(?:H|J|P)\d+", des, re.I)) and not is_ext_conn)
        is_switch = bool(_SWITCH_PAT.search(fp_text) or re.match(r"^(?:SW|KEY)\d+", des, re.I))
        is_reset_key = is_switch and (r["isResetKey"] or any(_RST_NET_PAT.match(n) for n in pad_nets))
        is_slide_sw = is_switch and bool(_SLIDE_SW_PAT.search(fp_text) or len(r["pads"]) >= 5)

        if is_header and not r["internalHeader"] and len(r["pads"]) >= 6:
            near_e, e_dist = _nearest_board_edge(r["bbox"], b_min_x, b_max_x, b_min_y, b_max_y)
            if e_dist <= 3.5:
                main_headers_by_edge[near_e].append(r)
        if is_switch and not is_reset_key and not is_slide_sw:
            user_tact_keys.append(r)

    b_cx = (b_min_x + b_max_x) / 2.0
    b_cy = (b_min_y + b_max_y) / 2.0
    for e_a, e_b, axis in (("top", "bottom", "x"), ("left", "right", "y")):
        if len(main_headers_by_edge[e_a]) == 1 and len(main_headers_by_edge[e_b]) == 1:
            ha, hb = main_headers_by_edge[e_a][0], main_headers_by_edge[e_b][0]
            if len(ha["pads"]) == len(hb["pads"]):
                ca = (ha["bbox"]["minX"] + ha["bbox"]["maxX"]) / 2.0 if axis == "x" else (ha["bbox"]["minY"] + ha["bbox"]["maxY"]) / 2.0
                cb = (hb["bbox"]["minX"] + hb["bbox"]["maxX"]) / 2.0 if axis == "x" else (hb["bbox"]["minY"] + hb["bbox"]["maxY"]) / 2.0
                if abs(ca - cb) > 0.6:
                    errors.append({
                        "code": "ASYMMETRIC_MAIN_HEADERS",
                        "message": (
                            f"Opposite-edge matching headers '{ha['designator']}' ({e_a}) and '{hb['designator']}' ({e_b}) "
                            f"are misaligned along {axis} ({ca:.2f} vs {cb:.2f}mm, >0.6mm). Align them symmetrically."
                        ),
                        "designators": [ha["designator"], hb["designator"]],
                    })
                board_center = b_cx if axis == "x" else b_cy
                board_span = board["width"] if axis == "x" else board["height"]
                avg_c = (ca + cb) / 2.0
                if abs(avg_c - board_center) > board_span * 0.12:
                    errors.append({
                        "code": "ASYMMETRIC_MAIN_HEADERS",
                        "message": (
                            f"Matching main headers '{ha['designator']}' & '{hb['designator']}' are off-center "
                            f"along {axis} (avg {avg_c:.1f}mm vs board center {board_center:.1f}mm, >12% offset). "
                            f"Center them symmetrically on the board."
                        ),
                        "designators": [ha["designator"], hb["designator"]],
                    })

    # R7. Aesthetic grouping: >=2 non-reset user tactile keys must be grouped side-by-side & aligned
    if len(user_tact_keys) >= 2:
        for ki in range(len(user_tact_keys)):
            ka = user_tact_keys[ki]
            others = [user_tact_keys[kj] for kj in range(len(user_tact_keys)) if kj != ki]
            nearest_k = min(others, key=lambda kb: math.hypot(ka["x"] - kb["x"], ka["y"] - kb["y"]))
            dist_k = math.hypot(ka["x"] - nearest_k["x"], ka["y"] - nearest_k["y"])
            aligned_k = abs(ka["x"] - nearest_k["x"]) <= 0.6 or abs(ka["y"] - nearest_k["y"]) <= 0.6
            same_rot = (int(round(ka["rotation"])) % 180) == (int(round(nearest_k["rotation"])) % 180)
            if dist_k > 12.0 or not aligned_k or not same_rot:
                errors.append({
                    "code": "SCATTERED_USER_KEYS",
                    "message": (
                        f"User keys '{ka['designator']}' and '{nearest_k['designator']}' should be grouped "
                        f"side-by-side & aligned (dist={dist_k:.1f}mm, aligned={aligned_k}, sameRot={same_rot}). "
                        f"Place non-reset user keys together neatly along one edge."
                    ),
                    "designators": [ka["designator"], nearest_k["designator"]],
                })
                break

    # R8. Power filter cap ordering ("big outside, small closest to IC pin" — 先大后小)
    for ic in ics:
        ic_pwr_pads_by_net: Dict[str, List[Dict[str, Any]]] = {}
        for p in ic["pads"]:
            if p["net"] and _is_power_net(p["net"]):
                ic_pwr_pads_by_net.setdefault(p["net"].upper(), []).append(p)
        for pnet, ic_pads in ic_pwr_pads_by_net.items():
            # Find nearby filter caps (within 10mm of this IC) connected between pnet and GND
            rail_caps: List[Tuple[float, float, Dict[str, Any]]] = []
            for r in resolved:
                if len(r["pads"]) != 2 or not re.match(r"^E?C\d+", r["designator"], re.I):
                    continue
                if _bbox_distance(r["bbox"], ic["bbox"]) > 10.0:
                    continue
                cap_pf = _parse_capacitance_pf(r.get("value", ""))
                if cap_pf is None:
                    continue
                p_net_pad = next((p for p in r["pads"] if p["net"].upper() == pnet), None)
                has_gnd = any(p["net"].upper() in _GND_NETS for p in r["pads"])
                if not (p_net_pad and has_gnd):
                    continue
                d_pad = min(math.hypot(p_net_pad["x"] - ip["x"], p_net_pad["y"] - ip["y"]) for ip in ic_pads)
                rail_caps.append((cap_pf, d_pad, r))
            if len(rail_caps) < 2:
                continue
            for ci in range(len(rail_caps)):
                for cj in range(len(rail_caps)):
                    cap_small, d_small, r_small = rail_caps[ci]
                    cap_big, d_big, r_big = rail_caps[cj]
                    if cap_big >= cap_small * 5.0 and d_small > d_big + 0.5:
                        errors.append({
                            "code": "FILTER_CAP_ORDER_REVERSED",
                            "message": (
                                f"On '{ic['designator']}' rail '{pnet}', smaller high-frequency cap "
                                f"'{r_small['designator']}' ({r_small['value']}, {d_small:.1f}mm from pin) is farther "
                                f"than larger bulk cap '{r_big['designator']}' ({r_big['value']}, {d_big:.1f}mm). "
                                f"Follow 'big outside, small closest to pin' (先大后小): swap '{r_small['designator']}' closer to '{ic['designator']}'."
                            ),
                            "icDesignator": ic["designator"],
                            "net": pnet,
                            "smallCap": r_small["designator"],
                            "bigCap": r_big["designator"],
                        })

    # R5. 2.5D Mechanical interference & keepout zones (plug-in screens, daughterboards, heatsinks)
    for kz_idx, kz in enumerate(spec.get("mechanicalKeepouts") or []):
        owner = str(kz.get("owner") or "").strip()
        style = str(kz.get("mountStyle") or "over_board").strip().lower()
        kbb = kz.get("bbox")
        if style == "overhang_out" and owner in placed_map:
            ow = placed_map[owner]
            near_edge, edge_dist = _nearest_board_edge(ow["bbox"], b_min_x, b_max_x, b_min_y, b_max_y)
            if edge_dist > 3.5:
                errors.append({
                    "code": "MECHANICAL_INTERFERENCE",
                    "message": (
                        f"Overhang module socket '{owner}' (mountStyle=overhang_out) is {edge_dist:.1f}mm "
                        f"from edge '{near_edge}' (> 3.5mm). Move it to the board edge so the module can extend outward."
                    ),
                    "owner": owner,
                })
        if not isinstance(kbb, dict):
            continue
        kz_box = {
            "minX": float(kbb["minX"]),
            "minY": float(kbb["minY"]),
            "maxX": float(kbb["maxX"]),
            "maxY": float(kbb["maxY"]),
        }
        max_h = 0.0 if style == "flush_embedded" else float(kz.get("maxAllowedHeightMm", 2.0))
        for r in resolved:
            if r["designator"] == owner:
                continue
            if _bbox_overlap(r["bbox"], kz_box, margin=0.0):
                comp_h = _estimate_component_height_mm(r)
                if max_h <= 0.0 or comp_h > max_h + EPS:
                    errors.append({
                        "code": "MECHANICAL_INTERFERENCE",
                        "message": (
                            f"Component '{r['designator']}' (est. height {comp_h:.1f}mm) collides with "
                            f"'{owner or f'keepout[{kz_idx}]'}' ({style}, maxAllowedHeight={max_h:.1f}mm)!"
                        ),
                        "designator": r["designator"],
                        "owner": owner,
                        "componentHeightMm": comp_h,
                        "maxAllowedHeightMm": max_h,
                    })

    # 5. Board area utilization & Manhattan ratline length estimate
    board_area = max(1.0, board["width"] * board["height"])
    comp_area = sum(
        max(0.0, r["bbox"]["maxX"] - r["bbox"]["minX"]) * max(0.0, r["bbox"]["maxY"] - r["bbox"]["minY"])
        for r in resolved
    )
    util_ratio = comp_area / board_area
    # Hard gate against oversized / overly sparse auto-sized boards (>=8 components, area >= 1000mm^2)
    if board["mode"] == "auto" and len(resolved) >= 8 and board_area >= 1000.0 and util_ratio < 0.30:
        target_area = comp_area / 0.42
        errors.append({
            "code": "BOARD_LAYOUT_TOO_SPARSE",
            "message": (
                f"Auto-sized board {board['width']}x{board['height']}mm ({board_area:.0f}mm^2) is too sparse: "
                f"footprint utilization is only {util_ratio * 100:.1f}% (< 30% minimum; total footprint area {comp_area:.0f}mm^2). "
                f"Tighten component spacing and eliminate wasted margins (target board area ~{target_area:.0f}mm^2)."
            ),
            "utilization": round(util_ratio, 3),
            "targetAreaMm2": round(target_area, 0),
        })
    elif util_ratio < 0.25 and len(resolved) >= 5:
        warnings.append({
            "code": "BOARD_LAYOUT_TOO_SPARSE",
            "message": (
                f"Component footprint utilization is only {util_ratio * 100:.1f}% on "
                f"{board['width']}x{board['height']}mm board. Pack modules tighter to shrink board size."
            ),
            "utilization": round(util_ratio, 3),
        })

    # Compute approximate total HPWL (Half-Perimeter Wire Length) across all non-GND nets
    net_pts: Dict[str, List[Tuple[float, float]]] = {}
    for r in resolved:
        for p in r["pads"]:
            net = str(p.get("net") or "").strip()
            if not net or net.upper() in _GND_NETS:
                continue
            net_pts.setdefault(net, []).append((r["x"], r["y"]))
    hpwl = 0.0
    for pts in net_pts.values():
        if len(pts) >= 2:
            hpwl += (max(p[0] for p in pts) - min(p[0] for p in pts)) + (max(p[1] for p in pts) - min(p[1] for p in pts))

    return {
        "ok": len(errors) == 0,
        "layers": layer_info,
        "boardOutline": board,
        "mountingHoles": holes,
        "errorCount": len(errors),
        "warningCount": len(warnings),
        "errors": errors,
        "warnings": warnings,
        "summary": {
            "componentCount": len(resolved),
            "boardSizeMm": f"{board['width']}x{board['height']}",
            "cornerRadiusMm": board["cornerRadius"],
            "mountingHoleCount": len(holes),
            "utilizationRatio": round(util_ratio, 3),
            "estimatedSignalHpwlMm": round(hpwl, 1),
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="MyEDA PCB L2 Offline Layout Linter")
    parser.add_argument("--spec", required=True, help="Path to pcb_layout_spec.json")
    parser.add_argument("--truth", required=True, help="Path to pcb_truth.json")
    parser.add_argument("--layers", type=int, default=None, help="Explicit copper layer count (2/4/6)")
    parser.add_argument("--board-size", default=None, help="Explicit board WxH in mm, e.g. 60x40")
    args = parser.parse_args()

    board_override = None
    if args.board_size:
        w_s, h_s = args.board_size.lower().split("x", 1)
        board_override = (float(w_s), float(h_s))

    spec = json.loads(Path(args.spec).read_text(encoding="utf-8"))
    truth = json.loads(Path(args.truth).read_text(encoding="utf-8"))
    res = lint_pcb_layout(spec, truth, board_override=board_override, layer_override=args.layers)
    print(json.dumps(res, ensure_ascii=False, indent=2))
    return 0 if res["ok"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
