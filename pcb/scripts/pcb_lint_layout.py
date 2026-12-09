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
        item = {
            "designator": des,
            "primitiveId": t_comp.get("primitiveId"),
            "name": t_comp.get("name", ""),
            "footprintName": t_comp.get("footprintName", ""),
            "x": x,
            "y": y,
            "rotation": rot,
            "layer": layer_id,
            "isThroughHole": bool(t_comp.get("isThroughHole", False)),
            "edgeConnector": bool(pl.get("edgeConnector", False)),
            "bbox": bbox,
            "pads": t_comp.get("pads") or [],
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

    # 1. Board outline containment check
    b_min_x, b_max_x = board["x"], board["x"] + board["width"]
    b_min_y, b_max_y = board["y"], board["y"] + board["height"]
    for r in resolved:
        bb = r["bbox"]
        edge_margin = 0.0 if r["edgeConnector"] else 1.0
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

    # 5. Board area utilization & Manhattan ratline length estimate
    board_area = max(1.0, board["width"] * board["height"])
    comp_area = sum(
        max(0.0, r["bbox"]["maxX"] - r["bbox"]["minX"]) * max(0.0, r["bbox"]["maxY"] - r["bbox"]["minY"])
        for r in resolved
    )
    util_ratio = comp_area / board_area
    if board["mode"] == "auto" and util_ratio < 0.12 and len(resolved) >= 5:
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
