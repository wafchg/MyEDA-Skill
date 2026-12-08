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

WARNING（提示；传 --strict 时升级为阻断）：
  - SINGLE_ENDED_NET         命名网络（网标/网符）全图仅出现一次，疑似悬空或拼写错误
  - TIGHT_COMPONENT_CLEARANCE 器件本体间距小于最小安全裕量
  - TITLE_BLOCK_PROXIMITY    器件落入默认 A4 图框标题栏区域附近
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from sch_truth_pull import _part_cache_key

EPS = 1e-6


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
) -> Dict[str, Any]:
    errors: List[Dict[str, Any]] = []
    warnings: List[Dict[str, Any]] = []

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
        rot = float(comp.get("rotation", 0))
        mir = bool(comp.get("mirror", False))
        geom = t_entry.get("geometry") or {}

        body_bbox = None
        if geom.get("bodyBBox"):
            body_bbox = _transform_bbox(geom["bodyBBox"], x, y, rot, mir)
        elif geom.get("fullBBox"):
            body_bbox = _transform_bbox(geom["fullBBox"], x, y, rot, mir)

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
            "pins": world_pins,
        }

        # Title-block proximity warning (default A4 lower-right title block heuristic)
        if body_bbox and body_bbox["maxX"] > 450 and body_bbox["minY"] < 150:
            warnings.append({
                "code": "TITLE_BLOCK_PROXIMITY",
                "message": f"Component '{ref}' ({des}) bbox {body_bbox} is close to/overlapping default A4 title block area (x>450, y<150).",
                "ref": ref,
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

    # 4. Validate netFlags & netLabels + track single-ended named nets
    for f_idx, nf in enumerate(spec.get("netFlags") or []):
        if "point" in nf:
            resolve_pt(nf["point"], f"netFlags[{f_idx}]")
        net = str(nf.get("net") or "").strip()
        if net:
            net_occurrences[net] = net_occurrences.get(net, 0) + 1

    for l_idx, nl in enumerate(spec.get("netLabels") or []):
        if "point" in nl:
            resolve_pt(nl["point"], f"netLabels[{l_idx}]")
        net = str(nl.get("net") or "").strip()
        if net:
            net_occurrences[net] = net_occurrences.get(net, 0) + 1

    # Also count named wires toward net references if they connect pins
    for w in spec.get("wires") or []:
        net = str(w.get("net") or "").strip()
        if net:
            net_occurrences[net] = net_occurrences.get(net, 0) + 1

    # Warn if a net label appears only once in netLabels+netFlags without another label/flag (heuristic)
    label_flag_counts: Dict[str, int] = {}
    for item in (spec.get("netFlags") or []) + (spec.get("netLabels") or []):
        n = str(item.get("net") or "").strip()
        if n:
            label_flag_counts[n] = label_flag_counts.get(n, 0) + 1
    for n, cnt in label_flag_counts.items():
        if cnt == 1 and n.upper() not in {"GND", "AGND", "PGND", "VCC", "VDD", "3V3", "5V", "VCC_3V3", "VCC_5V"}:
            # Single non-power net label is only a warning if it's not connecting two pins directly on a wire
            warnings.append({
                "code": "SINGLE_ENDED_NET",
                "message": f"Net label/flag '{n}' appears only once; verify it is not a typo or dangling net.",
                "net": n,
            })

    ok = len(errors) == 0
    strict_ok = ok and len(warnings) == 0
    return {
        "ok": strict_ok if strict else ok,
        "strict": strict,
        "errorCount": len(errors),
        "warningCount": len(warnings),
        "errors": errors,
        "warnings": warnings,
        "summary": {
            "components": len(resolved_comps),
            "wireSegments": len(all_segments),
            "netFlags": len(spec.get("netFlags") or []),
            "netLabels": len(spec.get("netLabels") or []),
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="MyEDA L2 Offline Forward Schematic Linter")
    parser.add_argument("--spec", required=True, help="Path to schematic_spec.json")
    parser.add_argument("--truth", required=True, help="Path to truth_cache.json")
    parser.add_argument("--min-clearance", type=float, default=20.0, help="Min component clearance in 10mil units")
    parser.add_argument("--strict", action="store_true", help="Treat warnings as blocking errors")
    args = parser.parse_args()

    spec = json.loads(Path(args.spec).read_text(encoding="utf-8"))
    truth = json.loads(Path(args.truth).read_text(encoding="utf-8"))
    res = lint_schematic_spec(spec, truth, min_clearance=args.min_clearance, strict=args.strict)
    print(json.dumps(res, ensure_ascii=False, indent=2))
    return 0 if res["ok"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
