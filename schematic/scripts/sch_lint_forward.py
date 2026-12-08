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

WARNING（提示；传 --strict 时升级为阻断）：
  - SINGLE_ENDED_NET         命名网络（网标/网符）全图仅出现一次，疑似悬空或拼写错误
  - TIGHT_COMPONENT_CLEARANCE 器件本体间距小于最小安全裕量
  - TITLE_BLOCK_PROXIMITY    器件落入默认 A4 图框标题栏区域附近
  - FRAGMENTED_GROUND_FLAGS  同一局部模块内存在多个邻近的分散地符号，建议共用地线汇流减少地符号数量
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
        if pt is not None:
            resolved_flags.append({
                "index": f_idx,
                "type": str(nf.get("type") or ""),
                "net": net,
                "x": pt[0],
                "y": pt[1],
            })

    for l_idx, nl in enumerate(spec.get("netLabels") or []):
        pt = None
        if "point" in nl:
            pt, _ = resolve_pt(nl["point"], f"netLabels[{l_idx}]")
        elif "x" in nl and "y" in nl:
            pt = (round(float(nl["x"]), 4), round(float(nl["y"]), 4))
        net = str(nl.get("net") or "").strip()
        if pt is not None:
            resolved_labels.append({
                "index": l_idx,
                "net": net,
                "x": pt[0],
                "y": pt[1],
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

    # Warn if a net label appears only once in netLabels+netFlags without another label/flag (heuristic)
    label_flag_counts: Dict[str, int] = {}
    for item in (spec.get("netFlags") or []) + (spec.get("netLabels") or []):
        n = str(item.get("net") or "").strip()
        if n:
            label_flag_counts[n] = label_flag_counts.get(n, 0) + 1
    for n, cnt in label_flag_counts.items():
        if cnt == 1 and n.upper() not in {"GND", "AGND", "PGND", "VCC", "VDD", "3V3", "5V", "VCC_3V3", "VCC_5V"}:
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
