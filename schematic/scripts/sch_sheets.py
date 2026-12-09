"""
MyEDA Schematic - Standard Sheet Sizes & Auto-Selection (sch_sheets.py)
统一管理嘉立创 EDA 专业版官方标准图框（A4 / A3 / A2 / A1）的真实尺寸、系统库 UUID 与智能选型：
- 未指定图纸大小时（默认 auto），遵循「先紧凑布局 → 再匹配最小标准图纸 → 最后微调模块外框满铺」原则：
  1. 规划期（Pulse 1）：仅提供紧凑规模参考（advisoryOnly=True），绝不提前锁死图纸，避免强行撑大或塞爆。
  2. 校验与写入期（L2 / Pulse 2）：根据 spec.json 中已布局的 blocks / 器件真实坐标自动匹配能容纳它们的最小标准纸张，
     并检测“实际器件很紧凑却人为把方框撑成更大纸张”的虚胖布局。
- 显式指定图纸大小时（命令行 --sheet 或 spec.json 的 sheetSize）：
  强制锁定该纸张进行 L2 越界校验与 Pulse 2 官方图框替换，绝不私自放大或缩小。
"""

from __future__ import annotations

from typing import Any, Dict, Optional, Tuple

SYSTEM_LIBRARY_UUID = "0819f05c4eef4c71ace90d822a990e87"

SHEET_ORDER: Tuple[str, ...] = ("A4", "A3", "A2", "A1")

# Exact JLCEDA Pro Drawing-Symbol_* inner usable bounds & lower-right title block (10mil units)
SHEET_PROFILES: Dict[str, Dict[str, Any]] = {
    "A4": {
        "size": "A4",
        "symbolName": "Drawing-Symbol_A4",
        "deviceUuid": "bc676184ec9748d7b372ad543982403a",
        "symbolUuid": "dae013dc9fb24993ad62a51f9f80d9cd",
        "libraryUuid": SYSTEM_LIBRARY_UUID,
        "innerBBox": {"minX": 20.0, "minY": 20.0, "maxX": 1150.0, "maxY": 805.0},
        "titleBlockBBox": {"minX": 455.0, "minY": 5.0, "maxX": 1165.0, "maxY": 195.0},
    },
    "A3": {
        "size": "A3",
        "symbolName": "Drawing-Symbol_A3",
        "deviceUuid": "0c5d0e47f9f04f14b0906112873b8a58",
        "symbolUuid": "b3ee1e6e9a054ea393eb4634fec943c6",
        "libraryUuid": SYSTEM_LIBRARY_UUID,
        "innerBBox": {"minX": 20.0, "minY": 20.0, "maxX": 1635.0, "maxY": 1150.0},
        "titleBlockBBox": {"minX": 940.0, "minY": 5.0, "maxX": 1650.0, "maxY": 195.0},
    },
    "A2": {
        "size": "A2",
        "symbolName": "Drawing-Symbol_A2",
        "deviceUuid": "6fd7efafc49e4f3896f12123eeccfba2",
        "symbolUuid": "6607beade7374abd9cbe7b1cb1f95d13",
        "libraryUuid": SYSTEM_LIBRARY_UUID,
        "innerBBox": {"minX": 20.0, "minY": 20.0, "maxX": 2320.0, "maxY": 1635.0},
        "titleBlockBBox": {"minX": 1625.0, "minY": 5.0, "maxX": 2335.0, "maxY": 195.0},
    },
    "A1": {
        "size": "A1",
        "symbolName": "Drawing-Symbol_A1",
        "deviceUuid": "510b08ce35694f9b887aceb56517bf87",
        "symbolUuid": "c36c7d7e1cdb40a6a806f30913eeeeb2",
        "libraryUuid": SYSTEM_LIBRARY_UUID,
        "innerBBox": {"minX": 20.0, "minY": 20.0, "maxX": 3285.0, "maxY": 2320.0},
        "titleBlockBBox": {"minX": 2590.0, "minY": 5.0, "maxX": 3300.0, "maxY": 195.0},
    },
}


def sheet_usable_area(profile: Dict[str, Any]) -> float:
    inner = profile["innerBBox"]
    tb = profile["titleBlockBBox"]
    total = (inner["maxX"] - inner["minX"]) * (inner["maxY"] - inner["minY"])
    tb_overlap_w = max(0.0, min(inner["maxX"], tb["maxX"]) - max(inner["minX"], tb["minX"]))
    tb_overlap_h = max(0.0, min(inner["maxY"], tb["maxY"]) - max(inner["minY"], tb["minY"]))
    return max(1.0, total - tb_overlap_w * tb_overlap_h)


for _k, _p in SHEET_PROFILES.items():
    _inner = _p["innerBBox"]
    _tb = _p["titleBlockBBox"]
    _p["notesAreaBBox"] = {
        "minX": _inner["minX"],
        "minY": _inner["minY"],
        "maxX": round(_tb["minX"] - 10.0, 1),
        "maxY": _tb["maxY"],
    }
    _p["mainBlocksAreaBBox"] = {
        "minX": _inner["minX"],
        "minY": round(_tb["maxY"] + 10.0, 1),
        "maxX": _inner["maxX"],
        "maxY": _inner["maxY"],
    }
    _p["mainBlocksArea"] = round(
        (_p["mainBlocksAreaBBox"]["maxX"] - _p["mainBlocksAreaBBox"]["minX"])
        * (_p["mainBlocksAreaBBox"]["maxY"] - _p["mainBlocksAreaBBox"]["minY"]),
        1,
    )
    _p["usableArea"] = round(sheet_usable_area(_p), 1)


def resolve_sheet_notes(
    spec: Dict[str, Any],
    sheet_profile: Dict[str, Any],
) -> list[Dict[str, Any]]:
    """
    Resolve spec['sheetNotes'] (list of strings or {text, x, y, color, fontSize, alignMode})
    into concrete placed notes in the lower-left blank area beside the title block.
    """
    raw_notes = spec.get("sheetNotes") or []
    if not raw_notes:
        return []
    nb = sheet_profile["notesAreaBBox"]
    default_x = round((nb["minX"] + 10.0) / 5.0) * 5.0
    start_y = round((nb["maxY"] - 15.0) / 5.0) * 5.0
    line_step = 18.0
    resolved: list[Dict[str, Any]] = []
    for idx, item in enumerate(raw_notes):
        if isinstance(item, str):
            text = item.strip()
            if not text:
                continue
            resolved.append({
                "index": idx,
                "text": text,
                "x": default_x,
                "y": round(start_y - len(resolved) * line_step, 1),
                "fontSize": 11.0,
                "color": "#FF0000",
                "alignMode": 1,
                "autoPlaced": True,
            })
        elif isinstance(item, dict):
            text = str(item.get("text") or "").strip()
            if not text:
                continue
            auto_y = round(start_y - len(resolved) * line_step, 1)
            resolved.append({
                "index": idx,
                "text": text,
                "x": float(item["x"]) if item.get("x") is not None else default_x,
                "y": float(item["y"]) if item.get("y") is not None else auto_y,
                "fontSize": float(item.get("fontSize", 11.0)),
                "color": str(item.get("color") or "#FF0000"),
                "alignMode": int(item.get("alignMode", 1)),
                "autoPlaced": item.get("x") is None or item.get("y") is None,
            })
    return resolved


def normalize_sheet_request(sheet: Optional[str]) -> str:
    """Normalize sheet request string to 'AUTO' or one of 'A4'/'A3'/'A2'/'A1'."""
    if sheet is None:
        return "AUTO"
    val = str(sheet).strip().upper()
    if not val or val == "AUTO":
        return "AUTO"
    if val in SHEET_PROFILES:
        return val
    raise ValueError(f"Unsupported sheet size '{sheet}'. Expected one of: auto, A4, A3, A2, A1.")


def get_sheet_profile(size: str) -> Dict[str, Any]:
    key = str(size).strip().upper()
    if key not in SHEET_PROFILES:
        raise ValueError(f"Unknown sheet size '{size}'.")
    return dict(SHEET_PROFILES[key])


def recommend_sheet_from_truth(
    spec: Dict[str, Any],
    truth_cache: Dict[str, Any],
    sheet_override: Optional[str] = None,
) -> Dict[str, Any]:
    """
    Recommend the best standard sheet size during Pulse 1 (Planning) based on:
    - explicit override / spec.sheetSize (if user specified one)
    - total component count, total pin count, and real symbol area from truth_cache.json
    """
    req = normalize_sheet_request(sheet_override if sheet_override is not None else spec.get("sheetSize"))
    if req != "AUTO":
        prof = get_sheet_profile(req)
        return {
            "size": req,
            "mode": "explicit",
            "reason": "Explicitly specified by user/CLI/spec.json",
            "innerBBox": prof["innerBBox"],
            "titleBlockBBox": prof["titleBlockBBox"],
            "symbolName": prof["symbolName"],
        }

    comps = spec.get("components") or []
    parts = truth_cache.get("parts") or {}
    parts_lower = {str(k).lower(): v for k, v in parts.items()}
    comp_count = len(comps)
    total_pins = 0
    total_symbol_area = 0.0

    for c in comps:
        if c.get("partKey"):
            pkey = str(c["partKey"])
        else:
            lcsc = str(c.get("lcsc") or "").strip().upper()
            sub = str(c.get("subPartName") or "").strip()
            if lcsc:
                pkey = f"LCSC:{lcsc}" + (f":{sub}" if sub else "")
            else:
                kw = str(c.get("keyword") or c.get("name") or "").strip()
                pkey = f"KW:{kw}" + (f":{sub}" if sub else "")
        entry = parts.get(pkey) or parts_lower.get(pkey.lower()) or {}
        geom = entry.get("geometry") or {}
        pins = geom.get("pins") or []
        total_pins += len(pins)
        bbox = geom.get("fullBBox") or geom.get("bodyBBox")
        if bbox:
            w = max(20.0, float(bbox["maxX"]) - float(bbox["minX"]))
            h = max(20.0, float(bbox["maxY"]) - float(bbox["minY"]))
            # Add realistic routing & label halo around each symbol
            total_symbol_area += (w + 45.0) * (h + 40.0)
        else:
            total_symbol_area += 105.0 * 90.0

    # Compact layout estimate (used strictly as planning reference, NOT a hard lock)
    estimated_needed_area = total_symbol_area * 1.35 + comp_count * 1600.0 + total_pins * 450.0

    chosen = "A1"
    for sz in SHEET_ORDER:
        usable = SHEET_PROFILES[sz]["usableArea"]
        if sz == "A4" and comp_count <= 35 and total_pins <= 130 and estimated_needed_area <= usable * 0.85:
            chosen = "A4"
            break
        if sz == "A3" and comp_count <= 95 and total_pins <= 360 and estimated_needed_area <= usable * 0.85:
            chosen = "A3"
            break
        if sz == "A2" and comp_count <= 180 and total_pins <= 700 and estimated_needed_area <= usable * 0.85:
            chosen = "A2"
            break
        if sz == "A1":
            chosen = "A1"
            break

    prof = get_sheet_profile(chosen)
    return {
        "size": chosen,
        "mode": "auto",
        "advisoryOnly": True,
        "workflowNote": "Do NOT lock sheet size upfront: layout each module compactly first, then fit the smallest standard sheet (A4/A3/A2/A1) to your compact layout, then fine-tune block frames to tile that sheet.",
        "reason": f"Advisory compact estimate {chosen} for {comp_count} components / {total_pins} pins (est. area {round(estimated_needed_area)} vs usable {prof['usableArea']}).",
        "metrics": {
            "componentCount": comp_count,
            "totalPins": total_pins,
            "estimatedNeededArea": round(estimated_needed_area, 1),
        },
        "innerBBox": prof["innerBBox"],
        "titleBlockBBox": prof["titleBlockBBox"],
        "symbolName": prof["symbolName"],
    }


def smallest_sheet_for_extent(width: float, height: float, pad: float = 40.0) -> str:
    """Return the smallest standard sheet whose innerBBox can comfortably fit a compact layout of (width, height)."""
    need_w = max(0.0, width) + pad
    need_h = max(0.0, height) + pad
    for sz in SHEET_ORDER:
        inner = SHEET_PROFILES[sz]["innerBBox"]
        avail_w = inner["maxX"] - inner["minX"]
        avail_h = inner["maxY"] - inner["minY"]
        if need_w <= avail_w and need_h <= avail_h:
            return sz
    return "A1"


def resolve_sheet_for_spec(
    spec: Dict[str, Any],
    truth_cache: Optional[Dict[str, Any]] = None,
    sheet_override: Optional[str] = None,
) -> Dict[str, Any]:
    """
    Resolve the active sheet profile for L2 linting & Pulse 2 drawing:
    - Priority: sheet_override (--sheet) > spec['sheetSize'] > 'auto'
    - If explicit (A4/A3/A2/A1): strictly lock to that sheet.
    - If auto: pick the smallest standard sheet whose innerBBox fits all declared blocks
      (or component coordinates if no blocks are declared).
    """
    req = normalize_sheet_request(sheet_override if sheet_override is not None else spec.get("sheetSize"))
    if req != "AUTO":
        prof = get_sheet_profile(req)
        return {
            "size": req,
            "mode": "explicit",
            "profile": prof,
            "reason": "Explicitly locked by --sheet or spec.sheetSize",
        }

    max_x = 0.0
    max_y = 0.0
    has_coords = False

    blocks = spec.get("blocks") or []
    for b in blocks:
        try:
            bx = float(b["x"])
            by = float(b["y"])
            bw = float(b["width"])
            bh = float(b["height"])
            max_x = max(max_x, bx + bw)
            max_y = max(max_y, by + bh)
            has_coords = True
        except (KeyError, TypeError, ValueError):
            continue

    if not has_coords:
        for c in spec.get("components") or []:
            try:
                max_x = max(max_x, float(c["x"]) + 60.0)
                max_y = max(max_y, float(c["y"]) + 60.0)
                has_coords = True
            except (KeyError, TypeError, ValueError):
                continue

    if not has_coords:
        if truth_cache is not None:
            rec = recommend_sheet_from_truth(spec, truth_cache)
            prof = get_sheet_profile(rec["size"])
            return {
                "size": rec["size"],
                "mode": "auto",
                "profile": prof,
                "reason": rec["reason"],
            }
        prof = get_sheet_profile("A4")
        return {
            "size": "A4",
            "mode": "auto",
            "profile": prof,
            "reason": "Defaulted to A4 (no coordinates yet).",
        }

    eps = 0.5
    chosen = "A1"
    for sz in SHEET_ORDER:
        inner = SHEET_PROFILES[sz]["innerBBox"]
        if max_x <= inner["maxX"] + eps and max_y <= inner["maxY"] + eps:
            chosen = sz
            break

    prof = get_sheet_profile(chosen)
    return {
        "size": chosen,
        "mode": "auto",
        "profile": prof,
        "reason": f"Auto-fitted smallest standard sheet {chosen} for layout extent maxX={round(max_x, 1)}, maxY={round(max_y, 1)}.",
    }
