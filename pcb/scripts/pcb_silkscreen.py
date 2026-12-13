"""
MyEDA PCB Step 6 - Zero-Overlap Silkscreen Designator Organizer (pcb_silkscreen.py)
零第三方依赖（仅 Python 标准库）：
- 绝对不移动任何器件封装位置，仅通过官方 `eda.pcb_PrimitiveAttribute.modify` 调整可见位号（Designator）的坐标/角度/字号
- 硬约束零重合：
  1. 不与任何器件本体/丝印框重合，绝不放在器件内部
  2. 不与任何焊盘、过孔重合
  3. 不与其他位号文字重合
  4. 不超出板框（含 3mm 圆角内缩）
  5. 紧邻所属器件（上/下/左/右均可，优先 0° 水平，窄缝允许 90° 竖排，防归属歧义）
"""

from __future__ import annotations

import json
import math
from typing import Any, Dict, List, Optional, Tuple

MIL_TO_MM = 0.0254
MM_TO_MIL = 39.37007874015748


def _rects_overlap(
    ax0: float, ay0: float, ax1: float, ay1: float,
    bx0: float, by0: float, bx1: float, by1: float,
) -> bool:
    return not (ax1 <= bx0 or bx1 <= ax0 or ay1 <= by0 or by1 <= ay0)


def _rect_rect_dist(
    ax0: float, ay0: float, ax1: float, ay1: float,
    bx0: float, by0: float, bx1: float, by1: float,
) -> float:
    dx = (bx0 - ax1) if ax1 < bx0 else ((ax0 - bx1) if bx1 < ax0 else 0.0)
    dy = (by0 - ay1) if ay1 < by0 else ((ay0 - by1) if by1 < ay0 else 0.0)
    return math.hypot(dx, dy)


def _pt_rect_dist(px: float, py: float, rx0: float, ry0: float, rx1: float, ry1: float) -> float:
    dx = (rx0 - px) if px < rx0 else ((px - rx1) if px > rx1 else 0.0)
    dy = (ry0 - py) if py < ry0 else ((py - ry1) if py > ry1 else 0.0)
    return math.hypot(dx, dy)


def _text_box_from_anchor(
    ax_mm: float,
    ay_mm: float,
    rot_deg: int,
    text: str,
    font_size_mil: float,
) -> Tuple[float, float, float, float]:
    """
    For JLCEDA Pro default AlignMode=3 (Left-Bottom):
      - rot=0:  text extends +X by w, +Y by h -> [ax, ay, ax + w, ay + h]
      - rot=90: text extends -X by h, +Y by w -> [ax - h, ay, ax, ay + w]
    Calibrated to JLCEDA Pro stroke font actual glyph advance (~0.62 * font_h).
    """
    h = font_size_mil * MIL_TO_MM * 1.05
    w = max(1, len(text)) * (font_size_mil * MIL_TO_MM) * 0.62 + 0.08
    if rot_deg % 180 == 0:
        return (ax_mm, ay_mm, ax_mm + w, ay_mm + h)
    return (ax_mm - h, ay_mm, ax_mm, ay_mm + w)


def _anchor_from_center(
    cx_mm: float,
    cy_mm: float,
    rot_deg: int,
    text: str,
    font_size_mil: float,
) -> Tuple[float, float, Tuple[float, float, float, float]]:
    h = font_size_mil * MIL_TO_MM * 1.05
    w = max(1, len(text)) * (font_size_mil * MIL_TO_MM) * 0.62 + 0.08
    if rot_deg % 180 == 0:
        ax = cx_mm - w / 2.0
        ay = cy_mm - h / 2.0
        return ax, ay, (ax, ay, ax + w, ay + h)
    ax = cx_mm + h / 2.0
    ay = cy_mm - w / 2.0
    return ax, ay, (ax - h, ay, ax, ay + w)


def pull_silkscreen_scene(
    client: Any,
    session_id: str,
    pcb_uuid: str,
    pcb_truth: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Read live exact component bboxes (via pull_pcb_truth), vias, board outline, and visible Designator attributes."""
    js = f"""
const tabId = await eda.dmt_EditorControl.openDocument({json.dumps(pcb_uuid)});
if (tabId) await eda.dmt_EditorControl.activateDocument(tabId);
const MM = 0.0254;

const vias = (await eda.pcb_PrimitiveVia.getAll()) || [];
const viaOut = vias.map(v => ({{
  x: Number(v.getState_X() || 0) * MM,
  y: Number(v.getState_Y() || 0) * MM,
  dia: Number(v.getState_Diameter ? v.getState_Diameter() : 24) * MM,
}}));

const attrs = (await eda.pcb_PrimitiveAttribute.getAll()) || [];
const desigAttrs = attrs
  .filter(a => a && a.getState_Key() === 'Designator' && (a.getState_ValueVisible() || a.getState_KeyVisible()))
  .map(a => ({{
    attrId: a.getState_PrimitiveId(),
    parentId: a.getState_ParentPrimitiveId(),
    text: String(a.getState_Value() || ''),
    x: Number(a.getState_X() || 0) * MM,
    y: Number(a.getState_Y() || 0) * MM,
    rotation: Number(a.getState_Rotation() || 0),
    fontSize: Number(a.getState_FontSize() || 45),
    lineWidth: Number(a.getState_LineWidth() || 6),
    alignMode: Number(a.getState_AlignMode() || 3),
    layer: Number(a.getState_Layer() || 3),
  }}));

return {{ vias: viaOut, designators: desigAttrs }};
"""
    live = client.invoke_js(session_id, js)
    comp_out = []
    for c in (pcb_truth or {}).get("components") or []:
        bb = c.get("bbox") or {}
        cx, cy = float(c.get("x") or 0.0), float(c.get("y") or 0.0)
        x_min = float(bb.get("minX", bb.get("xMin", cx - 1.0)))
        y_min = float(bb.get("minY", bb.get("yMin", cy - 1.0)))
        x_max = float(bb.get("maxX", bb.get("xMax", cx + 1.0)))
        y_max = float(bb.get("maxY", bb.get("yMax", cy + 1.0)))
        pads = [
            {
                "x": float(p["x"]),
                "y": float(p["y"]),
                "w": float(p.get("width") or 0.8),
                "h": float(p.get("height") or 0.8),
            }
            for p in (c.get("pads") or [])
        ]
        comp_out.append({
            "primitiveId": str(c.get("primitiveId") or ""),
            "designator": str(c.get("designator") or ""),
            "footprint": str(c.get("footprintName") or ""),
            "x": cx,
            "y": cy,
            "rotation": float(c.get("rotation") or 0.0),
            "layer": int(c.get("layer") or 1),
            "bbox": {"xMin": x_min, "yMin": y_min, "xMax": x_max, "yMax": y_max},
            "pads": pads,
        })
    return {
        "components": comp_out,
        "vias": live.get("vias") or [],
        "designators": live.get("designators") or [],
        "boardOutline": (pcb_truth or {}).get("boardOutline"),
    }


def compute_silkscreen_placements(
    scene: Dict[str, Any],
    preferred_font_mil: float = 36.0,
    min_font_mil: float = 32.0,
    line_width_mil: float = 6.0,
) -> Dict[str, Any]:
    """
    Compute non-overlapping, adjacent Designator placements for all visible component designators.
    Never modifies component positions!
    """
    comps = scene.get("components") or []
    vias = scene.get("vias") or []
    desigs = scene.get("designators") or []
    bo = scene.get("boardOutline")

    comp_by_id: Dict[str, Dict[str, Any]] = {c["primitiveId"]: c for c in comps}
    comp_by_des: Dict[str, Dict[str, Any]] = {c["designator"]: c for c in comps}

    if not bo:
        xs = [c["bbox"]["xMin"] for c in comps] + [c["bbox"]["xMax"] for c in comps]
        ys = [c["bbox"]["yMin"] for c in comps] + [c["bbox"]["yMax"] for c in comps]
        bo = {"x": min(xs) - 2.0, "y": min(ys) - 2.0, "width": max(xs) - min(xs) + 4.0, "height": max(ys) - min(ys) + 4.0, "cornerRadius": 3.0}

    bx0, by0 = float(bo["x"]), float(bo["y"])
    bx1, by1 = bx0 + float(bo["width"]), by0 + float(bo["height"])
    cr = float(bo.get("cornerRadius", 3.0))
    edge_margin = 0.95

    # Build hard obstacle lists
    # 1. Component body/silkscreen boxes (exact JLCEDA footprint bbox + snug 0.14mm non-sticking margin!)
    comp_boxes: List[Tuple[str, float, float, float, float]] = []
    pad_boxes: List[Tuple[float, float, float, float]] = []
    for c in comps:
        bb = c["bbox"]
        comp_boxes.append((
            c["primitiveId"],
            float(bb["xMin"]) - 0.14,
            float(bb["yMin"]) - 0.14,
            float(bb["xMax"]) + 0.14,
            float(bb["yMax"]) + 0.14,
        ))
        for p in c.get("pads") or []:
            hw = float(p["w"]) / 2.0 + 0.18
            hh = float(p["h"]) / 2.0 + 0.18
            pad_boxes.append((float(p["x"]) - hw, float(p["y"]) - hh, float(p["x"]) + hw, float(p["y"]) + hh))

    via_circles: List[Tuple[float, float, float]] = [
        (float(v["x"]), float(v["y"]), float(v.get("dia", 0.60)) / 2.0 + 0.16)
        for v in vias
    ]

    def inside_board(tx0: float, ty0: float, tx1: float, ty1: float) -> bool:
        if tx0 < bx0 + edge_margin or tx1 > bx1 - edge_margin or ty0 < by0 + edge_margin or ty1 > by1 - edge_margin:
            return False
        if cr > 0.5:
            for px, py in ((tx0, ty0), (tx1, ty0), (tx0, ty1), (tx1, ty1)):
                cx = (bx0 + cr) if px < bx0 + cr else ((bx1 - cr) if px > bx1 - cr else None)
                cy = (by0 + cr) if py < by0 + cr else ((by1 - cr) if py > by1 - cr else None)
                if cx is not None and cy is not None:
                    if math.hypot(px - cx, py - cy) > cr - edge_margin:
                        return False
        return True

    def count_collisions(
        tx0: float, ty0: float, tx1: float, ty1: float,
        placed_boxes: List[Tuple[float, float, float, float]],
    ) -> Tuple[int, int, int, int]:
        body_hits = 0
        for _, rx0, ry0, rx1, ry1 in comp_boxes:
            if _rects_overlap(tx0, ty0, tx1, ty1, rx0, ry0, rx1, ry1):
                body_hits += 1
        pad_hits = 0
        for rx0, ry0, rx1, ry1 in pad_boxes:
            if _rects_overlap(tx0, ty0, tx1, ty1, rx0, ry0, rx1, ry1):
                pad_hits += 1
        via_hits = 0
        for vx, vy, vr in via_circles:
            if _pt_rect_dist(vx, vy, tx0, ty0, tx1, ty1) < vr:
                via_hits += 1
        text_hits = 0
        for px0, py0, px1, py1 in placed_boxes:
            if _rects_overlap(tx0 - 0.18, ty0 - 0.18, tx1 + 0.18, ty1 + 0.18, px0, py0, px1, py1):
                text_hits += 1
        return body_hits, pad_hits, via_hits, text_hits

    # Order components: tightest / smallest / highest-neighbor-density first so dense banks (R7-R14, C1-C4) get clean slots!
    def sort_key(d: Dict[str, Any]) -> Tuple[int, float, str]:
        c = comp_by_id.get(d["parentId"]) or comp_by_des.get(d["text"])
        if not c:
            return (2, 0.0, d["text"])
        bb = c["bbox"]
        area = (bb["xMax"] - bb["xMin"]) * (bb["yMax"] - bb["yMin"])
        # Count nearby neighbors within 4.5mm
        nbrs = 0
        for pid2, rx0, ry0, rx1, ry1 in comp_boxes:
            if pid2 != c["primitiveId"] and _rect_rect_dist(bb["xMin"], bb["yMin"], bb["xMax"], bb["yMax"], rx0, ry0, rx1, ry1) < 4.0:
                nbrs += 1
        return (-nbrs, area, d["text"])

    ordered_desigs = sorted(desigs, key=sort_key)
    placed_boxes: List[Tuple[float, float, float, float]] = []
    updates: List[Dict[str, Any]] = []
    unresolved: List[str] = []

    for d in ordered_desigs:
        c = comp_by_id.get(d["parentId"]) or comp_by_des.get(d["text"])
        if not c:
            continue
        bb = c["bbox"]
        cx0, cy0, cx1, cy1 = float(bb["xMin"]), float(bb["yMin"]), float(bb["xMax"]), float(bb["yMax"])
        ccx, ccy = 0.5 * (cx0 + cx1), 0.5 * (cy0 + cy1)
        bw, bh = cx1 - cx0, cy1 - cy0
        text = d["text"]

        best_choice = None
        best_score = 1e18

        font_ladder = [preferred_font_mil] if abs(preferred_font_mil - min_font_mil) < 0.5 else [preferred_font_mil, min_font_mil]

        for f_mil in font_ladder:
            fh = f_mil * MIL_TO_MM * 1.05
            fw = max(1, len(text)) * (f_mil * MIL_TO_MM) * 0.62 + 0.08
            font_pen = 0.0 if f_mil == preferred_font_mil else 2.5

            # Detect if component is part of a horizontal bank (same Y within 0.35mm, adjacent X within 4.5mm)
            in_h_bank = any(
                c2["primitiveId"] != c["primitiveId"]
                and abs(float(c2["y"]) - float(c["y"])) <= 0.35
                and abs(float(c2["x"]) - float(c["x"])) <= 4.5
                for c2 in comps
            )

            # Snug search rings around all 4 sides (close to silkscreen outline without sticking!)
            gaps = (0.18, 0.28, 0.42, 0.62, 0.90, 1.25, 1.75, 2.40, 3.20)
            shifts = (0.0, -0.4, 0.4, -0.9, 0.9, -1.6, 1.6)

            for rot in (0, 90):
                tw, th = (fw, fh) if rot == 0 else (fh, fw)
                # Strongly keep horizontal (0°) for readability & bank uniformity!
                rot_pen = 0.0 if rot == 0 else (3.5 if in_h_bank else 1.8)

                for gap in gaps:
                    # 4 sides: Top, Bottom, Left, Right — strongly prefer dead-center (sh == 0.0)!
                    side_centers: List[Tuple[float, float, float]] = []
                    for sh in shifts:
                        sh_pen = abs(sh) * 1.85
                        # Top
                        side_centers.append((ccx + sh, cy1 + gap + th / 2.0, sh_pen))
                        # Bottom (stronger preference for Top in horizontal banks so R7-R14 stay on the same side!)
                        bot_extra = 1.35 if in_h_bank else 0.08
                        side_centers.append((ccx + sh, cy0 - gap - th / 2.0, sh_pen + bot_extra))
                        # Left (penalize side placement inside horizontal banks so R7-R14 stay aligned on Top/Bottom!)
                        lr_extra = 2.6 if in_h_bank else 0.12
                        side_centers.append((cx0 - gap - tw / 2.0, ccy + sh, sh_pen + lr_extra))
                        # Right
                        side_centers.append((cx1 + gap + tw / 2.0, ccy + sh, sh_pen + lr_extra))

                    # Also 4 diagonal corners only as last resort
                    for sx in (-1, 1):
                        for sy in (-1, 1):
                            px = (cx1 + gap + tw / 2.0) if sx > 0 else (cx0 - gap - tw / 2.0)
                            py = (cy1 + gap + th / 2.0) if sy > 0 else (cy0 - gap - th / 2.0)
                            side_centers.append((px, py, 2.2))

                    for cand_cx, cand_cy, side_pen in side_centers:
                        ax, ay, (tx0, ty0, tx1, ty1) = _anchor_from_center(cand_cx, cand_cy, rot, text, f_mil)
                        if not inside_board(tx0, ty0, tx1, ty1):
                            continue
                        b_hit, p_hit, v_hit, t_hit = count_collisions(tx0, ty0, tx1, ty1, placed_boxes)
                        if b_hit or p_hit or v_hit or t_hit:
                            continue

                        own_dist = _rect_rect_dist(tx0, ty0, tx1, ty1, cx0, cy0, cx1, cy1)
                        # Strong ambiguity penalty so labels NEVER drift closer to a neighboring component!
                        min_other = 1e9
                        for pid2, rx0, ry0, rx1, ry1 in comp_boxes:
                            if pid2 == c["primitiveId"]:
                                continue
                            od = _rect_rect_dist(tx0, ty0, tx1, ty1, rx0, ry0, rx1, ry1)
                            if od < min_other:
                                min_other = od
                        ambig_pen = max(0.0, (own_dist - min_other + 0.45)) * 6.0
                        center_pen = (abs(cand_cx - ccx) + abs(cand_cy - ccy)) * 0.10

                        score = own_dist * 3.0 + side_pen + rot_pen + font_pen + ambig_pen + center_pen
                        if score < best_score:
                            best_score = score
                            best_choice = (ax, ay, rot, f_mil, (tx0, ty0, tx1, ty1), own_dist)

                # Early exit if we already found a dead-center, close, unambiguous placement at preferred font!
                if best_choice is not None and best_score < 1.15:
                    break
            if best_choice is not None:
                break

        if best_choice is not None:
            ax, ay, rot, f_mil, box, own_dist = best_choice
            placed_boxes.append(box)
            updates.append({
                "attrId": d["attrId"],
                "designator": text,
                "xMm": round(ax, 4),
                "yMm": round(ay, 4),
                "rotation": rot,
                "fontSizeMil": f_mil,
                "lineWidthMil": line_width_mil,
                "alignMode": 3,
                "distToOwnCompMm": round(own_dist, 3),
                "zeroOverlap": True,
            })
        else:
            # Fallback: pick least-collision candidate (still outside body & inside board)
            unresolved.append(text)
            fallback_best = None
            fallback_key = (10**9, 10**9, 1e9)
            f_mil = min_font_mil
            fh = f_mil * MIL_TO_MM * 1.10
            fw = max(1, len(text)) * (f_mil * MIL_TO_MM) * 0.78 + 0.16
            for rot in (0, 90):
                tw, th = (fw, fh) if rot == 0 else (fh, fw)
                for gap in (0.4, 1.0, 1.8, 2.8, 4.0, 5.5):
                    for cand_cx, cand_cy in (
                        (ccx, cy1 + gap + th / 2.0),
                        (ccx, cy0 - gap - th / 2.0),
                        (cx0 - gap - tw / 2.0, ccy),
                        (cx1 + gap + tw / 2.0, ccy),
                    ):
                        ax, ay, (tx0, ty0, tx1, ty1) = _anchor_from_center(cand_cx, cand_cy, rot, text, f_mil)
                        if not inside_board(tx0, ty0, tx1, ty1):
                            continue
                        b_hit, p_hit, v_hit, t_hit = count_collisions(tx0, ty0, tx1, ty1, placed_boxes)
                        k = (b_hit + p_hit + t_hit, v_hit, _rect_rect_dist(tx0, ty0, tx1, ty1, cx0, cy0, cx1, cy1))
                        if k < fallback_key:
                            fallback_key = k
                            fallback_best = (ax, ay, rot, f_mil, (tx0, ty0, tx1, ty1), k[2])
            if fallback_best is not None:
                ax, ay, rot, f_mil, box, own_dist = fallback_best
                placed_boxes.append(box)
                updates.append({
                    "attrId": d["attrId"],
                    "designator": text,
                    "xMm": round(ax, 4),
                    "yMm": round(ay, 4),
                    "rotation": rot,
                    "fontSizeMil": f_mil,
                    "lineWidthMil": line_width_mil,
                    "alignMode": 3,
                    "distToOwnCompMm": round(own_dist, 3),
                    "zeroOverlap": False,
                })

    return {
        "ok": len(unresolved) == 0,
        "totalDesignators": len(ordered_desigs),
        "updatedCount": len(updates),
        "zeroOverlapCount": sum(1 for u in updates if u["zeroOverlap"]),
        "unresolved": unresolved,
        "updates": updates,
    }


def apply_silkscreen_updates(
    client: Any,
    session_id: str,
    pcb_uuid: str,
    updates: List[Dict[str, Any]],
) -> Dict[str, Any]:
    """Atomically apply Designator attribute coordinates/rotation/fontSize ONLY (never moves footprints!)."""
    payload = json.dumps(updates, ensure_ascii=False)
    js = f"""
const tabId = await eda.dmt_EditorControl.openDocument({json.dumps(pcb_uuid)});
if (tabId) await eda.dmt_EditorControl.activateDocument(tabId);
const MM_TO_MIL = {MM_TO_MIL};
const items = {payload};
const grpRes = await eda.pcb_Document.beginCommandGroup('MyEDA_Silkscreen_Tidy');
const groupId = typeof grpRes === 'string' ? grpRes : (grpRes && grpRes.groupId) ? String(grpRes.groupId) : '';
let modified = 0;
const failed = [];
try {{
  for (const it of items) {{
    const attr = await eda.pcb_PrimitiveAttribute.get(it.attrId);
    if (!attr) {{
      failed.push({{ designator: it.designator, reason: 'NOT_FOUND' }});
      continue;
    }}
    attr.setState_X(it.xMm * MM_TO_MIL);
    attr.setState_Y(it.yMm * MM_TO_MIL);
    attr.setState_Rotation(it.rotation);
    attr.setState_FontSize(it.fontSizeMil);
    attr.setState_LineWidth(it.lineWidthMil);
    attr.setState_AlignMode(it.alignMode);
    await attr.done();
    modified++;
  }}
  if (groupId) await eda.pcb_Document.commitCommandGroup(groupId);
}} catch (err) {{
  if (groupId) await eda.pcb_Document.rollbackCommandGroup(groupId);
  throw err;
}}
return {{ ok: failed.length === 0, modified, failed }};
"""
    return client.invoke_js(session_id, js)
