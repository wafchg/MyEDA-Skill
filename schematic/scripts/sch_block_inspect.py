"""
MyEDA Schematic L3/Pulse 3 - Block-Level Visual Inspection & Surgical Patch (sch_block_inspect.py)
分区块视觉精准截图与单区块增量热修：
1. `capture`: 基于 spec.json 中每个 block 的精确坐标，调用官方 SCH_Document.renderRegion
   导出单个功能区块的完整高清 PNG（含四周边框、右下角黑字标题、红字注释与全部内部电路，带安全留白），
   大幅节省视觉复核 Token 并看清每个引脚与文字细节。
2. `patch`: 当视觉复核或 DRC 发现某个区块存在问题时，只删除并重绘该单个区块内的图元，
   不动其它区块 -> 原生保存 -> 反向网表/DRC 复核 -> 仅重截该区块 PNG 确认！
"""

from __future__ import annotations

import argparse
import base64
import json
import shutil
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from eda_client import EdaCliClient, EdaCliError, env_flag, normalize_path
from sch_drc_audit import run_drc_and_netlist_audit
from sch_lint_forward import lint_schematic_spec
from sch_ops import apply_block_frames_and_texts, apply_schematic_ops, ensure_schematic_identity
from sch_pipeline import _build_ops_from_spec
from sch_save_verify import (
    PNG_MAGIC,
    export_post_save_screenshot,
    native_save_and_persist,
    verify_post_save_consistency,
)
from sch_sheets import resolve_sheet_for_spec, resolve_sheet_notes


def capture_block_screenshots(
    client: EdaCliClient,
    session_id: str,
    identity: Dict[str, Any],
    blocks: List[Dict[str, Any]],
    out_dir: Path,
    block_ids: Optional[List[str]] = None,
    pad: float = 12.0,
    width: int = 1600,
) -> List[Dict[str, Any]]:
    """
    Export crisp, full-content high-res PNG for each requested functional block using SCH_Document.renderRegion.
    Uses exact ISCH_SourceRegion { minX, minY, maxX, maxY } with padding so borders & texts are never clipped.
    """
    out_dir.mkdir(parents=True, exist_ok=True)
    selected = [
        b for b in blocks
        if (not block_ids or str(b.get("id")) in block_ids)
    ]
    if not selected:
        raise ValueError(f"No matching blocks found for ids={block_ids}")

    js = """
    const { identity, blocks, pad, width } = __CLI__.args;
    const tabId = await eda.dmt_EditorControl.openDocument(identity.pageUuid);
    if (!tabId || !(await eda.dmt_EditorControl.waitForDocumentReady(tabId, 60000))) {
      throw new Error(`CAPTURE_PAGE_NOT_READY: pageUuid=${identity.pageUuid}`);
    }
    await eda.sch_Document.waitForAllDocsConsistent({ timeoutMs: 60000 });

    async function blobToBase64(blob) {
      return await new Promise((resolve, reject) => {
        const reader = new FileReader();
        reader.onload = () => {
          const s = String(reader.result || '');
          const idx = s.indexOf(',');
          resolve(idx >= 0 ? s.slice(idx + 1) : s);
        };
        reader.onerror = () => reject(new Error('FileReader failed'));
        reader.readAsDataURL(blob);
      });
    }

    const outputs = [];
    for (const blk of blocks) {
      const minX = Number(blk.x) - Number(pad);
      const minY = Number(blk.y) - Number(pad);
      const maxX = Number(blk.x) + Number(blk.width) + Number(pad);
      const maxY = Number(blk.y) + Number(blk.height) + Number(pad);
      const res = await eda.sch_Document.renderRegion({
        projectId: identity.projectId,
        schematicName: identity.schematicName,
        pageName: identity.pageName,
        region: { minX, minY, maxX, maxY },
        width: Number(width),
        format: 'png'
      });
      if (!res || !res.ok || !res.value) {
        throw new Error(`RENDER_REGION_FAILED(${blk.id}): ${JSON.stringify(res?.error || res)}`);
      }
      const b64 = await blobToBase64(res.value);
      outputs.push({
        blockId: String(blk.id),
        title: String(blk.title || ''),
        region: { minX, minY, maxX, maxY },
        base64: b64
      });
    }
    return outputs;
    """
    rendered = client.invoke_js(
        session_id,
        js,
        args={"identity": identity, "blocks": selected, "pad": pad, "width": width},
        timeout_ms=120000,
    )

    results: List[Dict[str, Any]] = []
    for item in rendered:
        raw = base64.b64decode(item["base64"])
        if not raw.startswith(PNG_MAGIC):
            raise EdaCliError("INVALID_BLOCK_PNG", f"Block {item['blockId']} renderRegion did not return PNG bytes")
        png_path = out_dir / f"block_{item['blockId']}.png"
        png_path.write_bytes(raw)
        results.append({
            "blockId": item["blockId"],
            "title": item["title"],
            "region": item["region"],
            "outputPath": png_path.as_posix(),
            "sizeBytes": len(raw),
        })
    return results


def _clear_block_region_in_session(
    client: EdaCliClient,
    session_id: str,
    identity: Dict[str, Any],
    blk: Dict[str, Any],
) -> Dict[str, Any]:
    """Delete ONLY primitives (components, netFlags, wires, rects, texts) inside the target block's bbox."""
    js = """
    const { identity, blk } = __CLI__.args;
    const minX = Number(blk.x) - 2;
    const minY = Number(blk.y) - 2;
    const maxX = Number(blk.x) + Number(blk.width) + 2;
    const maxY = Number(blk.y) + Number(blk.height) + 2;
    const inBox = (x, y) => x >= minX && x <= maxX && y >= minY && y <= maxY;

    const tabId = await eda.dmt_EditorControl.openDocument(identity.pageUuid);
    await eda.dmt_EditorControl.waitForDocumentReady(tabId, 60000);
    await eda.sch_Document.waitForAllDocsConsistent({ timeoutMs: 60000 });

    const delCompIds = [];
    for (const c of (await eda.sch_PrimitiveComponent.getAll()) || []) {
      const cx = Number(c.getState_X());
      const cy = Number(c.getState_Y());
      const ctype = String(c.getState_ComponentType?.() || '');
      if (ctype === 'sheet') continue;
      if (inBox(cx, cy)) delCompIds.push(c.getState_PrimitiveId());
    }
    if (delCompIds.length) await eda.sch_PrimitiveComponent.delete(delCompIds);

    const delWireIds = [];
    for (const w of (await eda.sch_PrimitiveWire.getAll()) || []) {
      const line = w.getState_Line?.() || [];
      const flat = Array.isArray(line[0]) ? line.flat() : line;
      let hit = false;
      for (let i = 0; i + 1 < flat.length; i += 2) {
        if (inBox(Number(flat[i]), Number(flat[i + 1]))) { hit = true; break; }
      }
      if (hit) delWireIds.push(w.getState_PrimitiveId());
    }
    if (delWireIds.length) await eda.sch_PrimitiveWire.delete(delWireIds);

    const delRectIds = [];
    for (const r of (await eda.sch_PrimitiveRectangle.getAll()) || []) {
      const rx = Number(r.getState_TopLeftX());
      const ry = Number(r.getState_TopLeftY());
      const rw = Number(r.getState_Width());
      const rh = Number(r.getState_Height());
      if (inBox(rx + rw / 2, ry - rh / 2)) delRectIds.push(r.getState_PrimitiveId());
    }
    if (delRectIds.length) await eda.sch_PrimitiveRectangle.delete(delRectIds);

    const delTextIds = [];
    for (const t of (await eda.sch_PrimitiveText.getAll()) || []) {
      if (inBox(Number(t.getState_X()), Number(t.getState_Y()))) {
        delTextIds.push(t.getState_PrimitiveId());
      }
    }
    if (delTextIds.length) await eda.sch_PrimitiveText.delete(delTextIds);

    await eda.sch_Document.waitForAllDocsConsistent({ timeoutMs: 60000 });
    return {
      deletedComponents: delCompIds.length,
      deletedWires: delWireIds.length,
      deletedRects: delRectIds.length,
      deletedTexts: delTextIds.length
    };
    """
    return client.invoke_js(session_id, js, args={"identity": identity, "blk": blk}, timeout_ms=90000)


def _filter_spec_for_block(spec: Dict[str, Any], blk: Dict[str, Any], truth_cache: Dict[str, Any]) -> Dict[str, Any]:
    """Extract a sub-spec containing ONLY components, wires, netFlags, netLabels, noConnects inside blk."""
    from sch_lint_forward import _transform_point
    from sch_truth_pull import _part_cache_key

    bx, by = float(blk["x"]), float(blk["y"])
    bw, bh = float(blk["width"]), float(blk["height"])
    in_blk = lambda px, py: (bx - 2 <= px <= bx + bw + 2) and (by - 2 <= py <= by + bh + 2)

    member_refs = set(str(m) for m in (blk.get("members") or []))
    sub_comps = [
        c for c in (spec.get("components") or [])
        if str(c.get("ref") or c.get("designator")) in member_refs
        or in_blk(float(c["x"]), float(c["y"]))
    ]
    sub_refs = {str(c.get("ref") or c.get("designator")) for c in sub_comps}
    sub_des = {str(c.get("designator") or "") for c in sub_comps if c.get("designator")}

    truth_parts = truth_cache.get("parts") or {}
    pins_by_ref: Dict[str, List[Dict[str, Any]]] = {}
    for c in sub_comps:
        ref = str(c.get("ref") or c.get("designator"))
        t = truth_parts[_part_cache_key(c)]
        x, y = float(c["x"]), float(c["y"])
        rot, mir = float(c.get("rotation", 0)), bool(c.get("mirror", False))
        pins_by_ref[ref] = [
            {
                "pinNumber": str(p.get("pinNumber", "")),
                "pinName": str(p.get("pinName", "")),
                "x": _transform_point(float(p["x"]), float(p["y"]), x, y, rot, mir)[0],
                "y": _transform_point(float(p["x"]), float(p["y"]), x, y, rot, mir)[1],
            }
            for p in ((t.get("geometry") or {}).get("pins") or [])
        ]

    def pt_in_blk(pt: Any) -> bool:
        if isinstance(pt, (list, tuple)) and len(pt) == 2:
            return in_blk(float(pt[0]), float(pt[1]))
        if isinstance(pt, dict) and "pinRef" in pt:
            return str(pt["pinRef"].get("ref")) in sub_refs
        return False

    sub_wires = [w for w in (spec.get("wires") or []) if any(pt_in_blk(p) for p in w.get("line") or [])]
    sub_flags = [
        f for f in (spec.get("netFlags") or [])
        if ("point" in f and pt_in_blk(f["point"])) or ("x" in f and in_blk(float(f["x"]), float(f["y"])))
    ]
    sub_labels = [
        l for l in (spec.get("netLabels") or [])
        if ("point" in l and pt_in_blk(l["point"])) or ("x" in l and in_blk(float(l["x"]), float(l["y"])))
    ]
    sub_nc = []
    for nc in spec.get("noConnect") or []:
        if isinstance(nc, str) and "." in nc:
            head = nc.split(".", 1)[0].strip()
            if head in sub_refs or head in sub_des:
                sub_nc.append(nc)
        elif isinstance(nc, dict) and str(nc.get("ref")) in sub_refs:
            sub_nc.append(nc)

    return {
        "components": sub_comps,
        "wires": sub_wires,
        "netFlags": sub_flags,
        "netLabels": sub_labels,
        "noConnect": sub_nc,
        "blocks": [blk],
    }


def patch_single_block(
    project_path: Path,
    spec_path: Path,
    truth_cache_path: Path,
    block_id: str,
    out_dir: Path,
    strict: bool = False,
    close_after: bool = False,
    headless: bool = False,
    sheet: Optional[str] = None,
    refresh_full_png: bool = True,
) -> Dict[str, Any]:
    """
    Pulse 3 Surgical Patch:
      1. Run full L2 offline forward lint on updated spec.json (hard gate!)
      2. Delete ONLY primitives inside target block_id's bbox (other blocks 100% untouched!)
      3. Re-write ONLY target block_id's components, auto-split wires, flags, labels, NC, frame & texts
      4. Native save -> post-save anti-duplicate check -> reverse netlist audit + DRC -> capture ONLY patched block PNG!
    """
    spec = json.loads(spec_path.read_text(encoding="utf-8"))
    truth = json.loads(truth_cache_path.read_text(encoding="utf-8"))
    lint_res = lint_schematic_spec(spec, truth, strict=strict, sheet=sheet)
    if not lint_res["ok"]:
        return {"ok": False, "blockedAt": "l2ForwardLint", "l2ForwardLint": lint_res}

    blocks = spec.get("blocks") or []
    target_blk = next((b for b in blocks if str(b.get("id")) == block_id), None)
    if not target_blk:
        raise ValueError(f"Block id '{block_id}' not found in spec.json")

    sub_spec = _filter_spec_for_block(spec, target_blk, truth)
    sub_ops = _build_ops_from_spec(sub_spec, truth)
    sheet_info = resolve_sheet_for_spec(spec, truth_cache=truth, sheet_override=sheet)
    sheet_notes_count = len(resolve_sheet_notes(spec, sheet_info["profile"]))
    total_expected_rects = len(blocks)
    total_expected_texts = (
        sum(
            (1 if str(b.get("title") or "").strip() else 0) + len(b.get("notes") or [])
            for b in blocks
        )
        + sheet_notes_count
    )

    client = EdaCliClient()
    disk_root = project_path.parent if project_path.is_file() else project_path

    def _execute(sid: str) -> Dict[str, Any]:
        identity = ensure_schematic_identity(client, sid, create_if_empty=False)
        cleared = _clear_block_region_in_session(client, sid, identity, target_blk)
        written = apply_schematic_ops(client, sid, identity, sub_ops)
        frame_res = apply_block_frames_and_texts(client, sid, identity, [target_blk])
        save_res = native_save_and_persist(client, sid, identity, project_path=disk_root)
        verify_res = verify_post_save_consistency(
            client, sid, identity,
            expected_components=written["created"]["components"],
            expected_rects=total_expected_rects,
            expected_texts=total_expected_texts,
        )
        audit_res = run_drc_and_netlist_audit(
            client, sid, expected_nets=spec.get("expectedNets"), strict_drc=strict
        )
        shots = capture_block_screenshots(
            client, sid, identity, blocks, out_dir, block_ids=[block_id], pad=12.0, width=1400
        )
        block_shot = shots[0]
        synced_blocks_copy: Optional[str] = None
        if out_dir.name.lower() != "blocks":
            blocks_subdir = out_dir / "blocks"
            if blocks_subdir.is_dir():
                src_png = Path(block_shot["path"])
                dst_png = blocks_subdir / src_png.name
                shutil.copy2(src_png, dst_png)
                synced_blocks_copy = dst_png.as_posix()

        full_shot: Optional[Dict[str, Any]] = None
        if refresh_full_png:
            full_dir = out_dir.parent if out_dir.name.lower() == "blocks" else out_dir
            full_png_path = full_dir / f"{spec_path.stem}_post_save.png"
            full_shot = export_post_save_screenshot(
                client=client,
                session_id=sid,
                identity=identity,
                output_path=full_png_path,
            )

        return {
            "ok": bool(save_res["ok"] and verify_res["ok"] and audit_res["ok"] and (full_shot["ok"] if full_shot else True)),
            "patchedBlock": block_id,
            "cleared": cleared,
            "written": written["counts"],
            "frame": {"rectCount": frame_res["rectCount"], "textCount": frame_res["textCount"]},
            "nativeSave": {"ok": save_res["ok"], "saved": save_res["saveResult"]["saved"]},
            "postSaveConsistency": {"ok": verify_res["ok"], "counts": verify_res["counts"], "issues": verify_res["issues"]},
            "l2ReverseAuditAndDrc": audit_res,
            "blockScreenshot": block_shot,
            "syncedBlocksScreenshot": synced_blocks_copy,
            "refreshedFullScreenshot": full_shot,
        }

    with client.session(
        project_path=project_path,
        headless=headless,
        keep_open=not (close_after or headless),
        reuse=True,
        lock_owner=f"patch:{project_path.stem}:{block_id}",
    ) as sess:
        res = _execute(str(sess["sessionId"]))
        res["sessionReused"] = bool(sess.get("reused", False))
        return res


def main() -> int:
    parser = argparse.ArgumentParser(description="MyEDA Pulse 3: Block-Level High-Res Capture & Surgical Patch")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_cap = sub.add_parser("capture", help="Capture complete high-res PNG for one or all blocks")
    p_cap.add_argument("--project", required=True, help="Path to local .eprj3 project")
    p_cap.add_argument("--spec", required=True, help="Path to schematic_spec.json containing blocks")
    p_cap.add_argument("--out", required=True, help="Output directory for block PNGs")
    p_cap.add_argument("--block", action="append", default=None, help="Specific block id(s) to capture (default: all)")
    p_cap.add_argument("--pad", type=float, default=12.0, help="Padding around block border (10mil units)")
    p_cap.add_argument("--width", type=int, default=1600, help="Output PNG width in pixels")
    p_cap.add_argument("--headless", action="store_true", help="Run headless if a new session must be opened")
    p_cap.add_argument("--close-after", action="store_true", help="Close session if opened by this script")

    p_patch = sub.add_parser("patch", help="Surgically clear and redraw ONLY one block without touching others")
    p_patch.add_argument("--project", required=True, help="Path to local .eprj3 project")
    p_patch.add_argument("--spec", required=True, help="Path to updated schematic_spec.json")
    p_patch.add_argument("--truth-cache", required=True, help="Path to truth_cache.json")
    p_patch.add_argument("--block", required=True, help="Target block id to patch")
    p_patch.add_argument("--out", required=True, help="Output directory for post-patch block PNG")
    p_patch.add_argument("--sheet", default=None, help="Optional sheet size override (auto|A4|A3|A2|A1)")
    p_patch.add_argument("--strict", action="store_true", help="Strict lint & DRC mode")
    p_patch.add_argument("--no-full-png", action="store_true", help="Skip refreshing full schematic *_post_save.png after patch")
    p_patch.add_argument("--headless", action="store_true", help="Run headless if a new session must be opened")
    p_patch.add_argument("--close-after", action="store_true", help="Close session if opened by this script")

    args = parser.parse_args()
    proj_path = Path(args.project).expanduser().resolve()
    out_dir = Path(args.out).expanduser().resolve()
    headless = bool(args.headless or env_flag("MYEDA_HEADLESS", False))
    close_after = bool(args.close_after or env_flag("MYEDA_CLOSE_AFTER", False))

    if args.cmd == "patch":
        res = patch_single_block(
            project_path=proj_path,
            spec_path=Path(args.spec).expanduser().resolve(),
            truth_cache_path=Path(args.truth_cache).expanduser().resolve(),
            block_id=args.block,
            out_dir=out_dir,
            strict=args.strict,
            close_after=close_after,
            headless=headless,
            sheet=args.sheet,
            refresh_full_png=not args.no_full_png,
        )
        print(json.dumps(res, ensure_ascii=False, indent=2))
        if res.get("ok"):
            return 0
        return 2 if res.get("blockedAt") == "l2ForwardLint" else 1

    spec = json.loads(Path(args.spec).expanduser().resolve().read_text(encoding="utf-8"))
    blocks = spec.get("blocks") or []
    if not blocks:
        raise SystemExit("spec.json has no `blocks` defined.")

    client = EdaCliClient()
    with client.session(
        project_path=proj_path,
        headless=headless,
        keep_open=not (close_after or headless),
        reuse=True,
        lock_owner=f"capture:{proj_path.stem}",
    ) as sess:
        sid = str(sess["sessionId"])
        identity = ensure_schematic_identity(client, sid, create_if_empty=False)
        shots = capture_block_screenshots(
            client, sid, identity, blocks, out_dir,
            block_ids=args.block, pad=args.pad, width=args.width,
        )
        res = {
            "ok": True,
            "sessionReused": bool(sess.get("reused", False)),
            "sessionId": sid,
            "blocks": shots,
        }

    print(json.dumps(res, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
