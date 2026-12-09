"""
MyEDA Schematic L2 - Hybrid Pulse Sync End-to-End Pipeline (sch_pipeline.py)
串联完整的脉冲式原理图闭环流水线：
  [脉冲 1] 拉真相：按需拉取本板真实库器件与符号包围盒/引脚坐标 -> truth_cache.json
  [离线核心循环] L2 正向预检：毫秒级几何防重合 + 正交/防共线重叠 + 防误踩引脚 + 悬空网络检测
                 → 只要存在 ERROR 即硬阻断退出（exit 2），绝不污染 EDA 工程！
  [脉冲 2] 写入 + 原生保存 + 磁盘核验（严格要求 HALF_OFFLINE / OFFLINE 本地 .eprj3）
  [后置终审] L2 反向网表对账（SCH_Netlist）+ 官方原生 DRC（SCH_Drc）+ 后置高清 PNG 截图
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from eda_client import EdaCliClient, EdaCliError, env_flag
from sch_drc_audit import run_drc_and_netlist_audit
from sch_lint_forward import _point_on_ortho_segment, _transform_point, lint_schematic_spec
from sch_ops import (
    apply_block_frames_and_texts,
    apply_schematic_ops,
    ensure_schematic_identity,
    ensure_sheet_frame,
    get_runtime_env,
)
from sch_sheets import resolve_sheet_for_spec, resolve_sheet_notes
from sch_save_verify import (
    export_post_save_screenshot,
    native_save_and_persist,
    verify_post_save_consistency,
)
from sch_stage_guide import get_hints_for_lint
from sch_truth_pull import _part_cache_key, pull_truth_for_spec


def _build_ops_from_spec(spec: Dict[str, Any], truth_cache: Dict[str, Any]) -> List[Dict[str, Any]]:
    """
    Compile validated schematic_spec.json + truth_cache.json into L1 apply_schematic_ops list.
    Automatically groups physically touching wires into connected islands (Union-Find) and
    emits ONE multi-branch `add_wire` (`branches: Array<Array<number>>`) per island so all
    touching branches share ONE WIRE group in JLCEDA Pro without needing redundant wire.net texts!
    """
    truth_parts = truth_cache.get("parts") or {}
    ops: List[Dict[str, Any]] = []
    world_pins_by_ref: Dict[str, List[Dict[str, Any]]] = {}

    for comp in spec.get("components") or []:
        pkey = _part_cache_key(comp)
        t_entry = truth_parts[pkey]
        dev = t_entry["device"]
        ref = str(comp.get("ref") or comp.get("designator"))
        x, y = float(comp["x"]), float(comp["y"])
        rot = float(comp.get("rotation", 0))
        mir = bool(comp.get("mirror", False))
        world_pins_by_ref[ref] = [
            {
                "pinNumber": str(p.get("pinNumber", "")),
                "pinName": str(p.get("pinName", "")),
                "x": _transform_point(float(p["x"]), float(p["y"]), x, y, rot, mir)[0],
                "y": _transform_point(float(p["x"]), float(p["y"]), x, y, rot, mir)[1],
            }
            for p in ((t_entry.get("geometry") or {}).get("pins") or [])
        ]
        op: Dict[str, Any] = {
            "op": "add_component",
            "ref": ref,
            "libraryUuid": dev["libraryUuid"],
            "name": dev["name"],
            "x": comp["x"],
            "y": comp["y"],
        }
        for opt_k in ("designator", "rotation", "mirror", "subPartName", "properties"):
            if opt_k in comp and comp[opt_k] is not None:
                op[opt_k] = comp[opt_k]
        ops.append(op)

    def _resolve_world_pt(pt: Any) -> List[float]:
        if isinstance(pt, (list, tuple)) and len(pt) == 2:
            return [float(pt[0]), float(pt[1])]
        pr = pt["pinRef"]
        ref = str(pr["ref"])
        pin_q = str(pr["pin"])
        match = next(p for p in world_pins_by_ref[ref] if p["pinNumber"] == pin_q or p["pinName"] == pin_q)
        return [round(match["x"] + float(pt.get("dx", 0)), 4), round(match["y"] + float(pt.get("dy", 0)), 4)]

    # Group physically touching wires via Union-Find so each connected island becomes ONE WIRE group
    wires_raw = spec.get("wires") or []
    wire_segs: List[List[tuple[float, float, float, float]]] = []
    for w in wires_raw:
        pts = [_resolve_world_pt(p) for p in w["line"]]
        segs = [(pts[k][0], pts[k][1], pts[k + 1][0], pts[k + 1][1]) for k in range(len(pts) - 1)]
        wire_segs.append(segs)

    parent = list(range(len(wires_raw)))

    def uf_find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def uf_union(a: int, b: int) -> None:
        ra, rb = uf_find(a), uf_find(b)
        if ra != rb:
            parent[rb] = ra

    for i in range(len(wires_raw)):
        for j in range(i + 1, len(wires_raw)):
            touched = False
            for s1 in wire_segs[i]:
                x1, y1, x2, y2 = s1
                for s2 in wire_segs[j]:
                    x3, y3, x4, y4 = s2
                    if (
                        _point_on_ortho_segment(x1, y1, x3, y3, x4, y4)[0]
                        or _point_on_ortho_segment(x2, y2, x3, y3, x4, y4)[0]
                        or _point_on_ortho_segment(x3, y3, x1, y1, x2, y2)[0]
                        or _point_on_ortho_segment(x4, y4, x1, y1, x2, y2)[0]
                    ):
                        touched = True
                        break
                if touched:
                    break
            if touched:
                uf_union(i, j)

    islands: Dict[int, List[int]] = {}
    for idx in range(len(wires_raw)):
        islands.setdefault(uf_find(idx), []).append(idx)

    # Auto-split T-junction segments within each connected island so JLCEDA Pro ALWAYS renders
    # crisp red junction dots (never grey SHOWDANDLING dots when an endpoint lands mid-segment!)
    def _split_island_segments(segs: List[tuple[float, float, float, float]]) -> List[List[List[float]]]:
        endpoints: List[tuple[float, float]] = []
        for x1, y1, x2, y2 in segs:
            endpoints.append((x1, y1))
            endpoints.append((x2, y2))

        split_branches: List[List[List[float]]] = []
        for x1, y1, x2, y2 in segs:
            if abs(y1 - y2) < 1e-6:  # Horizontal segment
                lo, hi = min(x1, x2), max(x1, x2)
                cuts = sorted({
                    round(px, 4) for px, py in endpoints
                    if abs(py - y1) < 1e-6 and lo + 1e-4 < px < hi - 1e-4
                })
                pts_x = [lo, *cuts, hi]
                for k in range(len(pts_x) - 1):
                    split_branches.append([[pts_x[k], y1], [pts_x[k + 1], y1]])
            elif abs(x1 - x2) < 1e-6:  # Vertical segment
                lo, hi = min(y1, y2), max(y1, y2)
                cuts = sorted({
                    round(py, 4) for px, py in endpoints
                    if abs(px - x1) < 1e-6 and lo + 1e-4 < py < hi - 1e-4
                })
                pts_y = [lo, *cuts, hi]
                for k in range(len(pts_y) - 1):
                    split_branches.append([[x1, pts_y[k]], [x1, pts_y[k + 1]]])
            else:
                split_branches.append([[x1, y1], [x2, y2]])
        return split_branches

    for idxs in islands.values():
        island_flat_segs: List[tuple[float, float, float, float]] = []
        for i in idxs:
            island_flat_segs.extend(wire_segs[i])
        branches = _split_island_segments(island_flat_segs)
        nets = [wires_raw[i]["net"] for i in idxs if wires_raw[i].get("net")]
        op = {"op": "add_wire", "branches": branches}
        if nets:
            op["net"] = nets[0]
        ops.append(op)

    for nf in spec.get("netFlags") or []:
        op = {"op": "add_net_flag", "type": nf["type"], "net": nf["net"]}
        if "point" in nf:
            op["point"] = nf["point"]
        else:
            op["x"] = nf["x"]
            op["y"] = nf["y"]
        for opt_k in ("rotation", "mirror"):
            if opt_k in nf and nf[opt_k] is not None:
                op[opt_k] = nf[opt_k]
        ops.append(op)

    for nl in spec.get("netLabels") or []:
        op = {"op": "add_net_label", "net": nl["net"]}
        if "point" in nl:
            op["point"] = nl["point"]
        else:
            op["x"] = nl["x"]
            op["y"] = nl["y"]
        for opt_k in ("rotation", "mirror"):
            if opt_k in nl and nl[opt_k] is not None:
                op[opt_k] = nl[opt_k]
        ops.append(op)

    # Explicit No-Connect pins (green X markers via SCH_SourcePin.setNoConnect)
    des_to_ref = {
        str(c.get("designator") or ""): str(c.get("ref") or c.get("designator"))
        for c in (spec.get("components") or [])
    }
    for nc in spec.get("noConnect") or []:
        if isinstance(nc, str) and "." in nc:
            head, pin = nc.split(".", 1)
            ref = head if head in world_pins_by_ref else des_to_ref.get(head, head)
            ops.append({"op": "set_no_connect", "ref": ref, "pin": pin.strip(), "noConnect": True})
        elif isinstance(nc, dict) and nc.get("ref") and nc.get("pin"):
            ops.append({"op": "set_no_connect", "ref": str(nc["ref"]), "pin": str(nc["pin"]), "noConnect": True})

    return ops


def _create_local_project(client: EdaCliClient, session_id: str, project_name: str, env: Dict[str, Any]) -> Dict[str, Any]:
    js = """
    const { projectName } = __CLI__.args;
    const sleep = (ms) => new Promise(r => eda.sys_Timer.setTimeoutTimer('myeda-cp-' + Math.random(), ms, r));
    const safeSlug = projectName.replace(/[^a-zA-Z0-9-]/g, '-').replace(/-+/g, '-').replace(/^-|-$/g, '') || ('myeda-' + Date.now());
    const projUuid = await eda.dmt_Project.createProject(
      projectName,
      safeSlug,
      undefined,
      undefined,
      'Created by MyEDA schematic pipeline',
      undefined,
      'eprj3'
    );
    if (!projUuid) throw new Error('CREATE_PROJECT_FAILED');
    await sleep(1500);
    await eda.dmt_Project.openProject(projUuid);
    await eda.dmt_Project.waitForReady(projUuid, 60000);
    const info = await eda.dmt_Project.getCurrentProjectInfo();
    return { projUuid, friendly: projectName, projName: safeSlug, info };
    """
    proj = client.invoke_js(session_id, js, args={"projectName": project_name}, timeout_ms=90000)

    # Locate the actual .eprj3 manifest on local disk
    eprj_file: Optional[Path] = None
    roots = (env.get("paths") or {}).get("projects") or []
    if isinstance(roots, str):
        roots = [roots]
    for r in roots:
        rp = Path(r)
        if not rp.exists():
            continue
        for cand in rp.rglob("*.eprj3"):
            if proj["friendly"] in cand.as_posix() or proj["projName"] in cand.as_posix():
                eprj_file = cand
                break
        if eprj_file:
            break
    proj["eprj3Path"] = eprj_file.as_posix() if eprj_file else None
    return proj


def run_pipeline(
    spec_path: Path,
    out_dir: Path,
    truth_cache_path: Optional[Path] = None,
    refresh_truth: bool = False,
    project_path: Optional[str] = None,
    create_project_name: Optional[str] = None,
    sheet: Optional[str] = None,
    lint_only: bool = False,
    strict: bool = False,
    headless: bool = False,
    keep_open: bool = False,
    allow_online: bool = False,
) -> Dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    spec = json.loads(spec_path.read_text(encoding="utf-8"))
    cache_path = truth_cache_path or (out_dir / "truth_cache.json")

    report: Dict[str, Any] = {
        "spec": spec_path.as_posix(),
        "truthCache": cache_path.as_posix(),
        "stages": {},
    }

    # --- Pulse 1: Truth Pull ---
    if refresh_truth or not cache_path.exists():
        truth = pull_truth_for_spec(spec_path, cache_path, headless=headless, sheet_override=sheet)
        report["stages"]["pulse1Truth"] = {
            "source": "fresh_pull",
            "ok": truth.get("ok"),
            "pulledCount": truth.get("pulledCount"),
            "recommendedSheet": truth.get("recommendedSheet"),
            "errors": truth.get("errors"),
        }
    else:
        truth = json.loads(cache_path.read_text(encoding="utf-8"))
        report["stages"]["pulse1Truth"] = {
            "source": "cached",
            "ok": truth.get("ok", True),
            "pulledCount": len(truth.get("parts") or {}),
            "recommendedSheet": truth.get("recommendedSheet"),
        }

    # --- L2 Forward Offline Lint (Hard Gate) + L3 Actionable Hints ---
    sheet_info = resolve_sheet_for_spec(spec, truth_cache=truth, sheet_override=sheet)
    lint_res = lint_schematic_spec(spec, truth, strict=strict, sheet=sheet)
    report["sheet"] = lint_res.get("sheet")
    report["stages"]["l2ForwardLint"] = lint_res
    l3_hints = get_hints_for_lint(lint_res)
    if l3_hints:
        report["stages"]["l3Hints"] = l3_hints
    if not lint_res["ok"]:
        report["ok"] = False
        report["blockedAt"] = "l2ForwardLint"
        return report

    if lint_only:
        report["ok"] = True
        report["stoppedAt"] = "lint_only"
        return report

    # --- Pulse 2: Write + Native Save + Disk Check + Post-Save Audit & Screenshot ---
    client = EdaCliClient()
    ops = _build_ops_from_spec(spec, truth)
    local_eprj_path: Optional[Path] = Path(project_path).expanduser().resolve() if project_path else None

    with client.desktop_lock(owner=f"pipeline:{spec_path.name}"):
        health = client.health_check()
        run_mode = (health.get("mode") or {}).get("mode", "")
        report["stages"]["health"] = {
            "version": (health.get("detection") or {}).get("version"),
            "mode": run_mode,
        }
        if run_mode == "ONLINE" and not allow_online:
            raise EdaCliError(
                "ONLINE_MODE_BLOCKED",
                "Client is in ONLINE mode. Switch to HALF_OFFLINE/OFFLINE for reliable local .eprj3 wire persistence (or pass --allow-online to override).",
                health["mode"],
            )

        with client.session(
            project_path=local_eprj_path,
            headless=headless,
            keep_open=keep_open,
            reuse=True,
            lock_owner=f"pipeline:{spec_path.name}",
        ) as sess:
            sid = str(sess["sessionId"])
            report["sessionReused"] = bool(sess.get("reused", False))
            env = get_runtime_env(client, sid)

            if not local_eprj_path:
                pname = create_project_name or str(spec.get("projectName") or f"MyEDA_Sch_{spec_path.stem}")
                created_proj = _create_local_project(client, sid, pname, env)
                report["stages"]["project"] = created_proj
                if created_proj.get("eprj3Path"):
                    local_eprj_path = Path(created_proj["eprj3Path"])
            else:
                report["stages"]["project"] = {"eprj3Path": local_eprj_path.as_posix()}

            identity = ensure_schematic_identity(client, sid, create_if_empty=True)
            report["stages"]["identity"] = identity

            # Ensure official Drawing-Symbol_* sheet frame matches auto-selected or explicit sheet size
            sheet_frame_res = ensure_sheet_frame(client, sid, identity, sheet_info["profile"])
            report["stages"]["sheetFrame"] = sheet_frame_res

            batch = apply_schematic_ops(client, sid, identity, ops)
            report["stages"]["pulse2Write"] = batch["counts"]

            # Functional block frames (black rect + bottom-right title) & lower-left global sheetNotes
            blocks = spec.get("blocks") or []
            sheet_notes = resolve_sheet_notes(spec, sheet_info["profile"])
            block_res = {"rectCount": 0, "textCount": 0}
            if blocks or sheet_notes:
                block_res = apply_block_frames_and_texts(
                    client, sid, identity, blocks, sheet_notes=sheet_notes
                )
                report["stages"]["blockFrames"] = {
                    "rectCount": block_res["rectCount"],
                    "textCount": block_res["textCount"],
                    "sheetNoteCount": len(sheet_notes),
                }

            # Native Save + Dual Persist Barriers + Disk Check
            disk_root = local_eprj_path.parent if (local_eprj_path and local_eprj_path.is_file()) else local_eprj_path
            save_res = native_save_and_persist(
                client=client,
                session_id=sid,
                identity=identity,
                project_path=disk_root,
            )
            report["stages"]["nativeSave"] = {
                "ok": save_res["ok"],
                "saved": save_res["saveResult"]["saved"],
                "prePersist": save_res["saveResult"]["prePersist"],
                "postPersist": save_res["saveResult"]["postPersist"],
                "diskAfter": save_res["diskAfter"],
            }

            # Post-Save Consistency Verification (including anti-duplicate rect/text readback!)
            verify_res = verify_post_save_consistency(
                client=client,
                session_id=sid,
                identity=identity,
                expected_components=batch["created"]["components"],
                expected_min_wires=batch["counts"]["wires"],
                expected_min_net_flags=len(spec.get("netFlags") or []),
                expected_rects=block_res["rectCount"] if blocks else None,
                expected_texts=block_res["textCount"] if (blocks or sheet_notes) else None,
            )
            report["stages"]["postSaveConsistency"] = {
                "ok": verify_res["ok"],
                "counts": verify_res["counts"],
                "issues": verify_res["issues"],
            }

            # Post-Save L2 Reverse Netlist Audit + Official DRC
            audit_res = run_drc_and_netlist_audit(
                client=client,
                session_id=sid,
                expected_nets=spec.get("expectedNets"),
                strict_drc=strict,
            )
            report["stages"]["l2ReverseAuditAndDrc"] = audit_res

            # Post-Save High-Res PNG Screenshot (strictly AFTER save!)
            png_path = out_dir / f"{spec_path.stem}_post_save.png"
            shot_res = export_post_save_screenshot(
                client=client,
                session_id=sid,
                identity=identity,
                output_path=png_path,
            )
            report["stages"]["postSaveScreenshot"] = shot_res

    report["eprj3Path"] = local_eprj_path.as_posix() if local_eprj_path else None
    report["ok"] = bool(
        save_res["ok"]
        and verify_res["ok"]
        and audit_res["ok"]
        and shot_res["ok"]
    )
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description="MyEDA Schematic Hybrid Pulse Sync Pipeline (Pulse 1 + L2 + Pulse 2)")
    parser.add_argument("--spec", required=True, help="Path to schematic_spec.json")
    parser.add_argument("--out", required=True, help="Output directory for truth cache, report, and post-save PNG")
    parser.add_argument("--truth-cache", default=None, help="Optional existing truth_cache.json path")
    parser.add_argument("--refresh-truth", action="store_true", help="Force re-pulling truth_cache.json")
    parser.add_argument("--project", default=None, help="Existing local .eprj3 file path")
    parser.add_argument("--create-project", default=None, help="Name for a new local .eprj3 project (when --project omitted)")
    parser.add_argument("--sheet", default=None, help="Sheet size override (auto|A4|A3|A2|A1); defaults to spec.sheetSize or auto")
    parser.add_argument("--lint-only", action="store_true", help="Run Pulse 1 (if needed) + L2 offline forward lint only")
    parser.add_argument("--strict", action="store_true", help="Treat warnings as blocking errors")
    parser.add_argument("--headless", action="store_true", help="Run headless instead of visible window")
    parser.add_argument("--keep-open", action="store_true", default=True, help="Keep visible window open after completion (default: True)")
    parser.add_argument("--close-after", action="store_true", help="Close CLI-opened session window after completion (for batch/CI runs)")
    parser.add_argument("--allow-online", action="store_true", help="Bypass ONLINE mode safety guard")
    args = parser.parse_args()

    out_dir = Path(args.out).expanduser().resolve()
    headless = bool(args.headless or env_flag("MYEDA_HEADLESS", False))
    close_after = bool(args.close_after or env_flag("MYEDA_CLOSE_AFTER", False))
    keep_open = False if (close_after or headless) else bool(args.keep_open)
    res = run_pipeline(
        spec_path=Path(args.spec).expanduser().resolve(),
        out_dir=out_dir,
        truth_cache_path=Path(args.truth_cache).expanduser().resolve() if args.truth_cache else None,
        refresh_truth=args.refresh_truth,
        project_path=args.project,
        create_project_name=args.create_project,
        sheet=args.sheet,
        lint_only=args.lint_only,
        strict=args.strict,
        headless=headless,
        keep_open=keep_open,
        allow_online=args.allow_online,
    )
    (out_dir / "pipeline_report.json").write_text(
        json.dumps(res, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(json.dumps(res, ensure_ascii=False, indent=2))
    if res.get("ok"):
        return 0
    return 2 if res.get("blockedAt") == "l2ForwardLint" else 1


if __name__ == "__main__":
    raise SystemExit(main())
