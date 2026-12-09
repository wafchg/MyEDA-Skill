"""
MyEDA PCB Hybrid Pulse Sync Pipeline - Stage 1 (Native Sync + Layout Only, Routing Deferred)
支持两个清晰子命令：
1. `sync`   （脉冲 1）：从已保存原理图原生 importChanges() 转入 PCB -> 设置铜层数（默认 2 层）
                       -> 拉取全部真实封装物理包围盒/焊盘/飞线至 pcb_truth.json
2. `layout` （L2 + 脉冲 2）：L2 离线布局硬门禁（防重合/防超板框/防撞定位孔/单面铁律/源头绑定）
                            -> 自动推导紧凑 3mm 圆角板框与四角 M3 NPTH 定位孔（或锁定指定板框）
                            -> 事务写入布局 -> 原生保存 -> 官方布局 DRC -> 导出高清 2D 布局截图
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
MYEDA_ROOT = SCRIPT_DIR.parents[1]
SCH_SCRIPTS = MYEDA_ROOT / "schematic" / "scripts"
for p in (SCRIPT_DIR, SCH_SCRIPTS):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from eda_client import EdaCliClient, env_flag
from pcb_lint_layout import decide_layer_count, lint_pcb_layout
from pcb_ops import apply_pcb_layout, ensure_pcb_from_schematic, pull_pcb_truth, save_pcb_and_audit


def run_sync(
    project_path: Path,
    out_dir: Path,
    layers: Optional[int] = None,
    headless: bool = False,
    keep_open: bool = True,
) -> Dict[str, Any]:
    """Pulse 1: Native schematic -> PCB importChanges + pull real physical footprints/pads/ratlines."""
    out_dir.mkdir(parents=True, exist_ok=True)
    client = EdaCliClient()
    initial_layers = int(layers) if layers is not None else 2

    with client.session(
        project_path=project_path,
        headless=headless,
        keep_open=keep_open,
        reuse=True,
        lock_owner=f"pcb_sync:{project_path.stem}",
    ) as sess:
        sid = str(sess["sessionId"])
        sync_res = ensure_pcb_from_schematic(client, sid, layer_count=initial_layers)
        pcb_uuid = str(sync_res["pcbUuid"])
        truth = pull_pcb_truth(client, sid, pcb_uuid)

        # Auto-decide layer count when not explicitly specified (2-layer whenever sufficient)
        layer_decision = decide_layer_count(truth, requested_layers=layers)
        if layers is None and int(layer_decision["layers"]) != int(sync_res["layerCountAfter"]):
            sync_res = ensure_pcb_from_schematic(client, sid, layer_count=int(layer_decision["layers"]))
            truth["layerCount"] = sync_res["layerCountAfter"]

        truth["layerDecision"] = layer_decision
        truth["projectPath"] = project_path.as_posix()
        truth["schematicUuid"] = sync_res["schematicUuid"]

    truth_path = out_dir / "pcb_truth.json"
    truth_path.write_text(json.dumps(truth, ensure_ascii=False, indent=2), encoding="utf-8")

    return {
        "ok": bool(sync_res.get("ok") and truth.get("ok")),
        "projectPath": project_path.as_posix(),
        "pcbUuid": truth["pcbUuid"],
        "truthPath": truth_path.as_posix(),
        "sessionReused": bool(sess.get("reused", False)),
        "layerDecision": truth["layerDecision"],
        "componentCount": truth["componentCount"],
        "netCount": truth["netCount"],
        "ratlineCount": truth["ratlineCount"],
        "hasSchematicMountingHoles": truth["hasSchematicMountingHoles"],
    }


def _summarize_layout_drc(drc_raw: Any) -> Dict[str, Any]:
    """Separate physical layout collisions from expected unrouted-net/ratline items (since routing is deferred)."""
    if not isinstance(drc_raw, dict):
        return {"raw": drc_raw, "layoutErrorCount": 0, "unroutedIgnoredCount": 0, "layoutIssues": []}

    items = drc_raw.get("items") or drc_raw.get("errors") or drc_raw.get("violations") or []
    layout_issues = []
    unrouted_ignored = 0
    for it in items if isinstance(items, list) else []:
        text = json.dumps(it, ensure_ascii=False).lower()
        if any(k in text for k in ("no connection", "unrouted", "incomplete", "ratline", "未连接", "未布线", "飞线", "断线")):
            unrouted_ignored += 1
        else:
            layout_issues.append(it)
    return {
        "totalRawItems": len(items) if isinstance(items, list) else 0,
        "layoutErrorCount": len(layout_issues),
        "unroutedIgnoredCount": unrouted_ignored,
        "layoutIssues": layout_issues[:30],
    }


def run_layout(
    project_path: Path,
    spec_path: Path,
    out_dir: Path,
    truth_path: Optional[Path] = None,
    layers: Optional[int] = None,
    board_override: Optional[Tuple[float, float]] = None,
    lint_only: bool = False,
    headless: bool = False,
    keep_open: bool = True,
) -> Dict[str, Any]:
    """L2 Offline Layout Gate -> Pulse 2 Atomic Layout Write -> Native Save -> Layout DRC -> 2D PNG."""
    out_dir.mkdir(parents=True, exist_ok=True)
    spec = json.loads(spec_path.read_text(encoding="utf-8"))
    t_path = truth_path or (out_dir / "pcb_truth.json")

    if not t_path.exists():
        run_sync(project_path, out_dir, layers=layers, headless=headless, keep_open=keep_open)
    truth = json.loads(t_path.read_text(encoding="utf-8"))

    # L2 Offline Layout Hard Gate
    lint_res = lint_pcb_layout(
        spec,
        truth,
        board_override=board_override,
        layer_override=layers,
    )
    report: Dict[str, Any] = {
        "projectPath": project_path.as_posix(),
        "specPath": spec_path.as_posix(),
        "truthPath": t_path.as_posix(),
        "stages": {"l2LayoutLint": lint_res},
    }
    if not lint_res["ok"]:
        report["ok"] = False
        report["blockedAt"] = "l2LayoutLint"
        return report

    if lint_only:
        report["ok"] = True
        report["stoppedAt"] = "lint_only"
        return report

    target_layers = int(lint_res["layers"]["layers"])
    board_outline = lint_res["boardOutline"]
    mounting_holes = lint_res["mountingHoles"]
    placements = spec.get("placements") or []

    client = EdaCliClient()
    with client.session(
        project_path=project_path,
        headless=headless,
        keep_open=keep_open,
        reuse=True,
        lock_owner=f"pcb_layout:{project_path.stem}",
    ) as sess:
        sid = str(sess["sessionId"])
        report["sessionReused"] = bool(sess.get("reused", False))

        # Ensure native sync & layer count are locked in
        sync_res = ensure_pcb_from_schematic(client, sid, layer_count=target_layers)
        pcb_uuid = str(sync_res["pcbUuid"])
        report["stages"]["nativeSync"] = {
            "ok": sync_res["ok"],
            "pcbUuid": pcb_uuid,
            "layerCount": sync_res["layerCountAfter"],
        }

        # Apply board outline, corner M3 NPTH holes, and component placements atomically
        apply_res = apply_pcb_layout(
            client=client,
            session_id=sid,
            pcb_uuid=pcb_uuid,
            board_outline=board_outline,
            mounting_holes=mounting_holes,
            placements=placements,
        )
        report["stages"]["pulse2LayoutWrite"] = {
            "ok": apply_res["ok"],
            "movedCount": apply_res["movedCount"],
            "holeCount": len(apply_res["createdHoles"]),
            "outlinePrimitiveId": apply_res["outlinePrimitiveId"],
        }

        # Native save -> layout DRC -> post-save 2D screenshot
        png_path = out_dir / f"{spec_path.stem}_pcb_layout.png"
        save_res = save_pcb_and_audit(client, sid, pcb_uuid, png_path)
        drc_summary = _summarize_layout_drc(save_res.get("drcRaw"))
        report["stages"]["nativeSave"] = {"ok": save_res["saved"], "saved": save_res["saved"]}
        report["stages"]["layoutDrc"] = drc_summary
        if save_res.get("drcError"):
            report["stages"]["layoutDrc"]["drcError"] = save_res["drcError"]
        report["stages"]["postSaveScreenshot"] = save_res["screenshot"]

    report["ok"] = bool(
        sync_res["ok"]
        and apply_res["ok"]
        and save_res["saved"]
        and drc_summary["layoutErrorCount"] == 0
    )
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description="MyEDA PCB Pipeline (Stage 1: Native Sync & Layout)")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_sync = sub.add_parser("sync", help="Pulse 1: Native schematic -> PCB importChanges & pull pcb_truth.json")
    p_sync.add_argument("--project", required=True, help="Path to local .eprj3 project (with saved schematic)")
    p_sync.add_argument("--out", required=True, help="Output directory for pcb_truth.json")
    p_sync.add_argument("--layers", type=int, default=None, help="Explicit copper layers (2/4/6); omit for auto (2-layer preferred)")
    p_sync.add_argument("--headless", action="store_true", help="Run headless instead of visible window")
    p_sync.add_argument("--keep-open", action="store_true", default=True, help="Keep visible window open after completion (default: True)")
    p_sync.add_argument("--close-after", action="store_true", help="Close CLI-opened session window after completion")

    p_lay = sub.add_parser("layout", help="L2 Layout Lint + Pulse 2 Write + Native Save + Layout DRC + PNG")
    p_lay.add_argument("--project", required=True, help="Path to local .eprj3 project")
    p_lay.add_argument("--spec", required=True, help="Path to pcb_layout_spec.json")
    p_lay.add_argument("--out", required=True, help="Output directory for report & post-save PNG")
    p_lay.add_argument("--truth", default=None, help="Optional existing pcb_truth.json path")
    p_lay.add_argument("--layers", type=int, default=None, help="Explicit copper layers (2/4/6)")
    p_lay.add_argument("--board-size", default=None, help="Explicit board size WxH in mm, e.g. 60x40")
    p_lay.add_argument("--lint-only", action="store_true", help="Run offline L2 layout lint only")
    p_lay.add_argument("--headless", action="store_true", help="Run headless instead of visible window")
    p_lay.add_argument("--keep-open", action="store_true", default=True, help="Keep visible window open after completion (default: True)")
    p_lay.add_argument("--close-after", action="store_true", help="Close CLI-opened session window after completion")

    args = parser.parse_args()
    proj_path = Path(args.project).expanduser().resolve()
    out_dir = Path(args.out).expanduser().resolve()
    headless = bool(args.headless or env_flag("MYEDA_HEADLESS", False))
    close_after = bool(args.close_after or env_flag("MYEDA_CLOSE_AFTER", False))
    keep_open = False if (close_after or headless) else bool(args.keep_open)

    if args.cmd == "sync":
        res = run_sync(proj_path, out_dir, layers=args.layers, headless=headless, keep_open=keep_open)
        print(json.dumps(res, ensure_ascii=False, indent=2))
        return 0 if res.get("ok") else 1

    board_override = None
    if args.board_size:
        w_s, h_s = args.board_size.lower().split("x", 1)
        board_override = (float(w_s), float(h_s))

    res = run_layout(
        project_path=proj_path,
        spec_path=Path(args.spec).expanduser().resolve(),
        out_dir=out_dir,
        truth_path=Path(args.truth).expanduser().resolve() if args.truth else None,
        layers=args.layers,
        board_override=board_override,
        lint_only=args.lint_only,
        headless=headless,
        keep_open=keep_open,
    )
    (out_dir / "pcb_layout_report.json").write_text(
        json.dumps(res, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(json.dumps(res, ensure_ascii=False, indent=2))
    if res.get("ok"):
        return 0
    return 2 if res.get("blockedAt") == "l2LayoutLint" else 1


if __name__ == "__main__":
    raise SystemExit(main())
