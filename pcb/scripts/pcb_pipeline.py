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
from pcb_ops import (
    MIL_TO_MM,
    add_vias_and_rebuild_pour,
    apply_crystal_keepout_regions,
    apply_gnd_copper_pour,
    apply_pcb_layout,
    apply_pcb_routing,
    ensure_pcb_from_schematic,
    pull_pcb_truth,
    save_pcb_and_audit,
)
from pcb_router import BoardGridRouter
from pcb_silkscreen import (
    apply_silkscreen_updates,
    compute_silkscreen_placements,
    pull_silkscreen_scene,
)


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


def _summarize_full_drc(drc_raw: Any) -> Dict[str, Any]:
    """Summarize final post-routing + post-pour official PCB DRC."""
    if not isinstance(drc_raw, dict):
        return {"totalItems": 0, "noConnectionCount": 0, "otherErrorCount": 0, "noConnections": [], "otherErrors": []}
    items = drc_raw.get("items") or drc_raw.get("errors") or drc_raw.get("violations") or []
    no_conns = []
    others = []
    for it in items if isinstance(items, list) else []:
        text = json.dumps(it, ensure_ascii=False).lower()
        if any(k in text for k in ("no connection", "unrouted", "incomplete", "ratline", "未连接", "未布线", "飞线")):
            no_conns.append(it)
        else:
            others.append(it)
    return {
        "totalItems": len(items) if isinstance(items, list) else 0,
        "noConnectionCount": len(no_conns),
        "otherErrorCount": len(others),
        "noConnections": no_conns[:40],
        "otherErrors": others[:40],
    }


def run_route(
    project_path: Path,
    out_dir: Path,
    route_spec_path: Optional[Path] = None,
    pour_gnd: bool = True,
    add_stitching: bool = True,
    headless: bool = False,
    keep_open: bool = True,
) -> Dict[str, Any]:
    """
    Steps 2~5 End-to-End Routing & Pour Pipeline:
      1. Pull fresh placed PCB truth (real pad dimensions, nets, board outline)
      2. Run self-developed 8-dir 45-deg 2-layer A* router (skips GND for copper pour)
      3. Write tracks & vias atomically -> Step 3: Top/Bottom solid GND pour (preserveSilos=false)
      4. Step 4: Check DRC for any remaining isolated GND pads -> auto-place rescue GND vias & rebuild pour
      5. Step 5: Place evenly spaced GND stitching vias (viaType=2) & rebuild pour
      6. Native save -> Full official PCB DRC -> Post-save high-res 2D PNG screenshot
    """
    out_dir.mkdir(parents=True, exist_ok=True)
    route_spec = json.loads(route_spec_path.read_text(encoding="utf-8")) if route_spec_path else {}
    client = EdaCliClient()
    report: Dict[str, Any] = {
        "projectPath": project_path.as_posix(),
        "stages": {},
    }

    with client.session(
        project_path=project_path,
        headless=headless,
        keep_open=keep_open,
        reuse=True,
        lock_owner=f"pcb_route:{project_path.stem}",
    ) as sess:
        sid = str(sess["sessionId"])
        report["sessionReused"] = bool(sess.get("reused", False))

        # 1. Resolve current PCB & pull fresh post-layout pad truth
        pcb_info = client.invoke_js(
            sid,
            "for (let i = 0; i < 20; i++) { const pcbs = (await eda.dmt_Pcb.getAllPcbsInfo()) || []; if (pcbs.length) return pcbs[0]; await new Promise(r => setTimeout(r, 800)); } throw new Error('NO_PCB');",
        )
        pcb_uuid = str(pcb_info["uuid"])
        truth = pull_pcb_truth(client, sid, pcb_uuid)
        truth_path = out_dir / "pcb_truth_placed.json"
        truth_path.write_text(json.dumps(truth, ensure_ascii=False, indent=2), encoding="utf-8")
        report["truthPath"] = truth_path.as_posix()

        # 2. Offline self-developed PathFinder 8-dir 45-deg routing
        router = BoardGridRouter(truth, route_spec=route_spec)
        route_res = router.route_all(max_iterations=int(route_spec.get("maxIterations", 25)))
        report["stages"]["step2SelfRouter"] = {
            "ok": route_res["ok"],
            "totalRoutableNets": route_res["totalRoutableNets"],
            "routedNets": route_res["routedNets"],
            "failedNets": route_res["failedNets"],
            "skippedNets": route_res["skippedNets"],
            "iterations": route_res.get("iterations", 0),
            "offlineDrcCount": route_res.get("offlineDrcCount", 0),
            "trackCount": route_res["trackCount"],
            "viaCount": route_res["viaCount"],
            "topTrackLengthMm": route_res.get("topTrackLengthMm", 0.0),
            "bottomTrackLengthMm": route_res.get("bottomTrackLengthMm", 0.0),
            "bottomTrackRatio": route_res.get("bottomTrackRatio", 0.0),
        }

        # 3. Write tracks & vias atomically
        write_res = apply_pcb_routing(
            client=client,
            session_id=sid,
            pcb_uuid=pcb_uuid,
            tracks=route_res["tracks"],
            vias=route_res["vias"],
            clear_existing=True,
        )
        report["stages"]["step2Write"] = write_res

        # 4. Step 3: Crystal Keepout Regions (NO_WIRES + NO_POURS) + Top/Bottom solid GND copper pour
        xtal_keepouts = getattr(router, "crystal_keepout_rects", []) or []
        if xtal_keepouts:
            ko_res = apply_crystal_keepout_regions(
                client=client,
                session_id=sid,
                pcb_uuid=pcb_uuid,
                keepout_rects=xtal_keepouts,
            )
            report["stages"]["step3CrystalKeepout"] = ko_res

        gnd_net = str(route_spec.get("gndNet") or "GND")
        if pour_gnd:
            pour_res = apply_gnd_copper_pour(
                client=client,
                session_id=sid,
                pcb_uuid=pcb_uuid,
                board_outline=router.bo,
                gnd_net=gnd_net,
                layers=[1, 2],
            )
            report["stages"]["step3GndPour"] = pour_res

            # 5. Step 4: Inspect DRC for any isolated GND pads after pour -> auto rescue via!
            mid_drc = client.invoke_js(
                sid,
                "try { return await eda.pcb_Drc.checkDetailed(); } catch (e) { return { error: String(e?.message || e) }; }",
                timeout_ms=120000,
            )
            mid_sum = _summarize_full_drc(mid_drc)
            gnd_pad_by_pos = [
                (p["x"], p["y"])
                for p in router.all_pads
                if p["net"].upper() == gnd_net.upper()
            ]
            unconn_gnd_pts = []
            for nc in mid_sum["noConnections"]:
                pos = nc.get("position") or {}
                if "x" in pos and "y" in pos:
                    px_mm = float(pos["x"]) * MIL_TO_MM
                    py_mm = float(pos["y"]) * MIL_TO_MM
                    # Match against known GND pads within 0.8mm
                    for gx, gy in gnd_pad_by_pos:
                        if abs(gx - px_mm) <= 0.8 and abs(gy - py_mm) <= 0.8:
                            unconn_gnd_pts.append((gx, gy))
                            break
            if unconn_gnd_pts and not bool(route_spec.get("skipGndRescue", False)):
                r_tracks, r_vias = router.generate_rescue_gnd_vias(unconn_gnd_pts, gnd_net=gnd_net)
                if r_tracks or r_vias:
                    apply_pcb_routing(client, sid, pcb_uuid, r_tracks, r_vias, clear_existing=False)
                    client.invoke_js(sid, "await eda.pcb_PrimitivePour.rebuildAllCopperRegions(); return {ok:true};")
                report["stages"]["step4RescueGnd"] = {
                    "isolatedGndDetected": len(unconn_gnd_pts),
                    "rescueTracks": len(r_tracks),
                    "rescueVias": len(r_vias),
                }
            else:
                report["stages"]["step4RescueGnd"] = {"isolatedGndDetected": 0, "rescueVias": 0}

            # 6. Step 5: GND stitching vias
            if add_stitching:
                stitch_vias = router.generate_stitching_vias(
                    gnd_net=gnd_net,
                    spacing_mm=float(route_spec.get("stitchingSpacingMm", 8.0)),
                )
                stitch_res = add_vias_and_rebuild_pour(client, sid, pcb_uuid, stitch_vias, rebuild_pour=True)
                report["stages"]["step5StitchingVias"] = {
                    "stitchingViaCount": len(stitch_vias),
                    "createdVias": stitch_res.get("createdVias", 0),
                }

            # 6b. Closed-loop GND island repair: up to 3 rounds (prune orphan vias -> A* to TH GND pads -> re-check DRC)
            for _repair_round in range(3):
              post_drc = client.invoke_js(
                  sid,
                  "try { return await eda.pcb_Drc.checkDetailed(); } catch (e) { return { error: String(e?.message || e) }; }",
                  timeout_ms=120000,
              )
              post_sum = _summarize_full_drc(post_drc)
              if not post_sum["noConnections"] and not post_sum["otherErrors"]:
                  break
              orphan_via_ids = [
                  str(item["obj1"])
                  for item in (post_sum["noConnections"] + post_sum["otherErrors"])
                  if item.get("obj1") and item.get("obj1Type") in ("Via", "Track", "Line")
              ]
              orphan_via_ids.extend([
                  str(item["obj2"])
                  for item in post_sum["otherErrors"]
                  if item.get("obj2") and item.get("obj2Type") in ("Via",)
              ])
              orphan_via_ids = list(dict.fromkeys(orphan_via_ids))
              if orphan_via_ids:
                client.invoke_js(
                    sid,
                    f"""
const ids = {json.dumps(orphan_via_ids)};
const gndUpper = {json.dumps(gnd_net.upper())};
const toDel = [];
for (const id of ids) {{
  let hit = false;
  try {{
    const v = await eda.pcb_PrimitiveVia.get(id);
    if (v) {{
      const vNet = String((v.getState_Net && v.getState_Net()) || '').trim().toUpperCase();
      const vType = v.getState_ViaType ? Number(v.getState_ViaType()) : 0;
      if (vType === 2 || vNet === gndUpper) hit = true;
    }}
  }} catch (e) {{}}
  if (!hit) {{
    try {{
      const t = await eda.pcb_PrimitiveLine.get(id);
      if (t) {{
        const tNet = String((t.getState_Net && t.getState_Net()) || '').trim().toUpperCase();
        if (tNet === gndUpper) hit = true;
      }}
    }} catch (e) {{}}
  }}
  if (hit) toDel.push(id);
}}
if (toDel.length) {{
  for (let round = 0; round < 5; round++) {{
    let anyLeft = false;
    for (const did of toDel) {{
      try {{ await eda.pcb_PrimitiveVia.delete(did); }} catch (e) {{}}
      try {{ await eda.pcb_PrimitiveLine.delete(did); }} catch (e) {{}}
    }}
    for (const did of toDel) {{
      try {{ if (await eda.pcb_PrimitiveVia.get(did)) anyLeft = true; }} catch (e) {{}}
      try {{ if (await eda.pcb_PrimitiveLine.get(did)) anyLeft = true; }} catch (e) {{}}
    }}
    if (!anyLeft) break;
  }}
  await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
}}
return toDel.length;
""",
                )
              retry_gnd_pts = []
              for nc in post_sum["noConnections"]:
                  if nc.get("obj1Type") == "Via":
                      continue
                  pos = nc.get("position") or {}
                  if "x" in pos and "y" in pos:
                      px_mm = float(pos["x"]) * MIL_TO_MM
                      py_mm = float(pos["y"]) * MIL_TO_MM
                      for gx, gy in gnd_pad_by_pos:
                          if abs(gx - px_mm) <= 0.8 and abs(gy - py_mm) <= 0.8:
                              retry_gnd_pts.append((gx, gy))
                              break
              if not retry_gnd_pts:
                  break
              r2_tracks, r2_vias = router.generate_rescue_gnd_vias(
                  retry_gnd_pts,
                  gnd_net=gnd_net,
                  max_radius_mm=5.5,
                  force_astar=True,
                  th_only=(_repair_round < 1),
              )
              if not (r2_tracks or r2_vias):
                  break
              apply_pcb_routing(client, sid, pcb_uuid, r2_tracks, r2_vias, clear_existing=False)
              client.invoke_js(sid, "await eda.pcb_PrimitivePour.rebuildAllCopperRegions(); return true;")

            # 6b-final: Prune any remaining orphan GND vias/tracks in No Connection or Safe Spacing
            try:
                fin_drc = client.invoke_js(
                    sid,
                    "try { return await eda.pcb_Drc.checkDetailed(); } catch (e) { return {}; }",
                    timeout_ms=120000,
                )
                fin_sum = _summarize_full_drc(fin_drc)
                fin_orphans = list(dict.fromkeys([
                    str(it["obj1"])
                    for it in (fin_sum["noConnections"] + fin_sum["otherErrors"])
                    if it.get("obj1") and it.get("obj1Type") in ("Via", "Track", "Line")
                ] + [
                    str(it["obj2"])
                    for it in fin_sum["otherErrors"]
                    if it.get("obj2") and it.get("obj2Type") in ("Via",)
                ]))
                if fin_orphans:
                    client.invoke_js(
                        sid,
                        f"""
const ids = {json.dumps(fin_orphans)};
const gndUpper = {json.dumps(gnd_net.upper())};
const toDel = [];
for (const id of ids) {{
  let hit = false;
  try {{
    const v = await eda.pcb_PrimitiveVia.get(id);
    if (v) {{
      const vNet = String((v.getState_Net && v.getState_Net()) || '').trim().toUpperCase();
      const vType = v.getState_ViaType ? Number(v.getState_ViaType()) : 0;
      if (vType === 2 || vNet === gndUpper) hit = true;
    }}
  }} catch (e) {{}}
  if (!hit) {{
    try {{
      const t = await eda.pcb_PrimitiveLine.get(id);
      if (t) {{
        const tNet = String((t.getState_Net && t.getState_Net()) || '').trim().toUpperCase();
        if (tNet === gndUpper) hit = true;
      }}
    }} catch (e) {{}}
  }}
  if (hit) toDel.push(id);
}}
if (toDel.length) {{
  for (let r = 0; r < 5; r++) {{
    let any = false;
    for (const did of toDel) {{
      try {{ await eda.pcb_PrimitiveVia.delete(did); }} catch (e) {{}}
      try {{ await eda.pcb_PrimitiveLine.delete(did); }} catch (e) {{}}
    }}
    for (const did of toDel) {{
      try {{ if (await eda.pcb_PrimitiveVia.get(did)) any = true; }} catch (e) {{}}
      try {{ if (await eda.pcb_PrimitiveLine.get(did)) any = true; }} catch (e) {{}}
    }}
    if (!any) break;
  }}
  await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
}}
return toDel.length;
""",
                    )
            except Exception:  # noqa: BLE001
                pass

        # 6c. 地脚兜底：铺铜到不了的 GND SMD 焊盘，在焊盘内部打"盘中地孔"接到底层铺铜。
        #     逐候选偏移做真机 DRC 判定，只保留零新增违规的位置（可复现、不靠手调）。
        if pour_gnd and bool(route_spec.get("gndPadViaInPad", True)):
            try:
                gnd_pad_rects = [
                    (float(p["x"]), float(p["y"]), float(p["width"]), float(p["height"]))
                    for p in router.all_pads
                    if str(p["net"]).upper() == gnd_net.upper() and p["layers"] == (0,)
                ]
                vid = client.invoke_js(
                    sid,
                    """
const list=(await eda.dmt_Pcb.getAllPcbsInfo())||[];
const _tid=await eda.dmt_EditorControl.openDocument(list[0].uuid);
await eda.dmt_EditorControl.waitForDocumentReady(_tid, 60000);
const {rects}=__CLI__.args;
const MM=39.37007874015748;
async function drc(){ return await eda.pcb_Drc.checkDetailed(); }
function splitDrc(d){
  let nc=0, other=0;
  for (const v of (d.violations||[])){
    if (v.errorType==='No Connection') nc++; else other++;
  }
  return {nc, other};
}
let base=await drc();
const targets=[];
for (const v of (base.violations||[])){
  if (v.errorType!=='No Connection' || v.obj1Type!=='SMD Pad') continue;
  const x=(v.position?.x||0)/MM, y=(v.position?.y||0)/MM;
  for (const r of rects){ if (Math.abs(r[0]-x)<=0.8 && Math.abs(r[1]-y)<=0.8){ targets.push(r); break; } }
}
const fixed=[];
let bestS=splitDrc(base);
for (const r of targets){
  const [px,py,pw,ph]=r;
  const offs=[[0,0],[0,-0.25],[0,0.25],[-0.25,0],[0.25,0]];
  let done=false;
  for (const o of offs){
    const vx=px+o[0], vy=py+o[1];
    let created=null;
    try{
      created=await eda.pcb_PrimitiveVia.create('GND', vx*MM, vy*MM, 0.3*MM, 0.6*MM, 1, null, null, false);
    }catch(e){ continue; }
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    const cur=splitDrc(await drc());
    if (cur.nc<bestS.nc && cur.other<=bestS.other){ fixed.push([vx,vy]); bestS=cur; done=true; break; }
    const vidId = created.getState_PrimitiveId ? created.getState_PrimitiveId() : created.id;
    for (let rr=0; rr<5; rr++){
      try{ if (!(await eda.pcb_PrimitiveVia.get(vidId))) break; await eda.pcb_PrimitiveVia.delete(vidId); }catch(e){ break; }
    }
    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
  }
  if (!done) fixed.push([px,py,0]);
}
const d=await drc();
return {targets:targets.length, fixed:fixed, remaining:(d.violations||[]).length};
""",
                    timeout_ms=600000,
                    args={"rects": gnd_pad_rects},
                )
                report["stages"]["step6cGndPadViaInPad"] = {
                    "targets": (vid or {}).get("targets", 0),
                    "fixed": (vid or {}).get("fixed", []),
                    "remainingDrc": (vid or {}).get("remaining", None),
                }
            except Exception as _exc:  # noqa: BLE001
                report["stages"]["step6cGndPadViaInPad"] = {"error": str(_exc)[:200]}

        # 7. Final Native Save + Full Official PCB DRC + High-Res 2D PNG Screenshot
        png_path = out_dir / f"{project_path.stem}_pcb_routed.png"
        save_res = save_pcb_and_audit(client, sid, pcb_uuid, png_path)
        final_drc = _summarize_full_drc(save_res.get("drcRaw"))
        report["stages"]["nativeSave"] = {"ok": save_res["saved"], "saved": save_res["saved"]}
        report["stages"]["finalDrc"] = final_drc
        if save_res.get("drcError"):
            report["stages"]["finalDrc"]["drcError"] = save_res["drcError"]
        report["stages"]["postSaveScreenshot"] = save_res["screenshot"]

    report["ok"] = bool(
        route_res["ok"]
        and save_res["saved"]
        and final_drc["otherErrorCount"] == 0
        and final_drc["noConnectionCount"] == 0
    )
    return report


def run_silkscreen(
    project_path: Path,
    out_dir: Path,
    font_mil: float = 36.0,
    min_font_mil: float = 32.0,
    line_width_mil: float = 6.0,
    headless: bool = False,
    keep_open: bool = True,
) -> Dict[str, Any]:
    """
    Step 6 Standalone Silkscreen Organizer:
    ONLY moves/rotates/resizes visible Designator attributes — NEVER moves any component footprint,
    routing track, via, or copper pour!
    """
    out_dir.mkdir(parents=True, exist_ok=True)
    client = EdaCliClient()
    report: Dict[str, Any] = {
        "projectPath": project_path.as_posix(),
        "stages": {},
    }

    with client.session(
        project_path=project_path,
        headless=headless,
        keep_open=keep_open,
        reuse=True,
        lock_owner=f"pcb_silkscreen:{project_path.stem}",
    ) as sess:
        sid = str(sess["sessionId"])
        report["sessionReused"] = bool(sess.get("reused", False))

        pcb_info = client.invoke_js(
            sid,
            "for (let i = 0; i < 20; i++) { const pcbs = (await eda.dmt_Pcb.getAllPcbsInfo()) || []; if (pcbs.length) return pcbs[0]; await new Promise(r => setTimeout(r, 800)); } throw new Error('NO_PCB');",
        )
        pcb_uuid = str(pcb_info["uuid"])
        truth = pull_pcb_truth(client, sid, pcb_uuid)
        scene = pull_silkscreen_scene(client, sid, pcb_uuid, pcb_truth=truth)
        plan = compute_silkscreen_placements(
            scene,
            preferred_font_mil=font_mil,
            min_font_mil=min_font_mil,
            line_width_mil=line_width_mil,
        )
        report["stages"]["silkscreenPlan"] = {
            "ok": plan["ok"],
            "totalDesignators": plan["totalDesignators"],
            "updatedCount": plan["updatedCount"],
            "zeroOverlapCount": plan["zeroOverlapCount"],
            "unresolved": plan["unresolved"],
        }

        apply_res = apply_silkscreen_updates(client, sid, pcb_uuid, plan["updates"])
        report["stages"]["silkscreenWrite"] = apply_res

        png_path = out_dir / f"{project_path.stem}_pcb_silkscreen.png"
        save_res = save_pcb_and_audit(client, sid, pcb_uuid, png_path)
        final_drc = _summarize_full_drc(save_res.get("drcRaw"))
        report["stages"]["nativeSave"] = {"ok": save_res["saved"], "saved": save_res["saved"]}
        report["stages"]["finalDrc"] = final_drc
        report["stages"]["postSaveScreenshot"] = save_res["screenshot"]

    report["ok"] = bool(
        plan["ok"]
        and apply_res.get("ok")
        and save_res["saved"]
        and final_drc["otherErrorCount"] == 0
        and final_drc["noConnectionCount"] == 0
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

    p_rt = sub.add_parser("route", help="Steps 2-5: Self-developed 45-deg Router + GND Pour + Rescue Vias + Stitching Vias + DRC + PNG")
    p_rt.add_argument("--project", required=True, help="Path to local .eprj3 project (with placed PCB layout)")
    p_rt.add_argument("--out", required=True, help="Output directory for routing report & post-save PNG")
    p_rt.add_argument("--route-spec", default=None, help="Optional JSON strategy file (netWidthsMil, clearanceMil, skipNets, etc.)")
    p_rt.add_argument("--no-pour", action="store_true", help="Skip GND copper pour")
    p_rt.add_argument("--no-stitching", action="store_true", help="Skip GND stitching vias")
    p_rt.add_argument("--headless", action="store_true", help="Run headless instead of visible window")
    p_rt.add_argument("--keep-open", action="store_true", default=True, help="Keep visible window open after completion (default: True)")
    p_rt.add_argument("--close-after", action="store_true", help="Close CLI-opened session window after completion")

    p_sk = sub.add_parser("silkscreen", help="Step 6: Zero-overlap Designator silkscreen organizer (never moves footprints)")
    p_sk.add_argument("--project", required=True, help="Path to local .eprj3 project")
    p_sk.add_argument("--out", required=True, help="Output directory for silkscreen report & post-save PNG")
    p_sk.add_argument("--font-mil", type=float, default=36.0, help="Preferred designator font height in mil (default: 36)")
    p_sk.add_argument("--min-font-mil", type=float, default=32.0, help="Minimum fallback font height in mil (default: 32)")
    p_sk.add_argument("--line-width-mil", type=float, default=6.0, help="Silkscreen stroke width in mil (default: 6)")
    p_sk.add_argument("--headless", action="store_true", help="Run headless instead of visible window")
    p_sk.add_argument("--keep-open", action="store_true", default=True, help="Keep visible window open after completion (default: True)")
    p_sk.add_argument("--close-after", action="store_true", help="Close CLI-opened session window after completion")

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

    if args.cmd == "route":
        res = run_route(
            project_path=proj_path,
            out_dir=out_dir,
            route_spec_path=Path(args.route_spec).expanduser().resolve() if args.route_spec else None,
            pour_gnd=not args.no_pour,
            add_stitching=not args.no_stitching,
            headless=headless,
            keep_open=keep_open,
        )
        (out_dir / "pcb_route_report.json").write_text(
            json.dumps(res, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        print(json.dumps(res, ensure_ascii=False, indent=2))
        return 0 if res.get("ok") else 1

    if args.cmd == "silkscreen":
        res = run_silkscreen(
            project_path=proj_path,
            out_dir=out_dir,
            font_mil=args.font_mil,
            min_font_mil=args.min_font_mil,
            line_width_mil=args.line_width_mil,
            headless=headless,
            keep_open=keep_open,
        )
        (out_dir / "pcb_silkscreen_report.json").write_text(
            json.dumps(res, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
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
