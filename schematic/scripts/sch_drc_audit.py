"""
MyEDA Schematic L2 - Post-Save Reverse Netlist Audit & Official DRC (sch_drc_audit.py)
严格在 L1 原生保存与磁盘落盘核验之后执行：
1. 调用 SCH_Document.waitForAllDocsConsistent 等待画布与网表重建完成
2. 调用 SCH_Netlist.getNetlist('JLCEDA') 反读编辑器真实网表，与 spec.json 的 expectedNets 逐脚双向对账（含异网短路检测）
3. 调用 SCH_Drc.check(true, false, true) 执行嘉立创原生原理图 DRC，按 fatalError / error / warn 分级汇总
"""

from __future__ import annotations

import json
from typing import Any, Dict, List, Optional, Tuple

from eda_client import EdaCliClient


def _extract_pin_net_map(netlist_text: str) -> Tuple[Dict[Tuple[str, str], str], Dict[str, Any]]:
    """
    Parse JLCEDA JSON netlist string into {(designator, pinNumber): realNetName}.
    Handles both list and dict shapes of `components` and `pins`.
    """
    pin_map: Dict[Tuple[str, str], str] = {}
    meta: Dict[str, Any] = {"parsed": False, "componentCount": 0}
    if not netlist_text or not netlist_text.strip():
        meta["reason"] = "empty_netlist"
        return pin_map, meta

    try:
        data = json.loads(netlist_text)
    except json.JSONDecodeError as e:
        meta["reason"] = f"json_decode_error: {e}"
        return pin_map, meta

    meta["parsed"] = True
    comps = data.get("components") if isinstance(data, dict) else data
    if isinstance(comps, dict):
        comp_iter = list(comps.values())
    elif isinstance(comps, list):
        comp_iter = comps
    else:
        comp_iter = []

    meta["componentCount"] = len(comp_iter)
    for c in comp_iter:
        if not isinstance(c, dict):
            continue
        props = c.get("props") if isinstance(c.get("props"), dict) else {}
        des = str(
            c.get("designator")
            or c.get("Designator")
            or props.get("Designator")
            or props.get("designator")
            or c.get("name")
            or ""
        ).strip()
        if not des:
            continue
        pins = c.get("pinInfoMap") or c.get("pins")
        if isinstance(pins, dict):
            for pnum, net_val in pins.items():
                if isinstance(net_val, dict):
                    real_pnum = str(net_val.get("number") or pnum).strip()
                    net_name = str(net_val.get("net") or "").strip()
                else:
                    real_pnum = str(pnum).strip()
                    net_name = str(net_val or "").strip()
                pin_map[(des, real_pnum)] = net_name
        elif isinstance(pins, list):
            for p in pins:
                if not isinstance(p, dict):
                    continue
                pnum = str(p.get("number") or p.get("pinNumber") or p.get("pin") or "").strip()
                net_name = str(p.get("net") or p.get("netName") or "").strip()
                if pnum:
                    pin_map[(des, pnum)] = net_name

    return pin_map, meta


def _reconcile_expected_nets(
    pin_map: Dict[Tuple[str, str], str],
    expected_nets: Dict[str, List[str]],
) -> Dict[str, Any]:
    """
    Compare expectedNets ({ "VCC_3V3": ["U1.2", "C2.1", "R1.1"], ... }) against real netlist pin_map.
    Checks:
      1. Missing pins / unconnected pins
      2. Split nets (pins expected on same net landed on different real nets)
      3. Shorted nets (two distinct expected nets landed on the same real net!)
    """
    mismatches: List[Dict[str, Any]] = []
    real_net_owners: Dict[str, str] = {}
    checked_nets = 0

    for exp_net, endpoints in (expected_nets or {}).items():
        checked_nets += 1
        observed: Dict[str, List[str]] = {}
        for ep in endpoints:
            if "." not in ep:
                mismatches.append({
                    "code": "INVALID_EXPECTED_ENDPOINT",
                    "expectedNet": exp_net,
                    "endpoint": ep,
                })
                continue
            des, pin = ep.split(".", 1)
            key = (des.strip(), pin.strip())
            if key not in pin_map:
                mismatches.append({
                    "code": "PIN_MISSING_IN_NETLIST",
                    "expectedNet": exp_net,
                    "endpoint": ep,
                })
                continue
            real_net = pin_map[key]
            if not real_net:
                mismatches.append({
                    "code": "PIN_UNCONNECTED",
                    "expectedNet": exp_net,
                    "endpoint": ep,
                })
                continue
            observed.setdefault(real_net, []).append(ep)

        if len(observed) > 1:
            mismatches.append({
                "code": "NET_SPLIT",
                "expectedNet": exp_net,
                "observedRealNets": observed,
            })
        elif len(observed) == 1:
            real_net = next(iter(observed.keys()))
            if real_net in real_net_owners and real_net_owners[real_net] != exp_net:
                mismatches.append({
                    "code": "NET_SHORTED",
                    "realNet": real_net,
                    "shortedExpectedNets": [real_net_owners[real_net], exp_net],
                })
            else:
                real_net_owners[real_net] = exp_net

    return {
        "ok": len(mismatches) == 0,
        "checkedNets": checked_nets,
        "mismatches": mismatches,
    }


def run_drc_and_netlist_audit(
    client: EdaCliClient,
    session_id: str,
    expected_nets: Optional[Dict[str, List[str]]] = None,
    strict_drc: bool = False,
) -> Dict[str, Any]:
    """
    Run native SCH_Drc.check(true, false, true) and SCH_Netlist.getNetlist('JLCEDA')
    AFTER native save + canvas consistency barrier.
    """
    js = """
    // 确保画布与网表计算完全落稳
    const consistent = await eda.sch_Document.waitForAllDocsConsistent({ timeoutMs: 60000 });
    if (!consistent || !consistent.ok) {
      throw new Error(`AUDIT_CONSISTENT_FAILED: ${JSON.stringify(consistent)}`);
    }

    // 1. 官方原生原理图 DRC（详细数组模式，不弹窗）
    let drcRaw = [];
    let drcErr = null;
    try {
      const res = await eda.sch_Drc.check(true, false, true);
      drcRaw = Array.isArray(res) ? res : [];
    } catch (e) {
      drcErr = String(e?.message || e);
    }

    // 2. 官方原生网表（JLCEDA JSON 格式）
    let netlistText = '';
    let netlistErr = null;
    try {
      netlistText = await eda.sch_Netlist.getNetlist('JLCEDA');
    } catch (e) {
      netlistErr = String(e?.message || e);
    }

    return {
      consistent,
      drcRaw,
      drcErr,
      netlistText: typeof netlistText === 'string' ? netlistText : JSON.stringify(netlistText || ''),
      netlistErr
    };
    """
    raw = client.invoke_js(session_id, js, timeout_ms=90000)

    # Classify DRC violations
    fatal_list: List[Any] = []
    error_list: List[Any] = []
    warn_list: List[Any] = []
    for item in raw.get("drcRaw") or []:
        t = str(item.get("type", "")).lower() if isinstance(item, dict) else "error"
        if "fatal" in t:
            fatal_list.append(item)
        elif "warn" in t:
            warn_list.append(item)
        else:
            error_list.append(item)

    drc_ok = (
        raw.get("drcErr") is None
        and len(fatal_list) == 0
        and len(error_list) == 0
        and (not strict_drc or len(warn_list) == 0)
    )

    # Netlist reverse reconciliation
    pin_map, net_meta = _extract_pin_net_map(raw.get("netlistText") or "")
    if expected_nets:
        recon = _reconcile_expected_nets(pin_map, expected_nets)
    else:
        recon = {"ok": True, "checkedNets": 0, "mismatches": [], "note": "no expectedNets specified"}

    return {
        "ok": bool(drc_ok and recon["ok"] and raw.get("netlistErr") is None),
        "drc": {
            "ok": drc_ok,
            "error": raw.get("drcErr"),
            "fatalCount": len(fatal_list),
            "errorCount": len(error_list),
            "warnCount": len(warn_list),
            "fatals": fatal_list,
            "errors": error_list,
            "warnings": warn_list,
        },
        "netlistAudit": {
            "ok": bool(recon["ok"] and raw.get("netlistErr") is None),
            "error": raw.get("netlistErr"),
            "meta": net_meta,
            "pinCount": len(pin_map),
            **recon,
        },
    }
