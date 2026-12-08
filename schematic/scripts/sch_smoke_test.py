"""
MyEDA Schematic L1 - End-to-End Real-Machine Smoke Test
实机端到端验证：
1. CLI 自动检测 + doctor + mode query
2. 默认可见窗口（--headless false）打开/创建测试工程
3. 查库放 2 个真实电阻（C25804）+ 读取真实引脚几何 + 正交连线 + VCC/GND 符号 + 网络标签
4. 执行原生保存（SCH_Document.save）+ 双屏障 + 本地文件检查
5. 保存后执行一致性反读 + 正常窗口截图导出
6. 将嘉立创EDA 窗口最小化，再次执行后置截图导出，验证最小化状态下截图是否正常
7. 关闭会话并在必要时跨会话复核落盘结果
"""

from __future__ import annotations

import argparse
import ctypes
import json
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from eda_client import EdaCliClient
from sch_ops import apply_schematic_ops, ensure_schematic_identity, get_runtime_env, search_device
from sch_save_verify import (
    export_post_save_screenshot,
    save_verify_and_screenshot,
    verify_post_save_consistency,
)


def _find_lceda_hwnds() -> List[int]:
    """Find visible top-level JLCEDA / EasyEDA Pro window handles by process name on Windows."""
    if sys.platform != "win32":
        return []
    import csv
    import io
    import subprocess

    target_pids: set[int] = set()
    for img in ("lceda-pro.exe", "easyeda-pro.exe"):
        try:
            out = subprocess.check_output(
                ["tasklist", "/FI", f"IMAGENAME eq {img}", "/FO", "CSV", "/NH"],
                text=True,
                encoding="utf-8",
                errors="replace",
            )
            for row in csv.reader(io.StringIO(out)):
                if len(row) >= 2 and row[0].lower() == img:
                    target_pids.add(int(row[1]))
        except Exception:
            pass
    if not target_pids:
        return []

    user32 = ctypes.windll.user32
    hwnds: List[int] = []
    EnumWindowsProc = ctypes.WINFUNCTYPE(ctypes.c_bool, ctypes.c_void_p, ctypes.c_void_p)

    def callback(hwnd: int, _lparam: int) -> bool:
        if not user32.IsWindowVisible(hwnd):
            return True
        pid = ctypes.c_ulong()
        user32.GetWindowThreadProcessId(hwnd, ctypes.byref(pid))
        if pid.value in target_pids:
            hwnds.append(int(hwnd))
        return True

    user32.EnumWindows(EnumWindowsProc(callback), 0)
    return hwnds


def _set_windows_state(hwnds: List[int], minimize: bool) -> int:
    """Minimize (SW_MINIMIZE=6) or restore (SW_RESTORE=9) given Windows HWNDs."""
    if sys.platform != "win32" or not hwnds:
        return 0
    user32 = ctypes.windll.user32
    cmd = 6 if minimize else 9
    count = 0
    for h in hwnds:
        user32.ShowWindow(h, cmd)
        count += 1
    time.sleep(0.8)
    return count


def _create_temp_project_in_session(client: EdaCliClient, session_id: str, name_prefix: str) -> Dict[str, Any]:
    """Create a fresh test project inside the running session and open it."""
    js = """
    const { namePrefix } = __CLI__.args;
    const sleep = (ms) => new Promise(r => eda.sys_Timer.setTimeoutTimer('myeda-p-' + Math.random(), ms, r));
    const ts = Date.now();
    const friendly = `${namePrefix}_${ts}`;
    const projName = `myeda-l1-smoke-${ts}`;
    let projUuid = null;
    let lastErr = null;
    for (let attempt = 0; attempt < 5; attempt++) {
      try {
        projUuid = await eda.dmt_Project.createProject(
          friendly,
          projName,
          undefined,
          undefined,
          'MyEDA L1 schematic smoke test',
          undefined,
          'eprj3'
        );
        if (projUuid) break;
      } catch (e) {
        lastErr = e;
      }
      await sleep(1500);
    }
    if (!projUuid) throw new Error(`CREATE_PROJECT_FAILED: ${lastErr ? lastErr.message : 'undefined'}`);
    await sleep(1500);
    const opened = await eda.dmt_Project.openProject(projUuid);
    await eda.dmt_Project.waitForReady(projUuid, 60000);
    const info = await eda.dmt_Project.getCurrentProjectInfo();
    return {
      projUuid,
      friendly,
      projName,
      opened: Boolean(opened),
      info
    };
    """
    return client.invoke_js(session_id, js, args={"namePrefix": name_prefix}, timeout_ms=90000)


def run_smoke_test(
    project_path: Optional[str],
    output_dir: Path,
    headless: bool = False,
    keep_open: bool = False,
    test_minimize: bool = True,
) -> Dict[str, Any]:
    output_dir.mkdir(parents=True, exist_ok=True)
    client = EdaCliClient()
    report: Dict[str, Any] = {"steps": {}}

    # 1. Health check
    health = client.health_check()
    report["steps"]["health"] = {
        "executable": health["executable"],
        "version": (health["detection"] or {}).get("version"),
        "mode": health["mode"],
        "doctorConnectedBefore": health["doctor"].get("connected"),
    }

    # 2. Open session (visible window by default)
    with client.session(project_path=project_path, headless=headless, keep_open=keep_open) as sess:
        sid = str(sess["sessionId"])
        report["steps"]["session"] = sess

        env = get_runtime_env(client, sid)
        report["steps"]["runtimeEnv"] = env

        if not project_path:
            proj = _create_temp_project_in_session(client, sid, "MyEDA_L1_Smoke")
            report["steps"]["createdProject"] = proj

        # 3. Resolve / create schematic page identity
        identity = ensure_schematic_identity(client, sid, create_if_empty=True)
        report["steps"]["identity"] = identity

        # 4. Search a real resistor by LCSC code (C25804 = 10k 0402)
        devices = search_device(client, sid, lcsc_id="C25804")
        if not devices:
            devices = search_device(client, sid, keyword="10k 0402")
        if not devices:
            raise RuntimeError("Failed to find test resistor in library")
        dev = devices[0]
        report["steps"]["device"] = dev

        # 5. Place 2 resistors + read real pin geometry + connect wires + VCC/GND + NetLabel
        ops = [
            {
                "op": "add_component",
                "ref": "r1",
                "libraryUuid": dev["libraryUuid"],
                "name": dev["name"],
                "x": 200,
                "y": 200,
                "designator": "R1",
            },
            {
                "op": "add_component",
                "ref": "r2",
                "libraryUuid": dev["libraryUuid"],
                "name": dev["name"],
                "x": 400,
                "y": 200,
                "designator": "R2",
            },
            # Wire from R1 pin 1 leftwards by 60
            {
                "op": "add_wire",
                "line": [
                    {"pinRef": {"ref": "r1", "pin": "1"}},
                    {"pinRef": {"ref": "r1", "pin": "1"}, "dx": -60, "dy": 0},
                ],
                "net": "VCC_3V3",
            },
            # Wire connecting R1 pin 2 to R2 pin 1
            {
                "op": "add_wire",
                "line": [
                    {"pinRef": {"ref": "r1", "pin": "2"}},
                    {"pinRef": {"ref": "r2", "pin": "1"}},
                ],
                "net": "MID_NODE",
            },
            # Wire from R2 pin 2 rightwards by 60
            {
                "op": "add_wire",
                "line": [
                    {"pinRef": {"ref": "r2", "pin": "2"}},
                    {"pinRef": {"ref": "r2", "pin": "2"}, "dx": 60, "dy": 0},
                ],
                "net": "GND",
            },
            # Power flag at VCC_3V3 wire end
            {
                "op": "add_net_flag",
                "type": "Power",
                "net": "VCC_3V3",
                "point": {"pinRef": {"ref": "r1", "pin": "1"}, "dx": -60, "dy": 0},
            },
            # Ground flag at GND wire end
            {
                "op": "add_net_flag",
                "type": "Ground",
                "net": "GND",
                "point": {"pinRef": {"ref": "r2", "pin": "2"}, "dx": 60, "dy": 0},
            },
            # Net label on MID_NODE
            {
                "op": "add_net_label",
                "net": "MID_NODE",
                "point": {"pinRef": {"ref": "r1", "pin": "2"}, "dx": 20, "dy": 0},
            },
        ]
        batch = apply_schematic_ops(client, sid, identity, ops)
        report["steps"]["placement"] = batch["counts"]
        report["steps"]["placedComponents"] = [
            {
                "designator": c["designator"],
                "primitiveId": c["primitiveId"],
                "pinCount": len(c.get("pins") or []),
            }
            for c in batch["created"]["components"]
        ]

        # 6. Native Save -> Persist Barrier -> Disk Check -> Post-Save Consistency -> Post-Save Screenshot (Normal)
        normal_png = output_dir / "post_save_normal.png"
        gate = save_verify_and_screenshot(
            client=client,
            session_id=sid,
            identity=identity,
            project_path=project_path,
            expected_components=batch["created"]["components"],
            expected_min_wires=3,
            expected_min_net_flags=2,
            screenshot_path=normal_png,
        )
        report["steps"]["saveAndVerify"] = {
            "ok": gate["ok"],
            "saved": gate["save"]["saveResult"]["saved"],
            "prePersist": gate["save"]["saveResult"]["prePersist"],
            "postPersist": gate["save"]["saveResult"]["postPersist"],
            "diskAfter": gate["save"]["diskAfter"],
            "verifyCounts": gate["verify"]["counts"],
            "verifyIssues": gate["verify"]["issues"],
            "normalScreenshot": gate["screenshot"],
        }

        # 7. Minimize window test -> Post-save screenshot while minimized
        if test_minimize and not headless and sys.platform == "win32":
            hwnds = _find_lceda_hwnds()
            minimized_count = _set_windows_state(hwnds, minimize=True)
            try:
                min_png = output_dir / "post_save_minimized.png"
                min_shot = export_post_save_screenshot(
                    client=client,
                    session_id=sid,
                    identity=identity,
                    output_path=min_png,
                )
                report["steps"]["minimizedScreenshot"] = {
                    "hwndCount": len(hwnds),
                    "minimizedCount": minimized_count,
                    "result": min_shot,
                }
            finally:
                if keep_open:
                    _set_windows_state(hwnds, minimize=False)

    # 8. Cross-session reload verification if local project_path was given
    if project_path:
        with client.session(project_path=project_path, headless=headless, keep_open=False) as sess2:
            sid2 = str(sess2["sessionId"])
            id2 = ensure_schematic_identity(client, sid2, create_if_empty=False)
            # Open page so canvas readback is populated
            client.invoke_js(
                sid2,
                """
                const tabId = await eda.dmt_EditorControl.openDocument(__CLI__.args.pageUuid);
                await eda.dmt_EditorControl.waitForDocumentReady(tabId, 60000);
                return { tabId };
                """,
                args={"pageUuid": id2["pageUuid"]},
            )
            reload_verify = verify_post_save_consistency(
                client=client,
                session_id=sid2,
                identity=id2,
                expected_components=[{"designator": "R1"}, {"designator": "R2"}],
                expected_min_wires=3,
                expected_min_net_flags=2,
            )
            report["steps"]["crossSessionReloadVerify"] = reload_verify

    report["ok"] = bool(
        report["steps"]["saveAndVerify"]["ok"]
        and (
            "minimizedScreenshot" not in report["steps"]
            or report["steps"]["minimizedScreenshot"]["result"].get("ok")
        )
        and (
            "crossSessionReloadVerify" not in report["steps"]
            or report["steps"]["crossSessionReloadVerify"].get("ok")
        )
    )
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description="MyEDA Schematic L1 End-to-End Smoke Test")
    parser.add_argument("--project", default=None, help="Existing local .eprj3 path (optional)")
    parser.add_argument("--out", required=True, help="Output directory for post-save screenshots and report")
    parser.add_argument("--headless", action="store_true", help="Run headless instead of visible window")
    parser.add_argument("--keep-open", action="store_true", help="Keep visible window open after test")
    parser.add_argument("--no-minimize-test", action="store_true", help="Skip minimized-window screenshot test")
    args = parser.parse_args()

    out_dir = Path(args.out).expanduser().resolve()
    res = run_smoke_test(
        project_path=args.project,
        output_dir=out_dir,
        headless=args.headless,
        keep_open=args.keep_open,
        test_minimize=not args.no_minimize_test,
    )
    report_file = out_dir / "smoke_report.json"
    report_file.write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(res, ensure_ascii=False, indent=2))
    return 0 if res.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
