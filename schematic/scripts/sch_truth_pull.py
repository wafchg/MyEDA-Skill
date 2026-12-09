"""
MyEDA Schematic L2 - Pulse 1: Truth Puller (sch_truth_pull.py)
脉冲 1（同步拉真相）：
一次调用 CLI，批量拉取本板原理图设计稿（spec.json）中全部器件的：
  1. 真实库器件信息（libraryUuid, name, uuid, supplierId, symbolUuid）
  2. 真实符号几何信息（LIB_Symbol.getGeometry: bodyBBox, fullBBox, pins, textAnchors）
缓存到本地 truth_cache.json，供 L2 离线正向预检实现毫秒级零渲染迭代。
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

from eda_client import EdaCliClient, env_flag
from sch_sheets import recommend_sheet_from_truth


def _part_cache_key(part: Dict[str, Any]) -> str:
    """Stable lookup key for a component part specification."""
    if part.get("partKey"):
        return str(part["partKey"])
    lcsc = str(part.get("lcsc") or "").strip().upper()
    sub = str(part.get("subPartName") or "").strip()
    if lcsc:
        return f"LCSC:{lcsc}" + (f":{sub}" if sub else "")
    kw = str(part.get("keyword") or part.get("name") or "").strip()
    return f"KW:{kw}" + (f":{sub}" if sub else "")


def collect_unique_parts(spec: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Extract unique part descriptors from spec['parts'] and spec['components']."""
    seen: Dict[str, Dict[str, Any]] = {}
    for src in (spec.get("parts") or []) + (spec.get("components") or []):
        if not isinstance(src, dict):
            continue
        if not any(src.get(k) for k in ("lcsc", "keyword", "name", "partKey")):
            continue
        key = _part_cache_key(src)
        if key not in seen:
            seen[key] = {
                "partKey": key,
                "lcsc": src.get("lcsc"),
                "keyword": src.get("keyword") or src.get("name"),
                "subPartName": src.get("subPartName"),
            }
    return list(seen.values())


def pull_truth_in_session(
    client: EdaCliClient,
    session_id: str,
    parts: List[Dict[str, Any]],
    timeout_ms: int = 120000,
) -> Dict[str, Any]:
    """Batch-fetch real device + LIB_Symbol.getGeometry for every part in one invoke call."""
    js = """
    const { parts } = __CLI__.args;
    const sleep = (ms) => new Promise(r => eda.sys_Timer.setTimeoutTimer('myeda-tp-' + Math.random(), ms, r));

    const results = {};
    const errors = [];

    for (const p of (parts || [])) {
      const key = p.partKey;
      try {
        let dev = null;
        if (p.lcsc) {
          const res = await eda.lib_Device.getByLcscIds(p.lcsc);
          const list = Array.isArray(res) ? res : (res ? [res] : []);
          dev = list.find(Boolean) || null;
        }
        if (!dev && p.keyword) {
          for (let attempt = 0; attempt < 4; attempt++) {
            try {
              const res = await eda.lib_Device.search(p.keyword, undefined, undefined, undefined, 5, 1);
              if (res && res.length > 0) {
                dev = res[0];
                break;
              }
            } catch (e) {
              await sleep(800);
            }
          }
        }
        if (!dev) {
          errors.push({ partKey: key, error: 'DEVICE_NOT_FOUND' });
          continue;
        }

        const symbolUuid = dev.symbol?.uuid || dev.symbolUuid || null;
        const symbolLibraryUuid = dev.symbol?.libraryUuid || dev.libraryUuid || null;
        let geometry = null;
        if (symbolUuid && symbolLibraryUuid) {
          geometry = await eda.lib_Symbol.getGeometry(
            symbolUuid,
            symbolLibraryUuid,
            p.subPartName || undefined
          );
        }

        results[key] = {
          partKey: key,
          device: {
            uuid: dev.uuid,
            libraryUuid: dev.libraryUuid,
            name: dev.name,
            supplierId: dev.supplierId || p.lcsc || '',
            symbolUuid,
            symbolLibraryUuid,
            footprintUuid: dev.footprint?.uuid || dev.footprintUuid || null,
            footprintName: dev.footprint?.name || dev.footprintName || null
          },
          geometry: geometry || null
        };
      } catch (e) {
        errors.push({ partKey: key, error: String(e?.message || e) });
      }
    }

    return {
      ok: errors.length === 0,
      pulledCount: Object.keys(results).length,
      parts: results,
      errors
    };
    """
    return client.invoke_js(session_id, js, args={"parts": parts}, timeout_ms=timeout_ms)


def pull_truth_for_spec(
    spec_path: Path,
    cache_path: Path,
    client: Optional[EdaCliClient] = None,
    session_id: Optional[str] = None,
    headless: bool = False,
    sheet_override: Optional[str] = None,
) -> Dict[str, Any]:
    """Pull and save truth_cache.json for all parts referenced in spec.json, plus recommended sheet size."""
    spec = json.loads(spec_path.read_text(encoding="utf-8"))
    parts = collect_unique_parts(spec)
    if not parts:
        raise ValueError("No parts/components found in spec.json")

    cli = client or EdaCliClient()

    if session_id:
        with cli.desktop_lock(owner=f"truth_pull:{spec_path.name}"):
            data = pull_truth_in_session(cli, session_id, parts)
    else:
        with cli.session(
            headless=headless,
            keep_open=False,
            reuse=True,
            allow_reuse_any=True,
            lock_owner=f"truth_pull:{spec_path.name}",
        ) as sess:
            data = pull_truth_in_session(cli, str(sess["sessionId"]), parts)

    data["recommendedSheet"] = recommend_sheet_from_truth(spec, data, sheet_override=sheet_override)
    cache_path.parent.mkdir(parents=True, exist_ok=True)
    cache_path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    return data


def main() -> int:
    parser = argparse.ArgumentParser(description="MyEDA Pulse 1: Pull real library symbol geometry into truth_cache.json")
    parser.add_argument("--spec", required=True, help="Path to schematic_spec.json")
    parser.add_argument("--out", required=True, help="Output path for truth_cache.json")
    parser.add_argument("--sheet", default=None, help="Optional explicit sheet size (auto|A4|A3|A2|A1)")
    parser.add_argument("--headless", action="store_true", help="Use headless session for pulling truth")
    args = parser.parse_args()

    headless = bool(args.headless or env_flag("MYEDA_HEADLESS", False))
    res = pull_truth_for_spec(Path(args.spec), Path(args.out), headless=headless, sheet_override=args.sheet)
    print(json.dumps(res, ensure_ascii=False, indent=2))
    return 0 if res.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
