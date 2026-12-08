"""
MyEDA Schematic L1 - Native Save, Disk Persistence Check & Post-Save Verification + Screenshot
严格遵守执行顺序（铁律）：
  1. 源数据落盘预排空（SCH_SourceDocument.waitForPersistReady）
  2. 激活目标图页 + 原生保存（openDocument -> waitForDocumentReady -> SCH_Document.save()，等同人工点击保存）
  3. 再次落盘确认（waitForPersistReady）+ 本地磁盘 .eprj3 文件夹实体核验
  4. 保存完成之后：画布一致性屏障（SCH_Document.waitForAllDocsConsistent）
  5. 保存完成之后：源数据逐件反读 + 画布图元数量对账
  6. 保存完成之后：导出原理图高清 PNG 截图（优先离屏导出 getPngFile，窗口最小化也可正常出图）
"""

from __future__ import annotations

import base64
import time
from pathlib import Path
from typing import Any, Dict, List, Optional

from eda_client import EdaCliClient, EdaCliError

PNG_MAGIC = b"\x89PNG\r\n\x1a\n"
ZIP_MAGIC = b"PK\x03\x04"


def _inspect_local_eprj3(project_path: Optional[str | Path]) -> Dict[str, Any]:
    """Verify local .eprj3 project folder / file on OS disk."""
    if not project_path:
        return {"checked": False, "reason": "no local project_path provided"}

    p = Path(project_path).expanduser().resolve()
    if not p.exists():
        return {"checked": True, "ok": False, "reason": f"path does not exist: {p}"}

    if p.is_file():
        st = p.stat()
        return {
            "checked": True,
            "ok": st.st_size > 0,
            "kind": "file",
            "path": p.as_posix(),
            "sizeBytes": st.st_size,
            "mtime": st.st_mtime,
        }

    # Folder project (.eprj3)
    files: List[Dict[str, Any]] = []
    esch_files: List[Dict[str, Any]] = []
    latest_mtime = 0.0
    total_bytes = 0
    for f in p.rglob("*"):
        if f.is_file():
            st = f.stat()
            total_bytes += st.st_size
            if st.st_mtime > latest_mtime:
                latest_mtime = st.st_mtime
            entry = {
                "relPath": f.relative_to(p).as_posix(),
                "sizeBytes": st.st_size,
                "mtime": st.st_mtime,
            }
            files.append(entry)
            if f.suffix.lower() in {".esch2", ".esch", ".json"}:
                esch_files.append(entry)

    has_non_empty = any(f["sizeBytes"] > 0 for f in files)
    return {
        "checked": True,
        "ok": len(files) > 0 and has_non_empty,
        "kind": "folder",
        "path": p.as_posix(),
        "fileCount": len(files),
        "totalBytes": total_bytes,
        "latestMtime": latest_mtime,
        "keyFiles": esch_files[:30],
    }


def native_save_and_persist(
    client: EdaCliClient,
    session_id: str,
    identity: Dict[str, Any],
    project_path: Optional[str | Path] = None,
    persist_timeout_ms: int = 60000,
) -> Dict[str, Any]:
    """
    Execute native schematic save (equivalent to user clicking Save) + dual persist barriers
    + local .eprj3 disk verification.
    """
    disk_before = _inspect_local_eprj3(project_path)
    save_start_ts = time.time()

    js = """
    const { identity, persistTimeoutMs } = __CLI__.args;
    const { projectId, pageUuid } = identity;

    async function waitPersistWithRetry(label) {
      let res = await eda.sch_SourceDocument.waitForPersistReady({
        projectId,
        timeoutMs: persistTimeoutMs
      });
      if (!res || !res.ok) {
        const code = res?.error?.code;
        if (code === 'PERSIST_TIMEOUT') {
          res = await eda.sch_SourceDocument.waitForPersistReady({
            projectId,
            timeoutMs: Math.min(120000, persistTimeoutMs * 2)
          });
        }
      }
      if (!res || !res.ok) {
        throw new Error(`${label}_PERSIST_FAILED: ${JSON.stringify(res?.error || res)}`);
      }
      return res.value;
    }

    // 1. 先排空写入产生的源数据落盘队列
    const prePersist = await waitPersistWithRetry('PRE_SAVE');

    // 2. 激活目标原理图页签并等待文档就绪（SCH_Document.save() 作用于当前激活页）
    const tabId = await eda.dmt_EditorControl.openDocument(pageUuid);
    if (!tabId) {
      throw new Error(`OPEN_DOCUMENT_FAILED: pageUuid=${pageUuid}`);
    }
    const docReady = await eda.dmt_EditorControl.waitForDocumentReady(tabId, 60000);
    if (!docReady) {
      throw new Error(`DOCUMENT_NOT_READY: tabId=${tabId}`);
    }

    // 3. 等画布先与已写入源数据同步，避免旧画布覆盖新源数据
    const preConsistent = await eda.sch_Document.waitForAllDocsConsistent({ timeoutMs: 60000 });
    if (!preConsistent || !preConsistent.ok) {
      throw new Error(`PRE_SAVE_CONSISTENT_FAILED: ${JSON.stringify(preConsistent)}`);
    }

    // 4. 执行原生保存（等同人工点击保存）
    const saved = await eda.sch_Document.save();
    if (!saved) {
      throw new Error('NATIVE_SAVE_RETURNED_FALSE');
    }

    // 5. 保存后再次确认落盘队列排空
    const postPersist = await waitPersistWithRetry('POST_SAVE');
    const persistState = await eda.sch_SourceDocument.getPersistState({ projectId });

    return {
      tabId,
      saved: Boolean(saved),
      prePersist,
      postPersist,
      persistState: persistState?.value || persistState,
      preConsistent
    };
    """
    save_result = client.invoke_js(
        session_id,
        js,
        args={"identity": identity, "persistTimeoutMs": persist_timeout_ms},
        timeout_ms=max(120000, persist_timeout_ms * 2 + 60000),
    )

    disk_after = _inspect_local_eprj3(project_path)
    if disk_after.get("checked") and not disk_after.get("ok"):
        raise EdaCliError(
            "DISK_VERIFY_FAILED",
            f"Local project disk verification failed after save: {disk_after}",
            disk_after,
        )

    return {
        "ok": True,
        "savedAt": save_start_ts,
        "saveResult": save_result,
        "diskBefore": disk_before,
        "diskAfter": disk_after,
    }


def verify_post_save_consistency(
    client: EdaCliClient,
    session_id: str,
    identity: Dict[str, Any],
    expected_components: Optional[List[Dict[str, Any]]] = None,
    expected_min_wires: int = 0,
    expected_min_net_flags: int = 0,
    expected_rects: Optional[int] = None,
    expected_texts: Optional[int] = None,
) -> Dict[str, Any]:
    """
    MUST be called AFTER native_save_and_persist().
    Waits for canvas consistency, then reads back every expected component via Source.get,
    cross-checks canvas primitives (components, wires, netFlags), and verifies rectangles/texts
    have exact counts with ZERO invisible stacked duplicates!
    """
    js = """
    const {
      identity,
      expectedComponents,
      expectedMinWires,
      expectedMinNetFlags,
      expectedRects,
      expectedTexts
    } = __CLI__.args;
    const baseId = {
      projectId: identity.projectId,
      schematicName: identity.schematicName,
      pageName: identity.pageName
    };

    // 1. 保存后确认画布与源数据 100% 一致
    const consistent = await eda.sch_Document.waitForAllDocsConsistent({ timeoutMs: 60000 });
    if (!consistent || !consistent.ok) {
      throw new Error(`POST_SAVE_CONSISTENT_FAILED: ${JSON.stringify(consistent)}`);
    }

    // 2. 逐件通过 Source API 反读校验
    const missingComponents = [];
    const verifiedComponents = [];
    for (const exp of (expectedComponents || [])) {
      const q = { ...baseId };
      if (exp.primitiveId) q.primitiveId = exp.primitiveId;
      else if (exp.designator) q.designator = exp.designator;
      const res = await eda.sch_SourcePrimitiveComponent.get(q);
      if (!res || !res.ok || !res.value) {
        missingComponents.push({ expected: exp, error: res?.error || 'not_found' });
      } else {
        verifiedComponents.push({
          primitiveId: res.value.primitiveId || exp.primitiveId,
          designator: res.value.designator || exp.designator,
          x: res.value.x,
          y: res.value.y
        });
      }
    }

    // 3. 画布层反读统计
    const allComps = await eda.sch_PrimitiveComponent.getAll('part');
    const allFlags = await eda.sch_PrimitiveComponent.getAll('netflag');
    const allWires = await eda.sch_PrimitiveWire.getAll();
    const allRects = (await eda.sch_PrimitiveRectangle.getAll()) || [];
    const allTexts = (await eda.sch_PrimitiveText.getAll()) || [];

    const issues = [];
    if (missingComponents.length > 0) {
      issues.push(`Missing ${missingComponents.length} expected component(s) in Source readback`);
    }
    if ((allComps?.length || 0) < (expectedComponents?.length || 0)) {
      issues.push(`Canvas component count (${allComps?.length || 0}) < expected (${expectedComponents?.length || 0})`);
    }
    if ((allWires?.length || 0) < expectedMinWires) {
      issues.push(`Canvas wire count (${allWires?.length || 0}) < expected (${expectedMinWires})`);
    }
    if ((allFlags?.length || 0) < expectedMinNetFlags) {
      issues.push(`Canvas netflag count (${allFlags?.length || 0}) < expected (${expectedMinNetFlags})`);
    }
    if (expectedRects !== null && expectedRects !== undefined && allRects.length !== expectedRects) {
      issues.push(`Canvas rectangle count (${allRects.length}) != expected (${expectedRects})`);
    }
    if (expectedTexts !== null && expectedTexts !== undefined && allTexts.length !== expectedTexts) {
      issues.push(`Canvas text count (${allTexts.length}) != expected (${expectedTexts})`);
    }

    // 4. 写后防隐形叠字 / 叠框检测（杜绝表面看是一个字、拖动发现叠了一堆）
    const textSnapshots = allTexts.map(t => ({
      id: t.getState_PrimitiveId(),
      x: Number(t.getState_X()),
      y: Number(t.getState_Y()),
      content: String(t.getState_Content() || '')
    }));
    const duplicateTexts = [];
    for (let i = 0; i < textSnapshots.length; i++) {
      for (let j = i + 1; j < textSnapshots.length; j++) {
        const a = textSnapshots[i];
        const b = textSnapshots[j];
        if (Math.abs(a.x - b.x) < 5 && Math.abs(a.y - b.y) < 5) {
          duplicateTexts.push({ a, b });
          issues.push(`DUPLICATE_STACKED_TEXT_ON_CANVAS: '${a.content}' (${a.id}) & '${b.content}' (${b.id}) coincident at (${a.x},${a.y})`);
        }
      }
    }

    const rectSnapshots = allRects.map(r => ({
      id: r.getState_PrimitiveId(),
      x: Number(r.getState_TopLeftX()),
      y: Number(r.getState_TopLeftY()),
      w: Number(r.getState_Width()),
      h: Number(r.getState_Height())
    }));
    const duplicateRects = [];
    for (let i = 0; i < rectSnapshots.length; i++) {
      for (let j = i + 1; j < rectSnapshots.length; j++) {
        const a = rectSnapshots[i];
        const b = rectSnapshots[j];
        if (
          Math.abs(a.x - b.x) < 5 &&
          Math.abs(a.y - b.y) < 5 &&
          Math.abs(a.w - b.w) < 5 &&
          Math.abs(a.h - b.h) < 5
        ) {
          duplicateRects.push({ a, b });
          issues.push(`DUPLICATE_STACKED_RECT_ON_CANVAS: ${a.id} & ${b.id} coincident at (${a.x},${a.y},${a.w}x${a.h})`);
        }
      }
    }

    return {
      ok: issues.length === 0,
      consistent,
      counts: {
        canvasComponents: allComps?.length || 0,
        canvasNetFlags: allFlags?.length || 0,
        canvasWires: allWires?.length || 0,
        canvasRects: allRects.length,
        canvasTexts: allTexts.length,
        sourceVerifiedComponents: verifiedComponents.length
      },
      duplicateTexts,
      duplicateRects,
      verifiedComponents,
      missingComponents,
      issues
    };
    """
    return client.invoke_js(
        session_id,
        js,
        args={
            "identity": identity,
            "expectedComponents": expected_components or [],
            "expectedMinWires": expected_min_wires,
            "expectedMinNetFlags": expected_min_net_flags,
            "expectedRects": expected_rects,
            "expectedTexts": expected_texts,
        },
        timeout_ms=90000,
    )


def export_post_save_screenshot(
    client: EdaCliClient,
    session_id: str,
    identity: Dict[str, Any],
    output_path: str | Path,
    width: int = 2048,
) -> Dict[str, Any]:
    """
    MUST be called AFTER native_save_and_persist() + verify_post_save_consistency().
    Uses SCH_ManufactureData.getPngFile (offscreen export, works even when window is minimized),
    with automatic fallback to SCH_Document.renderRegion if needed.
    """
    out = Path(output_path).expanduser().resolve()
    out.parent.mkdir(parents=True, exist_ok=True)

    js = """
    const { identity, fileName, width } = __CLI__.args;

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

    // 确保保存后画布已落稳
    await eda.sch_Document.waitForAllDocsConsistent({ timeoutMs: 60000 });

    // 主路径：SCH_ManufactureData.getPngFile（离屏导出，最小化窗口也可工作）
    let method = 'SCH_ManufactureData.getPngFile';
    let fileObj = null;
    let primaryErr = null;
    try {
      fileObj = await eda.sch_ManufactureData.getPngFile(fileName, { width });
    } catch (e) {
      primaryErr = String(e?.message || e);
    }

    if (fileObj) {
      const b64 = await blobToBase64(fileObj);
      return {
        ok: true,
        method,
        returnedName: fileObj.name || fileName,
        mimeType: fileObj.type || '',
        sizeBytes: fileObj.size || 0,
        base64: b64
      };
    }

    // 兜底路径：SCH_Document.renderRegion（ISCH_SourceRegion 字段为 minX/minY/maxX/maxY）
    method = 'SCH_Document.renderRegion';
    const rRes = await eda.sch_Document.renderRegion({
      projectId: identity.projectId,
      schematicName: identity.schematicName,
      pageName: identity.pageName,
      region: { minX: 0, minY: 0, maxX: 1170, maxY: 830 },
      width,
      format: 'png'
    });
    if (!rRes || !rRes.ok || !rRes.value) {
      throw new Error(`SCREENSHOT_EXPORT_FAILED: primary=${primaryErr}, fallback=${JSON.stringify(rRes?.error || rRes)}`);
    }
    const b64 = await blobToBase64(rRes.value);
    return {
      ok: true,
      method,
      primaryErr,
      returnedName: rRes.value.name || fileName,
      mimeType: rRes.value.type || 'image/png',
      sizeBytes: rRes.value.size || 0,
      base64: b64
    };
    """
    res = client.invoke_js(
        session_id,
        js,
        args={"identity": identity, "fileName": out.name, "width": width},
        timeout_ms=120000,
    )
    raw_bytes = base64.b64decode(res["base64"])
    is_png = raw_bytes.startswith(PNG_MAGIC)
    is_zip = raw_bytes.startswith(ZIP_MAGIC)
    if not (is_png or is_zip):
        raise EdaCliError(
            "INVALID_IMAGE_BYTES",
            f"Exported screenshot is neither PNG nor ZIP (len={len(raw_bytes)}, head={raw_bytes[:16]!r})",
        )

    final_path = out if (is_png or out.suffix.lower() == ".zip") else out.with_suffix(".zip")
    final_path.write_bytes(raw_bytes)
    return {
        "ok": True,
        "method": res.get("method"),
        "outputPath": final_path.as_posix(),
        "format": "png" if is_png else "zip",
        "sizeBytes": len(raw_bytes),
    }


def save_verify_and_screenshot(
    client: EdaCliClient,
    session_id: str,
    identity: Dict[str, Any],
    project_path: Optional[str | Path] = None,
    expected_components: Optional[List[Dict[str, Any]]] = None,
    expected_min_wires: int = 0,
    expected_min_net_flags: int = 0,
    screenshot_path: Optional[str | Path] = None,
    screenshot_width: int = 2048,
) -> Dict[str, Any]:
    """
    One-stop post-write gate enforcing the iron order:
      Save + Persist + Disk Check -> Post-Save Consistency Check -> Post-Save Screenshot
    """
    save_report = native_save_and_persist(
        client=client,
        session_id=session_id,
        identity=identity,
        project_path=project_path,
    )
    verify_report = verify_post_save_consistency(
        client=client,
        session_id=session_id,
        identity=identity,
        expected_components=expected_components,
        expected_min_wires=expected_min_wires,
        expected_min_net_flags=expected_min_net_flags,
    )
    screenshot_report = None
    if screenshot_path is not None:
        screenshot_report = export_post_save_screenshot(
            client=client,
            session_id=session_id,
            identity=identity,
            output_path=screenshot_path,
            width=screenshot_width,
        )

    return {
        "ok": bool(save_report.get("ok") and verify_report.get("ok") and (screenshot_report is None or screenshot_report.get("ok"))),
        "save": save_report,
        "verify": verify_report,
        "screenshot": screenshot_report,
    }
