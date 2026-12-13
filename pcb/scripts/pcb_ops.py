"""
MyEDA PCB L1 - Native Schematic-to-PCB Sync, Truth Pull, Layout Apply, Save & Capture (pcb_ops.py)
零第三方依赖（仅 Python 标准库），复用 schematic/scripts/eda_client.py 的跨进程锁与会话管理。
核心职责：
1. 源头强绑定：基于已保存的原理图调用官方原生 pcb_Document.importChanges() 转入 PCB，严禁私造器件
2. 原生层数配置：pcb_Layer.setTheNumberOfCopperLayers(2/4/6)
3. 脉冲 1 拉真相：读取每个 PCB 器件的真实封装外框 (getPrimitivesBBox)、焊盘与飞线 (getRatlines)，统一转为 mm
4. 脉冲 2 写布局：事务写入 3mm 圆角矩形板框 (BOARD_OUTLINE)、四角 M3 非金属化定位孔 (NPTH) 与器件位置
5. 原生保存 + 布局阶段 DRC + 自动缩放导出高清 2D 布局截图
"""

from __future__ import annotations

import base64
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional

MYEDA_ROOT = Path(__file__).resolve().parents[2]
SCH_SCRIPTS = MYEDA_ROOT / "schematic" / "scripts"
if str(SCH_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCH_SCRIPTS))

from eda_client import EdaCliClient

MM_TO_MIL = 39.37007874015748
MIL_TO_MM = 1.0 / MM_TO_MIL
PNG_MAGIC = b"\x89PNG\r\n\x1a\n"


def mm_to_mil(v: float) -> float:
    return round(float(v) * MM_TO_MIL, 4)


def mil_to_mm(v: float) -> float:
    return round(float(v) * MIL_TO_MM, 4)


def ensure_pcb_from_schematic(
    client: EdaCliClient,
    session_id: str,
    layer_count: int = 2,
    timeout_ms: int = 120000,
) -> Dict[str, Any]:
    """
    Ensure the current project has a PCB bound to its saved schematic, run native
    pcb_Document.importChanges(schematicUuid), and configure the requested copper layer count.
    """
    if layer_count < 2 or layer_count > 32 or layer_count % 2 != 0:
        raise ValueError(f"layer_count must be an even integer in [2, 32], got {layer_count}")

    js = """
    const { layerCount } = __CLI__.args;
    const sleep = (ms) => new Promise(r => eda.sys_Timer.setTimeoutTimer('myeda-pcb-sync-' + Math.random(), ms, r));

    let projectInfo = null;
    for (let i = 0; i < 15; i++) {
      try { await eda.dmt_Project.waitForReady(undefined, 10000); } catch (e) {}
      try {
        projectInfo = await eda.dmt_Project.getCurrentProjectInfo();
        if (projectInfo && projectInfo.uuid) break;
      } catch (e) {}
      await sleep(800);
    }
    if (!projectInfo || !projectInfo.uuid) {
      throw new Error('NO_CURRENT_PROJECT: 当前会话没有打开任何工程');
    }

    const schematics = (await eda.dmt_Schematic.getAllSchematicsInfo()) || [];
    if (schematics.length === 0) {
      throw new Error('NO_SCHEMATIC_FOUND: 工程中没有原理图，严禁脱离原理图直接建 PCB');
    }
    const targetSch = schematics[0];

    // Check existing boards / PCBs
    let boards = (await eda.dmt_Board.getAllBoardsInfo()) || [];
    let pcbs = (await eda.dmt_Pcb.getAllPcbsInfo()) || [];
    let targetPcb = null;
    let createdNewPcb = false;

    const boundBoard = boards.find(b => b.schematic === targetSch.uuid || b.schematicUuid === targetSch.uuid);
    if (boundBoard) {
      const boundPcbUuid = boundBoard.pcb || boundBoard.pcbUuid;
      targetPcb = pcbs.find(p => p.uuid === boundPcbUuid) || pcbs[0] || null;
    } else if (pcbs.length > 0) {
      targetPcb = pcbs[0];
    }

    if (!targetPcb) {
      const newPcbUuid = await eda.dmt_Pcb.createPcb();
      if (!newPcbUuid) throw new Error('CREATE_PCB_FAILED');
      await eda.dmt_Project.waitForReady(projectInfo.uuid, 60000);
      pcbs = (await eda.dmt_Pcb.getAllPcbsInfo()) || [];
      targetPcb = pcbs.find(p => p.uuid === newPcbUuid) || pcbs[0];
      createdNewPcb = true;
    }
    if (!targetPcb || !targetPcb.uuid) {
      throw new Error('PCB_NOT_RESOLVED');
    }

    // Ensure board binding exists between schematic and PCB
    boards = (await eda.dmt_Board.getAllBoardsInfo()) || [];
    const hasBinding = boards.some(
      b => (b.schematic === targetSch.uuid || b.schematicUuid === targetSch.uuid) &&
           (b.pcb === targetPcb.uuid || b.pcbUuid === targetPcb.uuid)
    );
    if (!hasBinding) {
      try {
        await eda.dmt_Board.createBoard(targetSch.uuid, targetPcb.uuid);
        await eda.dmt_Project.waitForReady(projectInfo.uuid, 60000);
      } catch (e) {
        // Some JLCEDA builds auto-bind Board1 on createPcb(); ignore if already bound
      }
    }

    // Open and activate PCB editor tab
    const tabId = await eda.dmt_EditorControl.openDocument(targetPcb.uuid);
    if (!tabId || !(await eda.dmt_EditorControl.waitForDocumentReady(tabId, 60000))) {
      throw new Error(`PCB_OPEN_NOT_READY: pcbUuid=${targetPcb.uuid}`);
    }
    try {
      await eda.dmt_EditorControl.activateDocument(tabId);
    } catch (e) {}

    // Native Schematic -> PCB importChanges with force=true (non-interactive full sync, waits for completion!)
    const importOk = await eda.pcb_Document.importChanges(targetSch.uuid, true);
    if (!importOk) {
      throw new Error(`PCB_IMPORT_CHANGES_FAILED: schematicUuid=${targetSch.uuid}`);
    }
    for (let wi = 0; wi < 8; wi++) {
      const ids = (await eda.pcb_PrimitiveComponent.getAllPrimitiveId()) || [];
      if (ids.length > 0) break;
      await sleep(500);
    }

    // Configure copper layer count (default 2-layer; 4/6-layer when needed or requested)
    const curLayersBefore = await eda.pcb_Layer.getTheNumberOfCopperLayers();
    let setLayerOk = true;
    if (Number(curLayersBefore) !== Number(layerCount)) {
      setLayerOk = Boolean(await eda.pcb_Layer.setTheNumberOfCopperLayers(Number(layerCount)));
    }
    const curLayersAfter = await eda.pcb_Layer.getTheNumberOfCopperLayers();

    // Ensure ratlines are freshly calculated
    try {
      await eda.pcb_Document.startCalculatingRatline();
      await sleep(300);
    } catch (e) {}

    return {
      ok: Boolean(importOk !== false && setLayerOk),
      projectId: projectInfo.uuid,
      projectName: projectInfo.name || projectInfo.friendlyName || '',
      schematicUuid: targetSch.uuid,
      schematicName: targetSch.name || '',
      pcbUuid: targetPcb.uuid,
      pcbName: targetPcb.name || '',
      createdNewPcb,
      importChangesResult: importOk,
      layerCountBefore: curLayersBefore,
      layerCountAfter: curLayersAfter,
    };
    """
    return client.invoke_js(
        session_id,
        js,
        args={"layerCount": int(layer_count)},
        timeout_ms=timeout_ms,
    )


def pull_pcb_truth(
    client: EdaCliClient,
    session_id: str,
    pcb_uuid: str,
    timeout_ms: int = 120000,
) -> Dict[str, Any]:
    """
    Pulse 1 (PCB): Read every native component's real physical bbox, pads, nets, and ratlines
    from the open PCB document, and return normalized mm-based truth data.
    """
    js = r"""
    const { pcbUuid } = __CLI__.args;
    const MIL_TO_MM = 1.0 / 39.37007874015748;
    const r4 = (v) => Math.round(Number(v) * 10000) / 10000;
    const m2mm = (v) => r4(Number(v) * MIL_TO_MM);

    const tabId = await eda.dmt_EditorControl.openDocument(pcbUuid);
    if (!tabId || !(await eda.dmt_EditorControl.waitForDocumentReady(tabId, 60000))) {
      throw new Error(`PCB_TRUTH_NOT_READY: pcbUuid=${pcbUuid}`);
    }

    const comps = (await eda.pcb_PrimitiveComponent.getAll()) || [];
    const compList = [];
    for (const c of comps) {
      const pid = c.getState_PrimitiveId();
      const des = String((c.getState_Designator && c.getState_Designator()) || '');
      const name = String((c.getState_Name && c.getState_Name()) || '');
      const otherProps = (c.getState_OtherProperty && c.getState_OtherProperty()) || {};
      const valueStr = String(otherProps.Value || otherProps.value || otherProps['标称值'] || '').trim();
      const fpObj = c.getState_Footprint ? c.getState_Footprint() : null;
      const fpName = String((fpObj && fpObj.name) || (c.getState_FootprintName && c.getState_FootprintName()) || '');
      const xMil = Number(c.getState_X());
      const yMil = Number(c.getState_Y());
      const rot = Number((c.getState_Rotation && c.getState_Rotation()) || 0);
      const layer = Number((c.getState_Layer && c.getState_Layer()) || 1);

      let bboxMm = null;
      try {
        const bb = await eda.pcb_Primitive.getPrimitivesBBox([pid]);
        if (bb && Number.isFinite(bb.minX)) {
          bboxMm = {
            minX: m2mm(bb.minX),
            minY: m2mm(bb.minY),
            maxX: m2mm(bb.maxX),
            maxY: m2mm(bb.maxY),
            width: r4((bb.maxX - bb.minX) * MIL_TO_MM),
            height: r4((bb.maxY - bb.minY) * MIL_TO_MM),
            // Local offset relative to component origin at current rotation
            localMinX: m2mm(bb.minX - xMil),
            localMinY: m2mm(bb.minY - yMil),
            localMaxX: m2mm(bb.maxX - xMil),
            localMaxY: m2mm(bb.maxY - yMil),
          };
        }
      } catch (e) {}

      const padsOut = [];
      let isThroughHole = false;
      try {
        const pins = (await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(pid)) || [];
        for (const p of pins) {
          const pLayer = Number((p.getState_Layer && p.getState_Layer()) || layer);
          if (pLayer === 12) isThroughHole = true;
          const pxMil = Number(p.getState_X());
          const pyMil = Number(p.getState_Y());
          const pRot = Number((p.getState_Rotation && p.getState_Rotation()) || 0);
          const padShape = p.getState_Pad ? p.getState_Pad() : null;
          let pwMil = 24, phMil = 24;
          if (Array.isArray(padShape) && padShape.length >= 3) {
            pwMil = Math.abs(Number(padShape[1]) || 24);
            phMil = Math.abs(Number(padShape[2]) || pwMil);
          }
          const rotMod = Math.abs(Math.round(pRot)) % 180;
          const worldW = (rotMod >= 45 && rotMod <= 135) ? phMil : pwMil;
          const worldH = (rotMod >= 45 && rotMod <= 135) ? pwMil : phMil;
          padsOut.push({
            primitiveId: p.getState_PrimitiveId ? p.getState_PrimitiveId() : null,
            padNumber: String((p.getState_PadNumber && p.getState_PadNumber()) || ''),
            net: String((p.getState_Net && p.getState_Net()) || ''),
            layer: pLayer,
            x: m2mm(pxMil),
            y: m2mm(pyMil),
            width: m2mm(worldW),
            height: m2mm(worldH),
            localX: m2mm(pxMil - xMil),
            localY: m2mm(pyMil - yMil),
          });
        }
      } catch (e) {}

      const isMountingHoleComp =
        /^H\d+$/i.test(des) ||
        /mounting[\s_-]?hole|定位孔|安装孔/i.test(`${name} ${fpName}`);

      compList.push({
        primitiveId: pid,
        designator: des,
        name,
        value: valueStr,
        footprintName: fpName,
        layer,
        x: m2mm(xMil),
        y: m2mm(yMil),
        rotation: rot,
        isThroughHole,
        isMountingHoleComp,
        bbox: bboxMm,
        padCount: padsOut.length,
        pads: padsOut,
      });
    }

    let ratlinesRaw = [];
    try {
      const rl = await eda.pcb_Document.getRatlines();
      if (Array.isArray(rl)) ratlinesRaw = rl;
      else if (rl && Array.isArray(rl.ratlines)) ratlinesRaw = rl.ratlines;
    } catch (e) {}

    const layerCount = await eda.pcb_Layer.getTheNumberOfCopperLayers();
    const nets = (await eda.pcb_Net.getAllNetsName()) || [];

    // Read current BOARD_OUTLINE (layer 11) bbox in mm
    let boardOutlineMm = null;
    try {
      const outlineIds = [];
      for (const pl of ((await eda.pcb_PrimitivePolyline.getAll()) || [])) {
        if (Number(pl.getState_Layer()) === 11) outlineIds.push(pl.getState_PrimitiveId());
      }
      if (outlineIds.length > 0) {
        const obb = await eda.pcb_Primitive.getPrimitivesBBox(outlineIds);
        if (obb && Number.isFinite(obb.minX)) {
          boardOutlineMm = {
            x: m2mm(obb.minX),
            y: m2mm(obb.minY),
            width: r4((obb.maxX - obb.minX) * MIL_TO_MM),
            height: r4((obb.maxY - obb.minY) * MIL_TO_MM),
          };
        }
      }
    } catch (e) {}

    return {
      ok: true,
      unit: 'mm',
      pcbUuid,
      layerCount,
      boardOutline: boardOutlineMm,
      componentCount: compList.length,
      netCount: nets.length,
      nets,
      hasSchematicMountingHoles: compList.some(c => c.isMountingHoleComp),
      components: compList,
      ratlineCount: ratlinesRaw.length,
      ratlinesSample: ratlinesRaw.slice(0, 200),
    };
    """
    return client.invoke_js(
        session_id,
        js,
        args={"pcbUuid": pcb_uuid},
        timeout_ms=timeout_ms,
    )


def apply_pcb_layout(
    client: EdaCliClient,
    session_id: str,
    pcb_uuid: str,
    board_outline: Dict[str, Any],
    mounting_holes: List[Dict[str, Any]],
    placements: List[Dict[str, Any]],
    timeout_ms: int = 120000,
) -> Dict[str, Any]:
    """
    Pulse 2 (PCB): Atomically apply board outline (3mm rounded rect on BOARD_OUTLINE=11),
    optional corner M3 NPTH mechanical mounting holes, and component placements (mm -> mil).
    """
    js = r"""
    const { pcbUuid, boardOutline, mountingHoles, placements } = __CLI__.args;
    const MM_TO_MIL = 39.37007874015748;
    const mm2mil = (v) => Number(v) * MM_TO_MIL;

    const tabId = await eda.dmt_EditorControl.openDocument(pcbUuid);
    if (!tabId || !(await eda.dmt_EditorControl.waitForDocumentReady(tabId, 60000))) {
      throw new Error(`PCB_LAYOUT_NOT_READY: pcbUuid=${pcbUuid}`);
    }

    const grpRes = await eda.pcb_Document.beginCommandGroup('MyEDA_ApplyPcbLayout');
    const groupId = typeof grpRes === 'string' ? grpRes : (grpRes && grpRes.groupId) ? String(grpRes.groupId) : '';
    try {
      // 1. Replace existing BOARD_OUTLINE (layer 11) polylines/lines with clean rounded-rect board outline (loop until 0)
      for (let round = 0; round < 5; round++) {
        const oldPolys = (await eda.pcb_PrimitivePolyline.getAll()) || [];
        const outlineIds = [];
        for (const pl of oldPolys) {
          if (Number(pl.getState_Layer()) === 11) outlineIds.push(pl.getState_PrimitiveId());
        }
        const oldLines = (await eda.pcb_PrimitiveLine.getAll()) || [];
        const outlineLineIds = [];
        for (const ln of oldLines) {
          if (Number(ln.getState_Layer()) === 11) outlineLineIds.push(ln.getState_PrimitiveId());
        }
        if (outlineIds.length === 0 && outlineLineIds.length === 0) break;
        if (outlineIds.length > 0) await eda.pcb_PrimitivePolyline.delete(outlineIds);
        if (outlineLineIds.length > 0) await eda.pcb_PrimitiveLine.delete(outlineLineIds);
      }

      // Create rounded rectangle on BOARD_OUTLINE (11):
      // ['R', leftX, topY, width, height, rotation, cornerRadius] in mil (Y-up)
      const bx = mm2mil(boardOutline.x);
      const byTop = mm2mil(boardOutline.y + boardOutline.height);
      const bw = mm2mil(boardOutline.width);
      const bh = mm2mil(boardOutline.height);
      const br = mm2mil(boardOutline.cornerRadius !== undefined ? boardOutline.cornerRadius : 3.0);
      const poly = eda.pcb_MathPolygon.createPolygon(['R', bx, byTop, bw, bh, 0, br]);
      if (!poly) {
        throw new Error(`BOARD_OUTLINE_POLYGON_INVALID: ${JSON.stringify(boardOutline)}`);
      }
      const outlineObj = await eda.pcb_PrimitivePolyline.create('', 11, poly, 10, false);
      if (!outlineObj) {
        throw new Error('BOARD_OUTLINE_CREATE_FAILED');
      }

      // 2. Replace previously created MYEDA_MH* NPTH mechanical mounting holes (loop until 0)
      for (let round = 0; round < 5; round++) {
        const allPads = (await eda.pcb_PrimitivePad.getAll()) || [];
        const oldMhIds = [];
        for (const pad of allPads) {
          const pnum = String((pad.getState_PadNumber && pad.getState_PadNumber()) || '');
          if (/^MYEDA_MH\d+$/i.test(pnum)) {
            oldMhIds.push(pad.getState_PrimitiveId());
          }
        }
        if (oldMhIds.length === 0) break;
        await eda.pcb_PrimitivePad.delete(oldMhIds);
      }

      const createdHoles = [];
      for (let i = 0; i < (mountingHoles || []).length; i++) {
        const mh = mountingHoles[i];
        const hx = mm2mil(mh.x);
        const hy = mm2mil(mh.y);
        const holeDia = mm2mil(mh.holeDiameter !== undefined ? mh.holeDiameter : 3.2);
        const padDia = mm2mil(mh.padDiameter !== undefined ? mh.padDiameter : (mh.holeDiameter !== undefined ? mh.holeDiameter : 3.2));
        // Layer 12 (MULTI), metallization=false (NPTH mechanical mounting hole), net=''
        const padObj = await eda.pcb_PrimitivePad.create(
          12,
          `MYEDA_MH${i + 1}`,
          hx,
          hy,
          0,
          ['ELLIPSE', padDia, padDia],
          '',
          ['ROUND', holeDia],
          0,
          0,
          0,
          false
        );
        if (!padObj) {
          throw new Error(`MOUNTING_HOLE_CREATE_FAILED: index=${i}`);
        }
        createdHoles.push({
          id: `MYEDA_MH${i + 1}`,
          primitiveId: padObj.getState_PrimitiveId(),
          x: mh.x,
          y: mh.y,
          holeDiameter: mh.holeDiameter !== undefined ? mh.holeDiameter : 3.2,
        });
      }

      // 3. Move & rotate schematic-bound components (strictly by designator/primitiveId, ZERO fabricated parts)
      const allComps = (await eda.pcb_PrimitiveComponent.getAll()) || [];
      const byDes = new Map();
      const byPid = new Map();
      for (const c of allComps) {
        byPid.set(c.getState_PrimitiveId(), c);
        const des = String((c.getState_Designator && c.getState_Designator()) || '');
        if (des) byDes.set(des, c);
      }

      const moved = [];
      const missing = [];
      for (const pl of (placements || [])) {
        const target = (pl.primitiveId && byPid.get(pl.primitiveId)) || (pl.designator && byDes.get(String(pl.designator)));
        if (!target) {
          missing.push(pl.designator || pl.primitiveId || 'unknown');
          continue;
        }
        const pid = target.getState_PrimitiveId();
        const layerVal = pl.layer === 'BOTTOM' || Number(pl.layer) === 2 ? 2 : 1;
        await eda.pcb_PrimitiveComponent.modify(pid, {
          layer: layerVal,
          x: mm2mil(pl.x),
          y: mm2mil(pl.y),
          rotation: Number(pl.rotation || 0),
        });
        moved.push({
          designator: String((target.getState_Designator && target.getState_Designator()) || ''),
          primitiveId: pid,
          x: pl.x,
          y: pl.y,
          rotation: Number(pl.rotation || 0),
          layer: layerVal,
        });
      }

      if (missing.length > 0) {
        throw new Error(`UNKNOWN_PCB_COMPONENTS: Refusing to fabricate non-schematic parts: ${missing.join(', ')}`);
      }

      if (groupId) {
        await eda.pcb_Document.commitCommandGroup(groupId);
      }
      try { await eda.pcb_Document.startCalculatingRatline(); } catch (e) {}

      return {
        ok: true,
        outlinePrimitiveId: outlineObj.getState_PrimitiveId(),
        createdHoles,
        movedCount: moved.length,
        moved,
      };
    } catch (err) {
      if (groupId) {
        try { await eda.pcb_Document.rollbackCommandGroup(groupId); } catch (e) {}
      }
      throw err;
    }
    """
    return client.invoke_js(
        session_id,
        js,
        args={
            "pcbUuid": pcb_uuid,
            "boardOutline": board_outline,
            "mountingHoles": mounting_holes,
            "placements": placements,
        },
        timeout_ms=timeout_ms,
    )


def save_pcb_and_audit(
    client: EdaCliClient,
    session_id: str,
    pcb_uuid: str,
    screenshot_path: Path,
    timeout_ms: int = 120000,
) -> Dict[str, Any]:
    """
    Native PCB save -> layout-stage official DRC (filtering expected unrouted-net items)
    -> zoom to board outline -> export high-res 2D PNG screenshot.
    """
    js = r"""
    const { pcbUuid } = __CLI__.args;
    const sleep = (ms) => new Promise(r => eda.sys_Timer.setTimeoutTimer('myeda-pcb-save-' + Math.random(), ms, r));

    const tabId = await eda.dmt_EditorControl.openDocument(pcbUuid);
    if (!tabId || !(await eda.dmt_EditorControl.waitForDocumentReady(tabId, 60000))) {
      throw new Error(`PCB_SAVE_NOT_READY: pcbUuid=${pcbUuid}`);
    }

    // 1. Native save
    const saved = Boolean(await eda.pcb_Document.save());
    await sleep(500);

    // 2. Official PCB DRC (detailed)
    let drcRaw = null;
    let drcError = null;
    try {
      drcRaw = await eda.pcb_Drc.checkDetailed();
    } catch (e) {
      drcError = String(e?.message || e);
    }

    // 3. Zoom to board outline and capture 2D rendered PNG (strictly AFTER save)
    try {
      await eda.pcb_Document.zoomToBoardOutline();
      await sleep(400);
    } catch (e) {}

    async function blobToBase64(blob) {
      return await new Promise((resolve, reject) => {
        const reader = new FileReader();
        reader.onload = () => {
          const s = String(reader.result || '');
          const idx = s.indexOf(',');
          resolve(idx >= 0 ? s.slice(idx + 1) : s);
        };
        reader.onerror = () => reject(reader.error || new Error('FileReader failed'));
        reader.readAsDataURL(blob);
      });
    }

    let pngBase64 = null;
    let captureError = null;
    try {
      const imgBlob = await eda.dmt_EditorControl.getCurrentRenderedAreaImage(tabId);
      if (imgBlob) {
        pngBase64 = await blobToBase64(imgBlob);
      }
    } catch (e) {
      captureError = String(e?.message || e);
    }

    return {
      ok: saved,
      saved,
      drcRaw,
      drcError,
      pngBase64,
      captureError,
    };
    """
    res = client.invoke_js(session_id, js, args={"pcbUuid": pcb_uuid}, timeout_ms=timeout_ms)

    shot_info: Dict[str, Any] = {"ok": False, "path": screenshot_path.as_posix()}
    b64 = res.pop("pngBase64", None)
    if b64:
        raw = base64.b64decode(b64)
        if raw.startswith(PNG_MAGIC) and len(raw) > 512:
            screenshot_path.parent.mkdir(parents=True, exist_ok=True)
            screenshot_path.write_bytes(raw)
            shot_info = {"ok": True, "path": screenshot_path.as_posix(), "bytes": len(raw)}
        else:
            shot_info["error"] = "INVALID_PNG_BYTES"
    elif res.get("captureError"):
        shot_info["error"] = res["captureError"]

    res["screenshot"] = shot_info
    return res


def apply_pcb_routing(
    client: EdaCliClient,
    session_id: str,
    pcb_uuid: str,
    tracks: List[Dict[str, Any]],
    vias: List[Dict[str, Any]],
    clear_existing: bool = True,
    timeout_ms: int = 180000,
) -> Dict[str, Any]:
    """
    Write routed copper tracks (PCB_PrimitiveLine) and vias (PCB_PrimitiveVia) atomically in mm -> mil.
    When clear_existing=True, clears existing copper tracks (Top=1/Bottom=2) and vias first (never touches outline/components).
    """
    js = r"""
    const { pcbUuid, tracks, vias, clearExisting } = __CLI__.args;
    const MM_TO_MIL = 39.37007874015748;
    const mm2mil = (v) => Number(v) * MM_TO_MIL;

    const tabId = await eda.dmt_EditorControl.openDocument(pcbUuid);
    if (!tabId || !(await eda.dmt_EditorControl.waitForDocumentReady(tabId, 60000))) {
      throw new Error(`PCB_ROUTE_NOT_READY: pcbUuid=${pcbUuid}`);
    }
    try { await eda.dmt_EditorControl.activateDocument(tabId); } catch (e) {}

    const grpRes = await eda.pcb_Document.beginCommandGroup('MyEDA_ApplyPcbRouting');
    const groupId = typeof grpRes === 'string' ? grpRes : (grpRes && grpRes.groupId) ? String(grpRes.groupId) : '';
    try {
      let clearedTracks = 0;
      let clearedVias = 0;
      if (clearExisting) {
        // Retry delete until verified 0 (pcb_Primitive*.delete() can silently leave items behind)
        for (let round = 0; round < 5; round++) {
          const oldLines = (await eda.pcb_PrimitiveLine.getAll()) || [];
          const copperLineIds = [];
          for (const ln of oldLines) {
            const lay = Number(ln.getState_Layer());
            if (lay === 1 || lay === 2 || (lay >= 15 && lay <= 44)) {
              copperLineIds.push(ln.getState_PrimitiveId());
            }
          }
          const oldViaIds = (await eda.pcb_PrimitiveVia.getAllPrimitiveId()) || [];
          if (copperLineIds.length === 0 && oldViaIds.length === 0) break;
          if (copperLineIds.length > 0) {
            await eda.pcb_PrimitiveLine.delete(copperLineIds);
            clearedTracks += copperLineIds.length;
          }
          if (oldViaIds.length > 0) {
            await eda.pcb_PrimitiveVia.delete(oldViaIds);
            clearedVias += oldViaIds.length;
          }
        }
      }

      let createdTracks = 0;
      for (const tr of (tracks || [])) {
        const x1 = mm2mil(tr.x1);
        const y1 = mm2mil(tr.y1);
        const x2 = mm2mil(tr.x2);
        const y2 = mm2mil(tr.y2);
        if (Math.hypot(x2 - x1, y2 - y1) < 0.05) continue;
        const wMil = tr.widthMil !== undefined ? Number(tr.widthMil) : mm2mil(tr.widthMm || 0.254);
        const obj = await eda.pcb_PrimitiveLine.create(
          String(tr.net || ''),
          Number(tr.layer || 1),
          x1,
          y1,
          x2,
          y2,
          wMil,
          false
        );
        if (!obj) {
          throw new Error(`TRACK_CREATE_FAILED: net=${tr.net} (${tr.x1},${tr.y1})->(${tr.x2},${tr.y2})`);
        }
        createdTracks++;
      }

      let createdVias = 0;
      let skippedDupVias = 0;
      // HARD GUARD (never two holes on one spot): 补孔会被 step4 与闭合修复循环各调用一次，且相邻网格
      // 也能各落一孔。同坐标或相距 <0.8mm（= via 直径 0.6 + 6.6mil 间距）的孔一律跳过，否则官方 DRC
      // 必报 Other Spacing: Hole x Hole。
      const MIN_VIA_SEP_MIL = 0.8 * MM_TO_MIL;
      const seenPts = [];
      for (const ov of ((await eda.pcb_PrimitiveVia.getAll()) || [])) {
        try { seenPts.push([Number(ov.getState_X()), Number(ov.getState_Y())]); } catch (e) {}
      }
      for (const v of (vias || [])) {
        const holeMil = v.holeMil !== undefined ? Number(v.holeMil) : mm2mil(v.holeMm || 0.3);
        const diaMil = v.diameterMil !== undefined ? Number(v.diameterMil) : mm2mil(v.diameterMm || 0.6);
        const vType = v.viaType !== undefined ? Number(v.viaType) : 0; // 0=VIA, 2=SUTURE
        const vxMil = mm2mil(v.x);
        const vyMil = mm2mil(v.y);
        let tooClose = false;
        for (const p of seenPts) {
          if (Math.hypot(p[0] - vxMil, p[1] - vyMil) < MIN_VIA_SEP_MIL) {
            tooClose = true;
            break;
          }
        }
        if (tooClose) {
          skippedDupVias++;
          continue;
        }
        const obj = await eda.pcb_PrimitiveVia.create(
          String(v.net || ''),
          vxMil,
          vyMil,
          holeMil,
          diaMil,
          vType,
          null,
          null,
          false
        );
        if (!obj) {
          throw new Error(`VIA_CREATE_FAILED: net=${v.net} (${v.x},${v.y})`);
        }
        seenPts.push([vxMil, vyMil]);
        createdVias++;
      }

      if (groupId) await eda.pcb_Document.commitCommandGroup(groupId);
      try { await eda.pcb_Document.startCalculatingRatline(); } catch (e) {}

      return {
        ok: true,
        clearedTracks,
        clearedVias,
        createdTracks,
        createdVias,
        skippedDupVias,
      };
    } catch (err) {
      if (groupId) {
        try { await eda.pcb_Document.rollbackCommandGroup(groupId); } catch (e) {}
      }
      throw err;
    }
    """
    return client.invoke_js(
        session_id,
        js,
        args={
            "pcbUuid": pcb_uuid,
            "tracks": tracks,
            "vias": vias,
            "clearExisting": bool(clear_existing),
        },
        timeout_ms=timeout_ms,
    )


def apply_gnd_copper_pour(
    client: EdaCliClient,
    session_id: str,
    pcb_uuid: str,
    board_outline: Dict[str, Any],
    gnd_net: str = "GND",
    layers: List[int] = [1, 2],
    margin_mm: float = 0.35,
    timeout_ms: int = 120000,
) -> Dict[str, Any]:
    """
    Step 3: Create solid GND copper pours on requested layers (with preserveSilos=false to auto-remove dead copper)
    and rebuild all copper regions natively.
    """
    js = r"""
    const { pcbUuid, boardOutline, gndNet, layers, marginMm } = __CLI__.args;
    const MM_TO_MIL = 39.37007874015748;
    const mm2mil = (v) => Number(v) * MM_TO_MIL;

    const tabId = await eda.dmt_EditorControl.openDocument(pcbUuid);
    if (!tabId || !(await eda.dmt_EditorControl.waitForDocumentReady(tabId, 60000))) {
      throw new Error(`PCB_POUR_NOT_READY: pcbUuid=${pcbUuid}`);
    }
    try { await eda.dmt_EditorControl.activateDocument(tabId); } catch (e) {}

    // Remove previous MYEDA_GND_* pours (loop until verified 0)
    let removedOldPours = 0;
    for (let round = 0; round < 5; round++) {
      const oldPours = (await eda.pcb_PrimitivePour.getAll()) || [];
      const oldIds = [];
      for (const p of oldPours) {
        const pname = String((p.getState_PourName && p.getState_PourName()) || '');
        if (/^MYEDA_GND_/i.test(pname)) {
          oldIds.push(p.getState_PrimitiveId());
        }
      }
      if (oldIds.length === 0) break;
      await eda.pcb_PrimitivePour.delete(oldIds);
      removedOldPours += oldIds.length;
    }

    const bx = mm2mil(Number(boardOutline.x) + Number(marginMm));
    const byTop = mm2mil(Number(boardOutline.y) + Number(boardOutline.height) - Number(marginMm));
    const bw = mm2mil(Number(boardOutline.width) - 2 * Number(marginMm));
    const bh = mm2mil(Number(boardOutline.height) - 2 * Number(marginMm));
    const br = mm2mil(Math.max(0.0, Number(boardOutline.cornerRadius || 3.0) - Number(marginMm)));

    const createdPours = [];
    for (const lay of (layers || [1, 2])) {
      const poly = eda.pcb_MathPolygon.createComplexPolygon([['R', bx, byTop, bw, bh, 0, br]]);
      if (!poly) {
        throw new Error(`POUR_POLYGON_INVALID: layer=${lay}`);
      }
      const pName = `MYEDA_GND_L${lay}`;
      const pObj = await eda.pcb_PrimitivePour.create(
        String(gndNet || 'GND'),
        Number(lay),
        poly,
        'solid',
        false, // preserveSilos=false: auto-remove dead islands!
        pName,
        1,
        10,
        false
      );
      if (!pObj) {
        throw new Error(`POUR_CREATE_FAILED: layer=${lay}`);
      }
      createdPours.push({ layer: lay, name: pName, primitiveId: pObj.getState_PrimitiveId() });
    }

    await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
    try { await eda.pcb_Document.startCalculatingRatline(); } catch (e) {}

    return {
      ok: true,
      removedOldPours,
      createdPours,
    };
    """
    return client.invoke_js(
        session_id,
        js,
        args={
            "pcbUuid": pcb_uuid,
            "boardOutline": board_outline,
            "gndNet": gnd_net,
            "layers": list(layers),
            "marginMm": float(margin_mm),
        },
        timeout_ms=timeout_ms,
    )


def add_vias_and_rebuild_pour(
    client: EdaCliClient,
    session_id: str,
    pcb_uuid: str,
    vias: List[Dict[str, Any]],
    rebuild_pour: bool = True,
    timeout_ms: int = 120000,
) -> Dict[str, Any]:
    """Step 4 & 5: Add rescue GND vias or stitching vias (viaType=2) and rebuild copper pours."""
    if not vias:
        return {"ok": True, "createdVias": 0}
    res = apply_pcb_routing(
        client=client,
        session_id=session_id,
        pcb_uuid=pcb_uuid,
        tracks=[],
        vias=vias,
        clear_existing=False,
        timeout_ms=timeout_ms,
    )
    if rebuild_pour:
        client.invoke_js(
            session_id,
            "await eda.pcb_PrimitivePour.rebuildAllCopperRegions(); return {ok: true};",
            timeout_ms=timeout_ms,
        )
    return res


def apply_crystal_keepout_regions(
    client: EdaCliClient,
    session_id: str,
    pcb_uuid: str,
    keepout_rects: List[Dict[str, Any]],
    timeout_ms: int = 120000,
) -> Dict[str, Any]:
    """
    Create TopLayer (1) NO_WIRES(5) + NO_POURS(7) keepout regions under crystal bodies
    using official pcb_PrimitiveRegion.create(), after deleting previous MYEDA_XTAL_KEEPOUT*.
    """
    js = r"""
    const { pcbUuid, keepoutRects } = __CLI__.args;
    const MM_TO_MIL = 39.37007874015748;
    const mm2mil = (v) => Number(v) * MM_TO_MIL;

    const tabId = await eda.dmt_EditorControl.openDocument(pcbUuid);
    if (!tabId || !(await eda.dmt_EditorControl.waitForDocumentReady(tabId, 60000))) {
      throw new Error(`PCB_KEEPOUT_NOT_READY: pcbUuid=${pcbUuid}`);
    }
    try { await eda.dmt_EditorControl.activateDocument(tabId); } catch (e) {}

    let removedOld = 0;
    for (let round = 0; round < 5; round++) {
      const oldRegs = (await eda.pcb_PrimitiveRegion.getAll()) || [];
      const oldIds = [];
      for (const r of oldRegs) {
        const rname = String((r.getState_RegionName && r.getState_RegionName()) || '');
        if (!rname || /^MYEDA_XTAL_KEEPOUT/i.test(rname)) {
          oldIds.push(r.getState_PrimitiveId());
        }
      }
      if (oldIds.length === 0) break;
      await eda.pcb_PrimitiveRegion.delete(oldIds);
      removedOld += oldIds.length;
    }

    const created = [];
    for (let i = 0; i < (keepoutRects || []).length; i++) {
      const kr = keepoutRects[i];
      const x0 = mm2mil(kr.x0);
      const yTop = mm2mil(kr.y1);
      const w = mm2mil(Number(kr.x1) - Number(kr.x0));
      const h = mm2mil(Number(kr.y1) - Number(kr.y0));
      if (w <= 1 || h <= 1) continue;
      const poly = eda.pcb_MathPolygon.createPolygon(['R', x0, yTop, w, h, 0, 0]);
      if (!poly) continue;
      const rname = `MYEDA_XTAL_KEEPOUT_${i + 1}`;
      const lay = Number(kr.layer || 1);
      const rtypes = Array.isArray(kr.ruleType) ? kr.ruleType : [5, 7];
      const regObj = await eda.pcb_PrimitiveRegion.create(lay, poly, rtypes, rname, 10, false);
      if (regObj) {
        created.push({ name: rname, layer: lay, primitiveId: regObj.getState_PrimitiveId() });
      }
    }
    return { ok: true, removedOld, created };
    """
    return client.invoke_js(
        session_id,
        js,
        args={"pcbUuid": pcb_uuid, "keepoutRects": keepout_rects},
        timeout_ms=timeout_ms,
    )
