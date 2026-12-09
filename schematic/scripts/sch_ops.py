"""
MyEDA Schematic L1 - Schematic Source Operations
封装嘉立创EDA专业版原理图源数据（SCH_Source*）原子操作：
- 获取/初始化原理图身份三元组 (projectId, schematicName, pageName)
- 查库（支持 LCSC C 编号精确查询与关键字搜索，带冷启动重试）
- 批量摆放器件、读取真实引脚几何、画导线、放网络符号、放网络标签
- 每一笔 Source 写入均强制检查内层 res.ok，失败即抛错，绝不静默跳过
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional

from eda_client import EdaCliClient


def get_runtime_env(client: EdaCliClient, session_id: str) -> Dict[str, Any]:
    """Query editor runtime version, client flags, and allowed filesystem roots (graceful in ONLINE mode)."""
    js = """
    const isClient = eda.sys_Environment.isClient();
    const isHalfOfflineMode = eda.sys_Environment.isHalfOfflineMode();
    let paths = { projects: null, eda: null, libraries: null, note: null };
    try {
      paths.projects = await eda.sys_FileSystem.getProjectsPaths();
      paths.eda = await eda.sys_FileSystem.getEdaPath();
      paths.libraries = await eda.sys_FileSystem.getLibrariesPaths();
    } catch (e) {
      paths.note = String(e?.message || e);
    }
    return {
      version: eda.sys_Environment.getEditorCurrentVersion(),
      isClient,
      isHalfOfflineMode,
      paths
    };
    """
    return client.invoke_js(session_id, js)


def ensure_schematic_identity(
    client: EdaCliClient,
    session_id: str,
    schematic_name: Optional[str] = None,
    page_name: Optional[str] = None,
    create_if_empty: bool = True,
) -> Dict[str, Any]:
    """
    Resolve (projectId, schematicName, pageName, schematicUuid, pageUuid) for the current project.
    If the project has no schematic yet and create_if_empty=True, creates one and waits for project ready.
    """
    js = """
    const { schematicName, pageName, createIfEmpty } = __CLI__.args || {};
    const sleep = (ms) => new Promise(r => eda.sys_Timer.setTimeoutTimer('myeda-id-' + Math.random(), ms, r));
    let projectInfo = null;
    for (let i = 0; i < 20; i++) {
      try {
        await eda.dmt_Project.waitForReady(undefined, 10000);
      } catch (e) {}
      try {
        projectInfo = await eda.dmt_Project.getCurrentProjectInfo();
        if (projectInfo && projectInfo.uuid) break;
      } catch (e) {}
      await sleep(1000);
    }
    if (!projectInfo || !projectInfo.uuid) {
      throw new Error('NO_CURRENT_PROJECT: 当前会话没有打开任何工程');
    }
    let schematics = await eda.dmt_Schematic.getAllSchematicsInfo();
    if ((!schematics || schematics.length === 0) && createIfEmpty) {
      const schUuid = await eda.dmt_Schematic.createSchematic();
      if (!schUuid) throw new Error('CREATE_SCHEMATIC_FAILED');
      const ready = await eda.dmt_Project.waitForReady(projectInfo.uuid, 60000);
      if (!ready) throw new Error('PROJECT_NOT_READY_AFTER_CREATE_SCHEMATIC');
      schematics = await eda.dmt_Schematic.getAllSchematicsInfo();
    }
    if (!schematics || schematics.length === 0) {
      throw new Error('NO_SCHEMATIC_IN_PROJECT');
    }
    let targetSch = schematicName
      ? schematics.find(s => s.name === schematicName)
      : schematics[0];
    if (!targetSch) {
      throw new Error(`SCHEMATIC_NOT_FOUND: ${schematicName}`);
    }
    let pages = targetSch.page || [];
    for (let pi = 0; pi < 6 && pages.length === 0; pi++) {
      await sleep(800);
      schematics = await eda.dmt_Schematic.getAllSchematicsInfo();
      targetSch = schematicName
        ? (schematics || []).find(s => s.name === schematicName)
        : (schematics || [])[0];
      pages = (targetSch && targetSch.page) || [];
    }
    if (pages.length === 0 && createIfEmpty && targetSch) {
      await eda.dmt_Schematic.createSchematicPage(targetSch.uuid);
      await eda.dmt_Project.waitForReady(projectInfo.uuid, 60000);
      schematics = await eda.dmt_Schematic.getAllSchematicsInfo();
      targetSch = schematicName
        ? (schematics || []).find(s => s.name === schematicName)
        : (schematics || [])[0];
      pages = (targetSch && targetSch.page) || [];
    }
    if (pages.length === 0) {
      throw new Error(`NO_PAGE_IN_SCHEMATIC: ${targetSch.name}`);
    }
    const targetPage = pageName
      ? pages.find(p => p.name === pageName)
      : pages[0];
    if (!targetPage) {
      throw new Error(`PAGE_NOT_FOUND: ${pageName}`);
    }
    return {
      projectId: projectInfo.uuid,
      projectName: projectInfo.name || projectInfo.friendlyName || '',
      schematicUuid: targetSch.uuid,
      schematicName: targetSch.name,
      pageUuid: targetPage.uuid,
      pageName: targetPage.name
    };
    """
    return client.invoke_js(
        session_id,
        js,
        args={
            "schematicName": schematic_name,
            "pageName": page_name,
            "createIfEmpty": create_if_empty,
        },
    )


def search_device(
    client: EdaCliClient,
    session_id: str,
    lcsc_id: Optional[str] = None,
    keyword: Optional[str] = None,
    limit: int = 5,
) -> List[Dict[str, Any]]:
    """
    Search real library devices.
    Prefer lcsc_id (e.g. 'C25804') because getByLcscIds works even during client cold start.
    """
    if not lcsc_id and not keyword:
        raise ValueError("Provide either lcsc_id or keyword")
    js = """
    const { lcscId, keyword, limit } = __CLI__.args;
    const sleep = (ms) => new Promise(r => eda.sys_Timer.setTimeoutTimer('myeda-s-' + Math.random(), ms, r));

    if (lcscId) {
      const res = await eda.lib_Device.getByLcscIds(lcscId);
      const list = Array.isArray(res) ? res : (res ? [res] : []);
      return list.filter(Boolean).slice(0, limit).map(d => ({
        uuid: d.uuid,
        libraryUuid: d.libraryUuid,
        name: d.name,
        supplierId: d.supplierId || lcscId,
        symbolUuid: d.symbol?.uuid || d.symbolUuid || null,
        symbolLibraryUuid: d.symbol?.libraryUuid || d.libraryUuid || null
      }));
    }

    let lastErr = null;
    for (let attempt = 0; attempt < 4; attempt++) {
      try {
        const res = await eda.lib_Device.search(keyword, undefined, undefined, undefined, limit, 1);
        return (res || []).slice(0, limit).map(d => ({
          uuid: d.uuid,
          libraryUuid: d.libraryUuid,
          name: d.name,
          supplierId: d.supplierId || '',
          symbolUuid: d.symbol?.uuid || d.symbolUuid || null,
          symbolLibraryUuid: d.symbol?.libraryUuid || d.libraryUuid || null
        }));
      } catch (e) {
        lastErr = e;
        await sleep(1000);
      }
    }
    throw new Error(`DEVICE_SEARCH_FAILED: ${lastErr ? lastErr.message : 'unknown'}`);
    """
    return client.invoke_js(
        session_id,
        js,
        args={"lcscId": lcsc_id, "keyword": keyword, "limit": limit},
    )


def apply_schematic_ops(
    client: EdaCliClient,
    session_id: str,
    identity: Dict[str, Any],
    operations: List[Dict[str, Any]],
    timeout_ms: int = 120000,
) -> Dict[str, Any]:
    """
    Execute a batch of schematic Source API operations inside a single invoke call.

    Supported op types:
      - {"op": "add_component", "libraryUuid": "...", "name": "...", "x": 100, "y": 100,
         "designator": "R1", "rotation": 0, "mirror": false, "properties": {...}, "ref": "r1"}
      - {"op": "get_pin_geometry", "primitiveId": "..." | "ref": "r1"}
      - {"op": "add_wire", "line": [[x1, y1], [x2, y2]], "net": "VCC"}
      - {"op": "add_net_flag", "type": "Power"|"Ground"|"AnalogGround"|"ProtectGround",
         "net": "VCC", "x": 100, "y": 100, "rotation": 0, "mirror": false}
      - {"op": "add_net_label", "net": "SIG_A", "x": 100, "y": 100, "rotation": 0, "mirror": false}

    Wire endpoints can also reference a previously placed component's pin dynamically:
      {"pinRef": {"ref": "r1", "pin": "1"}, "dx": 0, "dy": 0}
    """
    js = """
    const { identity, operations } = __CLI__.args;
    const baseId = {
      projectId: identity.projectId,
      schematicName: identity.schematicName,
      pageName: identity.pageName
    };

    const refMap = {};      // ref -> { primitiveId, designator, pins }
    const created = {
      components: [],
      wires: [],
      netFlags: [],
      netLabels: [],
      noConnects: []
    };

    async function loadPinsForRef(refName) {
      const rec = refMap[refName];
      if (!rec) throw new Error(`UNKNOWN_REF: ${refName}`);
      if (!rec.pins) {
        const gRes = await eda.sch_SourcePin.getGeometry({
          ...baseId,
          primitiveId: rec.primitiveId
        });
        if (!gRes || !gRes.ok) {
          throw new Error(`GET_PIN_GEOMETRY_FAILED(${refName}): ${JSON.stringify(gRes?.error || gRes)}`);
        }
        rec.pins = gRes.value || [];
      }
      return rec.pins;
    }

    async function resolvePoint(pt) {
      if (Array.isArray(pt) && pt.length === 2) {
        return [Number(pt[0]), Number(pt[1])];
      }
      if (pt && typeof pt === 'object' && pt.pinRef) {
        const { ref, pin } = pt.pinRef;
        const pins = await loadPinsForRef(ref);
        const match = pins.find(
          p =>
            String(p.pinNumber ?? p.number ?? '') === String(pin) ||
            String(p.pinName ?? p.name ?? '') === String(pin)
        );
        if (!match) {
          const avail = pins.map(p => `${p.pinNumber ?? p.number}:${p.pinName ?? p.name}`).join(',');
          throw new Error(`PIN_NOT_FOUND: ref=${ref}, pin=${pin}, available=${avail}`);
        }
        return [Number(match.x) + Number(pt.dx || 0), Number(match.y) + Number(pt.dy || 0)];
      }
      throw new Error(`INVALID_POINT_SPEC: ${JSON.stringify(pt)}`);
    }

    for (let idx = 0; idx < operations.length; idx++) {
      const item = operations[idx];
      const op = item.op;

      if (op === 'add_component') {
        const opts = {
          ...baseId,
          libraryUuid: item.libraryUuid,
          name: item.name,
          x: Number(item.x),
          y: Number(item.y)
        };
        if (item.designator !== undefined) opts.designator = item.designator;
        if (item.rotation !== undefined) opts.rotation = Number(item.rotation);
        if (item.mirror !== undefined) opts.mirror = Boolean(item.mirror);
        if (item.subPartName !== undefined) opts.subPartName = item.subPartName;
        if (item.properties !== undefined) opts.properties = item.properties;

        const res = await eda.sch_SourcePrimitiveComponent.add(opts);
        if (!res || !res.ok) {
          throw new Error(`OP[${idx}] add_component failed: ${JSON.stringify(res?.error || res)}`);
        }
        const val = res.value || {};
        const primitiveId = val.primitiveId || val.id || String(val);
        const designator = val.designator || item.designator || '';
        const rec = {
          ref: item.ref || designator || `comp_${idx}`,
          primitiveId,
          designator,
          name: item.name,
          x: opts.x,
          y: opts.y,
          pins: null
        };
        if (item.fetchPins !== false) {
          const gRes = await eda.sch_SourcePin.getGeometry({ ...baseId, primitiveId });
          if (gRes && gRes.ok) {
            rec.pins = gRes.value || [];
          }
        }
        refMap[rec.ref] = rec;
        created.components.push(rec);

      } else if (op === 'get_pin_geometry') {
        const pid = item.primitiveId || (refMap[item.ref] && refMap[item.ref].primitiveId);
        if (!pid) throw new Error(`OP[${idx}] get_pin_geometry missing primitiveId/ref`);
        const gRes = await eda.sch_SourcePin.getGeometry({ ...baseId, primitiveId: pid });
        if (!gRes || !gRes.ok) {
          throw new Error(`OP[${idx}] get_pin_geometry failed: ${JSON.stringify(gRes?.error || gRes)}`);
        }
        if (item.ref && refMap[item.ref]) {
          refMap[item.ref].pins = gRes.value || [];
        }

      } else if (op === 'add_wire') {
        let lineArg;
        if (Array.isArray(item.branches)) {
          // Multi-branch connected wire island -> Array<Array<number>> (all branches share ONE WIRE group!)
          lineArg = [];
          for (const branch of item.branches) {
            const flat = [];
            for (const pt of branch) {
              const [px, py] = await resolvePoint(pt);
              flat.push(px, py);
            }
            lineArg.push(flat);
          }
        } else {
          const resolvedLine = [];
          for (const pt of item.line) {
            resolvedLine.push(await resolvePoint(pt));
          }
          lineArg = resolvedLine;
        }
        const opts = { ...baseId, line: lineArg };
        if (item.net !== undefined) opts.net = item.net;
        const res = await eda.sch_SourcePrimitiveWire.add(opts);
        if (!res || !res.ok) {
          throw new Error(`OP[${idx}] add_wire failed: ${JSON.stringify(res?.error || res)}`);
        }
        created.wires.push({
          value: res.value,
          line: lineArg,
          net: item.net || null
        });

      } else if (op === 'add_net_flag') {
        const [fx, fy] = item.point ? await resolvePoint(item.point) : [Number(item.x), Number(item.y)];
        const opts = {
          ...baseId,
          type: item.type,
          net: item.net,
          x: fx,
          y: fy
        };
        if (item.rotation !== undefined) opts.rotation = Number(item.rotation);
        if (item.mirror !== undefined) opts.mirror = Boolean(item.mirror);
        const res = await eda.sch_SourcePrimitiveComponent.addNetFlag(opts);
        if (!res || !res.ok) {
          throw new Error(`OP[${idx}] add_net_flag failed: ${JSON.stringify(res?.error || res)}`);
        }
        created.netFlags.push({
          value: res.value,
          type: item.type,
          net: item.net,
          x: fx,
          y: fy
        });

      } else if (op === 'add_net_label') {
        const [lx, ly] = item.point ? await resolvePoint(item.point) : [Number(item.x), Number(item.y)];
        const opts = {
          ...baseId,
          net: item.net,
          x: lx,
          y: ly
        };
        if (item.rotation !== undefined) opts.rotation = Number(item.rotation);
        if (item.mirror !== undefined) opts.mirror = Boolean(item.mirror);
        const res = await eda.sch_SourcePrimitiveAttribute.addNetLabel(opts);
        if (!res || !res.ok) {
          throw new Error(`OP[${idx}] add_net_label failed: ${JSON.stringify(res?.error || res)}`);
        }
        created.netLabels.push({
          value: res.value,
          net: item.net,
          x: lx,
          y: ly
        });

      } else if (op === 'set_no_connect') {
        const refName = item.ref;
        const pinQ = String(item.pin);
        const rec = refMap[refName];
        if (!rec) throw new Error(`OP[${idx}] set_no_connect unknown ref: ${refName}`);
        const pins = await loadPinsForRef(refName);
        const match = pins.find(
          p =>
            String(p.pinNumber ?? p.number ?? '') === pinQ ||
            String(p.pinName ?? p.name ?? '') === pinQ
        );
        if (!match || !match.pinId) {
          throw new Error(`OP[${idx}] set_no_connect pin not found: ${refName}.${pinQ}`);
        }
        const res = await eda.sch_SourcePin.setNoConnect({
          ...baseId,
          primitiveId: rec.primitiveId,
          pinId: match.pinId,
          noConnect: item.noConnect !== false
        });
        if (!res || !res.ok) {
          throw new Error(`OP[${idx}] set_no_connect failed: ${JSON.stringify(res?.error || res)}`);
        }
        created.noConnects.push({
          ref: refName,
          pin: pinQ,
          pinId: match.pinId,
          value: res.value
        });

      } else {
        throw new Error(`OP[${idx}] unsupported op: ${op}`);
      }
    }

    return {
      identity: baseId,
      created,
      counts: {
        components: created.components.length,
        wires: created.wires.length,
        netFlags: created.netFlags.length,
        netLabels: created.netLabels.length,
        noConnects: created.noConnects.length
      }
    };
    """
    return client.invoke_js(
        session_id,
        js,
        args={"identity": identity, "operations": operations},
        timeout_ms=timeout_ms,
    )


def apply_block_frames_and_texts(
    client: EdaCliClient,
    session_id: str,
    identity: Dict[str, Any],
    blocks: List[Dict[str, Any]],
    sheet_notes: Optional[List[Dict[str, Any]]] = None,
    timeout_ms: int = 90000,
) -> Dict[str, Any]:
    """
    Draw crisp black module block frames (SCH_PrimitiveRectangle.create),
    bottom-right black module titles (RIGHT_BOTTOM align=9), and global lower-left sheetNotes
    via SCH_PrimitiveText.create.
    Must be called before native_save_and_persist() so frames & texts are saved together.
    """
    sheet_notes = sheet_notes or []
    if not blocks and not sheet_notes:
        return {"rectCount": 0, "textCount": 0, "rects": [], "texts": []}

    js = """
    const { identity, blocks, sheetNotes } = __CLI__.args;
    const tabId = await eda.dmt_EditorControl.openDocument(identity.pageUuid);
    if (!tabId || !(await eda.dmt_EditorControl.waitForDocumentReady(tabId, 60000))) {
      throw new Error(`BLOCK_DRAW_PAGE_NOT_READY: pageUuid=${identity.pageUuid}`);
    }
    await eda.sch_Document.waitForAllDocsConsistent({ timeoutMs: 60000 });

    const rects = [];
    const texts = [];

    for (const blk of blocks) {
      const bx = Number(blk.x);
      const by = Number(blk.y);
      const bw = Number(blk.width);
      const bh = Number(blk.height);
      const topLeftX = bx;
      const topLeftY = by + bh; // Y-up coordinates: top edge is y + height

      // Crisp thin black border, no fill
      const rectObj = await eda.sch_PrimitiveRectangle.create(
        topLeftX,
        topLeftY,
        bw,
        bh,
        0,
        0,
        '#000000',
        'none',
        1
      );
      if (!rectObj) {
        throw new Error(`RECT_CREATE_FAILED: block=${blk.id}`);
      }
      rects.push({
        blockId: blk.id || '',
        primitiveId: rectObj.getState_PrimitiveId(),
        topLeftX,
        topLeftY,
        width: bw,
        height: bh
      });

      // Bottom-right black module title (alignMode = 9 -> RIGHT_BOTTOM)
      const title = String(blk.title || '').trim();
      if (title) {
        const tx = blk.titleX !== undefined ? Number(blk.titleX) : (bx + bw - 10);
        const ty = blk.titleY !== undefined ? Number(blk.titleY) : (by + 8);
        const tSize = blk.titleFontSize !== undefined ? Number(blk.titleFontSize) : 12;
        const tObj = await eda.sch_PrimitiveText.create(
          tx,
          ty,
          title,
          0,
          '#000000',
          null,
          tSize,
          false,
          false,
          false,
          9
        );
        if (!tObj) {
          throw new Error(`TITLE_TEXT_CREATE_FAILED: block=${blk.id}`);
        }
        texts.push({
          blockId: blk.id || '',
          kind: 'title',
          primitiveId: tObj.getState_PrimitiveId(),
          content: title,
          x: tx,
          y: ty,
          color: '#000000'
        });
      }

      // Optional red special notes (#FF0000)
      for (let ni = 0; ni < (blk.notes || []).length; ni++) {
        const note = blk.notes[ni];
        const ntext = String(note.text || '').trim();
        if (!ntext) continue;
        const nx = Number(note.x);
        const ny = Number(note.y);
        const nSize = note.fontSize !== undefined ? Number(note.fontSize) : 11;
        const nAlign = note.alignMode !== undefined ? Number(note.alignMode) : 1;
        const nColor = note.color || '#FF0000';
        const nObj = await eda.sch_PrimitiveText.create(
          nx,
          ny,
          ntext,
          0,
          nColor,
          null,
          nSize,
          false,
          false,
          false,
          nAlign
        );
        if (!nObj) {
          throw new Error(`NOTE_TEXT_CREATE_FAILED: block=${blk.id}, note=${ni}`);
        }
        texts.push({
          blockId: blk.id || '',
          kind: `note[${ni}]`,
          primitiveId: nObj.getState_PrimitiveId(),
          content: ntext,
          x: nx,
          y: ny,
          color: nColor
        });
      }
    }

    // Global lower-left sheetNotes (beside title block)
    for (let si = 0; si < (sheetNotes || []).length; si++) {
      const sn = sheetNotes[si];
      const stext = String(sn.text || '').trim();
      if (!stext) continue;
      const sx = Number(sn.x);
      const sy = Number(sn.y);
      const sSize = sn.fontSize !== undefined ? Number(sn.fontSize) : 11;
      const sAlign = sn.alignMode !== undefined ? Number(sn.alignMode) : 1;
      const sColor = sn.color || '#FF0000';
      const sObj = await eda.sch_PrimitiveText.create(
        sx,
        sy,
        stext,
        0,
        sColor,
        null,
        sSize,
        false,
        false,
        false,
        sAlign
      );
      if (!sObj) {
        throw new Error(`SHEET_NOTE_CREATE_FAILED: index=${si}`);
      }
      texts.push({
        blockId: '__sheetNotes__',
        kind: `sheetNote[${si}]`,
        primitiveId: sObj.getState_PrimitiveId(),
        content: stext,
        x: sx,
        y: sy,
        color: sColor
      });
    }

    return {
      rectCount: rects.length,
      textCount: texts.length,
      rects,
      texts
    };
    """
    return client.invoke_js(
        session_id,
        js,
        args={"identity": identity, "blocks": blocks, "sheetNotes": sheet_notes},
        timeout_ms=timeout_ms,
    )


def ensure_sheet_frame(
    client: EdaCliClient,
    session_id: str,
    identity: Dict[str, Any],
    sheet_profile: Dict[str, Any],
    timeout_ms: int = 120000,
) -> Dict[str, Any]:
    """
    Ensure the active schematic page uses the target JLCEDA official Drawing-Symbol_* sheet frame
    (A4 / A3 / A2 / A1). If the current page already has the target sheet frame, does nothing.
    """
    js = """
    const { identity, sheetProfile } = __CLI__.args;
    const tabId = await eda.dmt_EditorControl.openDocument(identity.pageUuid);
    if (!tabId || !(await eda.dmt_EditorControl.waitForDocumentReady(tabId, 60000))) {
      throw new Error(`SHEET_FRAME_PAGE_NOT_READY: pageUuid=${identity.pageUuid}`);
    }
    await eda.sch_Document.waitForAllDocsConsistent({ timeoutMs: 60000 });

    const targetName = String(sheetProfile.symbolName || '');
    const targetDeviceUuid = String(sheetProfile.deviceUuid || '');
    const targetSymbolUuid = String(sheetProfile.symbolUuid || '');
    const targetUuid = targetDeviceUuid || targetSymbolUuid;
    const targetLibUuid = String(sheetProfile.libraryUuid || '');

    const allComps = (await eda.sch_PrimitiveComponent.getAll()) || [];
    const existingSheets = [];
    for (const c of allComps) {
      const ctype = String((c.getState_ComponentType && c.getState_ComponentType()) || '').toLowerCase();
      const symObj = (c.getState_Symbol && c.getState_Symbol()) || null;
      const cname = String((c.getState_Name && c.getState_Name()) || (symObj && symObj.name) || '');
      const cSymUuid = String((symObj && symObj.uuid) || '');
      const pid = c.getState_PrimitiveId ? c.getState_PrimitiveId() : null;
      if (ctype === 'sheet' || /^Drawing-Symbol_/i.test(cname)) {
        existingSheets.push({
          primitiveId: pid,
          name: cname,
          symbolUuid: cSymUuid,
          x: c.getState_X ? Number(c.getState_X()) : 0,
          y: c.getState_Y ? Number(c.getState_Y()) : 0,
        });
      }
    }

    const matchingSheets = existingSheets.filter(
      s => s.name === targetName || (targetSymbolUuid && s.symbolUuid === targetSymbolUuid)
    );
    const staleSheets = existingSheets.filter(s => !matchingSheets.includes(s));

    if (matchingSheets.length >= 1) {
      // Keep the first matching target sheet frame and clean up any stale/duplicate frames (e.g., leftover A4)
      const keepSheet = matchingSheets[0];
      const extraIds = [
        ...staleSheets.map(s => s.primitiveId),
        ...matchingSheets.slice(1).map(s => s.primitiveId),
      ].filter(Boolean);
      if (extraIds.length > 0) {
        await eda.sch_PrimitiveComponent.delete(extraIds);
        await eda.sch_Document.waitForAllDocsConsistent({ timeoutMs: 60000 });
      }
      return {
        ok: true,
        action: extraIds.length > 0 ? 'cleaned_stale' : 'kept',
        sheetSize: sheetProfile.size,
        symbolName: targetName,
        removedIds: extraIds,
        primitiveId: keepSheet.primitiveId,
      };
    }

    const originX = existingSheets.length > 0 ? existingSheets[0].x : 0;
    const originY = existingSheets.length > 0 ? existingSheets[0].y : 0;
    const oldIds = existingSheets.map(s => s.primitiveId).filter(Boolean);
    if (oldIds.length > 0) {
      await eda.sch_PrimitiveComponent.delete(oldIds);
    }

    const created = await eda.sch_PrimitiveComponent.create(
      { libraryUuid: targetLibUuid, uuid: targetUuid },
      originX,
      originY,
      undefined,
      0,
      false,
      false,
      false
    );
    if (!created) {
      throw new Error(`SHEET_FRAME_CREATE_FAILED: ${targetName} (${targetUuid})`);
    }
    await eda.sch_Document.waitForAllDocsConsistent({ timeoutMs: 60000 });
    return {
      ok: true,
      action: 'replaced',
      sheetSize: sheetProfile.size,
      symbolName: targetName,
      deviceUuid: targetDeviceUuid || null,
      removedIds: oldIds,
      primitiveId: created.getState_PrimitiveId ? created.getState_PrimitiveId() : null,
      origin: { x: originX, y: originY },
    };
    """
    return client.invoke_js(
        session_id,
        js,
        args={"identity": identity, "sheetProfile": sheet_profile},
        timeout_ms=timeout_ms,
    )
