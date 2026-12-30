#!/usr/bin/env python3
"""
A.M.R 직관적 한국어 전체 라이프사이클 아키텍처 draw.io 생성기 (V6 — 전 분기 100% 마감 · 컴팩트 원통형 DB · 0관통·0겹침)
- 모든 다이아몬드(◇) 100% 예/아니오 분기 마감 (누락 0건)
- PC 1 (R1) / PC 2 (R2) 및 AMR 1 / AMR 2 완전 분리 라운딩
- 원통형 DB (shape=cylinder3) 내부를 실제 ERD 테이블 스타일로 컴팩트하게 압축
- Nav2 세부 노드 세로 파이프라인 + 0관통·0겹침 자동 기하 검증
- 출력: docs/diagrams/amr_lifecycle_architecture.drawio
"""

from pathlib import Path
import xml.etree.ElementTree as ET


class MonochromeDrawio:
    def __init__(self, width: int = 3920, height: int = 2480):
        self.width = width
        self.height = height
        self.cells: list[ET.Element] = []
        self._ids: set[str] = {"0", "1"}
        self.cells.append(ET.Element("mxCell", id="0"))
        self.cells.append(ET.Element("mxCell", id="1", parent="0"))

    def _reg(self, cid: str):
        if cid in self._ids:
            raise ValueError(f"Duplicate ID: {cid}")
        self._ids.add(cid)

    def v(self, cid: str, val: str, x: int, y: int, w: int, h: int, style: str, parent: str = "1"):
        self._reg(cid)
        c = ET.Element("mxCell", id=cid, value=val, style=style, vertex="1", parent=parent)
        ET.SubElement(c, "mxGeometry", x=str(x), y=str(y), width=str(w), height=str(h), **{"as": "geometry"})
        self.cells.append(c)
        return cid

    def e(
        self,
        cid: str,
        src: str,
        tgt: str,
        val: str = "",
        dashed: bool = False,
        bidir: bool = False,
        parent: str = "1",
        waypoints: list[tuple[int, int]] | None = None,
        extra: str = "",
    ):
        self._reg(cid)
        stroke = "#6B7280" if dashed else "#1F2937"
        dash = "dashed=1;dashPattern=6 4;" if dashed else ""
        bi = "startArrow=classic;" if bidir else ""
        style = (
            f"edgeStyle=orthogonalEdgeStyle;rounded=0;orthogonalLoop=1;jettySize=auto;"
            f"html=1;strokeColor={stroke};strokeWidth=1.5;{dash}{bi}"
            f"fontSize=10.5;fontColor=#111827;labelBackgroundColor=#FFFFFF;{extra}"
        )
        c = ET.Element("mxCell", id=cid, value=val, style=style, edge="1", source=src, target=tgt, parent=parent)
        geo = ET.SubElement(c, "mxGeometry", relative="1", **{"as": "geometry"})
        if waypoints:
            arr = ET.SubElement(geo, "Array", **{"as": "points"})
            for wx, wy in waypoints:
                ET.SubElement(arr, "mxPoint", x=str(wx), y=str(wy))
        self.cells.append(c)
        return cid

    def save_and_verify(self, out_path: Path):
        mxfile = ET.Element(
            "mxfile",
            host="app.diagrams.net",
            modified="2026-12-30T07:40:00.000Z",
            agent="A.M.R-Lifecycle-Builder-V6",
            version="24.7.17",
            type="device",
        )
        diag = ET.SubElement(mxfile, "diagram", id="amr-lifecycle-kr", name="A.M.R 전체 라이프사이클 (전분기 마감 · 컴팩트 원통DB · 무겹침)")
        model = ET.SubElement(
            diag, "mxGraphModel",
            dx="1900", dy="1100", grid="1", gridSize="10", guides="1", tooltips="1",
            connect="1", arrows="1", fold="1", page="1", pageScale="1",
            pageWidth=str(self.width), pageHeight=str(self.height),
            background="#FFFFFF", math="0", shadow="0",
        )
        root = ET.SubElement(model, "root")
        for c in self.cells:
            root.append(c)

        ET.indent(mxfile, space="  ")
        out_path.parent.mkdir(parents=True, exist_ok=True)
        ET.ElementTree(mxfile).write(out_path, encoding="utf-8", xml_declaration=False)

        # Strict audit: diamond completeness + 0 node crossings + 0 collinear overlaps
        parsed = ET.parse(out_path)
        cells_list = parsed.findall(".//mxCell")
        cells = {c.attrib["id"]: c for c in cells_list}
        assert len(cells) == len(cells_list), "Duplicate cell ID found"

        children_map: dict[str, list[str]] = {}
        out_deg: dict[str, int] = {}
        for c in cells_list:
            if c.attrib.get("vertex") == "1":
                children_map.setdefault(c.attrib.get("parent", "1"), []).append(c.attrib["id"])
            elif c.attrib.get("edge") == "1":
                out_deg[c.attrib["source"]] = out_deg.get(c.attrib["source"], 0) + 1

        missing_dia = [cid for cid, c in cells.items() if "rhombus" in c.attrib.get("style", "") and out_deg.get(cid, 0) < 2]

        def abs_box(cid: str):
            c = cells[cid]
            g = c.find("mxGeometry")
            x, y = float(g.attrib.get("x", 0)), float(g.attrib.get("y", 0))
            w, h = float(g.attrib.get("width", 0)), float(g.attrib.get("height", 0))
            p = c.attrib.get("parent", "1")
            while p not in ("0", "1", None):
                pg = cells[p].find("mxGeometry")
                x += float(pg.attrib.get("x", 0))
                y += float(pg.attrib.get("y", 0))
                p = cells[p].attrib.get("parent", "1")
            return (x, y, x + w, y + h)

        def parent_offset(pid: str):
            x, y = 0.0, 0.0
            p = pid
            while p not in ("0", "1", None):
                pg = cells[p].find("mxGeometry")
                x += float(pg.attrib.get("x", 0))
                y += float(pg.attrib.get("y", 0))
                p = cells[p].attrib.get("parent", "1")
            return (x, y)

        def anchor(box, ref_pt):
            cx, cy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
            dx, dy = ref_pt[0] - cx, ref_pt[1] - cy
            if abs(dx) >= abs(dy):
                return (box[2], cy) if dx >= 0 else (box[0], cy)
            return (cx, box[3]) if dy >= 0 else (cx, box[1])

        leaf_boxes = {}
        for cid, c in cells.items():
            if c.attrib.get("vertex") == "1" and cid not in children_map:
                if "text;" in c.attrib.get("style", ""):
                    continue
                leaf_boxes[cid] = abs_box(cid)

        all_segs = []
        node_hits = []
        edges = [c for c in cells_list if c.attrib.get("edge") == "1"]
        for c in edges:
            eid = c.attrib["id"]
            src, tgt = c.attrib["source"], c.attrib["target"]
            sb, tb = abs_box(src), abs_box(tgt)
            scx, scy = (sb[0] + sb[2]) / 2, (sb[1] + sb[3]) / 2
            tcx, tcy = (tb[0] + tb[2]) / 2, (tb[1] + tb[3]) / 2
            g = c.find("mxGeometry")
            arr = g.find("Array") if g is not None else None
            pox, poy = parent_offset(c.attrib.get("parent", "1"))
            wps = [(float(pt.attrib["x"]) + pox, float(pt.attrib["y"]) + poy) for pt in arr.findall("mxPoint")] if arr is not None else []
            if wps:
                p0 = anchor(sb, wps[0])
                pn = anchor(tb, wps[-1])
                pts = [p0]
                if abs(p0[0] - wps[0][0]) > 1 and abs(p0[1] - wps[0][1]) > 1:
                    pts.append((wps[0][0], p0[1]))
                pts.extend(wps)
                if abs(wps[-1][0] - pn[0]) > 1 and abs(wps[-1][1] - pn[1]) > 1:
                    pts.append((wps[-1][0], pn[1]))
                pts.append(pn)
            else:
                p0 = anchor(sb, (tcx, tcy))
                pn = anchor(tb, (scx, scy))
                if abs(p0[1] - pn[1]) < 15:
                    mid_y = (p0[1] + pn[1]) / 2
                    pts = [(p0[0], mid_y), (pn[0], mid_y)]
                elif abs(p0[0] - pn[0]) < 15:
                    mid_x = (p0[0] + pn[0]) / 2
                    pts = [(mid_x, p0[1]), (mid_x, pn[1])]
                else:
                    mid_x = (p0[0] + pn[0]) / 2
                    pts = [p0, (mid_x, p0[1]), (mid_x, pn[1]), pn]

            for i in range(len(pts) - 1):
                x1, y1 = pts[i]
                x2, y2 = pts[i + 1]
                if abs(x1 - x2) < 0.5 and abs(y1 - y2) < 0.5:
                    continue
                all_segs.append((eid, src, tgt, x1, y1, x2, y2))
                for nid, (bx0, by0, bx1, by1) in leaf_boxes.items():
                    if nid in (src, tgt):
                        continue
                    if abs(y1 - y2) < 1.0:
                        lx, rx = min(x1, x2), max(x1, x2)
                        if by0 + 2 < y1 < by1 - 2 and rx > bx0 + 2 and lx < bx1 - 2:
                            node_hits.append((eid, nid, f"H y={y1:.0f} x=[{lx:.0f},{rx:.0f}]"))
                    elif abs(x1 - x2) < 1.0:
                        ty, by = min(y1, y2), max(y1, y2)
                        if bx0 + 2 < x1 < bx1 - 2 and by > by0 + 2 and ty < by1 - 2:
                            node_hits.append((eid, nid, f"V x={x1:.0f} y=[{ty:.0f},{by:.0f}]"))

        collinear_hits = []
        for i in range(len(all_segs)):
            e1, _, _, ax1, ay1, ax2, ay2 = all_segs[i]
            for j in range(i + 1, len(all_segs)):
                e2, _, _, bx1, by1, bx2, by2 = all_segs[j]
                if e1 == e2:
                    continue
                if abs(ax1 - ax2) < 1 and abs(bx1 - bx2) < 1 and abs(ax1 - bx1) < 3:
                    lo, hi = max(min(ay1, ay2), min(by1, by2)), min(max(ay1, ay2), max(by1, by2))
                    if hi - lo > 6:
                        collinear_hits.append((e1, e2, f"V x={ax1:.0f} overlap={hi-lo:.0f}"))
                elif abs(ay1 - ay2) < 1 and abs(by1 - by2) < 1 and abs(ay1 - by1) < 3:
                    lo, hi = max(min(ax1, ax2), min(bx1, bx2)), min(max(ax1, ax2), max(bx1, bx2))
                    if hi - lo > 6:
                        collinear_hits.append((e1, e2, f"H y={ay1:.0f} overlap={hi-lo:.0f}"))

        print(f"Saved: {out_path} ({len(cells_list)} cells, {len(edges)} edges)")
        print(f"Audit -> Missing diamond branches: {len(missing_dia)} {missing_dia}")
        print(f"Geometry -> Node crossings: {len(node_hits)}, Edge overlaps: {len(collinear_hits)}")
        for h in node_hits[:15]:
            print("  [NODE HIT]", h)
        for h in collinear_hits[:20]:
            print("  [EDGE OVERLAP]", h)


# Monochrome Styles
S_ZONE = "swimlane;whiteSpace=wrap;html=1;startSize=40;fillColor=#374151;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=14;fontColor=#FFFFFF;rounded=1;arcSize=2;"
S_ZONE_PC = "swimlane;whiteSpace=wrap;html=1;startSize=40;fillColor=#1F2937;strokeColor=#111827;strokeWidth=2.2;fontStyle=1;fontSize=14;fontColor=#FFFFFF;rounded=1;arcSize=3;"
S_SUB = "swimlane;whiteSpace=wrap;html=1;startSize=28;fillColor=#F3F4F6;strokeColor=#374151;strokeWidth=1.5;fontStyle=1;fontSize=12;fontColor=#111827;rounded=1;arcSize=4;"
S_SUB_DASH = "swimlane;whiteSpace=wrap;html=1;startSize=28;fillColor=#FAFAFA;strokeColor=#6B7280;strokeWidth=1.5;dashed=1;fontStyle=1;fontSize=12;fontColor=#374151;rounded=1;arcSize=4;"
S_NAV_BOX = "swimlane;whiteSpace=wrap;html=1;startSize=28;fillColor=#E5E7EB;strokeColor=#111827;strokeWidth=1.8;fontStyle=1;fontSize=12;fontColor=#111827;rounded=0;"
S_DB_CYL = "shape=cylinder3;whiteSpace=wrap;html=1;boundedLbl=1;backgroundOutline=1;size=38;fillColor=#F3F4F6;strokeColor=#111827;strokeWidth=2.2;fontStyle=1;fontSize=13;fontColor=#111827;verticalAlign=top;"
S_ERD = "swimlane;whiteSpace=wrap;html=1;startSize=24;fillColor=#E5E7EB;strokeColor=#111827;strokeWidth=1.4;fontStyle=1;fontSize=11;fontColor=#111827;rounded=0;"
S_ERD_DASH = "swimlane;whiteSpace=wrap;html=1;startSize=24;fillColor=#F3F4F6;strokeColor=#6B7280;strokeWidth=1.3;dashed=1;fontStyle=1;fontSize=10.5;fontColor=#374151;rounded=0;"
S_ERD_BODY = "text;html=1;strokeColor=none;fillColor=#FFFFFF;align=left;verticalAlign=top;spacingLeft=6;spacingTop=4;fontSize=10.5;fontColor=#111827;"
S_BOX = "rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#1F2937;strokeWidth=1.4;fontSize=11;fontColor=#111827;"
S_BOX_B = "rounded=0;whiteSpace=wrap;html=1;fillColor=#F9FAFB;strokeColor=#111827;strokeWidth=1.6;fontStyle=1;fontSize=11;fontColor=#111827;"
S_BOX_S = "rounded=0;whiteSpace=wrap;html=1;fillColor=#FAFAFA;strokeColor=#6B7280;strokeWidth=1.2;dashed=1;fontSize=10;fontColor=#374151;"
S_BTN = "rounded=1;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#111827;strokeWidth=1.6;fontStyle=1;fontSize=11;fontColor=#111827;"
S_BTN_START = "rounded=1;whiteSpace=wrap;html=1;fillColor=#111827;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=11;fontColor=#FFFFFF;"
S_DIA = "rhombus;whiteSpace=wrap;html=1;fillColor=#F9FAFB;strokeColor=#111827;strokeWidth=1.5;fontStyle=1;fontSize=10.5;fontColor=#111827;"
S_TERM = "ellipse;whiteSpace=wrap;html=1;fillColor=#E5E7EB;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=12;fontColor=#111827;"
S_UI_FRAME = "swimlane;whiteSpace=wrap;html=1;startSize=32;fillColor=#E5E7EB;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=12.5;fontColor=#111827;rounded=1;arcSize=3;"
S_UI_SEC = "swimlane;whiteSpace=wrap;html=1;startSize=24;fillColor=#F3F4F6;strokeColor=#6B7280;strokeWidth=1.2;fontStyle=1;fontSize=11;fontColor=#111827;rounded=0;"
S_UI_AREA = "rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#9CA3AF;strokeWidth=1.2;fontSize=11;fontColor=#111827;"


def build():
    # Layout:
    # Z1 (UI):       x=40..760    (w=720)
    # Corridor 1:    x=760..1040  (280px)
    # Z2 (PC 3+DB):  x=1040..1900 (w=860)
    # Corridor 2:    x=1900..2300 (400px -> 16 unique non-overlapping x-lanes!)
    # Z3-A (PC 1):   x=2300..3260 (w=960, y=96..1476, h=1380)
    # Z3-B (PC 2):   x=2300..3260 (w=960, y=1510..2610, h=1100)
    # Corridor 3:    x=3260..3520 (260px)
    # Z4-A (AMR 1):  x=3520..3880 (w=360, y=96..1476, h=1380)
    # Z4-B (AMR 2):  x=3520..3880 (w=360, y=1510..2610, h=1100)
    d = MonochromeDrawio(width=3920, height=2660)

    d.v("title", "A.M.R 전체 시스템 흐름도 (PC 1 · PC 2 분리 · 컴팩트 원통형 DB · 전 분기 마감 · 0관통)", 40, 16, 2800, 34,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=22;fontStyle=1;fontColor=#111827;")
    d.v("legend", "범례:  실선 = 1단계 핵심 흐름   |   점선 = 2단계 확장 / 예외·거절·대기 분기   |   ◇ = 조건 판단 (모든 예/아니오 마감)   |   타원 = 종료(순찰 재개)", 40, 54, 2600, 24,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=12;fontColor=#374151;")

    # ==========================================================================
    # ZONE 1 (x=40, w=720): 관제 웹 화면 (가로형 데스크톱 목업)
    # ==========================================================================
    d.v("z_ui", "1. 관제 웹 화면 (PC 3 브라우저 · 가로형 목업)", 40, 96, 720, 2514, S_ZONE)

    d.v("ui_browser", "○ ○ ○    A.M.R. 관제 웹 화면                                                                       [1단계 · 모의 운용]", 20, 58, 680, 740, S_UI_FRAME, parent="z_ui")

    d.v("ui_sec_st", "로봇 상태 (실시간 수신)", 16, 46, 648, 72, S_UI_SEC, parent="ui_browser")
    d.v("ui_st_r1", "R1 전방 감독 · 도메인 3<br><small>현재 임무 · 배터리 · 통신 지연 · 경고 상태</small>", 10, 30, 308, 34, S_UI_AREA, parent="ui_sec_st")
    d.v("ui_st_r2", "R2 후방 경계 · 도메인 4<br><small>현재 임무 · 배터리 · 통신 지연 · 경고 상태</small>", 330, 30, 308, 34, S_UI_AREA, parent="ui_sec_st")

    d.v("ui_sec_map", "공통 지도 (로봇·사고 위치 · 버전 불일치 시 표시 보류)", 16, 132, 336, 200, S_UI_SEC, parent="ui_browser")
    d.v("ui_track", "", 22, 42, 292, 112, "rounded=1;arcSize=50;whiteSpace=wrap;html=1;fillColor=#F9FAFB;strokeColor=#4B5563;strokeWidth=1.5;", parent="ui_sec_map")
    d.v("ui_mk_r2", "R2", 52, 78, 38, 38, "ellipse;whiteSpace=wrap;html=1;fillColor=#E5E7EB;strokeColor=#111827;fontStyle=1;fontSize=11;", parent="ui_sec_map")
    d.v("ui_mk_acc", "사고", 148, 78, 42, 38, "ellipse;whiteSpace=wrap;html=1;fillColor=#111827;strokeColor=#111827;fontStyle=1;fontSize=11;fontColor=#FFFFFF;", parent="ui_sec_map")
    d.v("ui_mk_r1", "R1", 244, 78, 38, 38, "ellipse;whiteSpace=wrap;html=1;fillColor=#E5E7EB;strokeColor=#111827;fontStyle=1;fontSize=11;", parent="ui_sec_map")
    d.v("ui_trk_lbl", "실내 트랙 (승인 지도 기준)", 22, 166, 292, 22, "text;html=1;strokeColor=none;fillColor=none;align=left;fontSize=10.5;fontColor=#4B5563;", parent="ui_sec_map")

    d.v("ui_sec_vid", "현장 영상 (1대 선택)", 368, 132, 296, 200, S_UI_SEC, parent="ui_browser")
    d.v("btn_vid_r1", "R1", 200, 2, 40, 20, S_BTN, parent="ui_sec_vid")
    d.v("btn_vid_r2", "R2", 246, 2, 40, 20, S_BTN, parent="ui_sec_vid")
    d.v("ui_vid_slot", "선택된 로봇 실시간 영상 1대<br><small>전환 시 기존 영상 종료 · 끊김 표시</small>", 14, 38, 268, 146, S_UI_AREA, parent="ui_sec_vid")

    d.v("ui_sec_op", "사건 조작 · 현장 인원 및 진행 상태 표시", 16, 346, 648, 152, S_UI_SEC, parent="ui_browser")
    d.v("btn_start", "▶ ① 순찰 시작", 10, 36, 104, 42, S_BTN_START, parent="ui_sec_op")
    d.v("btn_evac", "대피 확인", 122, 36, 94, 42, S_BTN, parent="ui_sec_op")
    d.v("btn_hand", "인계 기록", 224, 36, 94, 42, S_BTN, parent="ui_sec_op")
    d.v("btn_close", "종료 승인", 326, 36, 94, 42, S_BTN, parent="ui_sec_op")
    d.v("btn_hold", "긴급 정지", 428, 36, 112, 42, S_BTN, parent="ui_sec_op")
    d.v("btn_reset", "초기화", 548, 36, 90, 42, S_BOX, parent="ui_sec_op")

    d.v("btn_evid", "증빙 사진", 10, 92, 116, 42, S_BTN, parent="ui_sec_op")
    d.v("ui_op_res", "조작 접수 · 처리 결과 표시<br><small>권한 거절 · 종료 잠금 · 로봇별 복귀 상태(접수/복귀중/완료/실패·미확인)</small>", 138, 92, 500, 42, S_UI_AREA, parent="ui_sec_op")

    d.v("ui_sec_tl", "사건 타임라인 (상태 변화 · 사진 수신 시 자동 갱신)", 16, 512, 648, 210, S_UI_SEC, parent="ui_browser")
    d.v("ui_tl_rows",
        "• 사고 감지 (R1)  →  R1 전방 · R2 후방 현장 배치  →  R2 후방 경고 시작<br>"
        "• 증빙 사진 열기 (사고 · 접근 차량 사진 확인)<br>"
        "• 대피 확인 (관제 담당자)  →  인계 기록  →  종료 승인<br>"
        "• 로봇 복귀 · 충전 도킹 완료 및 감시 공백 이력 표시",
        14, 36, 620, 158, "rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#9CA3AF;align=left;spacingLeft=12;fontSize=11;fontColor=#111827;", parent="ui_sec_tl")

    d.v("ui_hub", "화면 버튼 클릭 → 서버 요청 &amp; 결과 수신 (직선 연결)", 20, 840, 680, 775, S_SUB, parent="z_ui")
    d.v("p_start", "[▶ ① 순찰 시작] 클릭 → 순찰 출동 요청 (/api/operator/start-patrol)", 24, 48, 632, 46, S_BTN_START, parent="ui_hub")
    d.v("p_evac", "[대피 확인] 클릭 → 대피 확인 저장 요청 (/evacuation-confirm)", 24, 114, 632, 46, S_BTN, parent="ui_hub")
    d.v("p_hand", "[인계 기록] 클릭 → 현장 인계 기록 요청 (/handover)", 24, 180, 632, 46, S_BTN, parent="ui_hub")
    d.v("p_close", "[종료 승인] 클릭 → 사건 종료·복귀 요청 (/close)", 24, 246, 632, 46, S_BTN, parent="ui_hub")
    d.v("p_tl_ok", "← 정상 처리 결과 수신 (타임라인 갱신 · 다음 버튼 활성화 · 로봇별 완료 표시)", 24, 326, 632, 54, S_UI_AREA, parent="ui_hub")
    d.v("p_tl_err", "← 실패 · 거절 · 미확인 수신 (사유 표시 · 종료 잠금 · 정지/복귀 미확인 구분)", 24, 404, 632, 54, S_UI_AREA, parent="ui_hub")
    d.v("p_vid", "[R1 / R2 영상] 선택 → 실시간 영상 요청 (GET /stream/{로봇})", 24, 486, 632, 46, S_BTN, parent="ui_hub")
    d.v("p_evid", "[증빙 사진] 클릭 → 해당 사건 촬영 사진 조회", 24, 552, 632, 46, S_BTN, parent="ui_hub")
    d.v("p_hold", "[긴급 정지] 클릭 → 즉시 안전 정지 요청 (/safe-hold)", 24, 622, 632, 48, S_BTN, parent="ui_hub")
    d.v("p_reset", "[초기화] 클릭 → 브라우저 모의 화면만 재설정", 24, 694, 632, 46, S_BOX, parent="ui_hub")

    d.e("e_ui_b2h", "ui_browser", "ui_hub", "버튼 클릭 / 화면 결과 반영", bidir=True, parent="z_ui")

    # ==========================================================================
    # ZONE 2 (x=1040, w=860): PC 3 중앙 서버 · 판단 · 컴팩트 원통형 DB
    # ==========================================================================
    d.v("z_pc3", "2. PC 3 중앙 서버 (관제 통제 · 판단 · 원통형 DB · ROS 2 미연결)", 1040, 96, 860, 2514, S_ZONE)

    # Row 1: 통신 허브 · 순찰 시작(+아니오 거절) · 사고 확정 · 회피 선중계
    d.v("p3_ws", "중앙 통신 허브 (WebSocket)<br><small>R1·R2 위치·배터리·임무 상태 수신</small>", 24, 54, 240, 56, S_BOX_B, parent="z_pc3")
    d.v("p3_d_st", "점검 통과<br>(대기 중)?", 24, 134, 126, 68, S_DIA, parent="z_pc3")
    d.v("p3_st_tx", "순찰 시작 명령 전송<br><small>start_patrol</small>", 196, 140, 194, 56, S_BOX_B, parent="z_pc3")
    d.v("p3_st_no", "출동 거절 (점검 미통과 사유 표시)", 24, 232, 366, 44, S_BOX_S, parent="z_pc3")
    d.v("p3_inc", "사고 확정 · 사건 번호 발급<br><small>R1 전방 / R2 후방(2m) 배치 목표 생성</small>", 430, 136, 340, 62, S_BOX_B, parent="z_pc3")
    d.v("p3_rel", "회피 신호 최우선 중계 (R2 → R1)<br><small>DB 저장 기다리지 않고 R1에 즉시 전달</small>", 430, 236, 340, 62, S_BOX_B, parent="z_pc3")

    # Row 2: 관제 수동 승인 검증 체인
    d.v("g_op", "관제 수동 승인 검증 (버튼 순서·권한 확인 후 DB 기록)", 24, 336, 746, 650, S_SUB, parent="z_pc3")

    d.v("op_d_evac", "사건·권한<br>유효한가?", 50, 42, 130, 66, S_DIA, parent="g_op")
    d.v("op_evac_ok", "대피 확인 저장<br><small>인계 기록 버튼 활성화</small>", 246, 48, 320, 54, S_BOX, parent="g_op")

    d.v("op_d_hand", "대피 확인이<br>저장됐나?", 50, 168, 130, 66, S_DIA, parent="g_op")
    d.v("op_hand_ok", "현장 인계 저장<br><small>R2 후방 경고 유지 · 종료 확인 가능</small>", 246, 174, 320, 54, S_BOX, parent="g_op")

    d.v("op_d_cls", "선행 승인 &amp;<br>복귀 조건 OK?", 46, 294, 138, 70, S_DIA, parent="g_op")
    d.v("op_cls_ok", "종료 승인 저장 (담당자·시각)<br><small>R1·R2 복귀·도킹 명령 전송</small>", 246, 302, 320, 54, S_BOX_B, parent="g_op")

    d.v("op_d_ack", "로봇 복귀 &amp;<br>도킹 완료?", 46, 426, 138, 70, S_DIA, parent="g_op")
    d.v("op_done", "복귀 완료 표시<br><small>사건 최종 마감</small>", 246, 434, 320, 54, S_BOX_B, parent="g_op")

    d.v("op_rej", "거절 · 잠금 · 미확인 사유 반환<br><small>실패/미확인 로봇 구분 표시</small>", 46, 558, 520, 64, S_BOX, parent="g_op")

    # Row 3: 영상 중계 & 증빙 사진 조회
    d.v("g_media", "실시간 영상 중계 &amp; 증빙 사진 조회", 24, 1018, 746, 240, S_SUB, parent="z_pc3")
    d.v("p3_vid", "선택 로봇 영상 중계 (1대만 표시)<br><small>전환 시 이전 영상 닫기</small>", 24, 42, 290, 60, S_BOX, parent="g_media")
    d.v("p3_d_evid", "권한 &amp; 사건<br>일치하나?", 24, 134, 150, 74, S_DIA, parent="g_media")
    d.v("p3_evid_ok", "증빙 사진(JPEG) 반환<br><small>DB 저장 사진 조회 성공</small>", 224, 142, 240, 58, S_BOX, parent="g_media")
    d.v("p3_evid_no", "권한 거절 / 조회 실패 반환", 494, 142, 226, 58, S_BOX, parent="g_media")

    # Row 4: 긴급 정지 예외 처리 (+ 아니오: 정상 감시 유지)
    d.v("g_hold", "예외 처리 · 긴급 정지 (수동 정지 / 통신 끊김)", 24, 1288, 746, 296, S_SUB_DASH, parent="z_pc3")
    d.v("p3_d_hb", "수동 정지 또는<br>통신 끊김?", 24, 44, 156, 74, S_DIA, parent="g_hold")
    d.v("p3_hb_ok", "정상 감시 유지", 24, 142, 156, 36, S_BOX_S, parent="g_hold")
    d.v("p3_hold_tx", "신규 이동 차단 &amp;<br>긴급 정지 명령 전송", 230, 52, 210, 56, S_BOX_B, parent="g_hold")
    d.v("p3_d_hack", "정지 완료<br>응답 왔나?", 496, 44, 130, 74, S_DIA, parent="g_hold")
    d.v("p3_hack_ok", "정지 확인 표시 + 감시 공백 기록", 24, 216, 336, 52, S_BOX, parent="g_hold")
    d.v("p3_hack_no", "정지 미확인 표시 (로봇 자체 자동 정지)", 388, 216, 336, 52, S_BOX, parent="g_hold")

    # Row 5: 2단계 모의 119
    d.v("p3_119", "[2단계 점선] 모의 119 서버 (사고 확정 시 먼저 호출 → 인원 확인 후 추가 전달 / 실제 119 송신 0건)", 24, 1612, 746, 52, S_SUB_DASH, parent="z_pc3")

    # Row 6: 컴팩트 원통형 DB (진짜 ERD 테이블 스타일 · 빈공간 최소화!)
    d.v("g_db", "DB (중앙 데이터베이스 · SQLite)", 24, 1700, 812, 396, S_DB_CYL, parent="z_pc3")

    def erd_box(tid: str, title: str, body: str, x: int, y: int, w: int, h: int, dashed: bool = False):
        d.v(tid, title, x, y, w, h, S_ERD_DASH if dashed else S_ERD, parent="g_db")
        d.v(f"{tid}_b", body, 2, 25, w - 4, h - 27, S_ERD_BODY, parent=tid)

    erd_box("db_ev", "사건 현황 (events)",
            "PK 사건번호 · 지도버전 · 로봇<br>사고위치(x,y,방향) · 인원수<br>대피 · 인계 · 종료 승인",
            22, 82, 232, 92)
    erd_box("db_hist", "사건 타임라인 (history)",
            "PK 순번 · FK 사건번호<br>시간순 상태·경고·승인 이력<br>로봇 도착/복귀/정지 응답",
            288, 82, 232, 92)
    erd_box("db_snap", "증빙 사진 (snapshots)",
            "PK 사진번호 · FK 타임라인<br>사고·접근 JPEG 직접 저장<br>촬영 위치 · 신뢰도 · 근거",
            554, 82, 232, 92)

    erd_box("db_dn", "감시 공백 (downtime)",
            "PK 순번 · 로봇 · FK 사건(선택)<br>충전·단절·긴급정지 시작~종료",
            22, 206, 232, 74)
    erd_box("db_view", "사건+대표사진 통합 뷰",
            "목록: 사건 현황 + 최신 사진 1장<br>상세: 타임라인 + 사진 전체 조회",
            288, 206, 232, 74)
    erd_box("db_s2", "[2단계] 모의119 · 도로결함",
            "FK 사건번호 · 모의119 신고이력<br>포트홀·차선 후보 (승인전 미반영)",
            554, 206, 232, 74, dashed=True)

    d.e("edb_1", "db_ev", "db_hist", "1:N", parent="g_db")
    d.e("edb_2", "db_hist", "db_snap", "1:1", parent="g_db")
    d.e("edb_3", "db_dn", "db_ev", "선택", dashed=True, parent="g_db")
    d.e("edb_4", "db_ev", "db_view", "요약", parent="g_db", waypoints=[(268, 152), (268, 243)])
    d.e("edb_5", "db_snap", "db_view", "대표", parent="g_db", waypoints=[(670, 190), (404, 190)])

    # PC3 내부 연결선 (전용 통로 — 0관통 · 0겹침!)
    d.e("ep3_st", "p3_d_st", "p3_st_tx", "예", parent="z_pc3")
    d.e("ep3_st_n", "p3_d_st", "p3_st_no", "아니오", dashed=True, parent="z_pc3")
    d.e("ep3_1", "p3_ws", "p3_inc", "사고 신호", parent="z_pc3", waypoints=[(600, 82), (600, 124)])
    d.e("ep3_2", "p3_inc", "g_db", "사건 저장", parent="z_pc3", waypoints=[(796, 152), (796, 1682), (560, 1682)])
    d.e("ep3_3", "p3_rel", "g_db", "이력 기록", dashed=True, parent="z_pc3", waypoints=[(812, 252), (812, 1690), (620, 1690)])
    d.e("ep3_4", "op_d_evac", "op_evac_ok", "예", parent="g_op")
    d.e("ep3_5", "op_d_evac", "op_rej", "아니오", dashed=True, parent="g_op", waypoints=[(115, 126), (10, 126), (10, 574)])
    d.e("ep3_6", "op_d_hand", "op_hand_ok", "예", parent="g_op")
    d.e("ep3_7", "op_d_hand", "op_rej", "아니오", dashed=True, parent="g_op", waypoints=[(115, 252), (20, 252), (20, 588)])
    d.e("ep3_8", "op_d_cls", "op_cls_ok", "예", parent="g_op")
    d.e("ep3_9", "op_d_cls", "op_rej", "아니오", dashed=True, parent="g_op", waypoints=[(115, 382), (30, 382), (30, 602)])
    d.e("ep3_10", "op_d_ack", "op_done", "예", parent="g_op")
    d.e("ep3_11", "op_d_ack", "op_rej", "아니오", dashed=True, parent="g_op", waypoints=[(115, 514), (40, 514), (40, 616)])
    d.e("ep3_12", "g_op", "g_db", "승인 저장", parent="z_pc3", waypoints=[(828, 660), (828, 1696), (680, 1696)])
    d.e("ep3_16", "p3_d_evid", "p3_evid_ok", "예", parent="g_media")
    d.e("ep3_17", "p3_d_evid", "p3_evid_no", "아니오", dashed=True, parent="g_media", waypoints=[(99, 224), (607, 224)])
    d.e("ep3_18", "p3_d_hb", "p3_hold_tx", "예", parent="g_hold")
    d.e("ep3_18n", "p3_d_hb", "p3_hb_ok", "아니오", dashed=True, parent="g_hold")
    d.e("ep3_19", "p3_hold_tx", "p3_d_hack", "", parent="g_hold")
    d.e("ep3_20", "p3_d_hack", "p3_hack_ok", "예", parent="g_hold", waypoints=[(561, 186), (192, 186)])
    d.e("ep3_21", "p3_d_hack", "p3_hack_no", "아니오", dashed=True, parent="g_hold", waypoints=[(652, 81), (652, 242)])
    d.e("ep3_22", "p3_hack_ok", "g_db", "공백 기록", dashed=True, parent="z_pc3", waypoints=[(194, 1598), (782, 1598), (782, 1674), (480, 1674)])

    # ==========================================================================
    # ZONE 3-A (x=2300, y=96, w=960, h=1380): PC 1 (R1 전방 감독 · 전 분기 마감!)
    # ==========================================================================
    d.v("z_pc1", "3-A. PC 1 (R1 전방 감독 전담 · 도메인 3 · GPU 영상 인식 + 자율주행)", 2300, 96, 960, 1380, S_ZONE_PC)

    # Row 1: 출동 전 점검 + 3개 다이아몬드(배터리 / 순찰시작 / 위치정렬) 모두 아니오 분기 마감!
    d.v("r1_pre", "출동 전 점검<br><small>지도·센서 확인</small>", 20, 74, 120, 54, S_BOX_B, parent="z_pc1")
    d.v("r1_d_bat", "배터리<br>충분한가?", 162, 68, 96, 66, S_DIA, parent="z_pc1")
    d.v("r1_d_st", "대기 중<br>순찰 시작?", 286, 68, 108, 66, S_DIA, parent="z_pc1")
    d.v("r1_und", "충전기 출발 &amp;<br>위치 맞추기", 422, 74, 122, 54, S_BOX, parent="z_pc1")
    d.v("r1_d_loc", "위치 정렬<br>정확한가?", 572, 68, 96, 66, S_DIA, parent="z_pc1")
    d.v("r1_pat", "순찰 주행 · 대기 감시<br><small>충전 필요 시 도킹</small>", 702, 74, 234, 54, S_BOX_B, parent="z_pc1")

    # Row 1-B: 아니오 분기 결과 박스 (깔끔하게 바로 아래 1줄 정렬)
    d.v("r1_bat_no", "출동 보류 · 충전 유지<br>(감시 공백 기록)", 140, 158, 140, 38, S_BOX_S, parent="z_pc1")
    d.v("r1_st_no", "대기 유지 (충전·감시)", 288, 158, 118, 38, S_BOX_S, parent="z_pc1")
    d.v("r1_loc_no", "위치 재정렬 / 실패 시 긴급정지", 538, 158, 166, 38, S_BOX_S, parent="z_pc1")

    d.e("er1_0", "r1_pre", "r1_d_bat", "", parent="z_pc1")
    d.e("er1_1", "r1_d_bat", "r1_d_st", "예", parent="z_pc1")
    d.e("er1_1n", "r1_d_bat", "r1_bat_no", "아니오", dashed=True, parent="z_pc1")
    d.e("er1_2", "r1_d_st", "r1_und", "예", parent="z_pc1")
    d.e("er1_2n", "r1_d_st", "r1_st_no", "아니오", dashed=True, parent="z_pc1")
    d.e("er1_3", "r1_und", "r1_d_loc", "", parent="z_pc1")
    d.e("er1_4", "r1_d_loc", "r1_pat", "예", parent="z_pc1")
    d.e("er1_4n", "r1_d_loc", "r1_loc_no", "아니오", dashed=True, parent="z_pc1")

    # Row 2: R1 전방 영상 인식 (사고 확정? -> 아니오 -> 정상 근거 충분한가? -> 예/아니오 모두 마감!)
    d.v("g_v1", "① R1 전방 영상 인식 (우측 카메라 입력 → 좌측 중앙 서버 사고 전송)", 20, 214, 920, 232, S_SUB, parent="z_pc1")
    d.v("v1_tx", "사고 · 사진 전송<br><small>중앙 서버 보고</small>", 16, 40, 154, 52, S_BOX_B, parent="g_v1")
    d.v("v1_map", "지도 좌표 변환<br><small>증빙 사진 캡처</small>", 204, 40, 130, 52, S_BOX, parent="g_v1")
    d.v("v1_d_acc", "사고 확정?<br><small>(정체 제외)</small>", 368, 34, 104, 66, S_DIA, parent="g_v1")
    d.v("v1_d_ok", "정상 근거<br>충분한가?", 368, 120, 104, 62, S_DIA, parent="g_v1")
    d.v("v1_ok_n", "판단 보류(안전정지)<br>재확인 요청", 190, 128, 140, 46, S_BOX_S, parent="g_v1")
    d.v("v1_ok_y", "정상 정체 확정<br>순찰·감시 유지", 514, 128, 140, 46, S_BOX_S, parent="g_v1")
    d.v("v1_jud", "사고 판정<br><small>정차·차단 분석</small>", 514, 40, 140, 52, S_BOX_B, parent="g_v1")
    d.v("v1_det", "객체 탐지·추적<br><small>RT-DETR + ByteTrack</small>", 700, 38, 202, 54, S_BOX, parent="g_v1")
    d.v("v1_roi", "승인 의미지도<br><small>차로·갓길 영역 확인</small>", 700, 118, 202, 52, S_BOX, parent="g_v1")
    d.v("v1_s2", "[2단계 점선] 평시 택1: 포트홀·차선 / 인원 추적 / 이상 주행 의심 (비상 시 즉시 중단 · 종료 후 재개)", 16, 190, 888, 32, S_SUB_DASH, parent="g_v1")

    d.e("ev1_1", "v1_det", "v1_jud", "추적", parent="g_v1")
    d.e("ev1_1b", "v1_roi", "v1_jud", "차로", parent="g_v1", waypoints=[(678, 144), (678, 80)])
    d.e("ev1_2", "v1_jud", "v1_d_acc", "", parent="g_v1")
    d.e("ev1_3", "v1_d_acc", "v1_d_ok", "아니오", parent="g_v1")
    d.e("ev1_3y", "v1_d_ok", "v1_ok_y", "예", parent="g_v1")
    d.e("ev1_3n", "v1_d_ok", "v1_ok_n", "아니오", dashed=True, parent="g_v1")
    d.e("ev1_4", "v1_d_acc", "v1_map", "예(사고)", parent="g_v1")
    d.e("ev1_5", "v1_map", "v1_tx", "좌표", parent="g_v1")

    # Row 3: LEFT = 배치 & 대피 | RIGHT = Nav2 세로 블록
    d.v("g_dep1", "② R1 전방 배치 실행 (사고 전방 안전지점 이동)", 20, 466, 594, 188, S_SUB, parent="z_pc1")
    d.v("d1_go", "전방 배치 목표 수신<br><small>순찰 중단 → Nav2 전달</small>", 16, 44, 164, 56, S_BOX_B, parent="g_dep1")
    d.v("d1_arr", "전방 위치<br>도착했나?", 216, 36, 114, 72, S_DIA, parent="g_dep1")
    d.v("d1_ack", "배치 완료 보고<br><small>전방 감시 시작</small>", 366, 44, 210, 56, S_BOX_B, parent="g_dep1")
    d.v("d1_re", "길 막힘 시 다른 경로 재시도 (시간 초과 시 실패 보고 · 긴급 정지)", 16, 126, 560, 44, S_BOX, parent="g_dep1")

    d.e("ed1_1", "d1_go", "d1_arr", "", parent="g_dep1")
    d.e("ed1_2", "d1_arr", "d1_ack", "예", parent="g_dep1")
    d.e("ed1_3", "d1_arr", "d1_re", "아니오(막힘)", dashed=True, parent="g_dep1")

    d.v("g_ev1", "③ R1 인원 확인 · 대피 안내 · 자체 회피", 20, 676, 594, 210, S_SUB, parent="z_pc1")
    d.v("e1_rx", "회피 명령 수신<br><small>현장 인원수 확인</small>", 16, 44, 134, 56, S_BOX, parent="g_ev1")
    d.v("e1_d", "인원·경로<br>안전한가?", 174, 36, 108, 72, S_DIA, parent="g_ev1")
    d.v("e1_go", "대피 음성·화면 안내<br>&amp; 로봇 자체 회피", 306, 44, 142, 56, S_BOX_B, parent="g_ev1")
    d.v("e1_tx", "인원·사진 보고<br><small>중앙 서버</small>", 470, 44, 108, 56, S_BOX_B, parent="g_ev1")
    d.v("e1_blk", "인식 불명 / 경로 위험 시 → 위험 방향 안내 차단 · 안전 정지 후 재확인", 16, 138, 562, 50, S_BOX, parent="g_ev1")

    d.e("ee1_1", "e1_rx", "e1_d", "", parent="g_ev1")
    d.e("ee1_2", "e1_d", "e1_go", "예", parent="g_ev1")
    d.e("ee1_3", "e1_go", "e1_tx", "", parent="g_ev1")
    d.e("ee1_4", "e1_d", "e1_blk", "아니오", dashed=True, parent="g_ev1")

    d.v("nav1", "Nav2 (R1 자율주행)", 646, 466, 294, 420, S_NAV_BOX, parent="z_pc1")
    d.v("n1_map", "지도 불러오기<br><small>map_server · map.yaml</small>", 24, 42, 246, 52, S_BOX, parent="nav1")
    d.v("n1_loc", "현재 위치 찾기<br><small>amcl (라이다·바퀴 정합)</small>", 24, 114, 246, 52, S_BOX, parent="nav1")
    d.v("n1_pln", "목표 · 전체 경로 계획<br><small>bt_navigator → planner_server</small>", 24, 186, 246, 52, S_BOX, parent="nav1")
    d.v("n1_ctl", "주행 속도 제어 · 회피<br><small>controller_server · behavior_server</small>", 24, 258, 246, 52, S_BOX, parent="nav1")
    d.v("n1_col", "속도 다듬기 · 충돌 방지<br><small>velocity_smoother → collision_monitor</small>", 24, 330, 246, 56, S_BOX_B, parent="nav1")

    d.e("en1_1", "n1_map", "n1_loc", "", parent="nav1")
    d.e("en1_2", "n1_loc", "n1_pln", "", parent="nav1")
    d.e("en1_3", "n1_pln", "n1_ctl", "", parent="nav1")
    d.e("en1_4", "n1_ctl", "n1_col", "", parent="nav1")
    d.e("e_d1_n1", "d1_ack", "n1_pln", "목표", parent="z_pc1", waypoints=[(630, 538), (630, 678)])

    # Row 4: R1 복귀·충전 도킹 (+ 아니오: 도킹 재시도/실패)
    d.v("g_ret1", "④ R1 종료 승인 후 안전 복귀 &amp; 충전 도킹 (종료)", 20, 916, 920, 200, S_SUB, parent="z_pc1")
    d.v("rt1_cmd", "복귀 명령 수신<br><small>종료 승인 확인</small>", 18, 44, 152, 54, S_BOX_B, parent="g_ret1")
    d.v("rt1_nav", "안전 경로 복귀<br>&amp; 충전기 도킹", 210, 44, 154, 54, S_BOX, parent="g_ret1")
    d.v("rt1_d", "도킹 완료?", 406, 36, 110, 70, S_DIA, parent="g_ret1")
    d.v("rt1_no", "도킹 재시도 (실패 보고 · 긴급 정지)", 336, 134, 250, 42, S_BOX_S, parent="g_ret1")
    d.v("rt1_ack", "복귀 완료 보고<br><small>중앙 서버</small>", 558, 44, 146, 54, S_BOX, parent="g_ret1")
    d.v("r1_end", "종료<br><small>순찰 재개</small>", 754, 38, 126, 66, S_TERM, parent="g_ret1")

    d.e("ert1_1", "rt1_cmd", "rt1_nav", "", parent="g_ret1")
    d.e("ert1_2", "rt1_nav", "rt1_d", "", parent="g_ret1")
    d.e("ert1_3", "rt1_d", "rt1_ack", "예", parent="g_ret1")
    d.e("ert1_3n", "rt1_d", "rt1_no", "아니오", dashed=True, parent="g_ret1")
    d.e("ert1_4", "rt1_ack", "r1_end", "", parent="g_ret1")

    # Row 5: R1 로컬 안전 감시 (+ 아니오: 정상 감시 유지)
    d.v("g_fs1", "R1 안전 감시 · 긴급 정지 · 배터리 보호 (전 구간 예외)", 20, 1142, 920, 214, S_SUB_DASH, parent="z_pc1")
    d.v("fs1_d", "긴급정지 · 단절<br>위험 저전압?", 18, 38, 146, 70, S_DIA, parent="g_fs1")
    d.v("fs1_no", "정상 감시 유지", 18, 144, 146, 44, S_BOX_S, parent="g_fs1")
    d.v("fs1_can", "진행 중인 주행 취소<br>&amp; 신규 이동 차단", 204, 46, 174, 54, S_BOX_B, parent="g_fs1")
    d.v("fs1_stp", "즉시 바퀴 정지<br>+ 화면·LED 대체 경고", 418, 46, 184, 54, S_BOX_B, parent="g_fs1")
    d.v("fs1_ack", "정지 완료 보고<br><small>담당자 복구 대기</small>", 644, 46, 250, 54, S_BOX, parent="g_fs1")
    d.v("fs1_bat", "평시 순찰 중 배터리 부족 감지 → 순찰 중단 · 충전기 자동 복귀 도킹 + 감시 공백(충전) 기록", 204, 144, 690, 44, S_BOX, parent="g_fs1")

    d.e("efs1_1", "fs1_d", "fs1_can", "예", parent="g_fs1")
    d.e("efs1_1n", "fs1_d", "fs1_no", "아니오", dashed=True, parent="g_fs1")
    d.e("efs1_2", "fs1_can", "fs1_stp", "", parent="g_fs1")
    d.e("efs1_3", "fs1_stp", "fs1_ack", "", parent="g_fs1")

    # ==========================================================================
    # ZONE 3-B (x=2300, y=1510, w=960, h=1100): PC 2 (R2 후방 경계 · 전 분기 마감!)
    # ==========================================================================
    d.v("z_pc2", "3-B. PC 2 (R2 후방 경계 전담 · 도메인 4 · 접근 차량 추적 + 자율주행)", 2300, 1510, 960, 1100, S_ZONE_PC)

    d.v("r2_pre", "출동 전 점검<br><small>동일 지도·센서</small>", 20, 74, 120, 54, S_BOX_B, parent="z_pc2")
    d.v("r2_d_bat", "배터리<br>충분한가?", 162, 68, 96, 66, S_DIA, parent="z_pc2")
    d.v("r2_d_st", "대기 중<br>순찰 시작?", 286, 68, 108, 66, S_DIA, parent="z_pc2")
    d.v("r2_und", "충전기 출발 &amp;<br>위치 맞추기", 422, 74, 122, 54, S_BOX, parent="z_pc2")
    d.v("r2_d_loc", "위치 정렬<br>정확한가?", 572, 68, 96, 66, S_DIA, parent="z_pc2")
    d.v("r2_pat", "순찰 주행 · 대기 감시<br><small>충전 필요 시 도킹</small>", 702, 74, 234, 54, S_BOX_B, parent="z_pc2")

    d.v("r2_bat_no", "출동 보류 · 충전 유지<br>(감시 공백 기록)", 140, 158, 140, 38, S_BOX_S, parent="z_pc2")
    d.v("r2_st_no", "대기 유지 (충전·감시)", 288, 158, 118, 38, S_BOX_S, parent="z_pc2")
    d.v("r2_loc_no", "위치 재정렬 / 실패 시 긴급정지", 538, 158, 166, 38, S_BOX_S, parent="z_pc2")

    d.e("er2_0", "r2_pre", "r2_d_bat", "", parent="z_pc2")
    d.e("er2_1", "r2_d_bat", "r2_d_st", "예", parent="z_pc2")
    d.e("er2_1n", "r2_d_bat", "r2_bat_no", "아니오", dashed=True, parent="z_pc2")
    d.e("er2_2", "r2_d_st", "r2_und", "예", parent="z_pc2")
    d.e("er2_2n", "r2_d_st", "r2_st_no", "아니오", dashed=True, parent="z_pc2")
    d.e("er2_3", "r2_und", "r2_d_loc", "", parent="z_pc2")
    d.e("er2_4", "r2_d_loc", "r2_pat", "예", parent="z_pc2")
    d.e("er2_4n", "r2_d_loc", "r2_loc_no", "아니오", dashed=True, parent="z_pc2")

    # Row 2: LEFT = 후방 배치 + 후방 경고/접근 추적 | RIGHT = Nav2 세로 블록
    d.v("g_dep2", "① R2 후방 경계 배치 (사고차 뒤 안전거리 이동 · 삼각대 대체)", 20, 214, 594, 184, S_SUB, parent="z_pc2")
    d.v("d2_go", "후방 배치 목표 수신<br><small>순찰 중단 → Nav2 전달</small>", 16, 44, 164, 56, S_BOX_B, parent="g_dep2")
    d.v("d2_arr", "후방 위치<br>도착했나?", 216, 36, 114, 72, S_DIA, parent="g_dep2")
    d.v("d2_ack", "배치 완료 보고<br><small>후방 경고 즉시 시작</small>", 366, 44, 210, 56, S_BOX_B, parent="g_dep2")
    d.v("d2_re", "길 막힘 시 다른 경로 재시도 (시간 초과 시 실패 보고 · 긴급 정지)", 16, 124, 560, 44, S_BOX, parent="g_dep2")

    d.e("ed2_1", "d2_go", "d2_arr", "", parent="g_dep2")
    d.e("ed2_2", "d2_arr", "d2_ack", "예", parent="g_dep2")
    d.e("ed2_3", "d2_arr", "d2_re", "아니오(막힘)", dashed=True, parent="g_dep2")

    d.v("g_v2", "② R2 후방 경고 유지 &amp; 접근 차량 위험 추적 (RT-DETR · ByteTrack)", 20, 418, 594, 216, S_SUB, parent="z_pc2")
    d.v("v2_ev", "회피 신호 전송<br><small>최우선 + 사진</small>", 16, 44, 124, 56, S_BOX_B, parent="g_v2")
    d.v("v2_d", "비정상 접근<br>위험한가?", 166, 36, 112, 72, S_DIA, parent="g_v2")
    d.v("v2_trk", "접근 차량 추적<br><small>거리·충돌시간 계산</small>", 304, 44, 134, 56, S_BOX, parent="g_v2")
    d.v("v2_wrn", "후방 경고 유지<br><small>음향·화면·LED</small>", 462, 44, 116, 56, S_BOX_B, parent="g_v2")
    d.v("v2_ok", "정상 감속 시 → 후방 경고·감시 유지  |  인식 불명 시 → 경고 유지·안전 정지", 16, 142, 562, 52, S_BOX, parent="g_v2")

    d.e("ev2_1", "v2_wrn", "v2_trk", "", parent="g_v2")
    d.e("ev2_2", "v2_trk", "v2_d", "", parent="g_v2")
    d.e("ev2_3", "v2_d", "v2_ev", "예(위험)", parent="g_v2")
    d.e("ev2_4", "v2_d", "v2_ok", "아니오", parent="g_v2")

    d.v("nav2", "Nav2 (R2 자율주행)", 646, 214, 294, 420, S_NAV_BOX, parent="z_pc2")
    d.v("n2_map", "지도 불러오기<br><small>map_server · map.yaml</small>", 24, 42, 246, 52, S_BOX, parent="nav2")
    d.v("n2_loc", "현재 위치 찾기<br><small>amcl (라이다·바퀴 정합)</small>", 24, 114, 246, 52, S_BOX, parent="nav2")
    d.v("n2_pln", "목표 · 전체 경로 계획<br><small>bt_navigator → planner_server</small>", 24, 186, 246, 52, S_BOX, parent="nav2")
    d.v("n2_ctl", "주행 속도 제어 · 회피<br><small>controller_server · behavior_server</small>", 24, 258, 246, 52, S_BOX, parent="nav2")
    d.v("n2_col", "속도 다듬기 · 충돌 방지<br><small>velocity_smoother → collision_monitor</small>", 24, 330, 246, 56, S_BOX_B, parent="nav2")

    d.e("en2_1", "n2_map", "n2_loc", "", parent="nav2")
    d.e("en2_2", "n2_loc", "n2_pln", "", parent="nav2")
    d.e("en2_3", "n2_pln", "n2_ctl", "", parent="nav2")
    d.e("en2_4", "n2_ctl", "n2_col", "", parent="nav2")
    d.e("e_d2_n2", "d2_ack", "n2_pln", "목표", parent="z_pc2", waypoints=[(630, 286), (630, 426)])

    # Row 3: R2 복귀·충전 도킹 (+ 아니오: 도킹 재시도/실패)
    d.v("g_ret2", "③ R2 종료 승인 후 경고 해제 · 복귀 &amp; 충전 도킹 (종료)", 20, 658, 920, 198, S_SUB, parent="z_pc2")
    d.v("rt2_cmd", "복귀 명령 수신<br><small>후방 경고 끄기</small>", 18, 44, 152, 54, S_BOX_B, parent="g_ret2")
    d.v("rt2_nav", "안전 경로 복귀<br>&amp; 충전기 도킹", 210, 44, 154, 54, S_BOX, parent="g_ret2")
    d.v("rt2_d", "도킹 완료?", 406, 36, 110, 70, S_DIA, parent="g_ret2")
    d.v("rt2_no", "도킹 재시도 (실패 보고 · 긴급 정지)", 336, 132, 250, 42, S_BOX_S, parent="g_ret2")
    d.v("rt2_ack", "복귀 완료 보고<br><small>중앙 서버</small>", 558, 44, 146, 54, S_BOX, parent="g_ret2")
    d.v("r2_end", "종료<br><small>순찰 재개</small>", 754, 38, 126, 66, S_TERM, parent="g_ret2")

    d.e("ert2_1", "rt2_cmd", "rt2_nav", "", parent="g_ret2")
    d.e("ert2_2", "rt2_nav", "rt2_d", "", parent="g_ret2")
    d.e("ert2_3", "rt2_d", "rt2_ack", "예", parent="g_ret2")
    d.e("ert2_3n", "rt2_d", "rt2_no", "아니오", dashed=True, parent="g_ret2")
    d.e("ert2_4", "rt2_ack", "r2_end", "", parent="g_ret2")

    # Row 4: R2 로컬 안전 감시 (+ 아니오: 정상 감시 유지)
    d.v("g_fs2", "R2 안전 감시 · 긴급 정지 · 배터리 보호 (전 구간 예외)", 20, 876, 920, 206, S_SUB_DASH, parent="z_pc2")
    d.v("fs2_d", "긴급정지 · 단절<br>위험 저전압?", 18, 38, 146, 68, S_DIA, parent="g_fs2")
    d.v("fs2_no", "정상 감시 유지", 18, 138, 146, 44, S_BOX_S, parent="g_fs2")
    d.v("fs2_can", "진행 중인 주행 취소<br>&amp; 신규 이동 차단", 204, 44, 174, 54, S_BOX_B, parent="g_fs2")
    d.v("fs2_stp", "즉시 바퀴 정지<br>+ 화면·LED 대체 경고", 418, 44, 184, 54, S_BOX_B, parent="g_fs2")
    d.v("fs2_ack", "정지 완료 보고<br><small>담당자 복구 대기</small>", 644, 44, 250, 54, S_BOX, parent="g_fs2")
    d.v("fs2_bat", "평시 순찰 중 배터리 부족 감지 → 순찰 중단 · 충전기 자동 복귀 도킹 + 감시 공백(충전) 기록", 204, 138, 690, 44, S_BOX, parent="g_fs2")

    d.e("efs2_1", "fs2_d", "fs2_can", "예", parent="g_fs2")
    d.e("efs2_1n", "fs2_d", "fs2_no", "아니오", dashed=True, parent="g_fs2")
    d.e("efs2_2", "fs2_can", "fs2_stp", "", parent="g_fs2")
    d.e("efs2_3", "fs2_stp", "fs2_ack", "", parent="g_fs2")

    # ==========================================================================
    # ZONE 4-A / 4-B: AMR 1 (R1) · AMR 2 (R2) 하드웨어 (라운딩 분리!)
    # ==========================================================================
    d.v("z_amr1", "4-A. AMR 1 (R1 · 도메인 3)", 3520, 96, 360, 1380, S_ZONE_PC)
    d.v("hw1_sns", "Create3 센서 (R1)<br><small>바퀴 주행거리 · 배터리 · 충전 상태</small>", 24, 70, 312, 62, S_BOX_B, parent="z_amr1")
    d.v("hw1_cam", "OAK-D 전방 카메라 (R1)<br><small>전방 사고 · 인원 영상 촬영</small>", 24, 250, 312, 62, S_BOX_B, parent="z_amr1")
    d.v("hw1_lid", "RPLIDAR 레이저 스캐너 (R1)<br><small>주변 거리 360도 스캔</small>", 24, 576, 312, 62, S_BOX_B, parent="z_amr1")
    d.v("hw1_drv", "Create3 주행 바퀴 (R1)<br><small>순찰 · 전방 배치 · 자체 회피</small>", 24, 792, 312, 62, S_BOX_B, parent="z_amr1")
    d.v("hw1_dck", "충전 도킹 장치 (R1)<br><small>충전기 출발 / 자동 복귀 도킹</small>", 24, 954, 312, 62, S_BOX_B, parent="z_amr1")
    d.v("hw1_stp", "긴급 정지 구동부 · HMI (R1)<br><small>즉시 정지 · 대피 음성·화면·LED</small>", 24, 1184, 312, 62, S_BOX_B, parent="z_amr1")

    d.v("z_amr2", "4-B. AMR 2 (R2 · 도메인 4)", 3520, 1510, 360, 1100, S_ZONE_PC)
    d.v("hw2_sns", "Create3 센서 (R2)<br><small>바퀴 주행거리 · 배터리 · 충전 상태</small>", 24, 70, 312, 62, S_BOX_B, parent="z_amr2")
    d.v("hw2_lid", "RPLIDAR 레이저 스캐너 (R2)<br><small>주변 거리 360도 스캔</small>", 24, 322, 312, 62, S_BOX_B, parent="z_amr2")
    d.v("hw2_drv", "Create3 주행 바퀴 (R2)<br><small>순찰 · 후방 2m 경계 배치</small>", 24, 540, 312, 62, S_BOX_B, parent="z_amr2")
    d.v("hw2_dck", "충전 도킹 장치 (R2)<br><small>충전기 출발 / 자동 복귀 도킹</small>", 24, 696, 312, 62, S_BOX_B, parent="z_amr2")
    d.v("hw2_stp", "긴급 정지 · 후방 경고 HMI (R2)<br><small>즉시 정지 · 후방 음향·화면·LED</small>", 24, 916, 312, 62, S_BOX_B, parent="z_amr2")

    # ==========================================================================
    # CROSS-ZONE EDGES — Strict 0-crossing, 0-overlap routing!
    # ==========================================================================

    # --- Corridor 1 (x = 760 .. 1040, 280px) : UI <-> PC 3 ---
    d.e("x_p3_ui_push", "p3_ws", "ui_sec_st", "실시간 상태·지도 갱신")
    d.e("x_ui_start", "p_start", "p3_d_st", "순찰 시작 요청", waypoints=[(788, 1007), (788, 264)])
    d.e("x_ui_evac", "p_evac", "op_d_evac", "대피 확인 요청", waypoints=[(816, 1073), (816, 507)])
    d.e("x_ui_hand", "p_hand", "op_d_hand", "인계 기록 요청", waypoints=[(844, 1139), (844, 633)])
    d.e("x_ui_cls", "p_close", "op_d_cls", "종료 승인 요청", waypoints=[(872, 1205), (872, 761)])
    d.e("x_p3_ui_ok", "op_done", "p_tl_ok", "정상 처리 결과", waypoints=[(1470, 954), (900, 954), (900, 1289)])
    d.e("x_p3_ui_err", "op_rej", "p_tl_err", "실패·거절·미확인 사유", dashed=True, waypoints=[(928, 1022), (928, 1367)])
    d.e("x_ui_vid", "p_vid", "p3_vid", "선택 영상 요청", waypoints=[(956, 1445), (956, 1186)])
    d.e("x_ui_evid", "p_evid", "p3_d_evid", "증빙 사진 요청", waypoints=[(984, 1511), (984, 1285)])
    d.e("x_ui_hold", "p_hold", "p3_d_hb", "긴급 정지 요청", dashed=True, waypoints=[(1012, 1582), (1012, 1465)])

    # --- Corridor 2 (x = 1900 .. 2300, 400px) : PC 3 <-> PC 1 / PC 2 ---
    # 15 unique x lanes (24px apart): 1924..2260
    # 1. Start Patrol R1 / R2 (top margin y=148 / y=1562)
    d.e("x_p3_st1", "p3_st_tx", "r1_d_st", "순찰 시작 (R1)", waypoints=[(1310, 210), (1924, 210), (1924, 148), (2640, 148)])
    d.e("x_p3_st2", "p3_st_tx", "r2_d_st", "순찰 시작 (R2)", waypoints=[(1360, 222), (1948, 222), (1948, 1562), (2640, 1562)])
    # 2. Periodic Telemetry R1 / R2 -> PC 3 WS Hub (restored!)
    d.e("x_tel1", "r1_pat", "p3_ws", "위치·배터리 보고 (R1)", waypoints=[(3119, 136), (1972, 136), (1972, 166), (1296, 166)])
    d.e("x_tel2", "r2_pat", "p3_ws", "위치·배터리 보고 (R2)", waypoints=[(3119, 1550), (1996, 1550), (1996, 152), (1296, 152)])
    # 3. Accident detected R1 -> PC 3
    d.e("x_v1_inc", "v1_tx", "p3_inc", "사고 감지 + 사진 (R1)", waypoints=[(2020, 376), (2020, 246)])
    # 4. Deploy R1 / R2
    d.e("x_p3_dp1", "p3_inc", "d1_go", "전방 배치 명령 (R1)", waypoints=[(2044, 266), (2044, 634)])
    d.e("x_p3_dp2", "p3_inc", "d2_go", "후방 2m 배치 명령 (R2)", waypoints=[(2068, 282), (2068, 1796)])
    # 5. Evade Signal R2 -> PC 3 -> R1
    d.e("x_v2_ev", "v2_ev", "p3_rel", "⚡ 접근 위험 회피 신호 (R2)", waypoints=[(2092, 2000), (2092, 352)])
    d.e("x_p3_ev", "p3_rel", "e1_rx", "⚡ 최우선 회피 명령 (→R1)", waypoints=[(2116, 374), (2116, 844)])
    # 6. R1 Person Count -> PC 3 DB
    d.e("x_e1_cnt", "e1_tx", "g_db", "인원수 + 사진 저장 (R1)", waypoints=[(2928, 844), (2928, 998), (2140, 998), (2140, 1940)])
    # 7. Return & Dock command R1 / R2
    d.e("x_p3_rt1", "op_cls_ok", "rt1_cmd", "복귀·도킹 명령 (R1)", waypoints=[(2164, 754), (2164, 1083)])
    d.e("x_p3_rt2", "op_cls_ok", "rt2_cmd", "경고해제·복귀 명령 (R2)", waypoints=[(2188, 770), (2188, 2239)])
    # 8. Return ACK R1 / R2 -> PC 3 op_d_ack (routed cleanly through gap y=832/844 above op_d_ack -> drops into top!)
    d.e("x_rt_ack1", "rt1_ack", "op_d_ack", "복귀 완료 보고 (R1)", waypoints=[(2951, 1226), (2212, 1226), (2212, 832), (1179, 832)])
    d.e("x_rt_ack2", "rt2_ack", "op_d_ack", "복귀 완료 보고 (R2)", waypoints=[(2951, 2376), (2236, 2376), (2236, 844), (1179, 844)])
    # 9. Safe Hold R1 / R2
    d.e("x_p3_hd1", "p3_hold_tx", "fs1_d", "긴급 정지 명령 (R1)", dashed=True, waypoints=[(1399, 1528), (2260, 1528), (2260, 1311)])
    d.e("x_p3_hd2", "p3_hold_tx", "fs2_d", "긴급 정지 명령 (R2)", dashed=True, waypoints=[(1399, 1542), (2282, 1542), (2282, 2458)])

    # --- Corridor 3 (x = 3260 .. 3520, 260px) : PC 1 <-> AMR 1 & PC 2 <-> AMR 2 (100% 직선 1:1!) ---
    d.e("x_h1_sns", "hw1_sns", "r1_pat", "/odom · /battery · /dock_status")
    d.e("x_h1_cam", "hw1_cam", "v1_det", "/oakd/rgb/compressed (전방 영상)")
    d.e("x_h1_lid", "hw1_lid", "n1_loc", "/scan (라이다 스캔)")
    d.e("x_h1_drv", "n1_col", "hw1_drv", "/cmd_vel (자율주행 이동)")
    d.e("x_h1_dck", "r1_end", "hw1_dck", "/dock · /undock (충전 도킹)")
    d.e("x_h1_stp", "fs1_ack", "hw1_stp", "/cmd_vel=0 · /cmd_audio · /hmi", dashed=True)

    d.e("x_h2_sns", "hw2_sns", "r2_pat", "/odom · /battery · /dock_status")
    d.e("x_h2_lid", "hw2_lid", "n2_loc", "/scan (라이다 스캔)")
    d.e("x_h2_drv", "n2_col", "hw2_drv", "/cmd_vel (후방 2m 이동)")
    d.e("x_h2_dck", "r2_end", "hw2_dck", "/dock · /undock (충전 도킹)")
    d.e("x_h2_stp", "fs2_ack", "hw2_stp", "/cmd_vel=0 · /cmd_audio · /hmi", dashed=True)

    repo_root = Path(__file__).resolve().parents[2]
    d.save_and_verify(repo_root / "docs" / "diagrams" / "amr_lifecycle_architecture.drawio")


if __name__ == "__main__":
    build()
