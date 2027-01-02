#!/usr/bin/env python3
"""
===============================================================================
[파일 역할]    A.M.R 시스템 모니터(PC 3) 기능 상세 아키텍처 draw.io 초안 생성기
[소속 파트]    web (시스템 모니터링 파트 코드리뷰용 초안)
[핵심 로직]    전체 시스템 설계도(build_lifecycle_drawio.py)와 동일한 모노크롬 스타일·
               기하 검증(분기 누락 0건, 노드 관통 0건, 선 겹침 0건)으로 PC 3 내부 모듈과
               파일/API/WS/DB 입출력 흐름을 draw.io XML로 생성합니다.
[입출력 계약]  - Output: system_monitor_architecture_draft.drawio
[의존성/참고]  Python 표준 라이브러리(xml.etree.ElementTree), build_lifecycle_drawio.py
===============================================================================
"""

from pathlib import Path
import sys
import xml.etree.ElementTree as ET


class MonochromeDrawio:
    def __init__(self, width: int = 3020, height: int = 1920):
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
            f"fontSize=10;fontColor=#111827;labelBackgroundColor=#FFFFFF;{extra}"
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
            modified="2027-01-02T06:00:00.000Z",
            agent="A.M.R-SystemMonitor-Builder-Draft",
            version="24.7.17",
            type="device",
        )
        diag = ET.SubElement(
            mxfile,
            "diagram",
            id="amr-system-monitor-draft",
            name="A.M.R 시스템 모니터(PC 3) 기능 상세 아키텍처 (초안)",
        )
        model = ET.SubElement(
            diag, "mxGraphModel",
            dx="1800", dy="1100", grid="1", gridSize="10", guides="1", tooltips="1",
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

        def parse_style(style_str: str) -> dict[str, str]:
            res = {}
            for part in style_str.split(";"):
                if "=" in part:
                    k, v = part.split("=", 1)
                    res[k.strip()] = v.strip()
            return res

        def resolve_port(box, ref_pt, st: dict[str, str], kx: str, ky: str):
            if kx in st and ky in st:
                px = box[0] + float(st[kx]) * (box[2] - box[0])
                py = box[1] + float(st[ky]) * (box[3] - box[1])
                side = "H" if st[kx] in ("0", "1") else "V"
                return (px, py), side
            cx, cy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
            dx, dy = ref_pt[0] - cx, ref_pt[1] - cy
            if abs(dx) >= abs(dy):
                return ((box[2], cy) if dx >= 0 else (box[0], cy)), "H"
            return ((cx, box[3]) if dy >= 0 else (cx, box[1])), "V"

        leaf_boxes = {}
        for cid, c in cells.items():
            if c.attrib.get("vertex") == "1" and cid not in children_map:
                if "text;" in c.attrib.get("style", ""):
                    continue
                leaf_boxes[cid] = abs_box(cid)

        node_hits = []
        all_segs = []
        edges = [c for c in cells_list if c.attrib.get("edge") == "1"]
        for c in edges:
            eid = c.attrib["id"]
            src, tgt = c.attrib["source"], c.attrib["target"]
            st = parse_style(c.attrib.get("style", ""))
            sb, tb = abs_box(src), abs_box(tgt)
            scx, scy = (sb[0] + sb[2]) / 2, (sb[1] + sb[3]) / 2
            tcx, tcy = (tb[0] + tb[2]) / 2, (tb[1] + tb[3]) / 2
            g = c.find("mxGeometry")
            arr = g.find("Array") if g is not None else None
            pox, poy = parent_offset(c.attrib.get("parent", "1"))
            wps = [(float(pt.attrib["x"]) + pox, float(pt.attrib["y"]) + poy) for pt in arr.findall("mxPoint")] if arr is not None else []
            if wps:
                p0, s0 = resolve_port(sb, wps[0], st, "exitX", "exitY")
                pn, sn = resolve_port(tb, wps[-1], st, "entryX", "entryY")
                pts = [p0]
                if abs(p0[0] - wps[0][0]) > 1 and abs(p0[1] - wps[0][1]) > 1:
                    pts.append((wps[0][0], p0[1]) if s0 == "H" else (p0[0], wps[0][1]))
                pts.extend(wps)
                if abs(wps[-1][0] - pn[0]) > 1 and abs(wps[-1][1] - pn[1]) > 1:
                    pts.append((wps[-1][0], pn[1]) if sn == "H" else (pn[0], wps[-1][1]))
                pts.append(pn)
            else:
                p0, _ = resolve_port(sb, (tcx, tcy), st, "exitX", "exitY")
                pn, _ = resolve_port(tb, (scx, scy), st, "entryX", "entryY")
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
                all_segs.append((eid, (x1, y1), (x2, y2)))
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

        collinear_overlaps = []
        for i in range(len(all_segs)):
            e1, (x1, y1), (x2, y2) = all_segs[i]
            h1, v1 = abs(y1 - y2) < 1.0, abs(x1 - x2) < 1.0
            for j in range(i + 1, len(all_segs)):
                e2, (x3, y3), (x4, y4) = all_segs[j]
                if e1 == e2:
                    continue
                h2, v2 = abs(y3 - y4) < 1.0, abs(x3 - x4) < 1.0
                if h1 and h2 and abs(y1 - y3) < 5.0:
                    lo, hi = max(min(x1, x2), min(x3, x4)), min(max(x1, x2), max(x3, x4))
                    if hi - lo > 4.0:
                        collinear_overlaps.append((e1, e2, f"H y={y1:.0f}/{y3:.0f} x=[{lo:.0f},{hi:.0f}]"))
                if v1 and v2 and abs(x1 - x3) < 5.0:
                    lo, hi = max(min(y1, y2), min(y3, y4)), min(max(y1, y2), max(y3, y4))
                    if hi - lo > 4.0:
                        collinear_overlaps.append((e1, e2, f"V x={x1:.0f}/{x3:.0f} y=[{lo:.0f},{hi:.0f}]"))

        print(f"Saved: {out_path} ({len(cells_list)} cells, {len(edges)} edges)")
        print(f"Audit -> Missing diamond branches: {len(missing_dia)} {missing_dia}")
        print(f"Geometry -> Node crossings: {len(node_hits)} | Collinear overlaps: {len(collinear_overlaps)}")
        for h in node_hits[:20]:
            print("  [NODE HIT]", h)
        for o in collinear_overlaps[:20]:
            print("  [OVERLAP]", o)
        return len(missing_dia), len(node_hits), len(collinear_overlaps)


# Monochrome Styles (identical to docs/diagrams/build_lifecycle_drawio.py)
S_ZONE = "swimlane;whiteSpace=wrap;html=1;startSize=40;fillColor=#374151;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=14;fontColor=#FFFFFF;rounded=1;arcSize=2;"
S_ZONE_PC = "swimlane;whiteSpace=wrap;html=1;startSize=40;fillColor=#1F2937;strokeColor=#111827;strokeWidth=2.2;fontStyle=1;fontSize=14;fontColor=#FFFFFF;rounded=1;arcSize=3;"
S_SUB = "swimlane;whiteSpace=wrap;html=1;startSize=28;fillColor=#F3F4F6;strokeColor=#374151;strokeWidth=1.5;fontStyle=1;fontSize=12;fontColor=#111827;rounded=1;arcSize=4;"
S_SUB_DASH = "swimlane;whiteSpace=wrap;html=1;startSize=28;fillColor=#FAFAFA;strokeColor=#6B7280;strokeWidth=1.5;dashed=1;fontStyle=1;fontSize=12;fontColor=#374151;rounded=1;arcSize=4;"
S_DB_CYL = "shape=cylinder3;whiteSpace=wrap;html=1;boundedLbl=1;backgroundOutline=1;size=42;fillColor=#F3F4F6;strokeColor=#111827;strokeWidth=2.2;fontStyle=1;fontSize=13;fontColor=#111827;verticalAlign=top;"
S_ERD = "swimlane;whiteSpace=wrap;html=1;startSize=24;fillColor=#E5E7EB;strokeColor=#111827;strokeWidth=1.4;fontStyle=1;fontSize=10.5;fontColor=#111827;rounded=0;"
S_ERD_BODY = "text;html=1;strokeColor=none;fillColor=#FFFFFF;align=left;verticalAlign=top;spacingLeft=6;spacingTop=4;fontSize=10;fontColor=#111827;"
S_BOX = "rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#1F2937;strokeWidth=1.4;fontSize=10.5;fontColor=#111827;"
S_BOX_B = "rounded=0;whiteSpace=wrap;html=1;fillColor=#F9FAFB;strokeColor=#111827;strokeWidth=1.6;fontStyle=1;fontSize=10.5;fontColor=#111827;"
S_BOX_S = "rounded=0;whiteSpace=wrap;html=1;fillColor=#FAFAFA;strokeColor=#6B7280;strokeWidth=1.2;dashed=1;fontSize=10;fontColor=#374151;"
S_BTN = "rounded=1;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#111827;strokeWidth=1.6;fontStyle=1;fontSize=11;fontColor=#111827;"
S_BTN_START = "rounded=1;whiteSpace=wrap;html=1;fillColor=#111827;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=11;fontColor=#FFFFFF;"
S_DIA = "rhombus;whiteSpace=wrap;html=1;fillColor=#F9FAFB;strokeColor=#111827;strokeWidth=1.5;fontStyle=1;fontSize=10.5;fontColor=#111827;"


def build(out_path: Path):
    # Layout:
    # Z1 (Frontend):    x=40..640    (w=600)
    # Corridor 1:       x=640..840   (200px)
    # Z2 (REST/Auth):   x=840..1600  (w=760)
    # Corridor 2:       x=1600..1780 (180px)
    # Z3 (WS + DB):     x=1780..2520 (w=740)
    # Corridor 3:       x=2520..2660 (140px)
    # Z4 (Robots/Test): x=2660..2980 (w=320)
    d = MonochromeDrawio(width=3020, height=1920)

    d.v("title", "A.M.R 시스템 모니터 (PC 3) 기능 상세 아키텍처 — 코드리뷰용 초안 (파일 · API · WS · 락 · DB 매핑)", 40, 16, 2800, 34,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=22;fontStyle=1;fontColor=#111827;")
    d.v("legend", "범례:  실선 = 현재 구현 완료 (1단계 · 더미 통합 검증 완료)   |   점선 = 예외/거절 분기 또는 2단계/실장비 연동 예정   |   ◇ = 검증 분기(전 분기 마감)   |   PC 3는 ROS 2 미연결", 40, 54, 2800, 24,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=12;fontColor=#374151;")

    # ==========================================================================
    # ZONE 1 (x=40, w=600): 관제 웹 프론트엔드 (web/frontend/src/)
    # ==========================================================================
    d.v("z_fe", "1. 관제 웹 프론트엔드 (web/frontend/src · React + TypeScript + Vite)", 40, 96, 600, 1784, S_ZONE)

    # Sub 1-1: main.tsx
    d.v("fe_main", "진입점 & 세션·상태 오케스트레이션 (main.tsx)", 20, 56, 560, 410, S_SUB, parent="z_fe")
    d.v("fe_login", "LoginForm 컴포넌트<br><small>FormData로 제출 후 form.reset()<br>(비밀번호 상태/스토리지 미보관)</small>", 20, 44, 245, 76, S_BTN_START, parent="fe_main")
    d.v("fe_app", "App() 세션 · 직렬 요청 제어<br><small>pending Ref로 중복 클릭 방지(run)<br>401 수신 시 clearSession() 즉시 초기화</small>", 295, 44, 245, 76, S_BOX_B, parent="fe_main")
    d.v("fe_ver", "알림 배치 갱신 (updateVersion)<br><small>조작 중 WS 알림 유실 방지<br>종료 후 reloadDetail() 1회 병합 조회</small>", 20, 152, 245, 76, S_BOX, parent="fe_main")
    d.v("fe_load", "동시 조회 (loadDetail · Promise.all)<br><small>/api/events/{id} + /api/downtime 동시 갱신<br>실패 시 refreshError + 재시도 버튼</small>", 295, 152, 245, 76, S_BOX, parent="fe_main")
    d.v("fe_act", "sendAction() / startPatrol()<br><small>event_id + operator_id 전송<br>응답 message 표시 후 사건 상세 재조회</small>", 20, 260, 520, 62, S_BTN, parent="fe_main")
    d.v("fe_api", "services/api.ts — api&lt;Result&gt;() &amp; ApiError<br><small>동일 출처 쿠키 자동 포함 Fetch · HTTP 상태코드 유지(401/403/409 구분)</small>", 20, 342, 520, 52, S_BOX_B, parent="fe_main")

    d.e("efe_1", "fe_login", "fe_app", "onLogin", parent="fe_main")
    d.e("efe_2", "fe_app", "fe_load", "세션확인", parent="fe_main")
    d.e("efe_3", "fe_ver", "fe_load", "알림트리거", parent="fe_main")
    d.e("efe_4", "fe_act", "fe_api", "POST", parent="fe_main")

    # Sub 1-2: Dashboard.tsx
    d.v("fe_dash", "관제 대시보드 UI & 실시간 구독 (components/Dashboard.tsx)", 20, 496, 560, 760, S_SUB, parent="z_fe")
    d.v("fe_ws", "WS 구독 훅 (useEffect → /ws/dashboard)<br><small>• robot_state_update → R1/R2 상태 갱신 (connected=false 시 삭제)<br>• fsm_transition / alert_snapshot → onEventUpdate() 호출<br>• 단절 시 socketClosed=true → [상태 구독 다시 연결] + REST 보충</small>", 20, 44, 520, 106, S_BOX_B, parent="fe_dash")
    d.v("fe_rob", "로봇 상태 바 &amp; 순찰 제어 패널<br><small>R1(도메인3) · R2(도메인4) 실시간 상태 배지<br>[순찰 시작] 버튼 (busy / refreshError / safe_hold 시 비활성)</small>", 20, 178, 520, 82, S_BOX, parent="fe_dash")
    d.v("fe_case", "CasePanels — 사건 선택 · 증빙 · 수동 조작 버튼<br><small>• 순차 활성: PENDING(대피확인) → CONFIRMED(인계기록) → HANDED_OVER(종료승인)<br>• SAFE_HOLD 활성 시 일반 조작 차단 + [관제 정지 해제] 버튼 노출<br>• [증빙 스냅샷] 토글로 /api/snapshots/{id} 이미지 표시</small>", 20, 288, 520, 118, S_BOX_B, parent="fe_dash")
    d.v("fe_tl", "Timeline — 시간순 사건 이력 &amp; 증빙 링크<br><small>Asia/Seoul 시각 포맷 · robot_id / operator_id / note · 증빙 보기 링크</small>", 20, 434, 520, 76, S_BOX, parent="fe_dash")
    d.v("fe_map", "공통 지도 좌표 패널<br><small>현재: 사건 (map_x, map_y, map_yaw) 표시<br>[예정] map.pgm + R1/R2 마커 오버레이</small>", 20, 538, 248, 86, S_BOX_S, parent="fe_dash")
    d.v("fe_vid", "VideoPanel (R1/R2 선택)<br><small>현재: R1/R2 탭 전환 + 미연결 안내<br>[예정] GET /stream/{robot_id} 10fps</small>", 292, 538, 248, 86, S_BOX_S, parent="fe_dash")
    d.v("fe_dn", "감시 공백 패널 (downtime-panel)<br><small>robot_id · reason(SAFE_HOLD 등) · start_time · end_time(또는 '진행 중')</small>", 20, 652, 520, 78, S_BOX, parent="fe_dash")

    d.e("efd_1", "fe_ws", "fe_rob", "상태 반영", parent="fe_dash")
    d.e("efd_2", "fe_case", "fe_tl", "증빙 선택 공유", bidir=True, parent="fe_dash")

    # Sub 1-3: types/operator.ts
    d.v("fe_typ", "계약 타입 정의 (types/operator.ts)", 20, 1286, 560, 130, S_SUB, parent="z_fe")
    d.v("fe_typ_b", "Operator · OperatorAction('evacuation-confirm'|'handover'|'close'|'safe-hold'|'recover')<br>EventSummary · EventHistory · EventDetail(safe_hold_active, snapshots) · Downtime", 20, 42, 520, 68, S_BOX, parent="fe_typ")

    # Sub 1-4: Frontend Build/Serving Info
    d.v("fe_bld", "동일 출처 빌드 서빙 (vite.config.ts → dist/)", 20, 1446, 560, 110, S_SUB_DASH, parent="z_fe")
    d.v("fe_bld_b", "npm run build → web/frontend/dist/index.html + /assets<br>PC 3 FastAPI(main.py)가 같은 출처로 정적 서빙 (CORS 불필요 · 쿠키 보안 강화)", 20, 40, 520, 54, S_BOX_S, parent="fe_bld")

    d.e("efe_m2d", "fe_main", "fe_dash", "props / 콜백 / onEventUpdate", bidir=True, parent="z_fe")

    # ==========================================================================
    # ZONE 2 (x=840, w=760): FastAPI 보안 미들웨어 · 인증 · REST API
    # ==========================================================================
    d.v("z_api", "2. FastAPI 진입 · 보안 미들웨어 · 인증 · 관제 REST API (main.py · core/ · api/routes.py)", 840, 96, 760, 1784, S_ZONE)

    # Sub 2-1: main.py + settings.py
    d.v("be_main", "진입점 & 보안 미들웨어 (main.py · core/settings.py)", 20, 56, 720, 166, S_SUB, parent="z_api")
    d.v("be_mw", "prevent_api_cache() 미들웨어<br><small>• 교차 출처 POST(Origin 불일치) → 403 CSRF 차단<br>• /api/* 응답에 Cache-Control: no-store 강제<br>• docs/redoc/openapi 비활성화</small>", 20, 42, 340, 104, S_BOX_B, parent="be_main")
    d.v("be_cfg", "lifespan() &amp; settings.py<br><small>• 기동 시 init_database() 자동 실행<br>• 환경변수: AMR_DB, AMR_DEMO, AMR_ROBOT_TEST<br>• 쿠키: amr_session (8시간) · 비밀번호 12~256자(데모 PIN 4자리)</small>", 380, 42, 320, 104, S_BOX, parent="be_main")

    # Sub 2-2: auth.py + login/logout/session
    d.v("be_auth", "운영자 인증 & 세션 검증 (core/auth.py · core/reset_password.py · routes.py)", 20, 248, 720, 260, S_SUB, parent="z_api")
    d.v("au_in", "POST /api/auth/login<br><small>scrypt(n=16384,r=8,p=1)<br>hmac.compare_digest 상수시간 비교</small>", 20, 44, 210, 74, S_BOX_B, parent="be_auth")
    d.v("au_d_pw", "계정·PW<br>일치?", 260, 46, 98, 70, S_DIA, parent="be_auth")
    d.v("au_tok", "세션 발급 (HttpOnly · SameSite=Strict)<br><small>토큰 = 만료시각.urlsafe(32)<br>DB엔 sha256 해시만 저장</small>", 390, 44, 310, 74, S_BOX_B, parent="be_auth")
    d.v("au_401", "HTTP 401 반환<br><small>인증 실패 / 만료</small>", 240, 162, 138, 66, S_BOX_S, parent="be_auth")
    d.v("au_dep", "Depends(operator) 검증<br><small>쿠키 만료시각 + DB session_token 해시 대조<br>POST /logout 시 DB 토큰 NULL 무효화</small>", 410, 162, 290, 66, S_BOX, parent="be_auth")
    d.v("au_rst", "reset_password.py (CLI)<br><small>비밀번호 재설정 + 기존 세션 폐기</small>", 20, 162, 190, 66, S_BOX_S, parent="be_auth")

    d.e("eau_1", "au_in", "au_d_pw", "", parent="be_auth")
    d.e("eau_y", "au_d_pw", "au_tok", "예", parent="be_auth")
    d.e("eau_n", "au_d_pw", "au_401", "아니오", dashed=True, parent="be_auth")
    d.e("eau_t", "au_tok", "au_dep", "매 API 호출", parent="be_auth")

    # Sub 2-3: Operator Actions & Locks (routes.py)
    d.v("be_op", "Human-in-the-Loop 수동 승인 · 순찰 · 정지/복구 제어 (api/routes.py)", 20, 534, 720, 760, S_SUB, parent="z_api")

    d.v("op_pat", "POST /api/operator/start-patrol<br><small>movement_lock 획득 → 전역 정지 없음 &amp;<br>R1·R2 모두 IDLE + localization_ok + sensor_ok 확인</small>", 20, 44, 340, 80, S_BTN_START, parent="be_op")
    d.v("op_d_pat", "조건 모두<br>충족?", 394, 48, 108, 72, S_DIA, parent="be_op")
    d.v("op_pat_ok", "WS start_patrol 전송<br><small>target_robot='ALL'</small>", 538, 52, 162, 64, S_BOX_B, parent="be_op")

    d.v("op_seq", "POST /api/operator/{action}<br><small>1) user.operator_id == body.operator_id (403)<br>2) record_action() — BEGIN IMMEDIATE 트랜잭션<br>3) PENDING → CONFIRMED → HANDED_OVER → CLOSE</small>", 20, 174, 340, 102, S_BOX_B, parent="be_op")
    d.v("op_d_seq", "순서·권한<br>·정지 OK?", 394, 189, 108, 72, S_DIA, parent="be_op")
    d.v("op_seq_ok", "DB 갱신 + 이력 기록<br><small>close → return_dock<br>safe-hold → movement_paused</small>", 538, 188, 162, 74, S_BOX_B, parent="be_op")

    d.v("op_rej", "HTTP 403 / 409 거절 (원인 메시지 반환)<br><small>미연결 · 순서 위반 · 타 사건 SAFE_HOLD 잠금 · 복구 미확인</small>", 380, 320, 320, 58, S_BOX_S, parent="be_op")

    # Recovery state machine box
    d.v("op_rec", "recover_dummy() — 중첩 정지 보호 &amp; 부분 복구 재시도 (recovery_lock + movement_lock)", 20, 412, 680, 324, S_SUB, parent="be_op")
    d.v("rc_d1", "다른 사건<br>정지 남음?", 24, 48, 114, 72, S_DIA, parent="op_rec")
    d.v("rc_keep", "해당 사건 정지만 해제<br><small>전역 복구 명령 미전송<br>(타 사건 정지 유지)</small>", 178, 52, 176, 64, S_BOX, parent="op_rec")
    d.v("rc_tx", "마지막 정지 → 미완료 로봇만<br>WS recover_safe_hold 전송<br><small>recovery_sent 집합에 진행 추적</small>", 24, 162, 224, 74, S_BOX_B, parent="op_rec")
    d.v("rc_d2", "1초 내 R1·R2<br>PRECHECK?", 286, 162, 120, 74, S_DIA, parent="op_rec")
    d.v("rc_ok", "전역 복구 확정<br><small>downtime_logs.end_time 마감<br>movement_paused 해제</small>", 448, 162, 212, 74, S_BOX_B, parent="op_rec")
    d.v("rc_fail", "HTTP 409 (재시도 가능)<br><small>이미 PRECHECK된 로봇은 스킵하고 실패 로봇만 재전송</small>", 286, 260, 374, 48, S_BOX_S, parent="op_rec")

    d.e("eop_p1", "op_pat", "op_d_pat", "", parent="be_op")
    d.e("eop_py", "op_d_pat", "op_pat_ok", "예", parent="be_op")
    d.e("eop_pn", "op_d_pat", "op_rej", "아니오", dashed=True, parent="be_op", waypoints=[(448, 148), (522, 148), (522, 300), (522, 320)], extra="entryX=0.44;entryY=0;")
    d.e("eop_s1", "op_seq", "op_d_seq", "", parent="be_op")
    d.e("eop_sy", "op_d_seq", "op_seq_ok", "예", parent="be_op")
    d.e("eop_sn", "op_d_seq", "op_rej", "아니오", dashed=True, parent="be_op", extra="entryX=0.21;entryY=0;")

    d.e("erc_1", "rc_d1", "rc_keep", "예(≥2건)", parent="op_rec")
    d.e("erc_2", "rc_d1", "rc_tx", "아니오(1건)", parent="op_rec")
    d.e("erc_3", "rc_tx", "rc_d2", "", parent="op_rec")
    d.e("erc_4", "rc_d2", "rc_ok", "예", parent="op_rec")
    d.e("erc_5", "rc_d2", "rc_fail", "아니오", dashed=True, parent="op_rec")

    # Sub 2-4: Read & Snapshot APIs
    d.v("be_rd", "조회 & 증빙 스냅샷 API (api/routes.py)", 20, 1320, 720, 424, S_SUB, parent="z_api")
    d.v("rd_list", "GET /api/events · GET /api/events/{event_id}<br><small>events_with_evidence VIEW + event_history + snapshots + safe_hold_active</small>", 20, 44, 680, 62, S_BOX, parent="be_rd")
    d.v("rd_dn", "GET /api/downtime · GET /api/snapshots/{id}<br><small>감시 공백 역순 조회 · 증빙 JPEG 바이너리(image/jpeg) 반환</small>", 20, 126, 680, 62, S_BOX, parent="be_rd")
    d.v("rd_up", "POST /api/events/snapshot (multipart)<br><small>allow_dummy() 토큰 → SnapshotMetadata 검증<br>2 MiB 제한 + JPEG 매직바이트(FFD8..FFD9)</small>", 20, 218, 300, 86, S_BOX_B, parent="be_rd")
    d.v("rd_d_up", "토큰·유형<br>·JPEG OK?", 352, 224, 108, 74, S_DIA, parent="be_rd")
    d.v("rd_up_ok", "save_snapshot() 저장 후<br>WS alert_snapshot 푸시", 494, 226, 206, 70, S_BOX_B, parent="be_rd")
    d.v("rd_up_no", "403 / 409 / 413 / 415 / 422 거절", 352, 340, 348, 48, S_BOX_S, parent="be_rd")

    d.e("erd_1", "rd_up", "rd_d_up", "", parent="be_rd")
    d.e("erd_y", "rd_d_up", "rd_up_ok", "예", parent="be_rd")
    d.e("erd_n", "rd_d_up", "rd_up_no", "아니오", dashed=True, parent="be_rd")

    # ==========================================================================
    # ZONE 3 (x=1780, w=740): WS 오케스트레이터 & 원통형 SQLite DB
    # ==========================================================================
    d.v("z_core", "3. 실시간 WS 오케스트레이터 (ws/robot_test.py) & 원통형 SQLite DB (db/)", 1780, 96, 740, 1784, S_ZONE)

    # Sub 3-1: WS Orchestrator
    d.v("ws_box", "WebSocket 허브 · 계약 검증 · 우선순위 선중계 (app/ws/robot_test.py)", 20, 56, 700, 690, S_SUB, parent="z_core")
    d.v("ws_in", "WS /ws/robot/{robot_id}<br><small>allow_dummy(루프백+토큰) + 중복 접속 차단<br>Pydantic MESSAGE(Discriminated Union 5종)</small>", 20, 44, 290, 82, S_BOX_B, parent="ws_box")
    d.v("ws_d_v", "토큰·ID·<br>스키마 OK?", 346, 48, 114, 74, S_DIA, parent="ws_box")
    d.v("ws_1008", "WS close(1008) 거절<br><small>연결 종료 시 connected=False 푸시</small>", 496, 52, 184, 66, S_BOX_S, parent="ws_box")

    d.v("ws_h_tel", "Telemetry 수신<br><small>telemetry[id] 갱신 →<br>/ws/dashboard 즉시 푸시</small>", 20, 174, 200, 80, S_BOX, parent="ws_box")
    d.v("ws_h_inc", "Incident 수신 (movement_lock)<br><small>R1·R2 map_version 일치 확인<br>event_id 발급·DB 저장<br>정지 아니면 R1(+0.5)/R2(-2.0) 배치</small>", 240, 174, 224, 102, S_BOX_B, parent="ws_box")
    d.v("ws_h_ev", "★ EvadeSignal (R2→R1 선중계)<br><small>open_incidents &amp; !movement_paused<br>DB 저장 전 evade_command 즉시 송신<br>(목표 ≤0.5s · 실측 수 ms)</small>", 482, 174, 198, 102, S_BTN_START, parent="ws_box")

    d.v("ws_h_pc", "PersonCount · MissionAck 검증<br><small>R1 전용 · is_unknown ↔ (person_count is None)<br>경로 위험/불명 시 대피 유도 모순 차단 → DB 저장</small>", 20, 316, 444, 76, S_BOX, parent="ws_box")
    d.v("ws_h_st", "store_report() → SQLite<br><small>events / event_history 트랜잭션 기록</small>", 482, 316, 198, 76, S_BOX_B, parent="ws_box")

    # Dashboard push sub-box
    d.v("ws_dash", "WS /ws/dashboard &amp; push() 브로드캐스트 (dashboard_push_lock)", 20, 424, 660, 240, S_SUB, parent="ws_box")
    d.v("wd_d_op", "매 푸시마다<br>세션 유효?", 28, 48, 118, 74, S_DIA, parent="ws_dash")
    d.v("wd_send", "JSON 푸시 전송<br><small>• robot_state_update<br>• fsm_transition<br>• alert_snapshot</small>", 196, 44, 210, 82, S_BOX_B, parent="ws_dash")
    d.v("wd_kick", "세션 폐기/만료 감지<br><small>구독 제거 + WS close(1008)</small>", 442, 52, 196, 66, S_BOX_S, parent="ws_dash")
    d.v("wd_note", "핵심 보안 포인트: 로그아웃 또는 재로그인으로 DB session_token이 바뀌면<br>이미 열려 있던 구(舊) WebSocket 탭도 다음 푸시 시점에 즉시 차단(1008)", 28, 154, 610, 58, S_BOX, parent="ws_dash")

    d.e("ews_1", "ws_in", "ws_d_v", "", parent="ws_box")
    d.e("ews_no", "ws_d_v", "ws_1008", "아니오", dashed=True, parent="ws_box")
    d.e("ews_y1", "ws_d_v", "ws_h_inc", "예(handle_report)", parent="ws_box", waypoints=[(403, 146), (352, 146)])
    d.e("ews_y2", "ws_h_inc", "ws_h_tel", "Telemetry", parent="ws_box", extra="exitX=0;exitY=0.35;entryX=1;entryY=0.45;")
    d.e("ews_y3", "ws_h_inc", "ws_h_ev", "Evade", parent="ws_box")
    d.e("ews_p", "ws_h_pc", "ws_h_st", "검증통과", parent="ws_box")
    d.e("ews_e2s", "ws_h_ev", "ws_h_st", "선중계 후 저장", parent="ws_box")

    d.e("ewd_1", "wd_d_op", "wd_send", "예", parent="ws_dash")
    d.e("ewd_2", "wd_d_op", "wd_kick", "아니오(401)", dashed=True, parent="ws_dash", waypoints=[(87, 138), (540, 138)])

    # Sub 3-2: Cylindrical SQLite DB
    d.v("g_db", "SQLite 중앙 DB (db/schema.sql · db/database.py · STRICT · WAL · FK ON)", 20, 774, 700, 980, S_DB_CYL, parent="z_core")

    def erd_box(tid: str, title: str, body: str, x: int, y: int, w: int, h: int):
        d.v(tid, title, x, y, w, h, S_ERD, parent="g_db")
        d.v(f"{tid}_b", body, 2, 25, w - 4, h - 27, S_ERD_BODY, parent=tid)

    erd_box("db_op", "operators (담당자 인증)",
            "PK operator_id · username(UQ)<br>password_hash(salt:scrypt)<br>role(OPERATOR/ADMIN)<br>last_login_at · session_token(sha256)",
            20, 86, 316, 126)
    erd_box("db_ev", "events (사건 최신 상태)",
            "PK event_id · segment_id · map_version<br>robot_id · event_type(ACCIDENT|NEAR_MISS)<br>map_x/y/yaw (전부 NULL 또는 전부 존재)<br>person_count(0~5, NULL=UNKNOWN)<br>evacuation_status · FK operator_id · resolution",
            364, 86, 316, 146)

    erd_box("db_hist", "event_history (전 주기 타임라인)",
            "PK history_id · FK event_id<br>entry_type(9종) · timestamp · received_at<br>robot_id · operator_id(ACTION 필수)<br>payload_json(JSON 객체 검증)<br>UNIQUE(event_id, history_id)",
            20, 276, 316, 146)
    erd_box("db_snap", "event_snapshots (증빙 JPEG BLOB)",
            "PK snapshot_id · history_id(UQ)<br>복합 FK (event_id, history_id)<br>robot_id · map_x/y/yaw · confidence<br>evidence_ref(UQ) · jpeg(BLOB NN)",
            364, 276, 316, 146)

    erd_box("db_dn", "downtime_logs (감시 공백)",
            "PK log_id · robot_id · FK event_id<br>reason(CHARGING/COMM_LOSS/<br>  SENSOR_FAULT/SAFE_HOLD)<br>start_time · end_time(>=start)<br>부분 UQ(robot_id, reason) WHERE end IS NULL",
            20, 476, 316, 146)
    erd_box("db_view", "events_with_evidence (VIEW)",
            "events 전체 컬럼 +<br>최신 event_snapshots.evidence_ref 서브쿼리<br>→ GET /api/events 목록 조회에 사용<br>→ 상세는 event_snapshots 전체 반환",
            364, 476, 316, 146)

    erd_box("db_mig", "database.py 운영 안전장치",
            "• connect(): 매 연결마다 PRAGMA foreign_keys=ON + 자동 커밋/롤백<br>"
            "• active_holds(): ROW_NUMBER() 윈도우 함수로 사건별 최신 정지/복구 판별<br>"
            "• migrate_event_operator_fk(): 기존 events 데이터 무손실 보존하며 FK 추가 + foreign_key_check 검증<br>"
            "• seed_demo(): 데모 모드 초기 모의 사건·경고·증빙 자동 생성",
            20, 670, 660, 134)

    erd_box("db_idx", "조회 인덱스 (schema.sql)",
            "events_recent(timestamp DESC) · history_timeline(event_id, timestamp, history_id)<br>"
            "snapshots_event(event_id, snapshot_id) · downtime_recent(start_time DESC) · downtime_open_reason(부분 UQ)",
            20, 834, 660, 96)

    d.e("edb_1", "db_op", "db_ev", "FK", parent="g_db")
    d.e("edb_2", "db_ev", "db_hist", "1:N", parent="g_db", waypoints=[(522, 254), (178, 254)])
    d.e("edb_3", "db_hist", "db_snap", "복합FK", parent="g_db")
    d.e("edb_4", "db_ev", "db_view", "VIEW", parent="g_db", waypoints=[(690, 159), (690, 549)], extra="exitX=1;exitY=0.5;entryX=1;entryY=0.5;")

    # ==========================================================================
    # ZONE 4 (x=2660, w=320): 외부 경계 (로봇 브릿지 · 테스트 · 2단계 예정)
    # ==========================================================================
    d.v("z_ext", "4. 외부 연동 경계 & 자동화 검증", 2660, 96, 320, 1784, S_ZONE_PC)

    d.v("ext_r1", "PC 1 (R1 전방 감독 · 도메인 3)<br><small>ROS 2 ↔ WS 브릿지<br>송신: telemetry, incident,<br>  person_count, ack, snapshot<br>수신: start_patrol, dispatch,<br>  evade_command, return, hold</small>", 20, 72, 280, 156, S_BOX_B, parent="z_ext")
    d.v("ext_r2", "PC 2 (R2 후방 경계 · 도메인 4)<br><small>ROS 2 ↔ WS 브릿지<br>송신: telemetry, evade_signal,<br>  mission_ack, snapshot<br>수신: start_patrol, dispatch,<br>  return_dock, safe_hold</small>", 20, 260, 280, 148, S_BOX_B, parent="z_ext")

    d.v("ext_iso", "★ 아키텍처 격리 원칙<br><small>PC 3는 ROS 2 미설치·미연결<br>오직 WS / REST / MJPEG만 사용<br>(도메인 간섭·DDS 장애 차단)</small>", 20, 444, 280, 108, S_BOX, parent="z_ext")

    d.v("ext_tst", "자동화 테스트 스위트 (web/backend/tests/)", 20, 592, 280, 430, S_SUB, parent="z_ext")
    d.v("ext_t1", "dummy_robot.py<br><small>계약서 §3.1·3.3 기반<br>5종 보고 + JPEG multipart 픽스처</small>", 14, 42, 252, 74, S_BOX, parent="ext_tst")
    d.v("ext_t2", "test_dummy_robot.py (7개 테스트)<br><small>1) FixtureTest (유효/무효 2종)<br>2) test_full_exchange (전주기 왕복<br>   + R2→PC3→R1 지연 ≤0.5s 측정)<br>3) test_overlapping_holds_and_retry<br>   (중첩 정지 유지 + 부분 복구 재시도)<br>4) test_disconnect_and_revoked_dashboard<br>   (단절 알림 + 구 세션 WS 1008 차단)<br>5) test_reject_invalid_connections<br>6) RecoverySendTest (부분 송신 재시도)</small>", 14, 134, 252, 276, S_BOX_B, parent="ext_tst")

    d.v("ext_todo", "[점선] 1단계 잔여 / 2단계 확장", 20, 1062, 280, 680, S_SUB_DASH, parent="z_ext")
    d.v("ext_td1", "실장비 브릿지 연동 (app/ws/)<br><small>• ROBOT_TEST 해제 후 실장비 토큰/인증<br>• Heartbeat &gt;0.5s 감시 → COMM_LOSS<br>• 11개 고정 FSM 전이 오케스트레이터</small>", 14, 44, 252, 114, S_BOX_S, parent="ext_todo")
    d.v("ext_td2", "1단계 잔여 REST/UI<br><small>• POST /api/operator/manual-emergency<br>• GET /stream/{robot_id} MJPEG 프록시<br>• SLAM map.pgm + 마커 캔버스<br>• events.event_type 5종 확장 검토</small>", 14, 180, 252, 126, S_BOX_S, parent="ext_todo")
    d.v("ext_td3", "2단계 모의 119 (app/mock_119/)<br><small>• POST /mock-119/dispatch (선호출)<br>• PATCH 인원 보강 (중복 0건)<br>• mock_119_logs 테이블 · 실송신 0건</small>", 14, 328, 252, 114, S_BOX_S, parent="ext_todo")
    d.v("ext_td4", "2단계 고도화<br><small>• road_defects 테이블 &amp; 지도 승인<br>• 운영 KPI 대시보드 (가용성 ≥95%)</small>", 14, 464, 252, 96, S_BOX_S, parent="ext_todo")

    # ==========================================================================
    # CROSS-ZONE EDGES (Corridors 1, 2, 3 — strictly separated x lanes!)
    # ==========================================================================
    # Corridor 1 (x=640..840): Frontend <-> FastAPI REST & WS Dashboard
    d.e("c1_auth", "fe_api", "au_in", "[REST] POST /api/auth/login|logout<br>GET /api/auth/session", bidir=True,
        waypoints=[(740, 520), (740, 425)], extra="exitX=1;exitY=0.5;entryX=0;entryY=0.5;")
    d.e("c1_op", "fe_case", "op_seq", "[REST] POST /api/operator/*<br>({event_id, operator_id})", bidir=True,
        waypoints=[(710, 938), (710, 855)], extra="exitX=1;exitY=0.5;entryX=0;entryY=0.5;")
    d.e("c1_rd", "fe_dn", "rd_list", "[REST] GET /api/events · /snapshots<br>GET /api/downtime", bidir=True,
        waypoints=[(740, 1283), (740, 1491)], extra="exitX=1;exitY=0.5;entryX=0;entryY=0.5;")
    d.e("c1_ws", "fe_ws", "ws_dash", "[WS] /ws/dashboard<br>(상태·전이·스냅샷 푸시)", bidir=True,
        waypoints=[(680, 689), (680, 1898), (1700, 1898), (1700, 684)], extra="exitX=1;exitY=0.5;entryX=0;entryY=0.45;")

    # Corridor 2 (x=1600..1780): FastAPI REST <-> WS Orchestrator & SQLite DB
    d.e("c2_cmd", "op_pat_ok", "ws_in", "WS 명령 송신<br>(start/return/hold/recover)",
        waypoints=[(1690, 714), (1690, 237)], extra="exitX=1;exitY=0.5;entryX=0;entryY=0.5;")
    d.e("c2_snap", "rd_up_ok", "ws_dash", "push(alert_snapshot)",
        waypoints=[(1650, 1677), (1650, 749)], extra="exitX=1;exitY=0.5;entryX=0;entryY=0.72;")
    d.e("c2_db_w", "op_seq_ok", "g_db", "SQLite 읽기/쓰기<br>(BEGIN IMMEDIATE)", bidir=True,
        waypoints=[(1730, 855), (1730, 1200)], extra="exitX=1;exitY=0.5;entryX=0;entryY=0.33;")
    d.e("c2_db_r", "rd_dn", "g_db", "SELECT VIEW / BLOB / 공백", bidir=True,
        waypoints=[(1755, 1573), (1755, 1573)], extra="exitX=1;exitY=0.5;entryX=0;entryY=0.72;")

    # Corridor 3 (x=2520..2660): WS Orchestrator <-> R1/R2 & Automated Tests
    d.e("c3_r1", "ws_box", "ext_r1", "[WS] /ws/robot/R1<br>(JSON 계약)", bidir=True,
        waypoints=[(2590, 246), (2590, 246)], extra="exitX=1;exitY=0.14;entryX=0;entryY=0.5;")
    d.e("c3_r2", "ws_h_ev", "ext_r2", "[WS] /ws/robot/R2<br>(evade_signal)", bidir=True,
        waypoints=[(2565, 377), (2565, 430)], extra="exitX=1;exitY=0.5;entryX=0;entryY=0.5;")
    d.e("c3_tst", "ext_t2", "ws_box", "더미 통합 검증 (7종)", dashed=True, bidir=True,
        waypoints=[(2615, 960), (2615, 500)], extra="exitX=0;exitY=0.5;entryX=1;entryY=0.5;")

    return d.save_and_verify(out_path)


if __name__ == "__main__":
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("system_monitor_architecture_draft.drawio")
    build(out)
