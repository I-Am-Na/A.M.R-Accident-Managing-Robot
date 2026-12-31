#!/usr/bin/env python3
"""
A.M.R 전체 시스템 아키텍처 draw.io 생성기 (V7 — 피드백 5종 전수 반영)
1) 시스템 모니터: 로그인/로그아웃/인증(Auth Guard) + operators 계정 테이블
2) 원통형 DB: 테이블별 상세 엔트리(PK/FK/주요 컬럼) + DB 데이터 입출력(IN/OUT) 연결
3) 인터페이스별 통신 방식(REST/WS/MJPEG/ROS2 Topic/ROS2 Action) + 데이터 구조/메시지 타입 명시
4) Nav2 9개 개별 노드 분리(lifecycle_manager, map_server, amcl, bt_navigator, planner_server,
   controller_server, behavior_server, velocity_smoother, collision_monitor) 및 송수신 토픽 명시
5) AMR 1·2를 TurtleBot4 실제 주요 노드 4개(핵심: turtlebot4_bringup, create3 + rplidar_node, oakd_camera)로 구성
- 누락 분기 0건 & 노드/글씨 관통 0건 자동 기하 검증 포함
- 출력: docs/diagrams/amr_lifecycle_architecture.drawio
"""

from pathlib import Path
import xml.etree.ElementTree as ET


class MonochromeDrawio:
    def __init__(self, width: int = 4420, height: int = 2920):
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
            modified="2026-12-30T08:10:00.000Z",
            agent="A.M.R-Lifecycle-Builder-V7",
            version="24.7.17",
            type="device",
        )
        diag = ET.SubElement(mxfile, "diagram", id="amr-lifecycle-v7", name="A.M.R 전체 아키텍처 (인증 · DB입출력 · 프로토콜 · Nav2개별노드 · TB4노드)")
        model = ET.SubElement(
            diag, "mxGraphModel",
            dx="2200", dy="1400", grid="1", gridSize="10", guides="1", tooltips="1",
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

        # Strict audit: diamond completeness + 0 node crossings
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


# Monochrome Styles
S_ZONE = "swimlane;whiteSpace=wrap;html=1;startSize=40;fillColor=#374151;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=14;fontColor=#FFFFFF;rounded=1;arcSize=2;"
S_ZONE_PC = "swimlane;whiteSpace=wrap;html=1;startSize=40;fillColor=#1F2937;strokeColor=#111827;strokeWidth=2.2;fontStyle=1;fontSize=14;fontColor=#FFFFFF;rounded=1;arcSize=3;"
S_SUB = "swimlane;whiteSpace=wrap;html=1;startSize=28;fillColor=#F3F4F6;strokeColor=#374151;strokeWidth=1.5;fontStyle=1;fontSize=12;fontColor=#111827;rounded=1;arcSize=4;"
S_SUB_DASH = "swimlane;whiteSpace=wrap;html=1;startSize=28;fillColor=#FAFAFA;strokeColor=#6B7280;strokeWidth=1.5;dashed=1;fontStyle=1;fontSize=12;fontColor=#374151;rounded=1;arcSize=4;"
S_NAV_BOX = "swimlane;whiteSpace=wrap;html=1;startSize=28;fillColor=#E5E7EB;strokeColor=#111827;strokeWidth=1.8;fontStyle=1;fontSize=12;fontColor=#111827;rounded=0;"
S_DB_CYL = "shape=cylinder3;whiteSpace=wrap;html=1;boundedLbl=1;backgroundOutline=1;size=42;fillColor=#F3F4F6;strokeColor=#111827;strokeWidth=2.2;fontStyle=1;fontSize=13;fontColor=#111827;verticalAlign=top;"
S_ERD = "swimlane;whiteSpace=wrap;html=1;startSize=24;fillColor=#E5E7EB;strokeColor=#111827;strokeWidth=1.4;fontStyle=1;fontSize=10.5;fontColor=#111827;rounded=0;"
S_ERD_DASH = "swimlane;whiteSpace=wrap;html=1;startSize=24;fillColor=#F3F4F6;strokeColor=#6B7280;strokeWidth=1.3;dashed=1;fontStyle=1;fontSize=10.5;fontColor=#374151;rounded=0;"
S_ERD_BODY = "text;html=1;strokeColor=none;fillColor=#FFFFFF;align=left;verticalAlign=top;spacingLeft=6;spacingTop=4;fontSize=10;fontColor=#111827;"
S_TB_CORE = "swimlane;whiteSpace=wrap;html=1;startSize=28;fillColor=#111827;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=11.5;fontColor=#FFFFFF;rounded=1;arcSize=4;"
S_TB_SNS = "swimlane;whiteSpace=wrap;html=1;startSize=26;fillColor=#E5E7EB;strokeColor=#374151;strokeWidth=1.5;fontStyle=1;fontSize=11;fontColor=#111827;rounded=1;arcSize=4;"
S_BOX = "rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#1F2937;strokeWidth=1.4;fontSize=10.5;fontColor=#111827;"
S_BOX_B = "rounded=0;whiteSpace=wrap;html=1;fillColor=#F9FAFB;strokeColor=#111827;strokeWidth=1.6;fontStyle=1;fontSize=10.5;fontColor=#111827;"
S_BOX_S = "rounded=0;whiteSpace=wrap;html=1;fillColor=#FAFAFA;strokeColor=#6B7280;strokeWidth=1.2;dashed=1;fontSize=10;fontColor=#374151;"
S_BTN = "rounded=1;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#111827;strokeWidth=1.6;fontStyle=1;fontSize=11;fontColor=#111827;"
S_BTN_START = "rounded=1;whiteSpace=wrap;html=1;fillColor=#111827;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=11;fontColor=#FFFFFF;"
S_DIA = "rhombus;whiteSpace=wrap;html=1;fillColor=#F9FAFB;strokeColor=#111827;strokeWidth=1.5;fontStyle=1;fontSize=10.5;fontColor=#111827;"
S_TERM = "ellipse;whiteSpace=wrap;html=1;fillColor=#E5E7EB;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=12;fontColor=#111827;"
S_UI_FRAME = "swimlane;whiteSpace=wrap;html=1;startSize=32;fillColor=#E5E7EB;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=12;fontColor=#111827;rounded=1;arcSize=3;"
S_UI_SEC = "swimlane;whiteSpace=wrap;html=1;startSize=24;fillColor=#F3F4F6;strokeColor=#6B7280;strokeWidth=1.2;fontStyle=1;fontSize=11;fontColor=#111827;rounded=0;"
S_UI_AREA = "rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#9CA3AF;strokeWidth=1.2;fontSize=11;fontColor=#111827;"


def build_nav2_stack(d: MonochromeDrawio, prefix: str, parent: str, x: int, y: int, title: str):
    """Builds the 9 individual Nav2 nodes with explicit inter-node topics/actions."""
    nid = f"nav_{prefix}"
    d.v(nid, title, x, y, 504, 480, S_NAV_BOX, parent=parent)

    # Row A: lifecycle_manager -> map_server -> amcl
    d.v(f"{prefix}_lm", "lifecycle_manager<br><small>Nav2 노드 기동·관리</small>", 14, 38, 144, 54, S_BOX, parent=nid)
    d.v(f"{prefix}_ms", "map_server<br><small>map.pgm · map.yaml</small>", 182, 38, 140, 54, S_BOX, parent=nid)
    d.v(f"{prefix}_am", "amcl (위치 추정)<br><small>TF · /amcl_pose</small>", 346, 38, 144, 54, S_BOX_B, parent=nid)

    # Row B: bt_navigator -> planner_server & behavior_server
    d.v(f"{prefix}_bt", "bt_navigator<br><small>Action Server:<br>/navigate_to_pose</small>", 14, 134, 144, 66, S_BOX_B, parent=nid)
    d.v(f"{prefix}_pl", "planner_server<br><small>Global Costmap<br>전역 경로 생성</small>", 184, 134, 138, 66, S_BOX, parent=nid)
    d.v(f"{prefix}_bh", "behavior_server<br><small>제한 복구(spin/wait)<br>금지구역 금지</small>", 348, 134, 142, 66, S_BOX, parent=nid)

    # Row C: controller_server
    d.v(f"{prefix}_ct", "controller_server<br><small>Local Costmap 경로 추종</small>", 184, 240, 144, 56, S_BOX, parent=nid)

    # Row D: velocity_smoother
    d.v(f"{prefix}_vs", "velocity_smoother<br><small>급가감속 완화</small>", 184, 326, 144, 52, S_BOX, parent=nid)

    # Row E: collision_monitor -> /cmd_vel
    d.v(f"{prefix}_cm", "collision_monitor (충돌 방지)<br><small>/scan + /cmd_vel_smoothed → 최종 /cmd_vel</small>", 184, 408, 306, 56, S_BOX_B, parent=nid)

    # Internal Nav2 Topic / Action Edges
    d.e(f"e_{prefix}_lm", f"{prefix}_lm", f"{prefix}_ms", "기동", parent=nid)
    d.e(f"e_{prefix}_mp", f"{prefix}_ms", f"{prefix}_am", "/map", parent=nid)
    d.e(f"e_{prefix}_tf", f"{prefix}_am", f"{prefix}_bt", "TF·pose", parent=nid, waypoints=[(418, 112), (86, 112)])
    d.e(f"e_{prefix}_pl", f"{prefix}_bt", f"{prefix}_pl", "경로요청", parent=nid)
    d.e(f"e_{prefix}_bh", f"{prefix}_bt", f"{prefix}_bh", "복구요청", dashed=True, parent=nid, waypoints=[(86, 218), (398, 218)], extra="entryX=0.35;entryY=1;")
    d.e(f"e_{prefix}_pt", f"{prefix}_pl", f"{prefix}_ct", "Path", parent=nid)
    d.e(f"e_{prefix}_cv", f"{prefix}_ct", f"{prefix}_vs", "/cmd_vel_nav", parent=nid)
    d.e(f"e_{prefix}_bv", f"{prefix}_bh", f"{prefix}_vs", "/cmd_vel_nav", dashed=True, parent=nid, waypoints=[(440, 352)], extra="exitX=0.65;exitY=1;")
    d.e(f"e_{prefix}_sm", f"{prefix}_vs", f"{prefix}_cm", "/cmd_vel_smoothed", parent=nid)


def build_tb4_zone(d: MonochromeDrawio, zid: str, title: str, prefix: str, x: int, y: int, h: int, is_r1: bool):
    """Builds the TurtleBot4 actual 4-node ROS 2 architecture (2 core + 2 sensor drivers)."""
    d.v(zid, title, x, y, 400, h, S_ZONE_PC)

    # Sensor 1: oakd_camera (top-aligned with R1 Vision or R2 Rear Vision)
    cam_y = 244 if is_r1 else 454
    d.v(f"{prefix}_oak", "oakd_camera (depthai_ros_driver)", 20, cam_y, 360, 100, S_TB_SNS, parent=zid)
    d.v(f"{prefix}_oak_b",
        "• Pub: /oakd/rgb/image_raw/compressed (CompressedImage)<br>"
        "• Pub(선택): /oakd/stereo/image_raw · /camera_info",
        10, 32, 340, 58, S_BOX, parent=f"{prefix}_oak")

    # Sensor 2: rplidar_node
    lid_y = 516 if is_r1 else 244
    d.v(f"{prefix}_lid", "rplidar_node (RPLIDAR 드라이버)", 20, lid_y, 360, 92, S_TB_SNS, parent=zid)
    d.v(f"{prefix}_lid_b",
        "• Pub: /scan (sensor_msgs/LaserScan · 10~20Hz)<br>"
        "• 360° 2D 거리 스캔 → AMCL · collision_monitor",
        10, 32, 340, 50, S_BOX, parent=f"{prefix}_lid")

    # Core Node 1: create3 (핵심 베이스 노드)
    c3_y = 660 if is_r1 else 600
    d.v(f"{prefix}_c3", "★ create3 노드 (핵심 ① · Create3 베이스 제어)", 20, c3_y, 360, 290, S_TB_CORE, parent=zid)
    d.v(f"{prefix}_c3_sns", "상태 발행 (Pub)<br><small>/odom (Odometry) · /battery_state (BatteryState)<br>/dock_status (DockStatus)</small>", 12, 38, 336, 62, S_BOX, parent=f"{prefix}_c3")
    d.v(f"{prefix}_c3_drv", "주행 · 긴급정지 구동 (Sub)<br><small>/cmd_vel (geometry_msgs/Twist · 정지=0.0)</small>", 12, 112, 336, 52, S_BOX_B, parent=f"{prefix}_c3")
    d.v(f"{prefix}_c3_dck", "자동 도킹 액션 (Action Server)<br><small>/dock (Dock) · /undock (Undock)</small>", 12, 176, 336, 48, S_BOX, parent=f"{prefix}_c3")
    d.v(f"{prefix}_c3_aud", "부저 음향 출력 (Sub)<br><small>/cmd_audio (WARN 유도·비프 / EVAC 사이렌)</small>", 12, 234, 336, 44, S_BOX_B, parent=f"{prefix}_c3")

    # Core Node 2: turtlebot4_bringup (핵심 브링업 노드)
    bu_y = 1000 if is_r1 else 930
    d.v(f"{prefix}_bu", "★ turtlebot4_bringup 노드 (핵심 ② · RPi4 브링업)", 20, bu_y, 360, 210, S_TB_CORE, parent=zid)
    d.v(f"{prefix}_bu_hmi", "turtlebot4_node (HMI · 1단계 OLED/LED 제외)<br><small>선택: /hmi/display/message · /hmi/led<br>현장 경고는 create3 부저 + PC 3 UI 대체</small>", 12, 40, 336, 74, S_BOX_S, parent=f"{prefix}_bu")
    d.v(f"{prefix}_bu_tf", "robot_state_publisher (URDF TF 트리)<br><small>Pub: /tf · /tf_static (base_link → lidar · camera)</small>", 12, 128, 336, 64, S_BOX, parent=f"{prefix}_bu")


def build():
    # Wide layout with 5-point feedback fully integrated:
    # Z1 (UI + Auth):   x=40..780    (w=740)
    # Corridor 1:       x=780..1120  (340px)
    # Z2 (PC 3 + DB):   x=1120..2080 (w=960)
    # Corridor 2:       x=2080..2520 (440px)
    # Z3-A (PC 1):      x=2520..3660 (w=1140, y=96..1586, h=1490)
    # Z3-B (PC 2):      x=2520..3660 (w=1140, y=1620..2860, h=1240)
    # Corridor 3:       x=3660..3980 (320px)
    # Z4-A (AMR 1 TB4): x=3980..4380 (w=400, y=96..1586, h=1490)
    # Z4-B (AMR 2 TB4): x=3980..4380 (w=400, y=1620..2860, h=1240)
    d = MonochromeDrawio(width=4420, height=2920)

    d.v("title", "A.M.R 전체 시스템 아키텍처 (인증 · DB 상세입출력 · 프로토콜/데이터구조 · Nav2 개별노드 · TurtleBot4 핵심노드)", 40, 16, 3600, 34,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=22;fontStyle=1;fontColor=#111827;")
    d.v("legend", "범례:  실선 = 1단계 핵심 흐름   |   점선 = 2단계 확장 / 예외·거절 분기   |   ◇ = 조건 분기(전 분기 마감)   |   통신 표기 = [방식] 채널 (데이터 구조)", 40, 54, 3000, 24,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=12;fontColor=#374151;")

    # ==========================================================================
    # ZONE 1 (x=40, w=740): 관제 웹 화면 (로그인/로그아웃 포함 가로형 목업)
    # ==========================================================================
    d.v("z_ui", "1. 관제 웹 화면 (PC 3 브라우저 · 로그인/인증 + 가로형 목업)", 40, 96, 740, 2764, S_ZONE)

    d.v("ui_browser", "○ ○ ○    A.M.R. 관제 웹 화면                                [담당자: op_01]  [로그인 / 로그아웃]", 20, 56, 700, 760, S_UI_FRAME, parent="z_ui")

    # 0. 로그인 / 인증 바
    d.v("ui_sec_auth", "인증 상태: 로그인 완료 시 조작 버튼 활성 / 미인증 시 로그인 화면 전환 (Bearer Token)", 16, 42, 668, 34, S_UI_AREA, parent="ui_browser")

    # 1. 로봇 상태
    d.v("ui_sec_st", "로봇 상태 (WS /ws/dashboard · robot_state_update)", 16, 86, 668, 70, S_UI_SEC, parent="ui_browser")
    d.v("ui_st_r1", "R1 전방 감독 · 도메인 3<br><small>현재 임무 · 배터리 · 통신 지연 · 경고 상태</small>", 10, 28, 318, 34, S_UI_AREA, parent="ui_sec_st")
    d.v("ui_st_r2", "R2 후방 경계 · 도메인 4<br><small>현재 임무 · 배터리 · 통신 지연 · 경고 상태</small>", 340, 28, 318, 34, S_UI_AREA, parent="ui_sec_st")

    # 2. 공통 지도 | 현장 영상
    d.v("ui_sec_map", "공통 지도 (map_x, map_y, map_yaw · 버전 검증)", 16, 168, 346, 194, S_UI_SEC, parent="ui_browser")
    d.v("ui_track", "", 24, 40, 298, 108, "rounded=1;arcSize=50;whiteSpace=wrap;html=1;fillColor=#F9FAFB;strokeColor=#4B5563;strokeWidth=1.5;", parent="ui_sec_map")
    d.v("ui_mk_r2", "R2", 54, 74, 38, 38, "ellipse;whiteSpace=wrap;html=1;fillColor=#E5E7EB;strokeColor=#111827;fontStyle=1;fontSize=11;", parent="ui_sec_map")
    d.v("ui_mk_acc", "사고", 152, 74, 42, 38, "ellipse;whiteSpace=wrap;html=1;fillColor=#111827;strokeColor=#111827;fontStyle=1;fontSize=11;fontColor=#FFFFFF;", parent="ui_sec_map")
    d.v("ui_mk_r1", "R1", 250, 74, 38, 38, "ellipse;whiteSpace=wrap;html=1;fillColor=#E5E7EB;strokeColor=#111827;fontStyle=1;fontSize=11;", parent="ui_sec_map")
    d.v("ui_trk_lbl", "실내 트랙 (승인 지도 기준)", 24, 160, 298, 22, "text;html=1;strokeColor=none;fillColor=none;align=left;fontSize=10.5;fontColor=#4B5563;", parent="ui_sec_map")

    d.v("ui_sec_vid", "현장 영상 (HTTP MJPEG · 1대 선택)", 378, 168, 306, 194, S_UI_SEC, parent="ui_browser")
    d.v("btn_vid_r1", "R1", 210, 2, 40, 20, S_BTN, parent="ui_sec_vid")
    d.v("btn_vid_r2", "R2", 256, 2, 40, 20, S_BTN, parent="ui_sec_vid")
    d.v("ui_vid_slot", "선택된 로봇 실시간 영상 1대 (10fps)<br><small>GET /stream/{robot_id} (전환 시 기존 종료)</small>", 14, 36, 278, 144, S_UI_AREA, parent="ui_sec_vid")

    # 3. 사건 조작 패널
    d.v("ui_sec_op", "사건 조작 · 인증된 담당자(operator_id)만 실행 가능", 16, 374, 668, 148, S_UI_SEC, parent="ui_browser")
    d.v("btn_start", "▶ ① 순찰 시작", 10, 34, 108, 40, S_BTN_START, parent="ui_sec_op")
    d.v("btn_evac", "대피 확인", 126, 34, 96, 40, S_BTN, parent="ui_sec_op")
    d.v("btn_hand", "인계 기록", 230, 34, 96, 40, S_BTN, parent="ui_sec_op")
    d.v("btn_close", "종료 승인", 334, 34, 96, 40, S_BTN, parent="ui_sec_op")
    d.v("btn_hold", "긴급 정지", 438, 34, 114, 40, S_BTN, parent="ui_sec_op")
    d.v("btn_reset", "초기화", 560, 34, 96, 40, S_BOX, parent="ui_sec_op")

    d.v("btn_evid", "증빙 사진", 10, 88, 116, 42, S_BTN, parent="ui_sec_op")
    d.v("ui_op_res", "조작 접수 · 처리 결과 표시<br><small>인증 오류(401/403) · 순서 거절 · 로봇별 복귀 상태 표시</small>", 138, 88, 518, 42, S_UI_AREA, parent="ui_sec_op")

    # 4. 사건 타임라인 & 공백 이력
    d.v("ui_sec_tl", "사건 타임라인 · 감시 공백 이력 (GET /api/events/{id} · GET /api/downtime)", 16, 534, 668, 210, S_UI_SEC, parent="ui_browser")
    d.v("ui_tl_rows",
        "• 사고 감지(R1) → R1 전방 · R2 후방 배치 → R1 인원확인·부저 대피유도 / R2 후방 부저 경고<br>"
        "• 위험 접근 시(≤0.5s) 긴급 사이렌 격상 · R1 잔여 인원 재확인·자체 회피<br>"
        "• 증빙 사진 열기 (event_snapshots.jpeg 조회)<br>"
        "• 대피 확인 → 인계 기록 → 종료 승인 (operator_id · approval_time) · 공백 이력 조회",
        14, 34, 640, 160, "rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#9CA3AF;align=left;spacingLeft=12;fontSize=10.5;fontColor=#111827;", parent="ui_sec_tl")

    # UI 버튼 → API 송수신 허브
    d.v("ui_hub", "UI 버튼 → 통신 요청(REST/WS) &amp; DB 조회 결과 수신", 20, 854, 700, 910, S_SUB, parent="z_ui")
    d.v("p_auth", "[로그인 / 로그아웃] → REST POST /api/auth/login|logout ({username, password})", 20, 44, 660, 48, S_BTN_START, parent="ui_hub")
    d.v("p_start", "[▶ ① 순찰 시작] → REST POST /api/operator/start-patrol ({operator_id})", 20, 110, 660, 46, S_BTN_START, parent="ui_hub")
    d.v("p_evac", "[대피 확인] → REST POST /api/operator/evacuation-confirm ({event_id, operator_id})", 20, 174, 660, 46, S_BTN, parent="ui_hub")
    d.v("p_hand", "[인계 기록] → REST POST /api/operator/handover ({event_id, operator_id, note})", 20, 238, 660, 46, S_BTN, parent="ui_hub")
    d.v("p_close", "[종료 승인] → REST POST /api/operator/close ({event_id, operator_id, resolution})", 20, 302, 660, 46, S_BTN, parent="ui_hub")
    d.v("p_tl_ok", "← REST 200 OK / GET /api/events/{id} (타임라인 · 승인 상태 · 완료 표시)", 20, 382, 660, 52, S_UI_AREA, parent="ui_hub")
    d.v("p_tl_err", "← REST 401/403/409 (인증 거절 · 순서 위반 · 정지/복귀 미확인 사유)", 20, 456, 660, 52, S_UI_AREA, parent="ui_hub")
    d.v("p_vid", "[R1 / R2 영상] → HTTP GET /stream/{robot_id} (MJPEG 10fps)", 20, 534, 660, 46, S_BTN, parent="ui_hub")
    d.v("p_evid", "[증빙 사진] → REST GET /api/snapshots/{id} (event_snapshots.jpeg)", 20, 598, 660, 46, S_BTN, parent="ui_hub")
    d.v("p_hold", "[긴급 정지] → REST POST /api/operator/safe-hold ({robot_id, operator_id})", 20, 666, 660, 46, S_BTN, parent="ui_hub")
    d.v("p_db_rd", "← DB 조회 수신: GET /api/events (목록·뷰) · GET /api/downtime (공백 이력)", 20, 742, 660, 58, S_UI_AREA, parent="ui_hub")
    d.v("p_reset", "[초기화] → 브라우저 로컬 모의 상태 재설정 (location.reload)", 20, 826, 660, 46, S_BOX, parent="ui_hub")

    d.e("e_ui_b2h", "ui_browser", "ui_hub", "버튼 클릭 / 화면 결과 반영", bidir=True, parent="z_ui")

    # ==========================================================================
    # ZONE 2 (x=1120, w=960): PC 3 중앙 서버 (인증 · 오케스트레이터 · 원통형 DB)
    # ==========================================================================
    d.v("z_pc3", "2. PC 3 중앙 서버 (FastAPI :8000 · 인증 · 중앙 제어 · 원통형 SQLite DB · ROS 2 미연결)", 1120, 96, 960, 2764, S_ZONE)

    # Row 0: 로그인 / 로그아웃 / 인증 게이트 (신설!)
    d.v("g_auth", "인증 · 세션 관리 (POST /api/auth/login|logout · Bearer Token 검증)", 24, 52, 430, 214, S_SUB, parent="z_pc3")
    d.v("au_d_pw", "계정·PW<br>일치하나?", 18, 40, 108, 66, S_DIA, parent="g_auth")
    d.v("au_tok", "세션·토큰 발급<br><small>로그인/로그아웃 기록</small>", 156, 46, 132, 54, S_BOX_B, parent="g_auth")
    d.v("au_no", "401 인증 실패", 18, 140, 108, 46, S_BOX_S, parent="g_auth")
    d.v("au_d_tk", "API 토큰·<br>권한 유효?", 310, 40, 106, 66, S_DIA, parent="g_auth")
    d.v("au_403", "401/403 조작 차단", 286, 140, 130, 46, S_BOX_S, parent="g_auth")
    d.v("au_ok", "인증 통과<br><small>operator_id 주입</small>", 156, 140, 110, 46, S_BOX, parent="g_auth")

    d.e("eau_1", "au_d_pw", "au_tok", "예", parent="g_auth")
    d.e("eau_1n", "au_d_pw", "au_no", "아니오", dashed=True, parent="g_auth")
    d.e("eau_2", "au_tok", "au_d_tk", "토큰", parent="g_auth")
    d.e("eau_3", "au_d_tk", "au_ok", "예", parent="g_auth", waypoints=[(363, 122), (211, 122)])
    d.e("eau_3n", "au_d_tk", "au_403", "아니오", dashed=True, parent="g_auth")

    # Row 0-Right: 중앙 통신 허브 · 사고 확정 · 회피 선중계
    d.v("p3_ws", "중앙 WS 허브 (/ws/robot/{id})<br><small>JSON telemetry · mission_ack 수신</small>", 482, 54, 340, 56, S_BOX_B, parent="z_pc3")
    d.v("p3_inc", "사고 확정 · event_id 발급<br><small>R1 전방 / R2 후방(2m) 목표 생성</small>", 482, 132, 340, 58, S_BOX_B, parent="z_pc3")
    d.v("p3_rel", "회피 신호 최우선 선중계 (≤0.5s)<br><small>DB 대기 없이 R2→R1 긴급 사이렌·회피 중계</small>", 482, 208, 340, 58, S_BOX_B, parent="z_pc3")

    # Row 1: 순찰 시작 게이트 (인증 통과 후 진입)
    d.v("p3_d_st", "점검 통과<br>(대기 중)?", 24, 294, 122, 66, S_DIA, parent="z_pc3")
    d.v("p3_st_tx", "WS start_patrol 전송<br><small>{target:'ALL', operator_id}</small>", 184, 300, 210, 54, S_BOX_B, parent="z_pc3")
    d.v("p3_st_no", "출동 거절 (점검 미통과 사유 표시)", 424, 306, 250, 42, S_BOX_S, parent="z_pc3")

    # Row 2: 관제 수동 승인 검증 체인
    d.v("g_op", "관제 수동 승인 검증 (인증 통과 + DB 선행 승인 조회 후 갱신)", 24, 390, 798, 636, S_SUB, parent="z_pc3")

    d.v("op_d_evac", "사건·권한<br>유효한가?", 50, 40, 130, 64, S_DIA, parent="g_op")
    d.v("op_evac_ok", "대피 확인 저장 (events + history)<br><small>인계 기록 버튼 활성화</small>", 248, 46, 330, 52, S_BOX, parent="g_op")

    d.v("op_d_hand", "대피 확인이<br>저장됐나?", 50, 162, 130, 64, S_DIA, parent="g_op")
    d.v("op_hand_ok", "현장 인계 저장 (events + history)<br><small>R2 후방 경고 유지 · 종료 확인 가능</small>", 248, 168, 330, 52, S_BOX, parent="g_op")

    d.v("op_d_cls", "선행 승인 &amp;<br>복귀 조건 OK?", 46, 286, 138, 68, S_DIA, parent="g_op")
    d.v("op_cls_ok", "종료 승인 저장 (operator_id · 시각)<br><small>WS return_dock 전송 (실패 시 재승인)</small>", 248, 294, 330, 52, S_BOX_B, parent="g_op")

    d.v("op_d_ack", "2분 내 복귀 &amp;<br>도킹 완료?", 46, 416, 138, 68, S_DIA, parent="g_op")
    d.v("op_done", "복귀 완료 표시 (history ACK)<br><small>사건 최종 마감 (resolution)</small>", 248, 424, 330, 52, S_BOX_B, parent="g_op")

    d.v("op_rej", "거절 · 잠금 · 복귀 실패 사유 표시 (HTTP 403/409 · WS FAILED)<br><small>return_timeout·nav_unavailable·blocked 등 로봇별 표시 → 재승인</small>", 46, 546, 532, 62, S_BOX, parent="g_op")

    # Row 3: 영상 중계 & 증빙 사진 조회
    d.v("g_media", "실시간 영상 중계 (HTTP MJPEG) &amp; 증빙 사진 조회 (DB BLOB)", 24, 1054, 798, 236, S_SUB, parent="z_pc3")
    d.v("p3_vid", "선택 로봇 MJPEG 프록시 (1대 10fps)<br><small>GET /stream/{robot_id}</small>", 24, 40, 310, 58, S_BOX, parent="g_media")
    d.v("p3_d_evid", "인증·사건<br>소속 일치?", 24, 130, 148, 72, S_DIA, parent="g_media")
    d.v("p3_evid_ok", "증빙 JPEG 반환 (HTTP image/jpeg)<br><small>event_snapshots.jpeg 조회</small>", 228, 138, 260, 56, S_BOX, parent="g_media")
    d.v("p3_evid_no", "403/404 거절 · 조회 실패 반환", 530, 138, 240, 56, S_BOX, parent="g_media")

    # Row 4: 긴급 정지 예외 처리
    d.v("g_hold", "예외 처리 · 긴급 정지 (수동 정지 / Heartbeat >0.5s 단절)", 24, 1318, 798, 290, S_SUB_DASH, parent="z_pc3")
    d.v("p3_d_hb", "수동 정지 또는<br>통신 끊김?", 24, 42, 156, 72, S_DIA, parent="g_hold")
    d.v("p3_hb_ok", "정상 감시 유지", 24, 138, 156, 36, S_BOX_S, parent="g_hold")
    d.v("p3_hold_tx", "신규 이동 차단 &amp;<br>WS safe_hold 전송", 232, 50, 210, 56, S_BOX_B, parent="g_hold")
    d.v("p3_d_hack", "정지 완료<br>ACK 왔나?", 500, 42, 134, 72, S_DIA, parent="g_hold")
    d.v("p3_hack_ok", "정지 확인 표시 + downtime_logs 기록", 24, 212, 344, 52, S_BOX, parent="g_hold")
    d.v("p3_hack_no", "정지 미확인 표시 (로봇 로컬 watchdog 정지)", 400, 212, 368, 52, S_BOX, parent="g_hold")

    # Row 5: 2단계 모의 119
    d.v("p3_119", "[2단계 점선] 모의 119 서버 — REST POST /mock-119/dispatch (선호출) → PATCH (인원 추가) / 실송신 0건", 24, 1634, 798, 52, S_SUB_DASH, parent="z_pc3")

    # Row 6: 원통형 DB (상세 엔트리 + 데이터 입출력 연결!)
    d.v("g_db", "DB (중앙 데이터베이스 · SQLite STRICT · WAL · FK 활성)", 24, 1744, 912, 992, S_DB_CYL, parent="z_pc3")

    def erd_box(tid: str, title: str, body: str, x: int, y: int, w: int, h: int, dashed: bool = False):
        d.v(tid, title, x, y, w, h, S_ERD_DASH if dashed else S_ERD, parent="g_db")
        d.v(f"{tid}_b", body, 2, 25, w - 4, h - 27, S_ERD_BODY, parent=tid)

    # Row DB-1: operators | events | event_history
    erd_box("db_op", "operators (담당자 인증)",
            "PK operator_id (TEXT)<br>username (UNIQUE) · password_hash<br>role (OPERATOR/ADMIN)<br>last_login_at · session_token<br>→ OUT: PC3 인증 게이트 검증",
            20, 86, 266, 128)
    erd_box("db_ev", "events (사건 현황 · 최신상태)",
            "PK event_id · segment_id · map_version<br>robot_id · event_type · timestamp<br>map_x / map_y / map_yaw (REAL)<br>confidence · decision_reason · risk_state<br>warning_status · person_count(NULL=불명)<br>evacuation_status · FK operator_id<br>approval_time · resolution<br>→ OUT: 승인 검증 · UI 목록/타임라인",
            316, 86, 286, 178)
    erd_box("db_hist", "event_history (타임라인 1:0..N)",
            "PK history_id · FK event_id<br>entry_type (상태/경고/승인/ACK)<br>timestamp · received_at · robot_id<br>FK operator_id (ACTION 필수)<br>payload_json (JSON 객체)<br>→ OUT: UI 사건 타임라인 조회",
            632, 86, 260, 152)

    # Row DB-2: downtime_logs | events_with_evidence VIEW | event_snapshots
    erd_box("db_dn", "downtime_logs (감시 공백)",
            "PK log_id · robot_id · FK event_id(선택)<br>reason (CHARGING/COMM/SENSOR/HOLD)<br>start_time · end_time (NULL=진행중)<br>UNIQUE(robot_id, reason) 열린공백 1건<br>→ OUT: GET /api/downtime (UI 공백)",
            20, 306, 266, 134)
    erd_box("db_view", "events_with_evidence (VIEW)",
            "• events 전체 + 최신 snapshot의 evidence_ref<br>• 스냅샷 없으면 evidence_ref = NULL<br>• 상세 화면은 event_snapshots 전체 조회<br>→ OUT: GET /api/events (UI 사건 목록)",
            316, 306, 286, 134)
    erd_box("db_snap", "event_snapshots (증빙 JPEG 1:0..1)",
            "PK snapshot_id · 복합FK (event_id, history_id)<br>robot_id · map_x / map_y / map_yaw<br>confidence · decision_reason<br>evidence_ref (UNIQUE) · jpeg (BLOB NN)<br>→ OUT: PC3 증빙조회 → UI [증빙 사진]",
            632, 306, 260, 134)

    # Row DB-3: 2단계 테이블 + DB 데이터 흐름 요약
    erd_box("db_119", "[2단계] mock_119_logs",
            "PK call_id · FK event_id (중복 0건)<br>call_stage · report_status · payload<br>retry_count · mock_receipt<br>→ OUT: GET /api/mock-119/logs",
            20, 486, 266, 114, dashed=True)
    erd_box("db_def", "[2단계] road_defects",
            "PK defect_id · FK event_id<br>defect_type (POTHOLE/LANE) · map_pos<br>evidence_ref · review_status · operator_id<br>→ OUT: GET /api/road-defects (지도승인)",
            316, 486, 286, 114, dashed=True)
    erd_box("db_idx", "조회 인덱스 · DB 데이터 소비 요약",
            "• 인덱스: events_recent, history_timeline,<br>  snapshots_event, downtime_open_reason<br>• IN: 사고·인원·스냅샷·승인·공백·로그인<br>• OUT: 인증 · 승인검증 · UI목록/사진/공백",
            632, 486, 260, 114)

    # DB Internal FK / VIEW relations
    d.e("edb_0", "db_op", "db_ev", "FK(op)", parent="g_db", waypoints=[(298, 150)])
    d.e("edb_1", "db_ev", "db_hist", "1:0..N", parent="g_db")
    d.e("edb_2", "db_hist", "db_snap", "1:0..1", parent="g_db")
    d.e("edb_3", "db_dn", "db_ev", "선택FK", dashed=True, parent="g_db", waypoints=[(153, 280), (379, 280)], extra="entryX=0.22;entryY=1;")
    d.e("edb_4", "db_ev", "db_view", "사건요약", parent="g_db")
    d.e("edb_5", "db_snap", "db_view", "대표증빙", parent="g_db")

    # PC3 Internal Edges (DB IN on right x=846..900, DB OUT on left x=8..14!)
    d.e("ep3_st", "p3_d_st", "p3_st_tx", "예", parent="z_pc3")
    d.e("ep3_st_n", "p3_d_st", "p3_st_no", "아니오", dashed=True, parent="z_pc3", waypoints=[(85, 368), (549, 368)])
    d.e("ep3_1", "p3_ws", "p3_inc", "사고신호", parent="z_pc3")
    d.e("ep3_2", "p3_inc", "g_db", "INSERT events·history", parent="z_pc3", waypoints=[(852, 155), (852, 1712), (562, 1712)], extra="exitX=1;exitY=0.40;entryX=0.59;entryY=0;")
    d.e("ep3_3", "p3_rel", "g_db", "비동기 UPDATE", dashed=True, parent="z_pc3", waypoints=[(870, 237), (870, 1722), (617, 1722)], extra="exitX=1;exitY=0.50;entryX=0.65;entryY=0;")
    d.e("ep3_4", "op_d_evac", "op_evac_ok", "예", parent="g_op")
    d.e("ep3_5", "op_d_evac", "op_rej", "아니오", dashed=True, parent="g_op", waypoints=[(115, 122), (10, 122), (10, 556)], extra="entryX=0;entryY=0.16;")
    d.e("ep3_6", "op_d_hand", "op_hand_ok", "예", parent="g_op")
    d.e("ep3_7", "op_d_hand", "op_rej", "아니오", dashed=True, parent="g_op", waypoints=[(115, 244), (20, 244), (20, 570)], extra="entryX=0;entryY=0.38;")
    d.e("ep3_8", "op_d_cls", "op_cls_ok", "예", parent="g_op")
    d.e("ep3_9", "op_d_cls", "op_rej", "아니오", dashed=True, parent="g_op", waypoints=[(115, 372), (30, 372), (30, 583)], extra="entryX=0;entryY=0.60;")
    d.e("ep3_10", "op_d_ack", "op_done", "예", parent="g_op")
    d.e("ep3_11", "op_d_ack", "op_rej", "아니오", dashed=True, parent="g_op", waypoints=[(115, 512), (40, 512), (40, 598)], extra="entryX=0;entryY=0.84;")
    d.e("ep3_12", "g_op", "g_db", "승인 UPDATE/INSERT", parent="z_pc3", waypoints=[(888, 657), (888, 1732), (681, 1732)], extra="exitX=1;exitY=0.42;entryX=0.72;entryY=0;")
    d.e("ep3_16", "p3_d_evid", "p3_evid_ok", "예", parent="g_media")
    d.e("ep3_17", "p3_d_evid", "p3_evid_no", "아니오", dashed=True, parent="g_media", waypoints=[(98, 220), (650, 220)])
    d.e("ep3_18", "p3_d_hb", "p3_hold_tx", "예", parent="g_hold")
    d.e("ep3_18n", "p3_d_hb", "p3_hb_ok", "아니오", dashed=True, parent="g_hold")
    d.e("ep3_19", "p3_hold_tx", "p3_d_hack", "", parent="g_hold")
    d.e("ep3_20", "p3_d_hack", "p3_hack_ok", "예", parent="g_hold", waypoints=[(567, 184), (196, 184)])
    d.e("ep3_21", "p3_d_hack", "p3_hack_no", "아니오", dashed=True, parent="g_hold", waypoints=[(660, 78), (660, 238)])
    d.e("ep3_22", "p3_hack_ok", "g_db", "INSERT downtime", dashed=True, parent="z_pc3", waypoints=[(196, 1620), (834, 1620), (834, 1702), (462, 1702)], extra="entryX=0.48;entryY=0;")
    # DB OUT arrows inside PC3 (showing where DB data flows!)
    d.e("ep3_db_auth", "g_db", "g_auth", "SELECT operators", parent="z_pc3", waypoints=[(8, 1903), (8, 160)], extra="exitX=0;exitY=0.16;")
    d.e("ep3_db_evid", "g_db", "p3_evid_ok", "SELECT jpeg BLOB", parent="z_pc3", waypoints=[(908, 2060), (908, 1176), (382, 1176)])

    # ==========================================================================
    # ZONE 3-A (x=2520, y=96, w=1140, h=1490): PC 1 (R1 전방 감독 + Nav2 9개 개별 노드)
    # ==========================================================================
    d.v("z_pc1", "3-A. PC 1 (R1 전방 감독 · ROS_DOMAIN_ID=3 · Discovery :11811 · GPU Vision + Nav2)", 2520, 96, 1140, 1490, S_ZONE_PC)

    # Row 1: 출동 전 점검 + 전 분기 마감
    d.v("r1_pre", "출동 전 점검<br><small>지도·센서 확인</small>", 20, 72, 124, 54, S_BOX_B, parent="z_pc1")
    d.v("r1_d_bat", "배터리<br>충분한가?", 174, 66, 98, 66, S_DIA, parent="z_pc1")
    d.v("r1_d_st", "대기 중<br>순찰 시작?", 308, 66, 110, 66, S_DIA, parent="z_pc1")
    d.v("r1_und", "충전기 출발 &amp;<br>위치 맞추기", 456, 72, 130, 54, S_BOX, parent="z_pc1")
    d.v("r1_d_loc", "위치 정렬<br>정확한가?", 622, 66, 98, 66, S_DIA, parent="z_pc1")
    d.v("r1_pat", "순찰 주행 · 대기 감시<br><small>충전 필요 시 /dock</small>", 766, 72, 344, 54, S_BOX_B, parent="z_pc1")

    d.v("r1_bat_no", "출동 보류 · 충전 유지 (공백 기록)", 140, 156, 166, 36, S_BOX_S, parent="z_pc1")
    d.v("r1_st_no", "대기 유지 (충전·감시)", 312, 156, 122, 36, S_BOX_S, parent="z_pc1")
    d.v("r1_loc_no", "위치 재정렬 / 실패 시 긴급정지", 588, 156, 174, 36, S_BOX_S, parent="z_pc1")

    d.e("er1_0", "r1_pre", "r1_d_bat", "", parent="z_pc1")
    d.e("er1_1", "r1_d_bat", "r1_d_st", "예", parent="z_pc1")
    d.e("er1_1n", "r1_d_bat", "r1_bat_no", "아니오", dashed=True, parent="z_pc1")
    d.e("er1_2", "r1_d_st", "r1_und", "예", parent="z_pc1")
    d.e("er1_2n", "r1_d_st", "r1_st_no", "아니오", dashed=True, parent="z_pc1")
    d.e("er1_3", "r1_und", "r1_d_loc", "", parent="z_pc1")
    d.e("er1_4", "r1_d_loc", "r1_pat", "예", parent="z_pc1")
    d.e("er1_4n", "r1_d_loc", "r1_loc_no", "아니오", dashed=True, parent="z_pc1")

    # Row 2: R1 전방 영상 인식 (우측 카메라 -> 좌측 PC 3)
    d.v("g_v1", "① R1 전방 영상 인식 (RT-DETRv2-S · ByteTrack · SegFormer-B0[차선책 YOLOv11] · OpenCV → 사고 판정)", 20, 212, 1100, 234, S_SUB, parent="z_pc1")
    d.v("v1_tx", "사고 · 사진 전송<br><small>WS incident + REST snapshot</small>", 16, 40, 186, 52, S_BOX_B, parent="g_v1")
    d.v("v1_map", "TF2 지도 좌표 변환<br><small>증빙 JPEG 캡처</small>", 238, 40, 146, 52, S_BOX, parent="g_v1")
    d.v("v1_d_acc", "사고 확정?<br><small>(정체 제외)</small>", 422, 34, 112, 66, S_DIA, parent="g_v1")
    d.v("v1_d_ok", "정상 근거<br>충분한가?", 422, 120, 112, 62, S_DIA, parent="g_v1")
    d.v("v1_ok_n", "판단 보류(안전정지)<br>재확인 요청", 224, 128, 152, 46, S_BOX_S, parent="g_v1")
    d.v("v1_ok_y", "정상 정체 확정<br>순찰·감시 유지", 580, 128, 152, 46, S_BOX_S, parent="g_v1")
    d.v("v1_jud", "사고 판정 (V09)<br><small>접촉·방향이상 + 차로차단</small>", 580, 40, 152, 52, S_BOX_B, parent="g_v1")
    d.v("v1_det", "객체 탐지·ID유지 (RT-DETRv2-S+ByteTrack)<br><small>/robot1/vision/metric_tracks</small>", 792, 38, 290, 54, S_BOX, parent="g_v1")
    d.v("v1_roi", "승인 의미지도 (road_observation)<br><small>/robot1/vision/road_observation</small>", 792, 118, 290, 52, S_BOX, parent="g_v1")
    d.v("v1_s2", "[2단계 점선] 평시 택1: 포트홀·차선 SegFormer-B0(차선책 YOLOv11)(이현상) / 인원추적(김혜윤) / 이상주행(송세진) — 비상 시 즉시 중단", 16, 192, 1066, 32, S_SUB_DASH, parent="g_v1")

    d.e("ev1_1", "v1_det", "v1_jud", "tracks", parent="g_v1", extra="entryX=1;entryY=0.35;")
    d.e("ev1_1b", "v1_roi", "v1_jud", "ROI", parent="g_v1", waypoints=[(760, 144), (760, 79)], extra="entryX=1;entryY=0.75;")
    d.e("ev1_2", "v1_jud", "v1_d_acc", "", parent="g_v1")
    d.e("ev1_3", "v1_d_acc", "v1_d_ok", "아니오", parent="g_v1")
    d.e("ev1_3y", "v1_d_ok", "v1_ok_y", "예", parent="g_v1")
    d.e("ev1_3n", "v1_d_ok", "v1_ok_n", "아니오", dashed=True, parent="g_v1")
    d.e("ev1_4", "v1_d_acc", "v1_map", "예(사고)", parent="g_v1")
    d.e("ev1_5", "v1_map", "v1_tx", "MAP(x,y)", parent="g_v1")

    # Row 3: LEFT = 배치 & 대피 (w=572) | RIGHT = Nav2 9개 개별 노드 (w=504, h=480)
    d.v("g_dep1", "② R1 전방 배치 실행 (Action /navigate_to_pose)", 20, 468, 572, 224, S_SUB, parent="z_pc1")
    d.v("d1_go", "전방 배치 목표 수신<br><small>순찰 취소 → Nav2 전달</small>", 16, 52, 156, 56, S_BOX_B, parent="g_dep1")
    d.v("d1_arr", "전방 위치<br>도착했나?", 206, 44, 114, 72, S_DIA, parent="g_dep1")
    d.v("d1_ack", "배치 완료 보고 (WARN)<br><small>WS mission_ack → 즉시 유도</small>", 356, 52, 198, 56, S_BOX_B, parent="g_dep1")
    d.v("d1_re", "길 막힘 시 다른 경로 재시도 (20초 초과 시 실패 보고 · SAFE_HOLD)", 16, 152, 538, 46, S_BOX, parent="g_dep1")

    d.e("ed1_1", "d1_go", "d1_arr", "", parent="g_dep1")
    d.e("ed1_2", "d1_arr", "d1_ack", "예", parent="g_dep1")
    d.e("ed1_3", "d1_arr", "d1_re", "아니오(막힘)", dashed=True, parent="g_dep1")

    d.v("g_ev1", "③ R1 인원 확인 · 부저 대피 유도(WARN) · 긴급 사이렌/회피(EVAC)", 20, 718, 572, 230, S_SUB, parent="z_pc1")
    d.v("e1_rx", "배치(WARN) /<br>회피(EVAC) 진입", 16, 52, 130, 56, S_BOX, parent="g_ev1")
    d.v("e1_d", "인원·경로<br>안전한가?", 168, 44, 108, 72, S_DIA, parent="g_ev1")
    d.v("e1_go", "WARN: 부저 유도알림음<br>EVAC: 사이렌·자체회피", 298, 52, 136, 56, S_BOX_B, parent="g_ev1")
    d.v("e1_tx", "인원·사진 보고<br><small>1차+재확인</small>", 456, 52, 100, 56, S_BOX_B, parent="g_ev1")
    d.v("e1_blk", "인식 불명 / 경로 위험 시 → 위험 방향 안내 차단 · 안전 정지 후 재확인", 16, 156, 540, 50, S_BOX, parent="g_ev1")

    d.e("ee1_1", "e1_rx", "e1_d", "", parent="g_ev1")
    d.e("ee1_2", "e1_d", "e1_go", "예", parent="g_ev1")
    d.e("ee1_3", "e1_go", "e1_tx", "", parent="g_ev1")
    d.e("ee1_4", "e1_d", "e1_blk", "아니오", dashed=True, parent="g_ev1")

    # 9-node Nav2 Stack (PC 1)
    build_nav2_stack(d, "n1", "z_pc1", 616, 468, "Nav2 (R1 자율주행 · 9개 개별 노드)")
    d.e("e_d1_n1", "d1_ack", "n1_bt", "/navigate_to_pose", parent="z_pc1", waypoints=[(606, 540), (606, 635)], extra="exitX=1;exitY=0.35;")
    d.e("e_d1_ev1", "d1_ack", "e1_rx", "즉시 인원·유도", parent="z_pc1", waypoints=[(596, 562), (596, 704), (101, 704)], extra="exitX=1;exitY=0.75;entryX=0.5;entryY=0;")

    # Row 4: R1 복귀·충전 도킹
    d.v("g_ret1", "④ R1 종료 승인 후 복귀 &amp; 자동 도킹 (return_dock_node · 전체 2분 · 재시도 1회)", 20, 986, 1100, 200, S_SUB, parent="z_pc1")
    d.v("rt1_cmd", "WS return_dock 수신<br><small>검증 후 ACCEPTED</small>", 18, 44, 168, 54, S_BOX_B, parent="g_ret1")
    d.v("rt1_nav", "Nav2 대기(≤5s) · 복귀<br>&amp; /dock (재시도 1회)", 232, 44, 160, 54, S_BOX, parent="g_ret1")
    d.v("rt1_d", "2분 내<br>도킹 완료?", 438, 36, 114, 70, S_DIA, parent="g_ret1")
    d.v("rt1_no", "정지 · WS FAILED(detail) 보고 (SAFE_HOLD 제외)<br><small>timeout·nav_unavailable·blocked 등 → 재승인 대기</small>", 320, 132, 350, 48, S_BOX_S, parent="g_ret1")
    d.v("rt1_ack", "복귀 완료 보고<br><small>WS mission_ack(ARRIVED)</small>", 610, 44, 164, 54, S_BOX, parent="g_ret1")
    d.v("r1_end", "종료<br><small>순찰 재개</small>", 846, 38, 130, 66, S_TERM, parent="g_ret1")

    d.e("ert1_1", "rt1_cmd", "rt1_nav", "", parent="g_ret1")
    d.e("ert1_2", "rt1_nav", "rt1_d", "", parent="g_ret1")
    d.e("ert1_3", "rt1_d", "rt1_ack", "예", parent="g_ret1")
    d.e("ert1_3n", "rt1_d", "rt1_no", "아니오", dashed=True, parent="g_ret1")
    d.e("ert1_4", "rt1_ack", "r1_end", "", parent="g_ret1")

    # Row 5: R1 로컬 안전 감시
    d.v("g_fs1", "R1 안전 감시 (failsafe_monitor_node · 긴급 정지 · 복귀 막힘 제외 · 배터리 보호)", 20, 1216, 1100, 240, S_SUB_DASH, parent="z_pc1")
    d.v("fs1_d", "긴급정지 · 단절<br>위험 저전압?", 18, 42, 152, 72, S_DIA, parent="g_fs1")
    d.v("fs1_no", "정상 감시 유지", 18, 156, 152, 46, S_BOX_S, parent="g_fs1")
    d.v("fs1_can", "Nav2 Goal 취소<br>&amp; 신규 이동 차단", 220, 50, 186, 56, S_BOX_B, parent="g_fs1")
    d.v("fs1_stp", "Pub /cmd_vel = 0.0<br>+ PC 3 UI 긴급 알림", 458, 50, 200, 56, S_BOX_B, parent="g_fs1")
    d.v("fs1_ack", "정지 완료 보고 (WS)<br><small>담당자 복구 대기</small>", 716, 50, 340, 56, S_BOX, parent="g_fs1")
    d.v("fs1_bat", "평시 순찰 중 배터리 부족 감지 (/battery_state) → 순찰 중단 · /dock 자동 복귀 + 감시 공백(CHARGING) 기록", 220, 156, 836, 46, S_BOX, parent="g_fs1")

    d.e("efs1_1", "fs1_d", "fs1_can", "예", parent="g_fs1")
    d.e("efs1_1n", "fs1_d", "fs1_no", "아니오", dashed=True, parent="g_fs1")
    d.e("efs1_2", "fs1_can", "fs1_stp", "", parent="g_fs1")
    d.e("efs1_3", "fs1_stp", "fs1_ack", "", parent="g_fs1")

    # ==========================================================================
    # ZONE 3-B (x=2520, y=1620, w=1140, h=1240): PC 2 (R2 후방 경계 + Nav2 9개 개별 노드)
    # ==========================================================================
    d.v("z_pc2", "3-B. PC 2 (R2 후방 경계 · ROS_DOMAIN_ID=4 · Discovery :11812 · 접근 추적 + Nav2)", 2520, 1620, 1140, 1240, S_ZONE_PC)

    d.v("r2_pre", "출동 전 점검<br><small>동일 지도·센서</small>", 20, 72, 124, 54, S_BOX_B, parent="z_pc2")
    d.v("r2_d_bat", "배터리<br>충분한가?", 174, 66, 98, 66, S_DIA, parent="z_pc2")
    d.v("r2_d_st", "대기 중<br>순찰 시작?", 308, 66, 110, 66, S_DIA, parent="z_pc2")
    d.v("r2_und", "충전기 출발 &amp;<br>위치 맞추기", 456, 72, 130, 54, S_BOX, parent="z_pc2")
    d.v("r2_d_loc", "위치 정렬<br>정확한가?", 622, 66, 98, 66, S_DIA, parent="z_pc2")
    d.v("r2_pat", "순찰 주행 · 대기 감시<br><small>충전 필요 시 /dock</small>", 766, 72, 344, 54, S_BOX_B, parent="z_pc2")

    d.v("r2_bat_no", "출동 보류 · 충전 유지 (공백 기록)", 140, 156, 166, 36, S_BOX_S, parent="z_pc2")
    d.v("r2_st_no", "대기 유지 (충전·감시)", 312, 156, 122, 36, S_BOX_S, parent="z_pc2")
    d.v("r2_loc_no", "위치 재정렬 / 실패 시 긴급정지", 588, 156, 174, 36, S_BOX_S, parent="z_pc2")

    d.e("er2_0", "r2_pre", "r2_d_bat", "", parent="z_pc2")
    d.e("er2_1", "r2_d_bat", "r2_d_st", "예", parent="z_pc2")
    d.e("er2_1n", "r2_d_bat", "r2_bat_no", "아니오", dashed=True, parent="z_pc2")
    d.e("er2_2", "r2_d_st", "r2_und", "예", parent="z_pc2")
    d.e("er2_2n", "r2_d_st", "r2_st_no", "아니오", dashed=True, parent="z_pc2")
    d.e("er2_3", "r2_und", "r2_d_loc", "", parent="z_pc2")
    d.e("er2_4", "r2_d_loc", "r2_pat", "예", parent="z_pc2")
    d.e("er2_4n", "r2_d_loc", "r2_loc_no", "아니오", dashed=True, parent="z_pc2")

    # Row 2: LEFT = 후방 배치 & 접근 감시 | RIGHT = Nav2 9개 개별 노드
    d.v("g_dep2", "① R2 후방 2m 경계 배치 (Action /navigate_to_pose · 삼각대 대체)", 20, 214, 572, 224, S_SUB, parent="z_pc2")
    d.v("d2_go", "후방 배치 목표 수신<br><small>순찰 취소 → Nav2 전달</small>", 16, 52, 156, 56, S_BOX_B, parent="g_dep2")
    d.v("d2_arr", "후방 위치<br>도착했나?", 206, 44, 114, 72, S_DIA, parent="g_dep2")
    d.v("d2_ack", "배치 완료 보고<br><small>후방 경고 즉시 시작</small>", 356, 52, 198, 56, S_BOX_B, parent="g_dep2")
    d.v("d2_re", "길 막힘 시 다른 경로 재시도 (20초 초과 시 실패 보고 · SAFE_HOLD)", 16, 152, 538, 46, S_BOX, parent="g_dep2")

    d.e("ed2_1", "d2_go", "d2_arr", "", parent="g_dep2")
    d.e("ed2_2", "d2_arr", "d2_ack", "예", parent="g_dep2")
    d.e("ed2_3", "d2_arr", "d2_re", "아니오(막힘)", dashed=True, parent="g_dep2")

    d.v("g_v2", "② R2 후방 경고 유지 &amp; 접근 위험 추적 (RT-DETRv2-S · ByteTrack · OpenCV · TTC/TTE)", 20, 462, 572, 232, S_SUB, parent="z_pc2")
    d.v("v2_ev", "회피 신호·사이렌<br><small>WS 최우선(≤0.5s)</small>", 16, 52, 122, 56, S_BOX_B, parent="g_v2")
    d.v("v2_d", "비정상 접근<br>위험한가?", 162, 44, 110, 72, S_DIA, parent="g_v2")
    d.v("v2_trk", "접근 차량 추적<br><small>TTC≤3s·TTE≤5.5s</small>", 296, 52, 130, 56, S_BOX, parent="g_v2")
    d.v("v2_wrn", "후방 부저 경고<br><small>WARN비프/EVAC사이렌</small>", 448, 52, 110, 56, S_BOX_B, parent="g_v2")
    d.v("v2_ok", "정상 감속 시 → 후방 경고·감시 유지  |  인식 불명 시 → 경고 유지·안전 정지", 16, 156, 542, 50, S_BOX, parent="g_v2")

    d.e("ev2_1", "v2_wrn", "v2_trk", "", parent="g_v2")
    d.e("ev2_2", "v2_trk", "v2_d", "", parent="g_v2")
    d.e("ev2_3", "v2_d", "v2_ev", "예(위험)", parent="g_v2")
    d.e("ev2_4", "v2_d", "v2_ok", "아니오", parent="g_v2")

    # 9-node Nav2 Stack (PC 2)
    build_nav2_stack(d, "n2", "z_pc2", 616, 214, "Nav2 (R2 자율주행 · 9개 개별 노드)")
    d.e("e_d2_n2", "d2_ack", "n2_bt", "/navigate_to_pose", parent="z_pc2", waypoints=[(604, 294), (604, 381)])

    # Row 3: R2 복귀·충전 도킹
    d.v("g_ret2", "③ R2 종료 승인 후 경고 해제 · 복귀 &amp; 자동 도킹 (return_dock_node · 전체 2분 · 재시도 1회)", 20, 728, 1100, 198, S_SUB, parent="z_pc2")
    d.v("rt2_cmd", "WS return_dock 수신<br><small>경고 해제 · ACCEPTED</small>", 18, 44, 168, 54, S_BOX_B, parent="g_ret2")
    d.v("rt2_nav", "Nav2 대기(≤5s) · 복귀<br>&amp; /dock (재시도 1회)", 232, 44, 160, 54, S_BOX, parent="g_ret2")
    d.v("rt2_d", "2분 내<br>도킹 완료?", 438, 36, 114, 70, S_DIA, parent="g_ret2")
    d.v("rt2_no", "정지 · WS FAILED(detail) 보고 (SAFE_HOLD 제외)<br><small>timeout·nav_unavailable·blocked 등 → 재승인 대기</small>", 320, 130, 350, 48, S_BOX_S, parent="g_ret2")
    d.v("rt2_ack", "복귀 완료 보고<br><small>WS mission_ack(ARRIVED)</small>", 610, 44, 164, 54, S_BOX, parent="g_ret2")
    d.v("r2_end", "종료<br><small>순찰 재개</small>", 846, 38, 130, 66, S_TERM, parent="g_ret2")

    d.e("ert2_1", "rt2_cmd", "rt2_nav", "", parent="g_ret2")
    d.e("ert2_2", "rt2_nav", "rt2_d", "", parent="g_ret2")
    d.e("ert2_3", "rt2_d", "rt2_ack", "예", parent="g_ret2")
    d.e("ert2_3n", "rt2_d", "rt2_no", "아니오", dashed=True, parent="g_ret2")
    d.e("ert2_4", "rt2_ack", "r2_end", "", parent="g_ret2")

    # Row 4: R2 로컬 안전 감시
    d.v("g_fs2", "R2 안전 감시 (failsafe_monitor_node · 긴급 정지 · 복귀 막힘 제외 · 배터리 보호)", 20, 956, 1100, 240, S_SUB_DASH, parent="z_pc2")
    d.v("fs2_d", "긴급정지 · 단절<br>위험 저전압?", 18, 42, 152, 72, S_DIA, parent="g_fs2")
    d.v("fs2_no", "정상 감시 유지", 18, 156, 152, 46, S_BOX_S, parent="g_fs2")
    d.v("fs2_can", "Nav2 Goal 취소<br>&amp; 신규 이동 차단", 220, 50, 186, 56, S_BOX_B, parent="g_fs2")
    d.v("fs2_stp", "Pub /cmd_vel = 0.0<br>+ PC 3 UI 긴급 알림", 458, 50, 200, 56, S_BOX_B, parent="g_fs2")
    d.v("fs2_ack", "정지 완료 보고 (WS)<br><small>담당자 복구 대기</small>", 716, 50, 340, 56, S_BOX, parent="g_fs2")
    d.v("fs2_bat", "평시 순찰 중 배터리 부족 감지 (/battery_state) → 순찰 중단 · /dock 자동 복귀 + 감시 공백(CHARGING) 기록", 220, 156, 836, 46, S_BOX, parent="g_fs2")

    d.e("efs2_1", "fs2_d", "fs2_can", "예", parent="g_fs2")
    d.e("efs2_1n", "fs2_d", "fs2_no", "아니오", dashed=True, parent="g_fs2")
    d.e("efs2_2", "fs2_can", "fs2_stp", "", parent="g_fs2")
    d.e("efs2_3", "fs2_stp", "fs2_ack", "", parent="g_fs2")

    # ==========================================================================
    # ZONE 4-A / 4-B: TurtleBot4 실제 주요 노드 4개 (핵심: create3 + turtlebot4_bringup)
    # ==========================================================================
    build_tb4_zone(d, "z_amr1", "4-A. AMR 1 (R1 · robot3 · 192.168.107.103 · DOMAIN 3)", "tb1", 3980, 96, 1490, is_r1=True)
    build_tb4_zone(d, "z_amr2", "4-B. AMR 2 (R2 · robot11 · 192.168.107.111 · DOMAIN 4)", "tb2", 3980, 1620, 1240, is_r1=False)

    # ==========================================================================
    # CROSS-ZONE EDGES — Explicit [통신 방식] + 채널 + 데이터 구조 (0 node crossings!)
    # ==========================================================================

    # --- Corridor 1 (x = 780 .. 1120, 340px) : UI <-> PC 3 ---
    # Unique x lanes: 806, 834, 862, 890, 918, 946, 974, 1002, 1030, 1058, 1086
    d.e("x_p3_ui_push", "p3_ws", "ui_sec_st", "[WS JSON] /ws/dashboard<br>(robot_state_update·alert)", waypoints=[(1602, 130), (806, 130), (806, 217)])
    d.e("x_ui_auth", "p_auth", "au_d_pw", "[REST JSON] POST /api/auth/login|logout", waypoints=[(834, 1018), (834, 221)])
    d.e("x_ui_start", "p_start", "p3_d_st", "[REST JSON] /operator/start-patrol", waypoints=[(862, 1083), (862, 423)])
    d.e("x_ui_evac", "p_evac", "op_d_evac", "[REST JSON] /evacuation-confirm", waypoints=[(890, 1147), (890, 558)])
    d.e("x_ui_hand", "p_hand", "op_d_hand", "[REST JSON] /handover", waypoints=[(918, 1211), (918, 680)])
    d.e("x_ui_cls", "p_close", "op_d_cls", "[REST JSON] /close", waypoints=[(946, 1275), (946, 806)])
    d.e("x_p3_ui_ok", "op_done", "p_tl_ok", "[REST 200 JSON] 처리 결과", waypoints=[(1552, 982), (974, 982), (974, 1358)])
    d.e("x_p3_ui_err", "op_rej", "p_tl_err", "[REST 401/403/409] 거절·미확인", dashed=True, waypoints=[(1270, 1108), (1002, 1108), (1002, 1432)], extra="exitX=0.15;exitY=1;")
    d.e("x_ui_vid", "p_vid", "p3_vid", "[HTTP MJPEG] GET /stream/{id}", waypoints=[(1030, 1507), (1030, 1219)])
    d.e("x_ui_evid", "p_evid", "p3_d_evid", "[REST JPEG] GET /snapshots/{id}", waypoints=[(1058, 1571), (1058, 1316)])
    d.e("x_ui_hold", "p_hold", "p3_d_hb", "[REST JSON] /operator/safe-hold", dashed=True, waypoints=[(1086, 1639), (1086, 1492)])
    # DB OUT -> UI (GET /api/events · GET /api/downtime)
    d.e("x_db_ui_rd", "g_db", "p_db_rd", "[REST JSON] GET /api/events · /downtime<br>(VIEW · history · downtime 조회)", waypoints=[(1086, 2257), (1086, 1721)], extra="exitX=0;exitY=0.42;")

    # --- Corridor 2 (x = 2080 .. 2520, 440px) : PC 3 <-> PC 1 / PC 2 ---
    # 16 unique x lanes (24px apart): 2104 .. 2464
    d.e("x_p3_st1", "p3_st_tx", "r1_d_st", "[WS JSON] start_patrol (R1)", waypoints=[(1378, 374), (2104, 374), (2104, 146), (2883, 146)], extra="exitX=0.35;exitY=0;")
    d.e("x_p3_st2", "p3_st_tx", "r2_d_st", "[WS JSON] start_patrol (R2)", waypoints=[(1451, 384), (2128, 384), (2128, 1670), (2883, 1670)], extra="exitX=0.70;exitY=0;")
    d.e("x_tel1", "r1_pat", "p3_ws", "[WS JSON] telemetry (R1 0.2s)", waypoints=[(3458, 136), (2152, 136), (2152, 167)], extra="entryX=1;entryY=0.30;")
    d.e("x_tel2", "r2_pat", "p3_ws", "[WS JSON] telemetry (R2 0.2s)", waypoints=[(3458, 1658), (2176, 1658), (2176, 189)], extra="entryX=1;entryY=0.70;")
    d.e("x_v1_inc", "v1_tx", "p3_inc", "[WS+REST multipart] incident + JPEG", waypoints=[(2200, 374), (2200, 240)], extra="entryX=1;entryY=0.20;")
    d.e("x_p3_dp1", "p3_inc", "d1_go", "[WS JSON] dispatch_emergency (R1)", waypoints=[(2224, 264), (2224, 644)], extra="exitX=1;exitY=0.62;")
    d.e("x_p3_dp2", "p3_inc", "d2_go", "[WS JSON] dispatch_emergency (R2)", waypoints=[(2248, 277), (2248, 1914)], extra="exitX=1;exitY=0.84;")
    d.e("x_v2_ev", "v2_ev", "p3_rel", "[WS JSON] evade_signal (R2 ≤0.5s)", waypoints=[(2272, 2162), (2272, 317)], extra="entryX=1;entryY=0.22;")
    d.e("x_p3_ev", "p3_rel", "e1_rx", "[WS JSON] evade_command (→R1)", waypoints=[(2296, 349), (2296, 894)], extra="exitX=1;exitY=0.78;")
    d.e("x_e1_cnt", "e1_tx", "g_db", "[WS+REST] person_count + JPEG", waypoints=[(3124, 894), (3124, 1062), (2320, 1062), (2320, 2140)])
    d.e("x_p3_rt1", "op_cls_ok", "rt1_cmd", "[WS JSON] return_dock (R1)", waypoints=[(2344, 796), (2344, 1153)], extra="exitX=1;exitY=0.30;")
    d.e("x_p3_rt2", "op_cls_ok", "rt2_cmd", "[WS JSON] return_dock (R2)", waypoints=[(2368, 817), (2368, 2419)], extra="exitX=1;exitY=0.72;")
    d.e("x_rt_ack1", "rt1_ack", "op_d_ack", "[WS JSON] mission_ack (R1)", waypoints=[(3212, 1300), (2392, 1300), (2392, 872), (1238, 872)], extra="entryX=0.35;entryY=0;")
    d.e("x_rt_ack2", "rt2_ack", "op_d_ack", "[WS JSON] mission_ack (R2)", waypoints=[(3212, 2560), (2416, 2560), (2416, 886), (1284, 886)], extra="entryX=0.68;entryY=0;")
    d.e("x_p3_hd1", "p3_hold_tx", "fs1_d", "[WS JSON] safe_hold (R1)", dashed=True, waypoints=[(1450, 1552), (2440, 1552), (2440, 1390)], extra="exitX=0.35;exitY=1;")
    d.e("x_p3_hd2", "p3_hold_tx", "fs2_d", "[WS JSON] safe_hold (R2)", dashed=True, waypoints=[(1519, 1568), (2464, 1568), (2464, 2654)], extra="exitX=0.68;exitY=1;")

    # --- Corridor 3 (x = 3660 .. 3980, 320px) : PC 1 <-> AMR 1 & PC 2 <-> AMR 2 (ROS 2 DDS) ---
    # Unique x lanes in Corridor 3: 3710, 3760, 3810, 3860, 3910
    # R1 <-> AMR 1 (DOMAIN 3)
    d.e("x_r1_cam", "tb1_oak_b", "v1_det", "[ROS2 Topic] /oakd/rgb/compressed<br>(sensor_msgs/CompressedImage)")
    d.e("x_r1_lid", "tb1_lid_b", "n1_am", "[ROS2 Topic] /scan<br>(sensor_msgs/LaserScan)", waypoints=[(3710, 669), (3710, 629)])
    d.e("x_r1_sns", "tb1_c3_sns", "r1_pat", "[ROS2 Topic] /odom · /battery_state · /dock_status", waypoints=[(3760, 825), (3760, 195)])
    d.e("x_r1_drv", "n1_cm", "tb1_c3_drv", "[ROS2 Topic] /cmd_vel<br>(geometry_msgs/Twist)", waypoints=[(3810, 1000), (3810, 894)])
    d.e("x_r1_dck", "r1_end", "tb1_c3_dck", "[ROS2 Action] /dock · /undock<br>(irobot_create_msgs/action)", waypoints=[(3860, 1153), (3860, 956)])
    d.e("x_r1_aud", "fs1_ack", "tb1_c3_aud", "[ROS2 Topic] /cmd_vel=0 · /cmd_audio<br>(WARN 유도 / EVAC 사이렌)", dashed=True, waypoints=[(3910, 1390), (3910, 1012)])

    # R2 <-> AMR 2 (DOMAIN 4)
    d.e("x_r2_lid", "tb2_lid_b", "n2_am", "[ROS2 Topic] /scan<br>(sensor_msgs/LaserScan)", waypoints=[(3710, 1921), (3710, 1899)])
    d.e("x_r2_cam", "tb2_oak_b", "v2_trk", "[ROS2 Topic] /oakd/rgb/compressed<br>(CompressedImage)", waypoints=[(3760, 2135), (3760, 2070), (2901, 2070)])
    d.e("x_r2_sns", "tb2_c3_sns", "r2_pat", "[ROS2 Topic] /odom · /battery_state · /dock_status", waypoints=[(3810, 2289), (3810, 1719)])
    d.e("x_r2_drv", "n2_cm", "tb2_c3_drv", "[ROS2 Topic] /cmd_vel<br>(geometry_msgs/Twist)", waypoints=[(3860, 2270), (3860, 2358)])
    d.e("x_r2_dck", "r2_end", "tb2_c3_dck", "[ROS2 Action] /dock · /undock<br>(irobot_create_msgs/action)", waypoints=[(3910, 2419), (3910, 2420)])
    d.e("x_r2_aud", "fs2_ack", "tb2_c3_aud", "[ROS2 Topic] /cmd_vel=0 · /cmd_audio<br>(WARN 비프 / EVAC 사이렌)", dashed=True, waypoints=[(3944, 2654), (3944, 2476)])

    repo_root = Path(__file__).resolve().parents[2]
    d.save_and_verify(repo_root / "docs" / "diagrams" / "amr_lifecycle_architecture.drawio")


if __name__ == "__main__":
    build()
