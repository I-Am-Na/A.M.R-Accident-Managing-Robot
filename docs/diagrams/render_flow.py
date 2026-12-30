#!/usr/bin/env python3
"""
A.M.R 설계 플로우 다이어그램 렌더러
사용법:
    python docs/diagrams/render_flow.py docs/diagrams/flows/system_overall_flow.json
"""

import json
import math
import os
import sys
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

S = 2  # 2x supersampling for crisp anti-aliased output

# Cross-platform Korean font lookup (Windows + Ubuntu)
FONT_CANDIDATES_REG = [
    r"C:\Windows\Fonts\malgun.ttf",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/nanum/NanumGothic.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
]
FONT_CANDIDATES_BOLD = [
    r"C:\Windows\Fonts\malgunbd.ttf",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
]

def find_font(candidates):
    for p in candidates:
        if os.path.exists(p):
            return p
    raise FileNotFoundError(f"No suitable font found in: {candidates}")

FONT_REG_PATH = find_font(FONT_CANDIDATES_REG)
FONT_BOLD_PATH = find_font(FONT_CANDIDATES_BOLD)

def f(size, bold=False):
    return ImageFont.truetype(FONT_BOLD_PATH if bold else FONT_REG_PATH, int(size * S))

def sc(v):
    return int(round(v * S))

def draw_rounded_rect(draw, box, radius, fill=None, outline=None, width=2):
    x0, y0, x1, y1 = [sc(c) for c in box]
    draw.rounded_rectangle([x0, y0, x1, y1], radius=sc(radius), fill=fill, outline=outline, width=sc(width))

def draw_dashed_line(draw, p1, p2, color, width=3, dash=10, gap=7):
    x1, y1 = sc(p1[0]), sc(p1[1])
    x2, y2 = sc(p2[0]), sc(p2[1])
    dx, dy = x2 - x1, y2 - y1
    dist = math.hypot(dx, dy)
    if dist == 0:
        return
    ux, uy = dx / dist, dy / dist
    d_len, g_len = sc(dash), sc(gap)
    pos = 0.0
    w = sc(width)
    while pos < dist:
        end = min(pos + d_len, dist)
        draw.line([(x1 + ux * pos, y1 + uy * pos), (x1 + ux * end, y1 + uy * end)], fill=color, width=w)
        pos += d_len + g_len

def draw_dashed_rounded_rect(draw, box, radius, fill, outline, width=2.5, dash=10, gap=7):
    x0, y0, x1, y1 = box
    if fill:
        draw_rounded_rect(draw, box, radius, fill=fill, outline=None, width=0)
    r = radius
    draw_dashed_line(draw, (x0 + r, y0), (x1 - r, y0), outline, width, dash, gap)
    draw_dashed_line(draw, (x0 + r, y1), (x1 - r, y1), outline, width, dash, gap)
    draw_dashed_line(draw, (x0, y0 + r), (x0, y1 - r), outline, width, dash, gap)
    draw_dashed_line(draw, (x1, y0 + r), (x1, y1 - r), outline, width, dash, gap)
    w = sc(width)
    d = sc(2 * r)
    draw.arc([sc(x0), sc(y0), sc(x0) + d, sc(y0) + d], 180, 270, fill=outline, width=w)
    draw.arc([sc(x1) - d, sc(y0), sc(x1), sc(y0) + d], 270, 360, fill=outline, width=w)
    draw.arc([sc(x1) - d, sc(y1) - d, sc(x1), sc(y1)], 0, 90, fill=outline, width=w)
    draw.arc([sc(x0), sc(y1) - d, sc(x0) + d, sc(y1)], 90, 180, fill=outline, width=w)

def draw_arrowhead(draw, tip, direction, color, size=12):
    tx, ty = sc(tip[0]), sc(tip[1])
    sz = sc(size)
    hw = int(sz * 0.65)
    if direction == "right":
        pts = [(tx, ty), (tx - sz, ty - hw), (tx - sz, ty + hw)]
    elif direction == "left":
        pts = [(tx, ty), (tx + sz, ty - hw), (tx + sz, ty + hw)]
    elif direction == "down":
        pts = [(tx, ty), (tx - hw, ty - sz), (tx + hw, ty - sz)]
    else:
        pts = [(tx, ty), (tx - hw, ty + sz), (tx + hw, ty + sz)]
    draw.polygon(pts, fill=color)

def draw_text(draw, x, y, text, size=17, bold=False, color="#1E293B", align="left"):
    font = f(size, bold=bold)
    bbox = draw.textbbox((0, 0), text, font=font)
    tw = (bbox[2] - bbox[0]) / S
    if align == "right":
        x = x - tw
    elif align == "center":
        x = x - tw / 2
    draw.text((sc(x), sc(y)), text, font=font, fill=color)

EDGE_STYLES = {
    "dds_r1": {"color": "#2563EB", "dashed": False},
    "dds_r2": {"color": "#EA580C", "dashed": False},
    "ws":     {"color": "#7C3AED", "dashed": False},
    "rest":   {"color": "#0F766E", "dashed": False},
    "alert":  {"color": "#DC2626", "dashed": False},
    "opt":    {"color": "#D97706", "dashed": True},
}

def render(spec_path: Path):
    with open(spec_path, "r", encoding="utf-8") as fp:
        spec = json.load(fp)

    lanes = spec["lanes"]
    stages = spec["stages"]
    footer = spec.get("footer_band")

    # Layout constants
    LEFT_MARGIN = 205  # Space for left stage badges
    RIGHT_MARGIN = 48
    LANE_W = 385
    LANE_GAP = 178     # Generous space between swimlanes for protocol/data arrow labels
    TOP_HEADER_H = 176 if len(lanes) <= 3 else 148
    LANE_HEADER_H = 74
    STAGE_GAP = 22
    FOOTER_H = 128 if footer else 0
    BOTTOM_MARGIN = 40

    n_lanes = len(lanes)
    W = LEFT_MARGIN + n_lanes * LANE_W + (n_lanes - 1) * LANE_GAP + RIGHT_MARGIN
    stages_total_h = sum(st.get("height", 240) for st in stages) + STAGE_GAP * max(0, len(stages) - 1)
    SWIMLANE_TOP = TOP_HEADER_H
    SWIMLANE_BOTTOM = SWIMLANE_TOP + LANE_HEADER_H + 18 + stages_total_h + 18
    H = SWIMLANE_BOTTOM + (22 + FOOTER_H if footer else 0) + BOTTOM_MARGIN

    img = Image.new("RGB", (W * S, H * S), "#FFFFFF")
    draw = ImageDraw.Draw(img)

    # ---------------- Header ----------------
    title_size = 34 if n_lanes <= 3 else 40
    draw_text(draw, 48, 28, spec["title"], size=title_size, bold=True, color="#0F172A")
    draw_text(draw, 50, 82 if n_lanes <= 3 else 88, spec["subtitle"], size=18 if n_lanes <= 3 else 19, bold=False, color="#475569")

    # Legend (top right for wide layouts, dedicated row below subtitle for narrow layouts)
    legend_items = [
        ("ROS 2 DDS (D3/D4)", "#2563EB", False),
        ("WebSocket", "#7C3AED", False),
        ("REST / 스냅샷", "#0F766E", False),
        ("긴급 회피 (≤0.5s)", "#DC2626", False),
        ("2단계/검토 중 (점선)", "#D97706", True),
    ]
    lx = W - RIGHT_MARGIN
    ly = 126 if n_lanes <= 3 else 42
    for label, col, is_dash in reversed(legend_items):
        font = f(15, bold=True)
        bbox = draw.textbbox((0, 0), label, font=font)
        tw = (bbox[2] - bbox[0]) / S
        item_w = tw + 46
        lx -= item_w
        if is_dash:
            draw_dashed_line(draw, (lx, ly + 11), (lx + 30, ly + 11), col, width=3.5, dash=6, gap=4)
        else:
            draw.line([(sc(lx), sc(ly + 11)), (sc(lx + 30), sc(ly + 11))], fill=col, width=sc(3.5))
        draw_text(draw, lx + 36, ly + 1, label, size=15, bold=True, color="#334155")
        lx -= 18

    # ---------------- Swimlane Containers (Rounded per execution host) ----------------
    lane_x = {}
    for idx, lane in enumerate(lanes):
        x0 = LEFT_MARGIN + idx * (LANE_W + LANE_GAP)
        x1 = x0 + LANE_W
        lane_x[lane["id"]] = (x0, x1)

        # Full-height rounded swimlane background
        draw_rounded_rect(draw, (x0, SWIMLANE_TOP, x1, SWIMLANE_BOTTOM), 22, fill=lane["bg"], outline=lane["color"], width=2.5)
        # Rounded header banner inside swimlane
        draw_rounded_rect(draw, (x0 + 8, SWIMLANE_TOP + 8, x1 - 8, SWIMLANE_TOP + LANE_HEADER_H), 16, fill=lane["header_bg"], outline=None, width=0)
        draw_text(draw, (x0 + x1) / 2, SWIMLANE_TOP + 16, lane["title"], size=22, bold=True, color=lane["color"], align="center")
        draw_text(draw, (x0 + x1) / 2, SWIMLANE_TOP + 45, lane["subtitle"], size=15, bold=True, color="#475569", align="center")

    # ---------------- Stages & Nodes ----------------
    cur_y = SWIMLANE_TOP + LANE_HEADER_H + 18
    node_boxes = {}

    for st_idx, st in enumerate(stages):
        st_h = st.get("height", 240)
        y0 = cur_y
        y1 = y0 + st_h

        # Subtle horizontal divider + downward stage progression arrow on left
        if st_idx > 0:
            draw_dashed_line(draw, (44, y0 - STAGE_GAP / 2), (W - RIGHT_MARGIN, y0 - STAGE_GAP / 2), "#E2E8F0", width=2, dash=8, gap=8)
            cx = (44 + LEFT_MARGIN - 20) / 2
            draw.line([(sc(cx), sc(y0 - STAGE_GAP - 12)), (sc(cx), sc(y0 + 5))], fill="#64748B", width=sc(3.5))
            draw_arrowhead(draw, (cx, y0 + 13), "down", "#64748B", size=10)

        # Left Stage Pill
        pill_x0, pill_x1 = 44, LEFT_MARGIN - 20
        pill_y0, pill_y1 = y0 + 14, y1 - 14
        draw_rounded_rect(draw, (pill_x0, pill_y0, pill_x1, pill_y1), 16, fill="#F1F5F9", outline="#CBD5E1", width=2)
        draw_text(draw, (pill_x0 + pill_x1) / 2, (pill_y0 + pill_y1) / 2 - 36, st["name"], size=18, bold=True, color="#0F172A", align="center")
        # Wrap state string if needed
        state_parts = st["state"].split(" ")
        if len(st["state"]) > 16:
            mid = len(state_parts) // 2
            l1 = " ".join(state_parts[:mid])
            l2 = " ".join(state_parts[mid:])
            draw_text(draw, (pill_x0 + pill_x1) / 2, (pill_y0 + pill_y1) / 2 + 2, l1, size=13.5, bold=True, color="#475569", align="center")
            draw_text(draw, (pill_x0 + pill_x1) / 2, (pill_y0 + pill_y1) / 2 + 22, l2, size=13.5, bold=True, color="#475569", align="center")
        else:
            draw_text(draw, (pill_x0 + pill_x1) / 2, (pill_y0 + pill_y1) / 2 + 8, st["state"], size=13.5, bold=True, color="#475569", align="center")

        # Draw Nodes inside each lane
        for node in st["nodes"]:
            lx0, lx1 = lane_x[node["lane"]]
            lane_obj = next(l for l in lanes if l["id"] == node["lane"])
            nx0, nx1 = lx0 + 16, lx1 - 16
            ny0, ny1 = y0 + 14, y1 - 14
            node_boxes[node["id"]] = (nx0, ny0, nx1, ny1)

            border_col = "#DC2626" if node.get("highlight") else lane_obj["color"]
            bg_col = "#FFF5F5" if node.get("highlight") else "#FFFFFF"
            if node.get("dashed_note"):
                draw_rounded_rect(draw, (nx0, ny0, nx1, ny1), 15, fill=bg_col, outline=border_col, width=2.2)
            else:
                draw_rounded_rect(draw, (nx0, ny0, nx1, ny1), 15, fill=bg_col, outline=border_col, width=2.2)

            # Node Title
            draw_text(draw, nx0 + 16, ny0 + 16, node["title"], size=18.5, bold=True, color=border_col)
            # Subtle divider under title
            draw.line([(sc(nx0 + 14), sc(ny0 + 48)), (sc(nx1 - 14), sc(ny0 + 48))], fill="#E2E8F0", width=sc(1.5))

            # Node Lines
            for li, line in enumerate(node["lines"]):
                is_opt_line = ("[2단계" in line or "[검토 중" in line or "[점선" in line)
                lcol = "#B45309" if is_opt_line else "#1E293B"
                draw_text(draw, nx0 + 14, ny0 + 60 + li * 42, line, size=15.5, bold=is_opt_line, color=lcol)

        # Draw Edges for this stage
        for edge in st["edges"]:
            b_from = node_boxes[edge["from"]]
            b_to = node_boxes[edge["to"]]
            st_cfg = EDGE_STYLES.get(edge.get("style", "ws"), EDGE_STYLES["ws"])
            col = st_cfg["color"]
            is_dash = st_cfg["dashed"]
            y_off = edge.get("y_offset", 0)
            ey = (b_from[1] + b_from[3]) / 2 + y_off

            going_right = b_to[0] > b_from[0]
            if going_right:
                sx = b_from[2] + 3
                ex = b_to[0] - 3
                dir_end = "right"
                dir_start = "left"
            else:
                sx = b_from[0] - 3
                ex = b_to[2] + 3
                dir_end = "left"
                dir_start = "right"

            # Line
            p_start = (sx + (10 if (edge.get("bidirectional") and going_right) else (-10 if edge.get("bidirectional") else 0)), ey)
            p_end = (ex - (10 if going_right else -10), ey)
            if is_dash:
                draw_dashed_line(draw, p_start, p_end, col, width=3.5, dash=8, gap=6)
            else:
                draw.line([(sc(p_start[0]), sc(p_start[1])), (sc(p_end[0]), sc(p_end[1]))], fill=col, width=sc(3.5))

            draw_arrowhead(draw, (ex, ey), dir_end, col, size=12)
            if edge.get("bidirectional"):
                draw_arrowhead(draw, (sx, ey), dir_start, col, size=12)

            # Edge Label Pill centered in gap
            mid_x = (sx + ex) / 2
            lbl_lines = edge["label"].split("\n")
            max_tw = 0
            for ll in lbl_lines:
                bb = draw.textbbox((0, 0), ll, font=f(12.5, bold=True))
                max_tw = max(max_tw, (bb[2] - bb[0]) / S)
            box_w = max_tw + 14
            box_h = len(lbl_lines) * 18 + 10
            # Place label slightly above arrow line (or below if y_offset > 0)
            if y_off > 0:
                ly0 = ey + 8
            else:
                ly0 = ey - box_h - 8
            draw_rounded_rect(draw, (mid_x - box_w / 2, ly0, mid_x + box_w / 2, ly0 + box_h), 7, fill="#FFFFFF", outline=col, width=1.5)
            for li, ll in enumerate(lbl_lines):
                draw_text(draw, mid_x, ly0 + 4 + li * 18, ll, size=12.5, bold=True, color=col, align="center")

        cur_y = y1 + STAGE_GAP

    # ---------------- Footer Global SAFE_HOLD Band ----------------
    if footer:
        fy0 = SWIMLANE_BOTTOM + 22
        fy1 = fy0 + FOOTER_H
        draw_dashed_rounded_rect(draw, (44, fy0, W - RIGHT_MARGIN, fy1), 18, fill="#FEF2F2", outline="#DC2626", width=3, dash=12, gap=8)
        draw_text(draw, 74, fy0 + 16, footer["title"], size=22, bold=True, color="#B91C1C")
        for li, line in enumerate(footer["lines"]):
            draw_text(draw, 74, fy0 + 54 + li * 30, line, size=17, bold=False, color="#7F1D1D")

    # Downscale with LANCZOS and save
    out_img = img.resize((W, H), Image.Resampling.LANCZOS)
    repo_root = Path(__file__).resolve().parents[2]
    out_path = repo_root / spec["output"]
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_img.save(out_path, "PNG", optimize=True)
    print(f"Rendered: {out_path} ({W}x{H})")

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python docs/diagrams/render_flow.py <flow_spec.json>")
        sys.exit(1)
    render(Path(sys.argv[1]))
