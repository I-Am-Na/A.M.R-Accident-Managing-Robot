#!/usr/bin/env python3
"""
draw.io (.drawio) XML -> 순백색 배경 고해상도 PNG 렌더러
사용법:
    python docs/diagrams/render_drawio_png.py docs/diagrams/amr_lifecycle_architecture.drawio docs/images/amr_lifecycle_architecture.png
"""

import html
import math
import os
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

S = 2  # 2x supersampling

FONT_REG_LIST = [
    r"C:\Windows\Fonts\malgun.ttf",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/nanum/NanumGothic.ttf",
]
FONT_BOLD_LIST = [
    r"C:\Windows\Fonts\malgunbd.ttf",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf",
]

FONT_REG = next(p for p in FONT_REG_LIST if os.path.exists(p))
FONT_BOLD = next(p for p in FONT_BOLD_LIST if os.path.exists(p))

_font_cache = {}


def get_font(size: float, bold: bool = False):
    key = (int(round(size * S)), bold)
    if key not in _font_cache:
        _font_cache[key] = ImageFont.truetype(FONT_BOLD if bold else FONT_REG, key[0])
    return _font_cache[key]


def sc(v: float) -> int:
    return int(round(v * S))


def parse_style(style_str: str) -> dict[str, str]:
    res = {}
    for part in style_str.split(";"):
        if not part:
            continue
        if "=" in part:
            k, v = part.split("=", 1)
            res[k.strip()] = v.strip()
        else:
            res[part.strip()] = "1"
    return res


def clean_html_lines(val: str) -> list[tuple[str, bool]]:
    """Returns list of (text, is_small)."""
    if not val:
        return []
    val = html.unescape(val)
    raw_lines = re.split(r"<br\s*/?>|\n", val)
    out = []
    for ln in raw_lines:
        is_small = "<small>" in ln
        txt = re.sub(r"<[^>]+>", "", ln).strip()
        if txt:
            out.append((txt, is_small))
    return out


def draw_dashed_line(draw, p1, p2, color, width=2, dash=8, gap=5):
    x1, y1 = sc(p1[0]), sc(p1[1])
    x2, y2 = sc(p2[0]), sc(p2[1])
    dx, dy = x2 - x1, y2 - y1
    dist = math.hypot(dx, dy)
    if dist < 1:
        return
    ux, uy = dx / dist, dy / dist
    pos = 0.0
    d_len, g_len = sc(dash), sc(gap)
    w = max(1, sc(width))
    while pos < dist:
        end = min(pos + d_len, dist)
        draw.line([(x1 + ux * pos, y1 + uy * pos), (x1 + ux * end, y1 + uy * end)], fill=color, width=w)
        pos += d_len + g_len


def draw_arrow(draw, p_from, p_to, color, size=9):
    dx = p_to[0] - p_from[0]
    dy = p_to[1] - p_from[1]
    dist = math.hypot(dx, dy)
    if dist < 1e-3:
        return
    ux, uy = dx / dist, dy / dist
    tx, ty = sc(p_to[0]), sc(p_to[1])
    sz = sc(size)
    hw = sz * 0.55
    px, py = -uy, ux
    pts = [
        (tx, ty),
        (tx - ux * sz + px * hw, ty - uy * sz + py * hw),
        (tx - ux * sz - px * hw, ty - uy * sz - py * hw),
    ]
    draw.polygon(pts, fill=color)


def draw_multiline_text(draw, box, lines, base_size, bold, color, align="center", valign="middle"):
    if not lines:
        return
    x0, y0, x1, y1 = box
    line_specs = []
    total_h = 0
    for txt, is_small in lines:
        fs = max(9.5, base_size - 1.5) if is_small else base_size
        fnt = get_font(fs, bold=(bold and not is_small))
        bb = draw.textbbox((0, 0), txt, font=fnt)
        tw = (bb[2] - bb[0]) / S
        th = (bb[3] - bb[1]) / S
        lh = th + 4
        line_specs.append((txt, fnt, tw, th, lh))
        total_h += lh
    total_h -= 4

    if valign == "top":
        cy = y0 + 6
    else:
        cy = (y0 + y1 - total_h) / 2

    for txt, fnt, tw, th, lh in line_specs:
        if align == "left":
            tx = x0 + 10
        elif align == "right":
            tx = x1 - tw - 10
        else:
            tx = (x0 + x1 - tw) / 2
        draw.text((sc(tx), sc(cy)), txt, font=fnt, fill=color)
        cy += lh


def render_drawio(in_path: Path, out_path: Path):
    tree = ET.parse(in_path)
    model = tree.find(".//mxGraphModel")
    W = int(float(model.attrib.get("pageWidth", 3520)))
    H = int(float(model.attrib.get("pageHeight", 2140)))
    bg = model.attrib.get("background", "#FFFFFF")
    if bg in ("none", "transparent", ""):
        bg = "#FFFFFF"

    cells_list = model.findall(".//mxCell")
    cells = {c.attrib["id"]: c for c in cells_list}

    def abs_box(cid: str):
        c = cells[cid]
        g = c.find("mxGeometry")
        x = float(g.attrib.get("x", 0))
        y = float(g.attrib.get("y", 0))
        w = float(g.attrib.get("width", 0))
        h = float(g.attrib.get("height", 0))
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

    img = Image.new("RGB", (W * S, H * S), bg)
    draw = ImageDraw.Draw(img)

    # 1. Render all vertices in document order (respects z-order / container nesting)
    for c in cells_list:
        if c.attrib.get("vertex") != "1":
            continue
        cid = c.attrib["id"]
        st = parse_style(c.attrib.get("style", ""))
        x0, y0, x1, y1 = abs_box(cid)
        w, h = x1 - x0, y1 - y0
        fill = st.get("fillColor", "#FFFFFF")
        if fill == "none":
            fill = None
        stroke = st.get("strokeColor", "#111827")
        if stroke == "none":
            stroke = None
        sw = float(st.get("strokeWidth", 1.5))
        dashed = st.get("dashed") == "1"
        font_color = st.get("fontColor", "#111827")
        font_size = float(st.get("fontSize", 11.5))
        bold = st.get("fontStyle", "0") in ("1", "3")
        align = st.get("align", "center")
        lines = clean_html_lines(c.attrib.get("value", ""))

        if "swimlane" in st:
            start_sz = float(st.get("startSize", 30))
            # Body white background + border
            draw.rectangle([sc(x0), sc(y0), sc(x1), sc(y1)], fill="#FFFFFF", outline=stroke, width=max(1, sc(sw)))
            # Header fill
            if fill:
                draw.rectangle([sc(x0), sc(y0), sc(x1), sc(y0 + start_sz)], fill=fill, outline=stroke, width=max(1, sc(sw)))
            if dashed and stroke:
                draw_dashed_line(draw, (x0, y0), (x1, y0), stroke, sw)
                draw_dashed_line(draw, (x0, y1), (x1, y1), stroke, sw)
                draw_dashed_line(draw, (x0, y0), (x0, y1), stroke, sw)
                draw_dashed_line(draw, (x1, y0), (x1, y1), stroke, sw)
            draw_multiline_text(draw, (x0, y0, x1, y0 + start_sz), lines, font_size, bold, font_color, align="center")

        elif "rhombus" in st:
            mx, my = (x0 + x1) / 2, (y0 + y1) / 2
            pts = [(sc(mx), sc(y0)), (sc(x1), sc(my)), (sc(mx), sc(y1)), (sc(x0), sc(my))]
            draw.polygon(pts, fill=fill, outline=stroke)
            if stroke:
                for i in range(4):
                    draw.line([pts[i], pts[(i + 1) % 4]], fill=stroke, width=max(1, sc(sw)))
            draw_multiline_text(draw, (x0, y0, x1, y1), lines, font_size, bold, font_color, align="center")

        elif "ellipse" in st:
            draw.ellipse([sc(x0), sc(y0), sc(x1), sc(y1)], fill=fill, outline=stroke, width=max(1, sc(sw)))
            draw_multiline_text(draw, (x0, y0, x1, y1), lines, font_size, bold, font_color, align="center")

        elif st.get("shape") == "cylinder3":
            cap = float(st.get("size", min(18.0, h * 0.16)))
            valign = st.get("verticalAlign", "middle")
            # Cylinder body + bottom arc + top oval (unmistakable DB cylinder!)
            draw.ellipse([sc(x0), sc(y1 - cap), sc(x1), sc(y1)], fill=fill, outline=stroke, width=max(1, sc(sw)))
            draw.rectangle([sc(x0), sc(y0 + cap / 2), sc(x1), sc(y1 - cap / 2)], fill=fill, outline=None)
            if stroke:
                draw.line([(sc(x0), sc(y0 + cap / 2)), (sc(x0), sc(y1 - cap / 2))], fill=stroke, width=max(1, sc(sw)))
                draw.line([(sc(x1), sc(y0 + cap / 2)), (sc(x1), sc(y1 - cap / 2))], fill=stroke, width=max(1, sc(sw)))
            # Top oval cap with subtle shading
            top_fill = "#E5E7EB" if h > 150 else fill
            draw.ellipse([sc(x0), sc(y0), sc(x1), sc(y0 + cap)], fill=top_fill, outline=stroke, width=max(1, sc(sw)))
            if valign == "top":
                draw_multiline_text(draw, (x0, y0 + cap + 4, x1, y0 + cap + 34), lines, font_size, bold, font_color, align="center", valign="middle")
            else:
                draw_multiline_text(draw, (x0, y0 + cap, x1, y1 - cap / 2), lines, font_size, bold, font_color, align="center", valign="middle")

        elif "text" in st:
            if fill:
                draw.rectangle([sc(x0), sc(y0), sc(x1), sc(y1)], fill=fill, outline=stroke, width=max(1, sc(sw)) if stroke else 0)
            draw_multiline_text(draw, (x0, y0, x1, y1), lines, font_size, bold, font_color, align=align)

        else:
            radius = 10 if st.get("rounded") == "1" else 0
            if st.get("arcSize") == "50":
                radius = int(min(w, h) / 2)
            if radius > 0:
                draw.rounded_rectangle([sc(x0), sc(y0), sc(x1), sc(y1)], radius=sc(radius), fill=fill, outline=stroke, width=max(1, sc(sw)) if stroke else 0)
            else:
                draw.rectangle([sc(x0), sc(y0), sc(x1), sc(y1)], fill=fill, outline=stroke, width=max(1, sc(sw)) if stroke else 0)
            draw_multiline_text(draw, (x0, y0, x1, y1), lines, font_size, bold, font_color, align=align)

    # 2. Render all edges on top
    for c in cells_list:
        if c.attrib.get("edge") != "1":
            continue
        src_id = c.attrib.get("source")
        tgt_id = c.attrib.get("target")
        if src_id not in cells or tgt_id not in cells:
            continue
        st = parse_style(c.attrib.get("style", ""))
        stroke = st.get("strokeColor", "#1F2937")
        sw = float(st.get("strokeWidth", 1.5))
        dashed = st.get("dashed") == "1"
        bidir = st.get("startArrow") == "classic"

        sb = abs_box(src_id)
        tb = abs_box(tgt_id)
        scx, scy = (sb[0] + sb[2]) / 2, (sb[1] + sb[3]) / 2
        tcx, tcy = (tb[0] + tb[2]) / 2, (tb[1] + tb[3]) / 2

        g = c.find("mxGeometry")
        arr = g.find("Array") if g is not None else None
        pox, poy = parent_offset(c.attrib.get("parent", "1"))
        wps = []
        if arr is not None:
            for pt in arr.findall("mxPoint"):
                wps.append((float(pt.attrib["x"]) + pox, float(pt.attrib["y"]) + poy))

        def resolve_port(box, ref_pt, kx, ky):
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

        if wps:
            p0, s0 = resolve_port(sb, wps[0], "exitX", "exitY")
            pn, sn = resolve_port(tb, wps[-1], "entryX", "entryY")
            pts = [p0]
            if abs(p0[0] - wps[0][0]) > 1 and abs(p0[1] - wps[0][1]) > 1:
                pts.append((wps[0][0], p0[1]) if s0 == "H" else (p0[0], wps[0][1]))
            pts.extend(wps)
            if abs(wps[-1][0] - pn[0]) > 1 and abs(wps[-1][1] - pn[1]) > 1:
                pts.append((wps[-1][0], pn[1]) if sn == "H" else (pn[0], wps[-1][1]))
            pts.append(pn)
        else:
            p0, _ = resolve_port(sb, (tcx, tcy), "exitX", "exitY")
            pn, _ = resolve_port(tb, (scx, scy), "entryX", "entryY")
            if abs(p0[1] - pn[1]) < 15:
                mid_y = (p0[1] + pn[1]) / 2
                pts = [(p0[0], mid_y), (pn[0], mid_y)]
            elif abs(p0[0] - pn[0]) < 15:
                mid_x = (p0[0] + pn[0]) / 2
                pts = [(mid_x, p0[1]), (mid_x, pn[1])]
            else:
                mid_x = (p0[0] + pn[0]) / 2
                pts = [p0, (mid_x, p0[1]), (mid_x, pn[1]), pn]

        # Draw segments
        for i in range(len(pts) - 1):
            if dashed:
                draw_dashed_line(draw, pts[i], pts[i + 1], stroke, sw)
            else:
                draw.line([(sc(pts[i][0]), sc(pts[i][1])), (sc(pts[i + 1][0]), sc(pts[i + 1][1]))], fill=stroke, width=max(1, sc(sw)))

        draw_arrow(draw, pts[-2], pts[-1], stroke, size=9)
        if bidir:
            draw_arrow(draw, pts[1], pts[0], stroke, size=9)

        # Edge Label placed at midpoint of longest segment
        lines = clean_html_lines(c.attrib.get("value", ""))
        if lines:
            best_i = max(range(len(pts) - 1), key=lambda i: math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]))
            lx = (pts[best_i][0] + pts[best_i + 1][0]) / 2
            ly = (pts[best_i][1] + pts[best_i + 1][1]) / 2
            fnt = get_font(10.0, bold=False)
            max_tw = 0
            for txt, _ in lines:
                bb = draw.textbbox((0, 0), txt, font=fnt)
                max_tw = max(max_tw, (bb[2] - bb[0]) / S)
            bw = max_tw + 10
            bh = len(lines) * 15 + 6
            draw.rectangle([sc(lx - bw / 2), sc(ly - bh / 2), sc(lx + bw / 2), sc(ly + bh / 2)], fill="#FFFFFF", outline=None)
            draw_multiline_text(draw, (lx - bw / 2, ly - bh / 2, lx + bw / 2, ly + bh / 2), lines, 10.0, False, "#111827", align="center")

    out_img = img.resize((W, H), Image.Resampling.LANCZOS)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_img.save(out_path, "PNG", optimize=True)
    print(f"Exported white-bg PNG: {out_path} ({W}x{H})")


if __name__ == "__main__":
    if len(sys.argv) < 3:
        print("Usage: python render_drawio_png.py <input.drawio> <output.png>")
        sys.exit(1)
    render_drawio(Path(sys.argv[1]), Path(sys.argv[2]))
