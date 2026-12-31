"""
=============================================================================
[파일 역할] 상공 영상과 R2 센서 녹화를 사건 시각에 맞춰 합성한다.
[소속 파트] robot / simulation
[핵심 로직] 주행 검증 → 프레임 대응 → 음표 정렬 → 영상 변환
[입출력 계약] 입력은 전체 주행 raw 폴더다.
             출력은 로컬 MP4다.
[의존성/참고] Pillow, ffmpeg, Noto Sans CJK
             인터페이스 계약 V1.1 §2·3.1, SDD §4.3
[실행 조건] 실물은 관측 전용이며 모의 주행은 로컬 도메인 82·83에 한정한다.
=============================================================================
"""

import csv
import json
import os
import shutil
import subprocess
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ff = (
    os.getenv("FFMPEG")
    or shutil.which("ffmpeg")
    or next(
        (Path.home() / ".cache/rokey-demo-v1/imageio_ffmpeg/binaries").glob(
            "ffmpeg-linux*"
        ),
        None,
    )
)
if not ff:
    raise SystemExit("FFMPEG 환경 변수에 ffmpeg 실행 파일 경로를 지정하세요.")
f = Path(sys.argv[1])
if not (f / "frames").is_dir():
    raise SystemExit("전체 주행 녹화 폴더를 확인하세요.")
out = f / "AMR_Full_Gazebo.mp4"


def read(k):
    """이 실행에 해당하는 JSON만 불러온다."""
    return json.loads((f / (k + ".json")).read_text())


nav, res, pc, r1, r2, sounds = [
    read(k) for k in ["navigation", "result", "pc3", "r1", "r2", "audio"]
]
assert (
    nav["passed"]
    and res["passed"]
    and pc["received"] == r2["sent"]
    and pc["forwarded"] == r1["received"]
)
a = res["audio"]
trigger = a["evac_s"]
approved = nav["stop_s"]
last_end = sounds[-1]["sim_s"] + sum(ms for _, ms in sounds[-1]["notes"]) / 1000
frames = f / "frames"


def seq(key):
    """카메라별 프레임을 시뮬레이션 초 단위로 정렬한다."""
    return sorted((float(x.stem[4:]), x) for x in frames.glob(key + "_*"))


tops = seq("top")
rgbs = seq("rgb")
rows = [json.loads(l) for l in (f / "measurements.jsonl").read_text().splitlines()]
with (f / "path.csv").open() as stream:
    path = list(csv.DictReader(stream))
xy = {
    i: np.array(
        [
            [float(s[k]) for k in ("truth_s", "x", "y", "speed")]
            for s in path
            if s["robot"] == i
        ]
    )
    for i in ["R1", "R2"]
}
car = np.loadtxt(f / "truth.csv", delimiter=",")
start = max(tops[0][0], rgbs[0][0], min(x[0, 0] for x in xy.values()) - 0.38)
end = min(tops[-1][0], rgbs[-1][0], approved + 3.1)
incident = nav["detected_s"]
warn = nav["beeps"][0]
deployed = max(q[-1][0] for q in nav["acks"].values())
move = res["started"]
risk = res["detected_s"]
relay = max(trigger, risk + res["frame_to_r1_ms"] / 1000)
toc = [
    0,
    incident - start,
    warn - start,
    deployed - start,
    move - start,
    risk - start,
    trigger - start,
    approved - start,
    end - start,
]
print(toc, "frames", len(rgbs), len(tops), flush=True)
W, Ht = 1728, 1080
bg = "#091726"
white = "#F0F6FD"
dim = "#A9BDD1"
muted = "#748EA6"
mint = "#62E6CD"
blue = "#5DBBFF"
red = "#FF806E"
line = "#2A4257"
amber = "#FFC15C"


@lru_cache(None)
def font(size, bold):
    """크기와 굵기에 맞는 한글 글꼴을 재사용한다."""
    return ImageFont.truetype(
        "/usr/share/fonts/opentype/noto/NotoSansCJK-"
        + ("Bold" if bold else "Regular")
        + ".ttc",
        size,
        index=1,
    )


def tx(x, y, s, n, c=white, anchor="lm", b=True):
    """지정 좌표에 정렬 기준에 맞춰 문자열을 그린다."""
    d.text((x, y), s, font=font(n, b), fill=c, anchor=anchor)


def tag(x, y, s, c, lead=0):
    """화면 안에 라벨과 연결선을 그린다."""
    w = d.textlength(s, font=font(21, True)) / 2 + 15
    x = min(W - 65 - w, max(65 + w, x))
    d.rounded_rectangle((x - w, y - 20, x + w, y + 20), 7, fill=bg)
    if lead:
        d.line((x, y + 20, x, y + 20 + lead), fill=c, width=2)
    tx(x, y - 1, s, 21, c, "mm")


def photo(group, t):
    """가장 가까운 시각의 영상을 고르고 누락이 크면 중단한다."""
    stamp, p = min(group, key=lambda pair: abs(pair[0] - t))
    assert abs(t - stamp) < 0.18, (t, stamp)
    return Image.open(p).convert("RGB"), stamp


def val(q, s):
    """누락값은 대시로 표시하고 수치에 단위를 붙인다."""
    return "—" if q is None else f"{max(q, 0):.2f} {s}"


def point(x, y, z):
    """상공 카메라의 화각과 높이로 물체의 화면 좌표를 구한다."""
    k = 800 / (np.tan(1.345 / 2) * (5.4 - z))
    return 864 + x * k, 320 - (y + 0.47) * k + TOP - CROP


CROP = 110
TOP = 146
n = round((end - start) * 12)
proc = subprocess.Popen(
    [
        str(ff),
        "-y",
        "-loglevel",
        "error",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{W}x{Ht}",
        "-r",
        "12",
        "-i",
        "-",
        "-ss",
        str(start),
        "-i",
        str(f / "R2.wav"),
        "-t",
        str(n / 12),
        "-c:a",
        "aac",
        "-b:a",
        "128k",
        "-c:v",
        "libx264",
        "-r",
        "24",
        "-pix_fmt",
        "yuv420p",
        "-threads",
        "6",
        "-crf",
        "16",
        "-preset",
        "veryfast",
        "-movflags",
        "+faststart",
        str(out),
    ],
    stdin=subprocess.PIPE,
)
for j in range(n):
    t = start + j / 12
    canvas = Image.new("RGB", (W, Ht), bg)
    d = ImageDraw.Draw(canvas)
    img, stamp = photo(tops, t)
    src, rt = photo(rgbs, t)
    r = min(rows, key=lambda e: abs(e["sim_s"] - rt))
    if abs(r["sim_s"] - rt) > 0.01:
        r = {}
    alert = trigger <= t < approved
    ink = red if alert else amber if warn <= t < approved else mint
    tx(64, 48, "AMR 2대의 순찰과 2차 사고 예방", 36)
    tx(
        1664,
        48,
        f"Gazebo   /   AMR 교육장      •      1배속      {t - start:05.2f} s",
        23,
        dim,
        "rm",
    )
    steps = [
        (start, "갓길 순찰"),
        (incident, "사고 감지 · 비상 배치"),
        (warn, "R2 후방 경고"),
        (move, "차량 접근"),
        (relay, "긴급 사이렌 · R1 수신"),
        (approved, "종료 승인"),
    ]
    for i, (when, text) in enumerate(steps):
        x = 64 + 268 * i
        active = when <= t and (i == len(steps) - 1 or t < steps[i + 1][0])
        c = ink if active else white if t >= when else muted
        tx(x, 99, f"{i + 1:02d}   {text}", 21, c)
        d.rectangle(
            (x, 125, x + 257, 128),
            fill=ink if active else "#427A80" if when <= t else line,
        )
    canvas.paste(img.crop((0, CROP, 1600, 540)), (64, TOP))
    xcar = np.interp(stamp, car[:, 0], car[:, 1])
    ycar = nav["incident"]["y"]
    for x, txt, c in [
        (
            xcar,
            "후속 차량"
            if t < move
            else "접근 차량"
            if t < res["stop"]
            else "후속 차량 정차",
            red,
        ),
        (nav["incident"]["x"], "사고 차량" if t >= incident else "정지 차량", white),
    ]:
        xx, yy = point(x, ycar, 0.22)
        tag(xx, yy - 85, txt, c, 28)
    pos = {}
    for name, arr in xy.items():
        x, y, v = (np.interp(stamp, arr[:, 0], col) for col in arr.T[1:])
        pos[name] = (x, y, v)
        xx, yy = point(x, y, 0.33)
        tag(
            xx, yy + 61 if y > -0.86 else yy - 65, name, blue if name == "R1" else amber
        )
    tx(64, 620, "R2    /    OAK-D 모의 영상", 24)
    tx(544, 620, "RGB-D     12 Hz", 18, dim, "rm")
    if "box" in r:
        x, y, w, h = r["box"]
        ImageDraw.Draw(src).rectangle(
            (x - 4, y - 4, x + w + 4, y + h + 4),
            outline=red if alert else mint,
            width=3,
        )
    canvas.paste(src.resize((480, 360), Image.Resampling.LANCZOS), (64, 657))
    tx(594, 620, "주행 및 경고 상태", 24)
    tx(
        1664,
        620,
        "R2   /   "
        + (
            "발행 중지"
            if t >= approved
            else "긴급 사이렌"
            if alert
            else "일반 경고음"
            if t >= warn
            else "경고 대기"
        ),
        23,
        ink,
        "rm",
    )
    d.line((594, 655, 1664, 655), fill=line, width=2)
    if t < incident:
        title = "R1이 앞장서고 R2가 간격을 유지하며 순찰"
        sub = "갓길을 따라 이동하며 R1 라이다로 정지 차량을 확인합니다."
    elif t < incident + 2:
        title = "R1이 사고차 감지  ·  두 순찰 목표 취소"
        sub = "모의 관제가 같은 사건 번호로 두 로봇에 비상 목표를 보냈습니다."
    elif t < warn:
        title = "R1은 사고차 앞으로, R2는 뒤로 이동"
        sub = "R1은 갓길로 사고차를 지난 뒤 같은 차로에 진입합니다."
    elif t < deployed:
        title = "R2 도착  ·  일반 경고음 시작"
        sub = "R2는 후속 차량을 감시하고, R1은 사고차를 향해 정렬합니다."
    elif t < move:
        title = "두 로봇 배치 완료"
        sub = "R1은 사고차를, R2는 후속 차량을 바라봅니다."
    elif t < relay:
        title = "후속 차량 접근  ·  R2가 충돌 예상 시간 계산"
        sub = "연속 깊이 영상의 거리 변화로 접근 속도와 TTC를 추정합니다."
    elif t < approved:
        title = f"위험 감지  ·  TTC {res['ttc_s']:.2f}초에 긴급 사이렌 전환"
        sub = (
            "R2가 모의 관제에 위험 신호를 보내고 R1이 회피 명령을 받았습니다."
            if t < res["stop"] + 0.35
            else "후속 차량이 정차해도 해당 사건의 종료 승인까지 사이렌을 유지합니다."
        )
    else:
        title = "관제 종료 승인  ·  R2 경고 해제"
        sub = (
            "마지막으로 보낸 음표를 재생하고 있습니다."
            if t < last_end
            else "같은 사건 번호의 종료 승인을 받고 R2가 경고음 발행을 멈췄습니다."
        )
    tx(594, 702, title, 34, ink)
    tx(594, 760, sub, 24, white, "lm", False)
    if t < warn:
        items = [
            ("R1 주행 속도", val(pos["R1"][2], "m/s")),
            ("R2 주행 속도", val(pos["R2"][2], "m/s")),
            (
                "로봇 간 직선거리",
                val(np.hypot(*(np.array(pos["R1"]) - pos["R2"])[:2]), "m"),
            ),
        ]
    else:
        items = [
            ("후속 차량 간격", val(r.get("gap_m"), "m")),
            ("접근 속도", val(r.get("speed_mps"), "m/s")),
            ("충돌 예상 시간   TTC", val(r.get("ttc_sec"), "s")),
        ]
    for i, (key, value) in enumerate(items):
        x = 594 + 367 * i
        tx(x, 829, key, 21, dim)
        tx(x, 879, value, 34, red if i == 2 and alert and r.get("ttc_sec") else white)
    d.line((594, 931, 1664, 931), fill=line, width=2)
    if t < relay:
        tx(594, 980, "위험 신호 경로", 21, dim)
        tx(
            1664,
            980,
            "R2 감지     →     모의 관제 중계     →     R1 수신 대기",
            24,
            dim,
            "rm",
        )
    else:
        tx(594, 961, "R2    →    모의 관제    →    R1 수신 완료", 23, mint)
        tx(1664, 961, f"로컬 중계   {res['relay_ms']:.2f} ms", 21, mint, "rm")
        tx(
            594,
            1002,
            f"{r1['received']['event_id']}      /      evade_signal     →     evade_command",
            20,
            dim,
        )
        tx(1664, 1002, "WebSocket", 20, dim, "rm")
    proc.stdin.write(canvas.tobytes())
proc.stdin.close()
if proc.wait():
    raise RuntimeError("영상 변환 실패")
print(out)
