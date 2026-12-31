"""
=============================================================================
[파일 역할] 주행·진단 시계열과 완료된 회차별 통계를 제공한다.
[소속 파트] robot / tools / amr_verifier
[핵심 로직] 기록 읽기 → 판정 → 시나리오별 통계 → 파일 저장
[입출력 계약] 입력은 회차 폴더 또는 수집기 판정 결과다.
             출력은 HTML, JSON, CSV와 진행 정보다.
[의존성/참고] scoring.py, dashboard.html
             인터페이스 계약 V1.1 §2·3.1, SDD §4.3
[실행 조건] 실물은 관측 전용이며 모의 주행은 로컬 도메인 82·83에 한정한다.
=============================================================================
"""

import csv
import json
import math
import time
from statistics import mean

from runner import CASES, ROOT, save
from scoring import evaluate, from_gazebo, read


def series(path):
    """시각·거리·속도·TTC와 정지 상태를 읽는다. 작성 중인 마지막 줄은 다음에 읽는다."""
    if not path.is_file():
        return []
    lines = path.read_text().splitlines()
    rows = []
    for line in lines[-1500:]:
        try:
            m = json.loads(line)
            rows.append(
                [m.get(k) for k in ("sim_s", "gap_m", "speed_mps", "ttc_sec", "risk")]
            )
        except ValueError:
            continue
    return rows


def analyze(folder):
    """회차 폴더를 판정한다. 중단이나 원자료 오류는 통과로 집계하지 않는다."""
    info = read(folder / "run.json")
    case = info["case"]
    raw = folder / "raw"
    run = {
        "case": case,
        "id": folder.name,
        "source": "Gazebo",
        "status": "ERROR",
        "metrics": {},
        "checks": [],
    }
    try:
        if info["execution"] == "CANCELLED":
            run["status"] = "중단"
        elif info["execution"] == "RUNNING":
            run["status"] = "진행 중"
        elif info["execution"] == "OK" or (raw / "result.json").is_file():
            data = from_gazebo(raw, case)
            run.update(evaluate(data))
            if info["execution"] != "OK" and run["status"] == "PASS":
                run["status"] = "ERROR"
            run["coords"] = {
                k: data[k] for k in ["pose", "target", "amcl"] if k in data
            }
            save(folder / "evidence.json", data)
        elif (raw / "navigation.json").exists() and not read(raw / "navigation.json")[
            "passed"
        ]:
            run["status"] = "FAIL"
        if info.get("video", "OK") != "OK":
            run["note"] = "영상 변환 실패 · film.log 확인"
    except (OSError, ValueError, KeyError, TypeError, IndexError, StopIteration) as exc:
        run["note"] = "검증 자료 오류 · " + str(exc)
    if run["status"] == "ERROR":
        run.setdefault("note", "실행 오류 · " + info["execution"])
    run["series"] = series(raw / "measurements.jsonl")
    run["files"] = [
        str(p.relative_to(folder.parent))
        for p in [
            raw / "AMR_Full_Gazebo.mp4",
            raw / "R2.wav",
            raw / "path.csv",
            raw / "events.txt",
            raw / "navigation.json",
            raw / "measurements.jsonl",
            raw / "result.json",
            folder / "evidence.json",
            folder / "console.log",
            folder / "film.log",
        ]
        if p.is_file()
    ]
    run["monitor"] = info.get("monitor")
    for key in ("wall_s", "host_pct"):
        if key in info:
            run["metrics"][key] = info[key]
    if info.get("monitor"):
        attach_health(folder, run)
    return run


def health_rows(folder, live=False):
    """읽는 중인 행은 건너뛰고 실시간 조회는 끝 60초로 제한한다."""
    data = {}
    for role in ("R1", "R2"):
        path = folder / f"health_{role}.jsonl"
        if not path.exists():
            continue
        rows = []
        with path.open("rb") as f:
            if live:
                f.seek(max(0, path.stat().st_size - 120000))
            for line in f:
                try:
                    row = json.loads(line)
                    if isinstance(row, dict) and row.get("role") == role and "t" in row:
                        rows.append(row)
                except (ValueError, UnicodeError):
                    continue
        if rows:
            data[role] = {
                "rows": rows[-60:] if live else rows,
                "stale": live and time.time() - path.stat().st_mtime > 3,
            }
    return data


def attach_health(folder, run):
    """진단 기록 누락은 주행 실패와 구분한다. 단일 회차별 CSV와 보고서를 만든다."""
    data = health_rows(folder)
    run["health"] = data
    expected = {"R1", "R2"} if run["case"] == "full" else {"R2"}
    if run["case"] == "monitor":
        expected = {run["role"]}
    missing = expected - set(data)
    log = folder / "health.log"
    if missing or (
        log.exists() and "관측기 조기 종료" in log.read_text(errors="replace")
    ):
        run["note"] = (
            run.get("note", "") + " 진단 기록 확인 필요 " + " ".join(sorted(missing))
        ).strip()
    if log.exists() and log.stat().st_size:
        run["files"].append(folder.name + "/health.log")
    for role, entry in data.items():
        rows = entry["rows"]
        file = f"health_{role}.csv"
        write_csv(
            folder / file, rows, list(dict.fromkeys(k for row in rows for k in row))
        )
        run["files"].append(folder.name + "/" + file)
        metrics = run["metrics"]
        for key in (
            "observer_cpu",
            "observer_mib",
            "cpu_pct",
            "ram_pct",
            "gpu_pct",
            "scan_hz",
            "odom_hz",
            "rtt_ms",
        ):
            vals = [r[key] for r in rows if r.get(key) is not None]
            if vals:
                metrics[role + "_" + key] = mean(vals)
        nodes = [k for k in rows[0] if k.startswith("lc_")]
        if nodes:
            metrics[role + "_active_s"] = next(
                (r["t"] for r in rows if all(r[k] == "active" for k in nodes)), None
            )


def summary(runs):
    """조건별로 표본 수와 평균, 최대, 최소, 최근접 순위 P95를 계산한다. 실패 값도 포함한다."""
    result = []
    for case in [*CASES, "monitor"]:
        group = [x for x in runs if x["case"] == case]
        keys = sorted(set().union(*(r["metrics"] for r in group)))
        for key in keys:
            values = sorted(
                r["metrics"][key] for r in group if r["metrics"].get(key) is not None
            )
            if values:
                result.append(
                    {
                        "case": case,
                        "metric": key,
                        "n": len(values),
                        "mean": mean(values),
                        "min": min(values),
                        "max": max(values),
                        "p95": values[math.ceil(len(values) * 0.95) - 1],
                    }
                )
    return result


def write_csv(path, rows, keys):
    """사건 번호 등 외부 문자열을 스프레드시트 수식으로 실행하지 않게 한다."""

    def safe(v):
        """수식으로 해석될 수 있는 문자열에 따옴표를 붙여 내보낸다."""
        if isinstance(v, str) and v.lstrip().startswith(("=", "+", "-", "@")):
            return "'" + v
        return round(v, 7) if isinstance(v, float) else v

    tmp = path.with_suffix(".tmp")
    with tmp.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(keys)
        for r in rows:
            writer.writerow([safe(r.get(k)) for k in keys])
    tmp.replace(path)


def render(folder, runs=None):
    """수집 결과 또는 모의 회차를 같은 형식의 보고서로 저장하고 반환한다."""
    if runs is None:
        runs = [analyze(p.parent) for p in sorted(folder.glob("*/run.json"))]
    plan = read(folder / "plan.json") if (folder / "plan.json").exists() else {}
    result = {
        "name": folder.name,
        "runs": runs,
        "plan": plan,
        "stats": summary(runs),
        "cases": {**CASES, "monitor": "실기 진단"},
    }
    rows = [
        {
            **{
                k: r.get(k)
                for k in ["id", "case", "source", "event", "status", "note", "monitor"]
            },
            **r["metrics"],
        }
        for r in runs
    ]
    write_csv(
        folder / "metrics.csv",
        rows,
        list(dict.fromkeys(k for row in rows for k in row)),
    )
    write_csv(
        folder / "summary.csv",
        result["stats"],
        ["case", "metric", "n", "mean", "min", "max", "p95"],
    )
    save(folder / "report.json", result)
    page = (
        (ROOT / "dashboard.html")
        .read_text()
        .replace(
            "/*BOOT*/null",
            json.dumps(result, ensure_ascii=False, allow_nan=False).replace(
                "<", "\\u003c"
            ),
        )
    )
    (folder / "index.html").write_text(page)
    return result


def current(folder):
    """새 데이터가 없는 기동 중에도 상태를 보여 준다."""
    steps = sorted(folder.glob("*/run.json"))
    if not steps:
        return {}
    meta = read(steps[-1])
    raw = steps[-1].parent / "raw"
    log = raw.parent / "console.log"
    text = log.read_text(errors="replace").splitlines() if log.is_file() else []
    phase = "Gazebo 준비"
    for line in text:
        for prefix, label in [
            ("PATROL ", "갓길 순찰"),
            ("DETECTED ", "사고 감지"),
            ("EMERGENCY ", "비상 배치"),
            ("R2 AUDIO WARN", "일반 경고"),
            ("START ", "차량 접근"),
            ("R2 AUDIO EVAC", "긴급 사이렌"),
            ("r1 {", "R1 수신"),
            ("STOP ", "경고 종료"),
            ("PASS ", "결과 정리"),
        ]:
            if line.startswith(prefix):
                phase = label
    pos = {}
    if (raw / "path.csv").exists():
        for line in (raw / "path.csv").read_text().splitlines()[-10:]:
            row = line.split(",")
            if len(row) == 8 and row[0] in ("R1", "R2"):
                pos[row[0]] = list(map(float, row[4:6]))
    return {
        "i": len(steps),
        "case": meta["case"],
        "phase": phase,
        "monitor": meta.get("monitor"),
        "health": health_rows(raw.parent, live=True) if meta.get("monitor") else {},
        "pos": pos,
        "series": series(raw / "measurements.jsonl"),
    }
