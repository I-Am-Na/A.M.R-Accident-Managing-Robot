"""
=============================================================================
[파일 역할] 개발자용 로컬 검증 화면과 명령행을 제공한다.
[소속 파트] robot / tools / amr_verifier
[핵심 로직] 명령 검증 → 실행 또는 관측 → 결과 저장
[입출력 계약] 로컬 HTTP와 명령행에서 모의 시험·실기 진단 이력을 제공한다.
             출력은 시험 보고서, 수집 로그와 종료 코드다.
[의존성/참고] runner.py, report.py, field.py, Python 3.12
             인터페이스 계약 V1.1 §2·3.1, SDD §4.3
[실행 조건] 실물은 관측 전용이며 모의 주행은 로컬 도메인 82·83에 한정한다.
=============================================================================
"""

import argparse
import functools
import ipaddress
import json
import secrets
import sys
import threading
import webbrowser
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit

from field import collect, field_data
from report import attach_health, current, evaluate, health_rows, read, render
from runner import CASES, RESULTS, ROOT, launch, save, session


def serve(port, open_browser):
    """로컬 브라우저에서 시험 시작·중단과 결과 열람을 지원한다."""
    token = secrets.token_hex(24)
    lock = threading.Lock()
    cancel = threading.Event()
    state = {"busy": False, "folder": None, "error": ""}
    address = f"127.0.0.1:{port}"

    def run(folder, options):
        """시험 스레드가 끝나면 오류를 화면에 남기고 실행 잠금을 해제한다."""
        try:
            launch(folder, **options, stop=cancel, update=render)
            render(folder)
        except (OSError, RuntimeError, ValueError, KeyError, TypeError) as exc:
            state["error"] = str(exc)
        finally:
            state["busy"] = False

    class Handler(SimpleHTTPRequestHandler):
        """로컬 웹 요청을 받아 결과 폴더와 격리된 시험 실행만 제공한다."""

        def log_message(self, *args):
            """주기적인 상태 조회로 실행 로그가 묻히지 않도록 요청 출력을 끈다."""

        def respond(self, data, html=False, status=200):
            """상태 코드와 UTF-8 본문을 캐시 없이 응답한다."""
            raw = (
                data.encode()
                if html
                else json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
            )
            self.send_response(status)
            self.send_header(
                "Content-Type",
                ("text/html" if html else "application/json") + "; charset=utf-8",
            )
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            """허용된 로컬 요청에 대시보드, 상태 또는 결과 파일을 제공한다."""
            if self.headers.get("Host") != address:
                return self.send_error(403)
            path = urlsplit(self.path).path
            if path == "/":
                return self.respond(
                    (ROOT / "dashboard.html")
                    .read_text()
                    .replace('/*TOKEN*/""', json.dumps(token)),
                    True,
                )
            if path == "/status":
                folders = sorted(
                    [p.parent.name for p in RESULTS.glob("*/report.json")], reverse=True
                )
                latest = {}
                if state["busy"] and state["folder"]:
                    try:
                        latest = current(RESULTS / state["folder"])
                    except (ValueError, OSError):
                        pass
                field = {}
                if not state["busy"]:
                    folder = next(
                        iter(
                            sorted(
                                RESULTS.glob("*_monitor/001_monitor/live"), reverse=True
                            )
                        ),
                        None,
                    )
                    if folder:
                        field = health_rows(folder.parent, live=True)
                return self.respond(
                    dict(
                        **state, folders=folders, live=latest, field=field, cases=CASES
                    )
                )
            if not path.startswith("/results/"):
                return self.send_error(404)
            p = (ROOT / unquote(path).lstrip("/")).resolve()
            if p.is_file() and p.is_relative_to(RESULTS.resolve()):
                return super().do_GET()
            return self.send_error(404)

        def do_HEAD(self):
            """별도 경로를 통한 파일 조회는 허용하지 않는다."""
            return self.send_error(405)

        def do_POST(self):
            """같은 출처의 실행·중단 명령과 시험 옵션을 확인한 뒤 한 세션만 시작한다."""
            if (
                self.headers.get("Host") != address
                or self.headers.get("X-Verify") != token
                or self.headers.get("Origin") not in (None, "http://" + address)
            ):
                return self.send_error(403)
            with lock:
                if self.path == "/stop":
                    cancel.set()
                    return self.respond({"message": "중단 요청됨"})
                if self.path != "/run" or state["busy"]:
                    return self.respond({"message": "이미 실행 중"}, status=409)
                try:
                    size = int(self.headers.get("Content-Length", "0"))
                    if not 0 < size <= 4096:
                        raise ValueError()
                    opt = json.loads(self.rfile.read(size))
                    if (
                        not isinstance(opt, dict)
                        or set(opt) - {"monitor"}
                        != {"cases", "repeat", "gui", "record"}
                        or type(opt.get("monitor", True)) != bool
                        or type(opt["repeat"]) != int
                        or not 1 <= opt["repeat"] <= 100
                        or not isinstance(opt["cases"], list)
                        or not 1 <= len(opt["cases"]) <= 5
                        or not all(k in CASES for k in opt["cases"])
                        or not all(type(opt[k]) == bool for k in ("gui", "record"))
                    ):
                        raise ValueError()
                except (TypeError, ValueError):
                    return self.respond(
                        {"message": "시나리오와 반복 횟수를 확인하세요."}, status=400
                    )
                folder = session("gazebo")
                state.update(busy=True, folder=folder.name, error="")
                cancel.clear()
                threading.Thread(target=run, args=(folder, opt)).start()
                return self.respond({"message": "시험 시작"})

    server = ThreadingHTTPServer(
        ("127.0.0.1", port), functools.partial(Handler, directory=str(ROOT))
    )
    print("http://" + address, flush=True)
    if open_browser:
        webbrowser.open("http://" + address)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        cancel.set()
        server.server_close()


def main():
    """명령별 인자를 검사하고 필수 항목이 미완료이면 실패 코드를 돌려준다."""
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="mode", required=True)
    web = sub.add_parser("web")
    web.add_argument("--port", type=int, default=8765)
    web.add_argument("--no-browser", action="store_true")
    sim = sub.add_parser("run")
    sim.add_argument("--cases", nargs="+", choices=list(CASES), default=["full"])
    sim.add_argument("--repeat", type=int, default=1)
    sim.add_argument("--record", action="store_true")
    sim.add_argument("--gui", action="store_true")
    sim.add_argument(
        "--no-monitor", action="store_true", help="진단 프로세스 없이 비교 주행"
    )
    monitor = sub.add_parser("monitor", help="담당 PC에서 로봇 상태만 관측")
    monitor.add_argument("role", choices=["R1", "R2"])
    monitor.add_argument("--seconds", type=int, default=120)
    monitor.add_argument(
        "--peer", type=ipaddress.IPv4Address, help="선택적 ICMP 측정 대상 로봇 IP"
    )
    monitor.add_argument(
        "--pc3", type=ipaddress.IPv4Address, help="기존 관제 TCP 연결을 확인할 PC 3 IP"
    )
    replay = sub.add_parser("replay")
    replay.add_argument("folders", nargs="+", type=Path)
    for name in ["collect", "field"]:
        cmd = sub.add_parser(name)
        cmd.add_argument("folder", type=Path)
        cmd.add_argument("--config", type=Path, required=True)
        if name == "collect":
            cmd.add_argument("role", choices=["R1", "R2"])
            cmd.add_argument("--seconds", type=int, default=120)
    a = p.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if a.mode == "web":
        return serve(a.port, not a.no_browser)
    if a.mode == "monitor":
        import os

        from health import observe

        if (
            not 1 <= a.seconds <= 3600
            or os.getenv("ROS_DOMAIN_ID") != {"R1": "3", "R2": "4"}[a.role]
        ):
            p.error("담당 도메인 R1=3, R2=4와 관측 시간(1~3600초)을 확인하세요.")
        folder = session("monitor")
        step = folder / "001_monitor"
        step.mkdir()
        marker = step / "live"
        marker.touch()
        print("관측 중", step)
        try:
            observe(
                step,
                a.role,
                "field",
                a.seconds,
                str(a.peer) if a.peer else None,
                str(a.pc3) if a.pc3 else None,
            )
        finally:
            marker.unlink(missing_ok=True)
            run = {
                "case": "monitor",
                "role": a.role,
                "id": step.name,
                "source": "ROS 2 · " + a.role,
                "monitor": True,
                "status": "관측",
                "metrics": {},
                "checks": [],
                "files": [],
            }
            attach_health(step, run)
            render(folder, [run])
            print(folder / "index.html")
        return 0 if run["health"] else 1
    if a.mode == "collect":
        return collect(a.role, a.folder, a.config, a.seconds)
    if a.mode == "run":
        folder = session("gazebo")
        launch(
            folder,
            a.cases,
            a.repeat,
            a.record,
            a.gui,
            update=render,
            monitor=not a.no_monitor,
        )
        report = render(folder)
    elif a.mode == "field":
        d = field_data(a.folder, a.config)
        run = evaluate(d)
        folder = session("field")
        save(folder / "evidence.json", d)
        run.update(
            id="001_field",
            coords={k: d[k] for k in ("pose", "target", "amcl")},
            files=["evidence.json"],
        )
        report = render(folder, [run])
    else:
        import shutil

        folder = session("replay")
        for i, path in enumerate(a.folders, 1):
            if (path / "raw").is_dir():
                path = path / "raw"
            case = (
                "full"
                if (path / "navigation.json").is_file()
                else read(path / "result.json")["case"]
            )
            if case not in CASES:
                raise ValueError("잘못된 결과 폴더")
            step = folder / f"{i:03d}_{case}"
            step.mkdir()
            raw = step / "raw"
            raw.mkdir()
            for src in path.iterdir():
                if src.is_file() and src.suffix in (".json", ".csv", ".txt", ".jsonl"):
                    shutil.copyfile(src, raw / src.name)
            save(
                step / "run.json",
                {"case": case, "execution": "OK", "original": path.name},
            )
        report = render(folder)
    print(folder / "index.html")
    for r in report["runs"]:
        print(r["id"], r["status"], r.get("note", ""))
    if not report["runs"] or any(r["status"] != "PASS" for r in report["runs"]):
        return 1
    if a.mode == "run" and (
        len(report["runs"]) != len(a.cases) * a.repeat
        or any(r.get("note") for r in report["runs"])
    ):
        return 1
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, RuntimeError, KeyError, OSError, TypeError) as exc:
        sys.exit("실행 확인 필요 · " + str(exc))
