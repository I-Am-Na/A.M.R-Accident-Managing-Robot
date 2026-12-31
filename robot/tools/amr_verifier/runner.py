"""
=============================================================================
[파일 역할] 선택한 시나리오를 한 번에 한 회차씩 실행한다.
[소속 파트] robot / tools / amr_verifier
[핵심 로직] 잠금 → 시험 기동 → 종료·중단 확인 → 결과 갱신
[입출력 계약] 입력은 시나리오, 반복 횟수와 녹화 설정이다.
             출력은 회차별 로그와 실행 상태다.
[의존성/참고] Linux, robot/simulation/start.sh
             인터페이스 계약 V1.1 §2·3.1, SDD §4.3
[실행 조건] 실물은 관측 전용이며 모의 주행은 로컬 도메인 82·83에 한정한다.
=============================================================================
"""

import fcntl
import json
import os
import signal
import subprocess
import time
from contextlib import contextmanager
from datetime import datetime
from pathlib import Path
from threading import Event

ROOT = Path(__file__).resolve().parent
SIMULATION = ROOT.parents[1] / "simulation"
RESULTS = ROOT / "results"
CASES = {
    "full": "전체 주행",
    "approach": "동일 차로 접근",
    "fast": "고속 접근",
    "brake": "도중 정차",
    "adjacent": "옆 차로 통과",
}


def save(path, obj):
    """화면 갱신 중에 불완전한 JSON을 읽지 않도록 원자적으로 교체한다."""
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False))
    tmp.replace(path)


def session(mode):
    """현재 시각과 시험 유형으로 새 결과 폴더를 만들고 경로를 반환한다."""
    folder = RESULTS / (datetime.now().strftime("%Y%m%d_%H%M%S_%f") + "_" + mode)
    folder.mkdir(parents=True)
    return folder


def command(args, folder, log, env, stop, deadline):
    """종료 신호는 이번 실행의 런처에만 보내고 자식 정리를 기다린다."""
    with (folder / log).open("wb") as file:
        proc = subprocess.Popen(
            args,
            stdout=file,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            env=env,
            start_new_session=True,
        )
        try:
            end = time.monotonic() + deadline
            while proc.poll() is None:
                if stop.wait(0.2):
                    return "CANCELLED"
                if time.monotonic() > end:
                    return "TIMEOUT"
            return "OK" if proc.returncode == 0 else f"EXIT {proc.returncode}"
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGTERM)
                try:
                    proc.wait(timeout=18)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()


@contextmanager
def observers(step, scenario, env, monitor):
    """관측 실패는 로그에만 남긴다. 정리할 때 이 회차의 관측기만 종료한다."""
    workers = []
    with (step / "health.log").open("w") as log:
        try:
            for role in (
                (["R1", "R2"] if scenario == "full" else ["R2"]) if monitor else []
            ):
                try:
                    workers.append(
                        subprocess.Popen(
                            [
                                "setpriv",
                                "--pdeathsig",
                                "TERM",
                                "bash",
                                str(SIMULATION / "start.sh"),
                                scenario,
                                "--observe",
                                role,
                            ],
                            stdout=log,
                            stderr=subprocess.STDOUT,
                            env=env,
                            start_new_session=True,
                        )
                    )
                except OSError as exc:
                    print(exc, file=log)
            yield
        finally:
            for worker in workers:
                if worker.poll() is None:
                    worker.terminate()
                else:
                    print("관측기 조기 종료", worker.returncode, file=log)
            for worker in workers:
                try:
                    worker.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    worker.kill()
                    worker.wait()


def cpu_ticks():
    """ON/OFF 모두 같은 방식으로 호스트 전체 CPU의 누적 시간과 유휴 시간을 읽는다."""
    with open("/proc/stat") as f:
        ticks = list(map(int, f.readline().split()[1:9]))
    return sum(ticks), sum(ticks[3:5])


def launch(
    folder, cases, repeat, record=False, gui=False, stop=None, update=None, monitor=True
):
    """한 번에 한 회차만 기동한다. 중단과 실패도 분모에 남긴다."""
    if not cases or not all(c in CASES for c in cases) or not 1 <= repeat <= 100:
        raise ValueError("시나리오나 반복 횟수 확인")
    stop = stop or Event()
    with (RESULTS / ".gazebo.lock").open("a") as guard:
        try:
            fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("다른 자동 시험이 진행 중입니다.")
        save(
            folder / "plan.json",
            {
                "cases": cases,
                "repeat": repeat,
                "video": record,
                "gui": gui,
                "monitor": monitor,
            },
        )
        for idx, case in enumerate(cases * repeat, 1):
            if stop.is_set():
                break
            step = folder / f"{idx:03d}_{case}"
            step.mkdir()
            data = {"case": case, "monitor": monitor, "execution": "RUNNING"}
            save(step / "run.json", data)
            print(folder.name, step.name, flush=True)
            scenario = "full" if case == "full" else "rear"
            env = dict(
                os.environ,
                AMR_RUN_DIR=str(step / "raw"),
                PYTHONUNBUFFERED="1",
                OPENBLAS_NUM_THREADS="1",
            )
            args = ["bash", str(SIMULATION / "start.sh"), scenario]
            if not gui:
                args.append("--headless")
            if case != "full":
                args += ["--case", case]
            if case == "full" and record:
                args += ["--record"]
            try:
                total, idle = cpu_ticks()
                start = time.monotonic()
                with observers(step, scenario, env, monitor):
                    data["execution"] = command(
                        args, step, "console.log", env, stop, 260
                    )
                data["wall_s"] = round(time.monotonic() - start, 3)
                end, free = cpu_ticks()
                if end > total:
                    data["host_pct"] = round(
                        100 * (1 - (free - idle) / (end - total)), 3
                    )
                if record and case == "full" and data["execution"] == "OK":
                    data["video"] = command(
                        [
                            "/usr/bin/python3",
                            str(SIMULATION / "src/film.py"),
                            str(step / "raw"),
                        ],
                        step,
                        "film.log",
                        env,
                        stop,
                        180,
                    )
            except KeyboardInterrupt:
                data["execution"] = "CANCELLED"
                stop.set()
            except OSError as exc:
                data["execution"] = str(exc)
            finally:
                save(step / "run.json", data)
            if update:
                update(folder)
            if data["execution"] in ("TIMEOUT", "CANCELLED"):
                break
