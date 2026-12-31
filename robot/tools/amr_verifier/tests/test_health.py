"""
=============================================================================
[파일 역할] 상태 진단의 누락·지연과 기존 검증 보고서의 호환성을 확인한다.
[소속 파트] robot / tools / amr_verifier
[핵심 로직] 가상 시계·서비스·파일로 수신 공백, 활성 상태 무효화, 저장을 대조
[입출력 계약] 임시 폴더의 JSONL을 읽고 CSV·보고서를 확인한다.
             관측 대상 ROS 도메인이나 실물 장비에 연결하지 않는다.
[의존성/참고] pytest, health.py, report.py, SDD §3.1.2
[실행 조건] ROS 2 설치 없이 실행한다.
=============================================================================
"""

import csv
import json
import os
from concurrent.futures import Future
from types import SimpleNamespace

import health
import report
import runner


def test_rates(monkeypatch):
    """수신 공백 중 0 Hz와 첫 수신 전 결측을 구분하고 지연 직후에도 최대값을 남긴다."""
    r = health.Rates(["scan"])
    assert r.sample(0, 1)["scan_age_ms"] is None
    clock = iter([0.2, 0.4, 2.45, 2.6])
    monkeypatch.setattr(health, "time", SimpleNamespace(monotonic=lambda: next(clock)))
    for _ in range(2):
        r.receive("scan", None)
    assert r.sample(1, 1) == {"scan_hz": 2, "scan_age_ms": 600, "scan_gap_ms": 600}
    assert r.sample(2, 1)["scan_hz"] == 0
    for _ in range(2):
        r.receive("scan", None)
    assert r.sample(3, 1)["scan_gap_ms"] == 2050


def test_lifecycle_no_stale_active():
    """서비스가 사라지거나 응답이 지연되면 직전 active를 계속 보여주지 않는다."""
    life = health.Lifecycle.__new__(health.Lifecycle)
    client = SimpleNamespace(
        service_is_ready=lambda: True, call_async=lambda _: Future()
    )
    life.clients = {"amcl": client}
    life.due = {"amcl": 0}
    life.states = {"amcl": "미발견"}
    life.pending = {}
    life.request = object
    assert life.poll(0)["lc_amcl"] == "조회 중"
    future = life.pending["amcl"][0]
    future.set_result(SimpleNamespace(current_state=SimpleNamespace(label="active")))
    assert life.poll(1)["lc_amcl"] == "active"
    life.poll(3)
    assert life.poll(5)["lc_amcl"] == "응답 지연"
    life.poll(6)
    previous = life.pending["amcl"][0]
    life.changed("amcl", SimpleNamespace(goal_state=SimpleNamespace(label="inactive")))
    assert previous.cancelled()
    assert life.poll(7)["lc_amcl"] == "inactive"
    client.service_is_ready = lambda: False
    assert life.poll(8)["lc_amcl"] == "미발견"


def test_health_history(tmp_path):
    """잘린 마지막 행은 무시하되 전체 CSV와 최근 실시간 표본 수를 구분한다."""
    step = tmp_path / "001_full"
    step.mkdir()
    path = step / "health_R1.jsonl"
    rows = [
        {
            "role": "R1",
            "t": i,
            "lc_amcl": "active" if i >= 4 else "inactive",
            "cpu_pct": 20,
            "gpu_pct": None,
        }
        for i in range(1, 64)
    ]
    path.write_text("".join(json.dumps(x) + "\n" for x in rows) + '{"t":')
    os.utime(path, (1, 1))
    live = report.health_rows(step, live=True)["R1"]
    assert live["stale"] and len(live["rows"]) == 60
    run = {
        "id": step.name,
        "case": "full",
        "files": [],
        "metrics": {},
        "status": "PASS",
    }
    report.attach_health(step, run)
    assert "R2" in run["note"] and run["status"] == "PASS"
    assert run["metrics"]["R1_active_s"] == 4
    assert "R1_gpu_pct" not in run["metrics"]
    with (step / "health_R1.csv").open(encoding="utf-8-sig") as f:
        assert len(list(csv.DictReader(f))) == 63
    report.render(tmp_path, [run])
    assert "health_R1.csv" in (tmp_path / "index.html").read_text()
    assert "R1_cpu_pct" in (tmp_path / "summary.csv").read_text()


def test_disabled_launch_no_workers(tmp_path, monkeypatch):
    """비교 기준 회차에 진단 프로세스가 생기지 않도록 보장한다."""

    def blocked(*args, **kw):
        raise AssertionError("관측기 실행")

    monkeypatch.setattr(runner.subprocess, "Popen", blocked)
    with runner.observers(tmp_path, "full", {}, False):
        assert not report.health_rows(tmp_path)


def test_probe_unavailable_is_not_packet_loss(monkeypatch):
    """권한 거부와 실제 무응답을 구분하고 오류 후 추가 프로세스를 띄우지 않는다."""
    host = health.Host.__new__(health.Host)
    host.peer = "127.0.0.1"
    host.sent = host.lost = 0
    host.ping_error = False
    host.rtt = None
    host.ping = SimpleNamespace(
        returncode=2, poll=lambda: 2, communicate=lambda: ("", None)
    )
    monkeypatch.setattr(
        health.subprocess,
        "Popen",
        lambda *a, **kw: (_ for _ in ()).throw(AssertionError()),
    )
    assert host.network() == {"ping_error": True}
    assert host.network() == {"ping_error": True}
    assert host.sent == host.lost == 0


def test_probe_loss_and_recovery(monkeypatch):
    """정상 응답과 무응답 시도를 함께 집계하고 이전 RTT가 남지 않게 한다."""
    host = health.Host.__new__(health.Host)
    host.peer = "127.0.0.1"
    host.sent = host.lost = 0
    host.ping_error = False
    host.rtt = None
    host.ping = SimpleNamespace(
        returncode=0, poll=lambda: 0, communicate=lambda: ("time=2.45 ms", None)
    )
    timeout = SimpleNamespace(
        returncode=1, poll=lambda: 1, communicate=lambda: ("", None)
    )
    monkeypatch.setattr(health.subprocess, "Popen", lambda *a, **kw: timeout)
    assert host.network() == {"rtt_ms": 2.45, "ping_n": 1, "loss_pct": 0}
    assert host.network() == {"rtt_ms": None, "ping_n": 2, "loss_pct": 50}
