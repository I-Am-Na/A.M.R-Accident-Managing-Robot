"""
=============================================================================
[파일 역할] 모의 시험 자료와 수집 기록으로 판정과 실패 처리를 검증한다.
[소속 파트] robot / tools / amr_verifier
[핵심 로직] 격리된 입력 복원 → 경계값과 누락 주입 → 판정 대조
[입출력 계약] 입력은 tests/fixtures의 센서·관제·주행 표본이다.
             출력은 pytest 결과이며 실제 실행 이력은 변경하지 않는다.
[의존성/참고] pytest, scoring.py, field.py
             인터페이스 계약 V1.1 §2·3.1, SDD §4.3
[실행 조건] 실물은 관측 전용이며 모의 주행은 로컬 도메인 82·83에 한정한다.
=============================================================================
"""

import json
from pathlib import Path

import pytest
from field import field_data
from report import analyze, summary
from scoring import evaluate, from_gazebo

FIXTURES = Path(__file__).parent / "fixtures"
SAMPLE = FIXTURES / "ros"


def restore(folder, case):
    """축약된 모의 입력을 임시 회차 폴더에만 풀어 원본 파서를 시험한다."""
    raw = folder / "raw"
    raw.mkdir()
    for name, obj in json.loads((FIXTURES / f"{case}.json").read_text()).items():
        (raw / f"{name}.json").write_text(json.dumps(obj))
    (folder / "run.json").write_text(json.dumps({"case": case, "execution": "OK"}))
    return raw


@pytest.fixture
def data(tmp_path):
    """전체 시험의 기준값을 각 테스트마다 새로 읽는다."""
    return from_gazebo(restore(tmp_path, "full"), "full")


@pytest.mark.parametrize("case", ["full", "approach", "fast", "brake", "adjacent"])
def test_sim(case, tmp_path):
    """다섯 시나리오가 실제 실행 폴더 없이도 재판정되는지 확인한다."""
    restore(tmp_path, case)
    assert analyze(tmp_path)["status"] == "PASS"


@pytest.mark.parametrize(
    "key,value,status",
    [
        ("delay", 500, "PASS"),
        ("delay", 500.001, "FAIL"),
        ("delay", -1, "FAIL"),
        ("delay", None, "미검증"),
        ("clearance", 0.30, "PASS"),
        ("clearance", 0.299, "FAIL"),
        ("post", 1, "FAIL"),
        ("observed", 2.9, "FAIL"),
        ("linked", False, "FAIL"),
        ("signal_count", 2, "FAIL"),
        ("approved", None, "미검증"),
        ("wrong", False, "FAIL"),
        ("cancel", False, "FAIL"),
        ("switch", 501, "FAIL"),
        ("fixture", False, "FAIL"),
    ],
)
def test_limits(data, key, value, status):
    """허용 경계, 기준 이탈과 관측 누락을 구별한다."""
    data[key] = value
    assert evaluate(data)["status"] == status


def test_bad_audio(data):
    """승인 전 일반 경고로 돌아간 오류를 검출한다."""
    data["audio"][-1][1] = "WARN"
    assert evaluate(data)["status"] == "FAIL"


def test_gap(data):
    """발행 주기 초과를 검출한다."""
    del data["audio"][3:8]
    assert evaluate(data)["status"] == "FAIL"


def test_position(data):
    """후방 허용 거리 끝과 범위 이탈을 구별한다."""
    data["pose"]["R2"] = [-1.57, -0.435]
    assert evaluate(data)["status"] == "PASS"
    data["pose"]["R2"][0] = -1.569
    assert evaluate(data)["status"] == "FAIL"


def test_rotation(data):
    """차체 축에 투영한 후방 거리를 확인한다."""
    data["car"].update(x=0, y=0, yaw=1.5707963267948966)
    data["pose"]["R2"] = [0, -2.3]
    data["target"]["R2"].update(x=0, y=-2.3)
    assert evaluate(data)["metrics"]["gap_m"] == pytest.approx(2)


def test_20s(data):
    """배치 시간 20초는 포함하고 초과는 거부한다."""
    data["start"] = data["arrival"]["R1"] - 20
    assert evaluate(data)["status"] == "PASS"
    data["start"] -= 0.01
    assert evaluate(data)["status"] == "FAIL"


def test_no_measure(data):
    """AMCL 추정값만으로 실측 항목을 통과시키지 않는다."""
    data["amcl"] = data.pop("pose")
    result = evaluate(data)
    assert result["metrics"]["gap_m"] is None and result["status"] == "미검증"


def test_ros():
    """격리 수집 자료는 외부 측정과 동기화가 없으면 부분 검증으로 남긴다."""
    sample = field_data(SAMPLE, SAMPLE / "config.json")
    r = evaluate(sample)
    assert r["source"] == "격리 ROS 수집"
    assert sample["cancel"] and sample["wrong"] and r["metrics"]["urgent"] > 0
    assert (
        r["status"] == "미검증"
        and r["metrics"]["deploy_s"] is None
        and r["metrics"]["R2_amcl_cm"] > 0
    )


def test_bad_join(tmp_path):
    """서로 다른 사건의 수집 기록을 거부한다."""
    d = json.loads((SAMPLE / "config.json").read_text())
    d["event_id"] = "다른 사건"
    p = tmp_path / "config.json"
    p.write_text(json.dumps(d))
    with pytest.raises(ValueError):
        field_data(SAMPLE, p)


def test_no_relay(data):
    """중계 자료가 없는 경우 성공으로 처리하지 않는다."""
    del data["linked"]
    assert evaluate(data)["status"] == "미검증"


def test_report_aggregation(data):
    """실패 수치는 포함하고 누락 수치는 제외하여 P95를 계산한다."""
    good = evaluate(data)
    data["delay"] = 600
    bad = evaluate(data)
    data["delay"] = None
    empty = evaluate(data)
    d = next(i for i in summary([good, bad, empty]) if i["metric"] == "delay_ms")
    assert d["p95"] == 600 and d["n"] == 2


def test_lost_file(tmp_path):
    """원본 파일 누락을 실행 오류로 표시한다."""
    (tmp_path / "run.json").write_text(json.dumps({"case": "full", "execution": "OK"}))
    assert analyze(tmp_path)["status"] == "ERROR"


def test_field_join(tmp_path):
    """동일 격리 실행의 관제 기록과 외부 측정 예시를 결합해 공통 판정기를 확인한다."""
    raw = restore(tmp_path, "full")
    replay = from_gazebo(raw, "full")
    messages = json.loads((raw / "pc3.json").read_text())
    config = json.loads((SAMPLE / "config.json").read_text())
    captured = field_data(SAMPLE, SAMPLE / "config.json")
    t = next(
        json.loads(line)["t"]
        for line in (SAMPLE / "R2.jsonl").read_text().splitlines()
        if json.loads(line)["key"] == "signal"
    )
    #  테스트용 시각을 만들어 경계와 메시지 대조만 검증한다.
    config.update(
        clocks_synced=True,
        incident_utc_s=min(captured["arrival"].values()) - 10,
        car=replay["car"],
        measured_xy_m=replay["pose"],
        min_clearance_m=replay["clearance"],
        relay_trace={
            "frame_utc_s": t - 0.004,
            "sent_utc_s": t,
            "r1_utc_s": t + 0.012,
            "pc3_received": messages["received"],
            "pc3_forwarded": messages["forwarded"],
            "r1_received": json.loads((raw / "r1.json").read_text())["received"],
        },
    )
    p = tmp_path / "config.json"
    p.write_text(json.dumps(config))
    assert evaluate(field_data(SAMPLE, p))["status"] == "PASS"
    config["relay_trace"]["r1_received"]["event_id"] = "다른 사건"
    p.write_text(json.dumps(config))
    assert evaluate(field_data(SAMPLE, p))["status"] == "FAIL"


@pytest.mark.parametrize("role,domain", [("R1", "3"), ("R2", "4")])
def test_field_rejects_legacy_commands(role, domain, tmp_path, monkeypatch):
    """실물 관측 설정에 이전 시험용 명령 토픽을 넣어도 DDS에 연결하지 않는다."""
    import rclpy
    from field import collect

    monkeypatch.setenv("ROS_DOMAIN_ID", domain)
    monkeypatch.setattr(rclpy, "init", lambda **kw: pytest.fail("실물 ROS 초기화 금지"))
    config = tmp_path / "field.json"
    config.write_text(json.dumps({"topics": {role: {"dispatch": "/lab/dispatch"}}}))
    with pytest.raises(ValueError, match="field.example"):
        collect(role, tmp_path, config, 1)
