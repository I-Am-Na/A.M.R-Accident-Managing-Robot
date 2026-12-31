"""
===============================================================================
[파일 역할] 후방 단독 시험에서만 도착을 모의하고 관제 승인에 따른 실제 /cmd_audio 음표를 계측한다.
[소속 파트] 격리 Gazebo 시험 · R2 경고 검증
[핵심 로직] 연결 확인 → 도착 → 내부 경고 수신 → 오승인 거부 → 정상 승인 후 무발행
[입출력 계약] 로봇 내부 arrived·stopped, 계약 V1.1의 return_dock과 AudioNoteVector
             녹음 파일은 실제 수신된 주파수와 길이로 생성한다.
[의존성/참고] SDD S-03·04, ROS 2 Jazzy, irobot_create_msgs
[실행 조건] WARN 시작 상태 한 건을 재현한다. R1에는 발행하지 않는다.
===============================================================================
"""

import json
import shutil
import subprocess
import time
import wave
from itertools import pairwise

import numpy as np
from irobot_create_msgs.msg import AudioNoteVector
from std_msgs.msg import String
from wire import stamp

RATE = 44100
NORMAL = [[1040, 280], [680, 280]]
URGENT = [
    [f, 40]
    for f in (
        760,
        875,
        990,
        1105,
        1220,
        1335,
        1450,
        1565,
        1680,
        1565,
        1450,
        1335,
        1220,
        1105,
        990,
        875,
    )
]


def pcm(notes):
    """음표마다 주파수를 변경하고 위상을 이어서 부저 한 주기를 낮은 음량으로 재현한다."""
    hz = np.repeat(
        [hz for hz, _ in notes], [round(RATE * ms / 1000) for _, ms in notes]
    )
    data = np.sin(2 * np.pi * np.cumsum(hz) / RATE) * 3200
    envelope = np.linspace(0, 1, 120)
    data[:120] *= envelope
    data[-120:] *= envelope[::-1]
    return data.astype("<i2")


def save(path, data):
    """모노 16비트 WAV를 기록한다."""
    with wave.open(str(path), "wb") as f:
        f.setparams((1, 2, RATE, 0, "NONE", "NONE"))
        f.writeframes(data.tobytes())


class SoundCheck:
    """한 사건의 R2 발행자와 실제 수신 패턴을 독립적으로 대조한다."""

    def __init__(self, node, folder, event, play, rear_pose=None):
        """후방 단독 시험에서만 모의 도착 좌표(m)를 받아 도착을 발행한다."""
        self.node = node
        self.folder = folder
        self.event = event
        self.player = (
            (shutil.which("pw-play") or shutil.which("aplay")) if play else None
        )
        self.process = None
        self.start_s = self.wrong_s = self.approval_s = self.stopped = None
        self.stopped_ns = None
        self.entries = []
        self.rear_pose = rear_pose
        self.arrived = (
            node.create_publisher(String, "/lab/arrived", 1) if rear_pose else None
        )
        node.create_subscription(AudioNoteVector, "/cmd_audio", self.record, 20)
        node.create_subscription(String, "/lab/stopped", self.on_stop, 1)

    def step(self, t, stop):
        """후방 배치 완료를 한 번 모의하고 정차 이후 두 번의 승인 입력을 재현한다."""
        self.now = t
        if self.arrived is not None and self.start_s is None:
            if (
                t < 0.35
                # 경고 노드와 모의 감지기 모두 준비되어야 도착 통지를 놓치지 않는다.
                or self.arrived.get_subscription_count() < 2
                or not self.node.count_subscribers("/r2_warning/evade_signal")
                or not self.node.count_subscribers("/r2_warning/return_dock")
                or not self.node.count_publishers("/lab/stopped")
                or not self.node.count_publishers("/cmd_audio")
            ):
                return False
            names = [
                x.node_name
                for x in self.node.get_publishers_info_by_topic("/cmd_audio")
            ]
            if names != ["r2_warning"]:
                raise RuntimeError(f"R2 단일 부저 발행자 불일치 {names}")
            cmd = {
                "type": "dispatch_emergency",
                "event_id": self.event,
                "target_robot": "R2",
                "role": "REAR_GUARD",
                "target_pose": {
                    "x": self.rear_pose[0],
                    "y": self.rear_pose[1],
                    "yaw": np.pi,
                },
                "enable_warning": True,
            }
            ack = {
                "type": "mission_ack",
                "event_id": self.event,
                "robot_id": "R2",
                "mission": "DISPATCH_EMERGENCY",
                "status": "ARRIVED",
                "timestamp": stamp(),
                "detail": "rear_guard_fixture",
            }
            self.arrived.publish(String(data=json.dumps({"dispatch": cmd, "ack": ack})))
            self.start_s = t
        if stop is not None:
            if t >= stop + 0.4 and self.wrong_s is None:
                self.wrong_s = t
                (self.folder / "wrong.request").touch()
            if t >= stop + 2.4 and self.approval_s is None:
                self.approval_s = t
                (self.folder / "approve.request").touch()
        return bool(self.entries)

    def record(self, msg):
        """발행 시각과 수신 시각을 구분해 기록하고 GUI에서만 음표를 재생한다."""
        received = time.monotonic_ns()
        notes = [
            [n.frequency, n.max_runtime.sec * 1000 + n.max_runtime.nanosec / 1e6]
            for n in msg.notes
        ]
        if self.stopped is not None or msg.append or notes not in (NORMAL, URGENT):
            raise RuntimeError("승인 후 발행 또는 규격 외 부저 패턴")
        mode = "WARN" if notes == NORMAL else "EVAC"
        s = msg.header.stamp
        entry = {
            "sim_s": s.sec + s.nanosec / 1e9,
            "receive_ns": received,
            "mode": mode,
            "notes": notes,
        }
        if not self.entries or self.entries[-1]["mode"] != mode:
            print("R2 AUDIO", mode, entry["sim_s"], flush=True)
        self.entries.append(entry)
        path = self.folder / (mode + ".wav")
        if not path.exists():
            save(path, pcm(notes))
        if self.player:
            self.stop_player()
            self.process = subprocess.Popen([self.player, str(path)])

    def on_stop(self, msg):
        """승인된 사건이 맞는지 확인하고 뒤늦은 부저 출력을 검출할 기준을 남긴다."""
        if self.approval_s is None or json.loads(msg.data)["event_id"] != self.event:
            raise RuntimeError("잘못된 승인으로 정지")
        self.stopped_ns = time.monotonic_ns()
        self.stopped = self.now

    def stop_player(self):
        """이 시험에서 생성한 재생기만 중단한다."""
        if self.process and self.process.poll() is None:
            self.process.terminate()
            self.process.wait(timeout=1)

    def close(self):
        """시험 종료 후 수신 기록을 남긴다."""
        self.stop_player()
        (self.folder / "audio.json").write_text(json.dumps(self.entries, indent=2))

    def evaluate(self, events, end):
        """위험 시각 직후의 한 번의 전환과 승인 시점까지의 유지, 승인 후 무발행을 검증한다."""
        warn = [e for e in self.entries if e["mode"] == "WARN"]
        evac = [e for e in self.entries if e["mode"] == "EVAC"]
        wrong = json.loads((self.folder / "wrong.json").read_text())
        approved = json.loads((self.folder / "approve.json").read_text())
        gap = max(
            [b["sim_s"] - a["sim_s"] for a, b in pairwise(self.entries)]
            + [self.stopped - self.entries[-1]["sim_s"]]
        )
        ok = (
            len(warn) >= 2
            and self.entries == warn + evac
            and gap <= 0.75
            and end - self.stopped >= 3
            and self.entries[-1]["receive_ns"] > wrong["send_ns"]
            and approved["send_ns"] <= self.stopped_ns
            and wrong["command"]["event_id"] != self.event
            and approved["command"]["event_id"] == self.event
        )
        delay = None
        if events:
            if not evac:
                raise RuntimeError("경보 전환 누락")
            delay = (evac[0]["receive_ns"] - events["r2"]["frame_ns"]) / 1e6
            ok = (
                ok
                and 0 <= delay <= 500
                and len(evac) >= 2
                and warn[-1]["receive_ns"] < events["r2"]["frame_ns"]
            )
        else:
            ok = ok and not evac
        # append=False이면 새 명령 도착 시 이전 패턴의 남은 부분을 덮어쓴다.
        wave_data = np.zeros(round((end + 1) * RATE), dtype="<i2")
        for e in self.entries:
            offset = round(e["sim_s"] * RATE)
            data = pcm(e["notes"])
            wave_data[offset : offset + len(data)] = data
        save(self.folder / "R2.wav", wave_data)
        return {
            "warn_count": len(warn),
            "evac_count": len(evac),
            "evac_s": evac[0]["sim_s"] if evac else None,
            "frame_to_audio_ms": delay,
            "max_gap_s": gap,
            "wrong_s": self.wrong_s,
            "approved_s": self.stopped,
            "quiet_s": end - self.stopped,
            "passed": bool(ok),
        }
