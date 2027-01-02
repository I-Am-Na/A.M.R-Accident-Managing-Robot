"""
===============================================================================
[파일 역할] R1·R2의 상대 위치만 중계한다. ROS 도메인과 마스크 서버는 공유하지 않는다.
[소속 파트] robot / amr_navigation
[핵심 로직] pair_status → 지도 식별자와 HMAC을 붙여 지정 PC에 전송 → peer_status
[입출력 계약] 팀 pair_gap의 telemetry 부분집합만 허용한다. 주행 명령은 중계하지 않는다.
[의존성/참고] SDD §2·§3.3, 계약 §1, ROS 2 센서 QoS, Python 표준 UDP
[실행 조건] 양 PC의 지도·시각·전용 비밀키 일치. 손실 시 기존 순찰부가 신선도를 검사한다.
===============================================================================
"""
import hashlib
import hmac
import ipaddress
import os
from pathlib import Path
import socket
import time

from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from amr_navigation.pair_gap import read_status


def settings(semantic, peer):
    """지정한 상대와 로컬 키 파일을 검사한다. 비밀키는 인자나 로그로 전달하지 않는다."""
    addr = ipaddress.IPv4Address(peer)
    if addr.is_unspecified or addr.is_multicast or addr.is_loopback or addr.is_reserved:
        raise ValueError('상대 PC의 전용 IPv4 주소가 필요합니다.')
    path = Path(os.environ.get('AMR_PAIR_KEY_FILE', ''))
    if not path.is_file() or path.stat().st_mode & 0o077:
        raise ValueError('AMR_PAIR_KEY_FILE 소유자 전용 파일이 필요합니다.')
    key = path.read_bytes()
    if len(key) < 32:
        raise ValueError('공유키는 32바이트 이상이어야 합니다.')
    root = Path(semantic).parent
    version = hashlib.sha256()
    for name in ('semantic_map.json', 'AMR_Map.yaml', 'AMR_Map.pgm', 'shoulder_lines.yaml', 'shoulder_lines.png'):
        version.update((root/name).read_bytes())
    return (str(addr), 39124), hmac.digest(key, version.digest(), 'sha256')


def unpack(packet, key, role, last, now):
    """서명·로봇·시간을 검증한 상태만 반환한다. 중복과 순서 역전은 버린다."""
    if not 32 < len(packet) <= 2048:
        return None
    tag, data = packet[:32], packet[32:]
    if not hmac.compare_digest(tag, hmac.digest(key, data, 'sha256')):
        return None
    try:
        text = data.decode()
        status = read_status(text, role)
        if status and last < status['seconds'] and abs(now-status['seconds']) <= .5:
            return status['seconds'], text
    except (ValueError, OverflowError, OSError, RecursionError):
        pass
    return None


class PeerLink:
    """단일 실행기에서 차단 없이 최신 위치만 교환한다."""

    def __init__(self, node, semantic, peer):
        """상대 주소에 연결된 UDP 소켓 하나만 열고 동일한 주행 노드의 토픽을 사용한다."""
        self.addr, self.key = settings(semantic, peer)
        self.node, self.last = node, 0.
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('', self.addr[1]))
        self.sock.connect(self.addr)
        self.sock.setblocking(False)
        self.output = node.create_publisher(String, 'peer_status', qos_profile_sensor_data)
        node.create_subscription(String, 'pair_status', self.send, qos_profile_sensor_data)
        node.create_timer(.025, self.receive)

    def send(self, msg):
        """자기 역할의 유효한 위치만 전송한다. 전송 지연으로 주행 처리를 막지 않는다."""
        try:
            data = msg.data.encode()
            if len(data) <= 2016 and read_status(msg.data, self.node._role):
                self.sock.send(hmac.digest(self.key, data, 'sha256') + data)
        except (OSError, ValueError, OverflowError, RecursionError):
            return

    def receive(self):
        """한 주기의 수신량을 제한한다. 단절 시 옛 위치를 재발행하지 않는다."""
        for _ in range(8):
            try:
                packet = self.sock.recv(2049)
            except OSError:
                return
            result = unpack(packet, self.key, self.node._peer_role, self.last, time.time())
            if result:
                self.last, text = result
                self.output.publish(String(data=text))
