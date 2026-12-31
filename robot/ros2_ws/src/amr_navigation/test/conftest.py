"""
===============================================================================
[파일 역할]    모든 테스트를 실제 로봇 네트워크에서 분리하는 pytest 공통 설정
[소속 파트]    robot (시험 전용)
[핵심 로직]    ROS 초기화 전에 Discovery Server 설정 제거 -> 탐색 범위를 이 PC로 제한
[입출력 계약]  - Input : 셸의 ROS 환경 변수 / - Output: 테스트 프로세스의 환경 변수
[의존성/참고]  /etc/turtlebot4_discovery/setup.bash (로봇용 Discovery Server 설정)
===============================================================================
"""

import os

# Discovery Server에 연결되면 도메인 번호가 달라도 서로 보인다(2026-12-31 확인).
# 따라서 domain_id만 바꿔서는 켜져 있는 실제 로봇과 분리되지 않는다.
for name in ('ROS_DISCOVERY_SERVER', 'ROS_SUPER_CLIENT', 'ROS_STATIC_PEERS',
             'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTRTPS_DEFAULT_PROFILES_FILE'):
    os.environ.pop(name, None)
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
