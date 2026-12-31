#!/usr/bin/env bash
# =============================================================================
# [파일 역할] 웹 검증실과 명령행 시험의 공통 진입점이다.
# [소속 파트] robot / tools / amr_verifier
# [핵심 로직] 무인자는 웹 화면을 열고 나머지는 지정한 작업만 실행한다.
# [입출력 계약] 입력은 verify.py의 명령과 옵션이다.
#              출력은 로컬 화면 또는 실행 결과와 종료 코드다.
# [의존성/참고] Python 3.12, 실물 구독 시 ROS 2 Jazzy
#              인터페이스 계약 V1.1 §2, SDD §4.3
# [격리] 실기 터미널의 도메인 설정은 collect와 monitor에서만 사용한다.
# =============================================================================
set -e
app="$(cd "$(dirname "$0")" && pwd)"
if [ "$#" -eq 0 ]; then set -- web; fi
if [[ "$1" == collect || "$1" == monitor ]]; then source /opt/ros/jazzy/setup.bash; fi
exec /usr/bin/python3 -B -u "$app/verify.py" "$@"
