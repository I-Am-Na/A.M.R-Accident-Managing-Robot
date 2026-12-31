#!/usr/bin/env bash
# =============================================================================
# [파일 역할] 검증기에서 선택한 로컬 Gazebo 시험을 시작한다.
# [소속 파트] robot / simulation
# [핵심 로직] 실기 발견 설정 해제 → 원본 모듈 경로 지정 → 모의 시험 또는 읽기 전용 관측기 실행
# [입출력 계약] 입력은 full 또는 rear, 시험 옵션과 회차별 AMR_RUN_DIR이다.
#              출력은 시험 프로세스의 로그와 종료 코드다.
# [의존성/참고] ROS 2 Jazzy, Gazebo Harmonic, requirements.txt
#              인터페이스 계약 V1.1 §1.1·2·3.1, SDD §4.3
# [격리] 실제 로봇의 3·4 대신 로컬 공유 메모리 도메인 82·83을 쓴다.
# =============================================================================
set -e
cd "$(dirname "$0")"
: "${AMR_RUN_DIR:?robot/tools/amr_verifier/start.sh run 으로 시작하세요.}"
scenario="$1"
shift
case "$scenario" in
  full) export ROS_DOMAIN_ID=82 GZ_PARTITION="amr_dual_lab_${UID}" ;;
  rear) export ROS_DOMAIN_ID=83 GZ_PARTITION="amr_risk_${UID}_$$" ;;
  *) echo 'full 또는 rear를 지정하세요.' >&2; exit 2 ;;
esac
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS FASTDDS_DEFAULT_PROFILES_FILE FASTRTPS_DEFAULT_PROFILES_FILE ROS_LOCALHOST_ONLY ROS_NAMESPACE
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export SKIP_DEFAULT_XML=1 GZ_IP=127.0.0.1 PYTHONDONTWRITEBYTECODE=1
source /opt/ros/jazzy/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/config/local.xml"

# 관측기도 주행과 같은 로컬 DDS 설정을 쓰되 별도 프로세스로 실행한다.
if [[ "${1:-}" == --observe ]]; then
    if [[ "$2" == R2 ]]; then export ROS_DOMAIN_ID=83; fi
    exec /usr/bin/python3 -B ../tools/amr_verifier/health.py "$2" "$scenario"
fi

# 두 시나리오에서 동일한 작업 트리의 파일을 사용한다. 누락 시 다른 설치본으로 대체하지 않는다.
AMR_NAVIGATION=$(realpath -e ../ros2_ws/src/amr_navigation)
export AMR_NAVIGATION
for module in patrol_and_deploy_node emergency_dispatch incident_targets test/lab_drive test/lab_warning r2_warning; do
    if [[ ! -f "$AMR_NAVIGATION/$module.py" ]]; then
        echo "원본 누락 · $AMR_NAVIGATION/$module.py" >&2
        exit 1
    fi
done
export PYTHONPATH="$AMR_NAVIGATION:$PWD/src:$PWD/.deps:$PYTHONPATH"
if ! /usr/bin/python3 -c 'from websockets.sync.server import serve'; then
    echo 'robot/simulation에서 /usr/bin/python3 -m pip install --target .deps -r requirements.txt 실행 필요' >&2
    exit 1
fi
echo "AMR 원본 경로 · $AMR_NAVIGATION"
exec /usr/bin/python3 -u "scenarios/$scenario/lab.py" "$@"
