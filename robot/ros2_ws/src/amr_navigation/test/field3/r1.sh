#!/bin/bash
# ======================================================================
# [파일 역할] 현장 R1 단독 서버 선택
# [소속 파트] robot / amr_navigation 시험
# [핵심 로직] 자식 셸에서 robot3 서버만 선택한다.
# [입출력 계약] 01용 명령 → 점검 또는 실물 실행
# [의존성/참고] field.sh, inspect01.sh
# [기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
# [실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
# [격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
# ======================================================================
# 로봇에 Discovery Server가 있는 현장의 01 전용. 부모 터미널 설정은 유지한다.
set -eo pipefail
cd "$(dirname "$(realpath "$0")")"
[[ $# == 1 ]] || exit 2
case "$1" in loc|rviz|verify|run|env) ;; *) exit 2;; esac
export FIELD3_R1_SERVER=192.168.107.103 ROS_DOMAIN_ID=3 ROS_SUPER_CLIENT=True
export ROS_DISCOVERY_SERVER=";;;${FIELD3_R1_SERVER}:11811;" RMW_IMPLEMENTATION=rmw_fastrtps_cpp
echo "01 robot3 · ROS_DOMAIN_ID=$ROS_DOMAIN_ID · $ROS_DISCOVERY_SERVER"
case "$1" in
 env|verify)
   export PATH=/usr/bin:/bin:$PATH PYTHONDONTWRITEBYTECODE=1
   source /opt/ros/jazzy/setup.bash
   source "$HOME/turtlebot4_ws/install/setup.bash"
   export PYTHONPATH="$PWD:$PWD/../gazebo/incident_deployment:$(realpath ../..):$PYTHONPATH"
   python3 -B -c 'import common;print(common.environment("01",False))'
   if [[ $1 == verify ]];then exec bash inspect01.sh robot3-only;fi;;
 *) exec bash field.sh "$1" 01;;
esac
