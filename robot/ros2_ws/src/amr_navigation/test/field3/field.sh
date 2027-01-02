#!/bin/bash
# ======================================================================
# [파일 역할] 실물 시험 진입점
# [소속 파트] robot / amr_navigation 시험
# [핵심 로직] 중복 구동을 차단하고 확인 입력 후 주행과 기록을 관리한다.
# [입출력 계약] 명령과 역할 → 회차별 기록과 보고서
# [의존성/참고] setup.sh, preflight.py, control.py
# [기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
# [실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
# [격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
# ======================================================================
set -eo pipefail
umask 077
if [[ "$1" == measure || "$1" == report ]] && [[ "$2" != 01 && "$2" != 02 ]];then
  [[ -d "$2" ]] || exit 2
  set -- "$1" "$(realpath "$2")"
fi
cd "$(dirname "$(realpath "$0")")"
export TZ=Asia/Seoul PYTHONDONTWRITEBYTECODE=1 PATH=/usr/bin:/bin:$PATH
op=$1
export CASE=$2 MODE=field
root="${AMR_RESULTS_DIR:-$HOME/.local/share/amr/실험결과}/실물테스트"
case "$op" in
 preview|check|measure|report) ;;
 run|stop|loc|rviz) [[ "$CASE" == 01 || "$CASE" == 02 ]] || exit 2;;
 *) echo "bash field.sh preview | check | loc/rviz/run/stop 01 또는 02 | measure/report 결과폴더";exit 2;;
esac
if [[ $op == stop ]];then
  active=$(cat "$root/active-$CASE")
  [[ -d "$active" && "$active" == "$root/"* ]] || exit 1
  touch "$active/stop"
  echo '중단 요청 전송. 실물 정지를 직접 확인하세요.'
  exit
fi
source /opt/ros/jazzy/setup.bash
source "$HOME/turtlebot4_ws/install/setup.bash"
N="$(realpath ../..)"
export PYTHONPATH="$PWD:$PWD/../gazebo/incident_deployment:$N:$PYTHONPATH"
case "$op" in
 preview) exec python3 -B common.py;;
 check)
   export TEST_DIR=$(mktemp -d)
   trap 'rm -rf -- "$TEST_DIR"' EXIT
   source setup.sh
   python3 -B -c 'import analyze,report,watch,amr_navigation.patrol_and_deploy_node'  # 모듈 확인
   # 노드를 시작하지 않고 배치와 경고 모듈을 불러올 수 있는지 확인한다.
   python3 -B -c "from amr_navigation.emergency_dispatch import EmergencyDispatch, validate_dispatch; from amr_navigation.r2_warning import R2Warning"
   for pkg in turtlebot4_navigation turtlebot4_viz rosbag2_storage_mcap; do ros2 pkg prefix "$pkg"; done
   echo '로컬 빌드·의존성 확인 완료';exit;;
 report|measure)
   if [[ "$CASE" == 01 || "$CASE" == 02 ]];then CASE=$(cat "$root/latest-$CASE");fi
   if [[ $op == measure ]];then exec python3 -B report.py "$CASE" measure;fi
   python3 -B analyze.py "$CASE"
   exec python3 -B report.py "$CASE";;
esac
[[ -t 0 && -z "$POINT_ISOLATED" ]] || { echo '실물 담당 PC 터미널에서만 가능'; exit 2; }
ns=$(python3 -B -c 'import os,common;print(common.environment(os.environ["CASE"],False))')
python3 -B common.py
case "$op" in
 loc) exec ros2 launch turtlebot4_navigation localization.launch.py namespace:="$ns" map:="$N/../../../maps/AMR_Map.yaml" use_sim_time:=false;;
 rviz) exec ros2 launch turtlebot4_viz view_navigation.launch.py namespace:="$ns" use_sim_time:=false;;
esac
mkdir -p "$root/$(date +%F)"
exec 9>"$root/field3.lock"
flock -n 9 || { echo '다른 시험 실행 중'; exit 1; }
read -r -p "폐쇄 모형·지도 일치·단독 제어·정지 수단 확인 후 $ns 입력 > " confirm
[[ "$confirm" == "$ns" ]] || exit 2
export TEST_DIR="$root/$(date +%F)/$(date +%H%M%S_%N)_${CASE}_$ns"
mkdir "$TEST_DIR"
export ROS_LOG_DIR="$TEST_DIR/ros"
echo "기록 $TEST_DIR"
echo "$TEST_DIR" > "$root/latest-$CASE"
date -Ins > "$TEST_DIR/time"
printf '%q ' bash field.sh run "$CASE" > "$TEST_DIR/command"
trap 'code=$?; date -Ins >> "$TEST_DIR/time"; echo "$code" >> "$TEST_DIR/time"; rm -f "$root/active-$CASE"; echo "결과 $TEST_DIR"' EXIT
source setup.sh
python3 -B -c 'import analyze,report,watch,amr_navigation.patrol_and_deploy_node'
python3 -B preflight.py 2>&1 | tee "$P/preflight.log"
echo "$P" > "$root/active-$CASE"
trap ':' INT
rc=0
python3 -Bu control.py 2>&1 | (trap '' INT; tee "$P/run.log") || rc=$?
trap - INT
if [[ -s "$P/info.txt" ]];then
  python3 -B analyze.py "$P" 2>&1 | tee "$P/analysis.log"
  python3 -B report.py "$P"
  echo "$P" > "$root/latest-$CASE"
  python3 -B -c 'import sys,json;v=json.load(open(sys.argv[1]));sys.exit(0 if v["procedure_ok"] and v["record_ok"] and (sys.argv[2]=="01" or v["audio_commands"]) else 1)' "$P/verdict.json" "$CASE" || rc=1
else
  echo '기록 미완료. run.log, nav.log, record.log 확인 필요'
  rc=1
fi
exit "$rc"
