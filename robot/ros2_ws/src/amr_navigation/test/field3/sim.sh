# ======================================================================
# [파일 역할] 격리 내부 시뮬레이터 기동
# [소속 파트] robot / amr_navigation 시험
# [핵심 로직] 격리를 확인하고 준비 신호 후 감독기를 시작한다.
# [입출력 계약] 환경 경로와 역할 → Gazebo 로그와 주행 기록
# [의존성/참고] amr_gazebo, control.py
# [기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
# [실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
# [격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
# ======================================================================
set -eo pipefail
[[ $POINT_ISOLATED == 1 && ( $2 == 01 || $2 == 02 ) ]] || exit 2
G=$1;export CASE=$2 MODE=sim
source "$G/sim_env.sh"
[[ $POINT_ISOLATED == 1 && $ROS_DOMAIN_ID == 81 && $(ip -o link|wc -l) == 1 ]]
source setup.sh
B="$TEST_DIR/prefix"
touch "$B/share/ament_index/resource_index/packages/amr_gazebo"
ln -s "$G" "$B/share/amr_gazebo"
bash "$G/drive.sh" --headless >"$TEST_DIR/gz.log" 2>&1 &
gz=$!
trap 'kill -TERM "$gz" 2>/dev/null || true' EXIT
until grep -q READY "$TEST_DIR/gz.log";do kill -0 $gz;sleep .3;done
python3 -Bu control.py
