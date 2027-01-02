#!/bin/bash
# ============================================================================
# [파일 역할] 두 노트북에서 사용하는 통합 시험 진입점
# [소속 파트] robot / AMR 실물 시험
# [핵심 로직] 의존성 및 역할 검사 → 전용 launch 빌드와 지도 사본 → 명시한 단계만 실행
# [입출력 계약] check, build, link, inspect, loc, rviz, nav, run과 역할 → 각 PC의 ROS 2
# [의존성/참고] Jazzy, TurtleBot4, field3 환경 함수, 계약 §1
# 로컬 검사는 실물 DDS에 접속하지 않는다.
# 실물은 기존 담당 PC 서버와 직접 연결된 환경에서만 실행한다.
# ============================================================================
set -eo pipefail
umask 077
cd "$(dirname "$(realpath "$0")")"
N=$(realpath ../..)
R=$(realpath "$N/../../..")
base="${XDG_CACHE_HOME:-$HOME/.cache}/amr-pair"
source /opt/ros/jazzy/setup.bash
source "$HOME/turtlebot4_ws/install/setup.bash"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$N:$PWD:$PYTHONPATH"
case "$1" in
 check)
    unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    /usr/bin/python3 link.py
    exec /usr/bin/python3 -c 'import drive, session; print("모듈 확인 완료")';;
 build)
    mkdir -p "$base"
    ver=$(/usr/bin/python3 link.py --version)
    cd "$base"
    rm -f pair.version
    if ! command -v colcon >/dev/null && [[ -x "$HOME/venvs/rokey_venv/bin/colcon" ]]; then
        export PATH="$PATH:$HOME/venvs/rokey_venv/bin"
    fi
    colcon build --base-paths "$N" --packages-select amr_navigation
    mkdir -p maps
    cp -a "$R/maps/." maps/
    printf "%s\n" "$ver" > pair.version
    exit;;
 link|inspect|loc|rviz|nav|run) ;;
 *) echo 'bash pair.sh check | build | link/inspect/loc/rviz/nav/run R1 또는 R2 [상대 PC IP]'; exit 2;;
esac
[[ -t 0 && -z "$POINT_ISOLATED" && -f "$base/install/setup.bash" ]] || exit 2
version=$(/usr/bin/python3 link.py --version)
[[ -n "$version" && $(cat "$base/pair.version") == "$version" ]] || { echo '변경 감지. 양쪽 재빌드 필요'; exit 1; }
source "$base/install/setup.bash"
cmp "$N/launch/pair_keepout.launch.py" "$base/install/amr_navigation/share/amr_navigation/launch/pair_keepout.launch.py"
cmp "$N/config/nav2_r2.yaml" "$base/install/amr_navigation/share/amr_navigation/config/nav2_r2.yaml"
source ../field3/amr_env.bash
case "$2" in
 R1) amr_r1; ns=robot3;;
 R2) amr_r2; ns=robot11;;
 *) exit 2;;
esac
export FASTRTPS_DEFAULT_PROFILES_FILE="$N/config/fastdds_real.xml"
export ROS_SUPER_CLIENT=False
export PYTHONPATH="$N:$PWD:$PYTHONPATH"
for f in AMR_Map.yaml AMR_Map.pgm semantic_map.json shoulder_lines.yaml shoulder_lines.png; do
    cmp "$base/maps/$f" "$R/maps/$f" || exit 1
done
case "$1" in
 inspect) ROS_SUPER_CLIENT=True exec /usr/bin/python3 guard.py "$ns" inspect;;
 loc) exec ros2 launch turtlebot4_navigation localization.launch.py namespace:="$ns" map:="$base/maps/AMR_Map.yaml" use_sim_time:=false;;
 rviz) exec ros2 launch turtlebot4_viz view_navigation.launch.py namespace:="$ns" use_sim_time:=false;;
 nav) exec ros2 launch amr_navigation pair_keepout.launch.py namespace:="$ns" semantic_map:="$base/maps/semantic_map.json";;
 link|run)
    [[ $# == 3 && $(timedatectl show -p NTPSynchronized --value) == yes ]]
    if [[ $1 == link ]]; then
        PAIR_LAUNCH="link-$2" exec /usr/bin/python3 -u session.py "$2" "$3"
    fi
    exec 9>"$base/pair.lock"
    flock -n 9 || exit 1
    export PAIR_LAUNCH="$2"
    exec /usr/bin/python3 -u session.py "$2" "$3";;
esac
