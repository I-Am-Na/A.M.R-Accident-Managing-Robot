#!/bin/bash
# ======================================================================
# [파일 역할] 실물 통신 차단
# [소속 파트] robot / amr_navigation 시험
# [핵심 로직] 네트워크와 공유 메모리를 분리하고 루프백만 허용한다.
# [입출력 계약] 출력 폴더와 명령 → 격리 프로세스
# [의존성/참고] unshare, Jazzy, 도메인 81
# [기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
# [실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
# [격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
# ======================================================================
# 개인 검증 전용. 외부 인터페이스, 호스트 PID·IPC·DDS 공유 메모리·임시 소켓을 분리한다.
set -eu
cd "$(dirname "$(realpath "$0")")"
exec env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin LANG=C.UTF-8 TZ=Asia/Seoul \
unshare --user --map-root-user --net --ipc --pid --fork --kill-child --mount --mount-proc bash -ec '
  mount --make-rprivate /
  for path in /tmp /dev/shm /run; do mount -t tmpfs tmpfs "$path"; done
  ip link set lo up
  [[ $(ip -o link | wc -l) == 1 && -z $(ip route) && -z $(ip -6 route show default) ]]
  ip -br addr
  readlink /proc/self/ns/{net,ipc,pid,mnt}
  export ROS_HOME=/tmp/ros XDG_RUNTIME_DIR=/tmp/runtime PYTHONDONTWRITEBYTECODE=1
  mkdir -m 700 "$XDG_RUNTIME_DIR"
  source /opt/ros/jazzy/setup.bash
  source "$HOME/turtlebot4_ws/install/setup.bash"
  unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS ROS_NAMESPACE FASTDDS_DEFAULT_PROFILES_FILE FASTRTPS_DEFAULT_PROFILES_FILE ROS_LOCALHOST_ONLY
  export POINT_ISOLATED=1 PYTHONPATH="$PWD:$PYTHONPATH" MPLCONFIGDIR=/tmp/mpl GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0=safe.directory GIT_CONFIG_VALUE_0="$(realpath ../../../../../..)"
  export TEST_DIR="$1" ROS_LOG_DIR="$1/ros" ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp SKIP_DEFAULT_XML=1 GZ_IP=127.0.0.1
  shift
  echo "$ROS_DOMAIN_ID $ROS_AUTOMATIC_DISCOVERY_RANGE $GZ_IP"
  exec "$@"
' isolated "$@"
