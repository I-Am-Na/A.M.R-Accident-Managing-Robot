#!/usr/bin/env bash
# =============================================================================
# [파일 역할]    복귀·도킹 Gazebo 통합 테스트 실행
# [소속 파트]    robot (시험 전용)
# [핵심 로직]    시뮬레이터 전용 환경(도메인 81·LOCALHOST) 적용 -> pytest 실행
# [입출력 계약]  - Input : AMR_GAZEBO_DIR(시뮬레이터 폴더), --gui(화면 표시), pytest 인자
#                - Output: pytest 결과
# [의존성/참고]  AMR_Gazebo_v1.2.0/amr_gazebo/sim_env.sh
# =============================================================================
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export AMR_GAZEBO_DIR="${AMR_GAZEBO_DIR:-$HOME/Downloads/AMR_Gazebo_v1.2.0/amr_gazebo}"
if [[ ! -r "$AMR_GAZEBO_DIR/sim_env.sh" ]]; then
  echo "시뮬레이터를 찾을 수 없습니다: $AMR_GAZEBO_DIR (AMR_GAZEBO_DIR로 지정하세요)" >&2
  exit 1
fi
if [[ "${1:-}" = --gui ]]; then export AMR_GAZEBO_GUI=1; shift; fi
# 실제 로봇(도메인 3/4)과 섞이지 않도록 시뮬레이터가 정한 격리 환경을 그대로 쓴다.
source "$AMR_GAZEBO_DIR/sim_env.sh"
cd "$here/../.."
exec python3 -m pytest -s -v -p no:cacheprovider test/gazebo "$@"
