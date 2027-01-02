#!/bin/bash
# ======================================================================
# [파일 역할] 격리 모형 회차 실행
# [소속 파트] robot / amr_navigation 시험
# [핵심 로직] 주행 종료 후 기록과 위치를 별도로 판정한다.
# [입출력 계약] 01 또는 02 → MCAP과 판정 보고서
# [의존성/참고] isolate.sh, sim.sh, field.sh
# [기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
# [실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
# [격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
# ======================================================================
set -eo pipefail
cd "$(dirname "$(realpath "$0")")"
[[ $# == 1 && ( $1 == 01 || $1 == 02 ) ]] || { echo 'bash gazebo.sh 01 또는 02'; exit 2; }
export TZ=Asia/Seoul
G=$(realpath "${AMR_GAZEBO_DIR:-../../../amr_gazebo}")
[[ -r "$G/drive.sh" && -r "$G/sim_env.sh" ]] || { echo 'amr_gazebo 경로를 확인하세요.'; exit 2; }
root="${AMR_RESULTS_DIR:-$HOME/.local/share/amr/실험결과}/Gazebo/$(date +%F)"
mkdir -p "$root"
out=$(realpath "$root")/$(date +%H%M%S_%N)_field3_$1
mkdir "$out"
echo "$out"
date -Ins > "$out/time"
trap 'code=$?; date -Ins >> "$out/time"; echo "$code" >> "$out/time"' EXIT
printf '%q ' bash gazebo.sh "$1" > "$out/command"
sha256sum "$G"/{drive.sh,sim_env.sh,drive/*.py} > "$out/simulator.sha256"
# 중단된 주행도 남아 있는 MCAP을 분석하되 주행 오류를 성공으로 덮지 않는다.
rc=0
bash isolate.sh "$out" timeout 205 bash sim.sh "$G" "$1" 2>&1 | tee "$out/run.log" || rc=$?
if [[ -s "$out/info.txt" ]]; then
  bash isolate.sh "$out" bash field.sh report "$out" 2>&1 | tee "$out/analysis.log"
  /usr/bin/python3 - "$out/verdict.json" "$1" <<'PY' || rc=1
import json, sys
from pathlib import Path
v = json.loads(Path(sys.argv[1]).read_text())
ok = all(v[k] for k in ('sim', 'position_ok', 'procedure_ok', 'record_ok'))
sys.exit(0 if ok and (sys.argv[2] == '01' or v['audio_commands']) else 1)
PY
else
  echo 'MCAP 정보 누락. run.log와 record.log 확인 필요'
  rc=1
fi
exit "$rc"
