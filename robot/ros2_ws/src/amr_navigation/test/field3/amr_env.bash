# ======================================================================
# [파일 역할] 담당 PC 통신 환경 선택
# [소속 파트] robot / amr_navigation 시험
# [핵심 로직] 로봇에 직접 연결된 PC 주소로 도메인과 서버를 지정한다.
# [입출력 계약] 역할 → 현재 셸의 ROS 환경 변수
# [의존성/참고] Fast DDS, iproute2
# [기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
# [실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
# [격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
# ======================================================================
# Bash에서 source로 불러온다. 불러올 때는 함수만 정의하며 ROS를 실행하지 않는다.
# Jazzy와 TurtleBot 4 작업공간이 설정된 새 터미널에서 역할을 하나씩 선택한다.
if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    printf '사용법: source "%s"\n' "$0" >&2
    exit 2
fi

amr_status() {
    local label='등록된 조합과 다름'
    case "${ROS_DOMAIN_ID-}|${ROS_DISCOVERY_SERVER-}" in
        '3|;;;'*':11811;') label='R1 /robot3' ;;
        '4|;;;;'*':11812;') label='R2 /robot11' ;;
    esac
    printf '%s · 환경값만 표시 (연결 미확인)\n' "$label"
    printf 'ROS_DOMAIN_ID=%s\nROS_DISCOVERY_SERVER="%s"\nRMW_IMPLEMENTATION=%s\nROS_SUPER_CLIENT=%s\n' \
        "${ROS_DOMAIN_ID-}" "${ROS_DISCOVERY_SERVER-}" "${RMW_IMPLEMENTATION-}" "${ROS_SUPER_CLIENT-}"
}

_amr_select_robot_env() {
    local robot domain server target port slots pc
    case "${1-}" in
        R1) robot=robot3; domain=3; target=192.168.107.103; port=11811; slots=';;;' ;;
        R2) robot=robot11; domain=4; target=192.168.107.111; port=11812; slots=';;;;' ;;
        *) return 2 ;;
    esac
    case "${ROS_NAMESPACE-}" in
        ''|/|"$robot"|"/$robot") ;;
        *) printf '다른 ROS_NAMESPACE가 설정되어 있어 변경하지 않았습니다. 새 터미널을 사용하세요.\n' >&2; return 1 ;;
    esac
    if [[ -n ${ROS_STATIC_PEERS-} || ${ROS_LOCALHOST_ONLY-} == 1 ||
          ${ROS_AUTOMATIC_DISCOVERY_RANGE-} == OFF || ${ROS_AUTOMATIC_DISCOVERY_RANGE-} == LOCALHOST ]]; then
        printf '별도 탐색 설정이 있어 변경하지 않았습니다. 새 터미널을 사용하세요.\n' >&2
        return 1
    fi
    # 계약 §1.1에서 서버는 담당 PC다. 로봇으로 향하는 로컬 경로의 출발 IP만 읽는다.
    pc=$(ip -4 route get "$target" | awk '/ via / {exit} {for(i=1;i<NF;i++) if ($i=="src") {print $(i+1); exit}}')
    case "$pc" in
        ''|127.*|192.168.107.103|192.168.107.111)
            printf '담당 PC의 직접 연결 IPv4 주소를 확인하세요. 환경을 변경하지 않았습니다.\n' >&2
            return 1 ;;
    esac
    server="${slots}${pc}:${port};"
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    if [[ -t 0 ]]; then export ROS_SUPER_CLIENT=True; else export ROS_SUPER_CLIENT=False; fi
    export ROS_DOMAIN_ID="$domain"
    export ROS_DISCOVERY_SERVER="$server"
    amr_status
}

amr_r1() { _amr_select_robot_env R1; }
amr_r2() { _amr_select_robot_env R2; }
