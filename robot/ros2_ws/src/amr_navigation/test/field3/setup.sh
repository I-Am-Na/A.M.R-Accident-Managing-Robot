#!/bin/bash
# ======================================================================
# [파일 역할] 회차별 Nav2 구성
# [소속 파트] robot / amr_navigation 시험
# [핵심 로직] 원본 지도를 복사하고 정렬 플러그인을 빌드한다.
# [입출력 계약] TEST_DIR → 임시 ROS 패키지와 해시 목록
# [의존성/참고] CMake, AxisChecker
# [기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
# [실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
# [격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
# ======================================================================
# 원본 대신 실행 폴더에 ROS 패키지 진입점과 임시 설정만 만든다.
set -eo pipefail
P=$TEST_DIR
N="$(realpath ../..)"
export PYTHONPATH="$PWD:$PWD/../gazebo/incident_deployment:$N:$PYTHONPATH"
python3 -B common.py
cp -r "$N/../../../maps" "$P/maps"
git -C "$N" rev-parse HEAD > "$P/head"
sha256sum *.py *.sh *.bash ../gazebo/incident_deployment/{checker.cpp,corridor.py,CMakeLists.txt} baseline.sha256 > "$P/version_field"
cp baseline.sha256 "$P/sources"
B="$P/prefix"
mkdir -p "$B"/{share/ament_index/resource_index/{packages,nav2_core__pluginlib__plugin},share/amr_navigation/config,share/axis_checker,lib/amr_navigation}
touch "$B"/share/ament_index/resource_index/packages/{amr_navigation,axis_checker}
cp -r "$N/launch" "$B/share/amr_navigation/launch"
sed 's/nav2_controller::SimpleGoalChecker/AxisChecker/' "$N/config/nav2_r2.yaml" > "$P/nav2.yaml"
cp "$P/nav2.yaml" "$B/share/amr_navigation/config/nav2_r2.yaml"
echo "<package><name>axis_checker</name></package>" >"$B/share/axis_checker/package.xml"
echo share/axis_checker/plugins.xml >"$B/share/ament_index/resource_index/nav2_core__pluginlib__plugin/axis_checker"
echo '<library path="axis_checker"><class type="AxisChecker" base_class_type="nav2_core::GoalChecker"/></library>' >"$B/share/axis_checker/plugins.xml"
cmake -S ../gazebo/incident_deployment -B "$P/build" >"$P/build.log" 2>&1
cmake --build "$P/build" >>"$P/build.log" 2>&1
cp "$P/build/libaxis_checker.so" "$B/lib/"
sha256sum "$B/lib/libaxis_checker.so" >>"$P/sources"
ln -s "$PWD/bridge.py" "$B/lib/amr_navigation/patrol_and_deploy_node"
printf '#!/usr/bin/python3\nfrom amr_navigation.line_tracker_node import main\nmain()\n' > "$B/lib/amr_navigation/line_tracker_node"
chmod +x "$B/lib/amr_navigation/line_tracker_node"
export AMENT_PREFIX_PATH="$B:$AMENT_PREFIX_PATH"
