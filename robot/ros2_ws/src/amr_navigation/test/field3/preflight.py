"""
======================================================================
[파일 역할] 실물 출발 전 검사
[소속 파트] robot / amr_navigation 시험
[핵심 로직] 중복 제어 노드와 필수 센서 발행자를 검사한다.
[입출력 계약] ROS 그래프 → 오류 시 실행 차단
[의존성/참고] rclpy, common
[기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
[실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
[격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
======================================================================
"""
import os,time,sys,shutil
import rclpy
from common import environment,require
ns='/'+environment(os.environ['CASE'],False)
require(os.environ.get('ROS_SUPER_CLIENT','').lower()=='true','대화형 환경에서 역할 선택 필요')
require(shutil.disk_usage(os.environ['TEST_DIR']).free>5*1024**3,'기록 공간 5 GiB 이상 필요')
rclpy.init()
node=rclpy.create_node('field3_preflight')
try:
    until=time.monotonic()+6
    while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.1)
    for topic in ['/clock','/keepout_filter_mask',ns+'/plan',ns+'/navigate_to_pose/_action/status',ns+'/cmd_audio']:
        require(not node.count_publishers(topic),'기존 발행자 확인 '+topic)
    for name,space in node.get_node_names_and_namespaces():
        if space==ns:require(name not in ('controller_server','bt_navigator','patrol_and_deploy_node','line_tracker_node','planner_server'),'중복 제어 '+name)
    for topic in ['map','amcl_pose','scan','odom','oakd/rgb/image_raw/compressed']:
        require(node.count_publishers(ns+'/'+topic)==1,'단일 발행자 확인 '+ns+'/'+topic)
    print('기존 위치추정·센서와 제어 중복 검사 완료')
finally:
    node.destroy_node()
    rclpy.shutdown()
