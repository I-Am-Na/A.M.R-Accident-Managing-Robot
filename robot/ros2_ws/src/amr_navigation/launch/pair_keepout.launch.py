"""
===============================================================================
[파일 역할] 두 로봇 시험에서 각 PC의 금지구역, Nav2, 선 추적만 기동한다.
[소속 파트] robot / amr_navigation / pair
[핵심 로직] 지도 사본 검증 → 금지 마스크 생성 → 필터와 주행 기반 노드 기동, 최종 속도는 정지기 경유
[입출력 계약] 입력은 semantic_map 경로와 robot3 또는 robot11 네임스페이스다.
             출력은 /keepout_filter_mask, /costmap_filter_info, pair_nav_vel, 선 추적 결과다.
[의존성/참고] shoulder_zone, turtlebot4_navigation, nav2_r2.yaml, SDD §3.1.2
[실행 조건] 위치 추정은 먼저 실행하고 순찰은 session.py의 Drive만 담당한다.
===============================================================================
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from nav2_common.launch import RewrittenYaml

from amr_navigation.shoulder_zone import load_shoulder_zone, write_keepout_mask


def launch_setup(context):
    """지도 검증이나 마스크 생성 실패 시 Nav2를 시작하지 않고 예외를 전파한다."""
    namespace = LaunchConfiguration('namespace').perform(context)
    semantic = Path(LaunchConfiguration('semantic_map').perform(context)).resolve()
    mask = semantic.with_name('keepout_mask.yaml')
    write_keepout_mask(load_shoulder_zone(semantic), mask)
    params = Path(get_package_share_directory('amr_navigation')) / 'config/nav2_r2.yaml'
    # 원본 Nav2는 그대로 두고 충돌 감시를 통과한 최종 출력만 독립 정지기로 보낸다.
    routed = RewrittenYaml(source_file=str(params), param_rewrites={'cmd_vel_out_topic': 'pair_nav_vel'})
    nav2 = Path(get_package_share_directory('turtlebot4_navigation')) / 'launch/nav2.launch.py'

    # 두 PC의 DDS 도메인은 분리돼 있다. 비용지도는 각 도메인의 절대 토픽을 구독한다.
    return [
        Node(package='nav2_map_server', executable='map_server', name='keepout_mask_server',
             output='screen', parameters=[{'yaml_filename': str(mask),
                                           'topic_name': 'keepout_filter_mask', 'frame_id': 'map'}]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server',
             name='costmap_filter_info_server', output='screen', parameters=[{
                 'type': 0, 'filter_info_topic': 'costmap_filter_info',
                 'mask_topic': '/keepout_filter_mask', 'base': 0.0, 'multiplier': 1.0}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_keepout', output='screen', parameters=[{
                 'autostart': True, 'node_names': ['keepout_mask_server', 'costmap_filter_info_server']}]),
        # 실물 도킹은 Create3 액션만 사용한다. 미사용 Nav2 도킹 서버의 직접 속도 출력을 분리한다.
        SetRemap("docking_server:cmd_vel", "pair_unused_dock_vel"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2)),
            launch_arguments={'params_file': routed, 'namespace': namespace,
                              'use_sim_time': 'false'}.items()),
        # 순찰 노드를 여기서도 실행하면 Drive와 Nav2 목표를 중복 전송할 수 있다.
        Node(package='amr_navigation', executable='line_tracker_node', output='screen',
             namespace=namespace, parameters=[{'semantic_map': str(semantic)}],
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
    ]


def generate_launch_description():
    """실물 시험용 지도 사본과 담당 로봇을 필수 인자로 받는다."""
    return LaunchDescription([
        DeclareLaunchArgument('semantic_map', description='시험용 semantic_map.json 사본'),
        DeclareLaunchArgument('namespace', choices=['robot3', 'robot11']),
        OpaqueFunction(function=launch_setup),
    ])
