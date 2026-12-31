"""
===============================================================================
[파일 역할]    갓길 금지구역을 만들고 Nav2(R2 설정)와 갓길 주행 노드를 함께 실행한다.
[소속 파트]    robot
[핵심 로직]    1) semantic_map.json -> keepout_mask 재생성 -> 2) 금지구역 서버 실행
               -> 3) Nav2, patrol_and_deploy_node, line_tracker_node 실행
[입출력 계약]  - Input : semantic_map:=<robot/maps/semantic_map.json 경로>
                         namespace:=robot11 (R2 실기), 시뮬레이션은 sim_shoulder.launch.py 사용
               - Output: /keepout_filter_mask, /costmap_filter_info
[의존성/참고]  shoulder_zone.py, config/nav2_r2.yaml, turtlebot4_navigation
               위치 추정(map_server, amcl)은 이 파일 전에 따로 실행한다.
===============================================================================
"""

from pathlib import Path

from amr_navigation.shoulder_zone import load_shoulder_zone, write_keepout_mask
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    """갓길 구간이 잘못됐으면 예외로 launch 전체를 중단한다(구간 없이 주행 금지)."""
    semantic_map = Path(LaunchConfiguration('semantic_map').perform(context)).resolve()
    mask_yaml = semantic_map.with_name('keepout_mask.yaml')
    # 매번 다시 만들어, 선 지도를 바꾼 뒤 예전 금지구역이 남아 쓰이는 일을 막는다.
    write_keepout_mask(load_shoulder_zone(semantic_map), mask_yaml)

    namespace = LaunchConfiguration('namespace').perform(context)
    sim_time = LaunchConfiguration('use_sim_time').perform(context)
    remap_tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    node_params = [{
        'use_sim_time': sim_time == 'true',
        'semantic_map': str(semantic_map),
        'camera_topic': LaunchConfiguration('camera_topic').perform(context),
        'spin_overshoot_deg': float(LaunchConfiguration('spin_overshoot_deg').perform(context))}]
    params = str(Path(get_package_share_directory('amr_navigation')) / 'config' / 'nav2_r2.yaml')
    nav2_launch = Path(get_package_share_directory('turtlebot4_navigation')) / 'launch'
    return [
        Node(package='nav2_map_server', executable='map_server', name='keepout_mask_server',
             output='screen', parameters=[{
                 'yaml_filename': str(mask_yaml),
                 'topic_name': 'keepout_filter_mask',
                 'frame_id': 'map'}]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server',
             name='costmap_filter_info_server', output='screen', parameters=[{
                 'type': 0,  # 0 = 진입 금지(keepout) 필터
                 'filter_info_topic': 'costmap_filter_info',
                 # '/'가 없으면 costmap이 /global_costmap/ 아래에서 찾아 필터가 적용되지 않는다.
                 'mask_topic': '/keepout_filter_mask',
                 'base': 0.0,
                 'multiplier': 1.0}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_keepout', output='screen', parameters=[{
                 'autostart': True,
                 'node_names': ['keepout_mask_server', 'costmap_filter_info_server']}]),
        # 금지구역이 없는 기본 설정으로 Nav2를 켜는 실수를 막기 위해 여기서 함께 실행한다.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2_launch / 'nav2.launch.py')),
            launch_arguments={
                'params_file': params,
                'namespace': namespace,
                'use_sim_time': sim_time}.items()),
        Node(package='amr_navigation', executable='patrol_and_deploy_node', output='screen',
             namespace=namespace, parameters=node_params, remappings=remap_tf),
        # 영상 처리가 정지·취소 처리를 늦추지 않도록 주행 노드와 분리한다.
        Node(package='amr_navigation', executable='line_tracker_node', output='screen',
             namespace=namespace, parameters=node_params,
             remappings=remap_tf),
    ]


def generate_launch_description():
    """launch 인자를 선언하고 실행 항목을 구성한다."""
    return LaunchDescription([
        DeclareLaunchArgument('semantic_map', description='semantic_map.json 경로'),
        DeclareLaunchArgument('namespace', default_value='', description='로봇 이름. R2 실기는 robot11'),
        DeclareLaunchArgument('camera_topic', default_value='oakd/rgb/image_raw/compressed'),
        # 실기 측정값 31~42도(회전 속도 1.0)를 지금 속도 0.5에 맞춰 절반으로 둔 값.
        DeclareLaunchArgument('spin_overshoot_deg', default_value='18.0',
                              description='회전을 멈출 때 더 도는 각도(도). 명령에서 미리 뺀다'),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=launch_setup),
    ])
