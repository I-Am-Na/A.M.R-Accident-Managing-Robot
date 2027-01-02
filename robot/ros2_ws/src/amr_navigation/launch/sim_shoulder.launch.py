"""
===============================================================================
[파일 역할]    Gazebo의 가상 로봇 한 대에 위치 추정과 갓길 주행을 연결한다. (실기 사용 금지)
[소속 파트]    robot
[핵심 로직]    1) 시뮬레이션 도메인 확인 -> 2) AMR_Map + AMCL 실행(도크 앞 초기 위치)
               -> 3) shoulder_keepout.launch.py 실행
[입출력 계약]  - Input : semantic_map:=<robot/maps/semantic_map.json 경로>(같은 폴더의
                         AMR_Map.yaml도 읽음), robot:=robot11 (R2 쪽 도크) 또는 robot3
                         두 대를 함께 켤 때는 sim_pair.launch.py 사용
               - Output: /<robot>/amcl_pose, /<robot>/cmd_vel
[의존성/참고]  amr_gazebo(start.sh, sim_env.sh), shoulder_keepout.launch.py
===============================================================================
"""

import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def launch_setup(context):
    """sim_env.sh를 거치지 않은 터미널이면 실행을 거부한다."""
    # 실기 도메인(3, 4)에서 켜면 가상 로봇용 명령이 실제 네트워크로 나갈 수 있다.
    if os.environ.get('ROS_DOMAIN_ID') != '81' or os.environ.get('ROS_DISCOVERY_SERVER'):
        raise RuntimeError('amr_gazebo의 sim_env.sh를 source한 새 터미널에서 실행하세요.')

    robot = LaunchConfiguration('robot').perform(context)
    # 실기(run_all.py)와 같은 지도를 쓰도록 semantic_map.json 옆의 SLAM 지도를 읽는다.
    # 설치된 launch 파일 위치로는 robot/maps를 찾을 수 없어 인자로 받은 경로를 기준으로 삼는다.
    semantic_map = Path(LaunchConfiguration('semantic_map').perform(context)).resolve()
    slam_map = semantic_map.with_name('AMR_Map.yaml')
    gazebo = Path(get_package_share_directory('amr_gazebo'))
    track = yaml.safe_load((gazebo / 'config/track_dimensions.yaml').read_text(encoding='utf-8'))
    fit = yaml.safe_load((gazebo / 'validation/fit.yaml').read_text(encoding='utf-8'))

    # amr_gazebo/drive/prepare.py의 출발 위치를 트랙 좌표에서 AMR_Map 좌표로 바꾼다.
    estimate = track['estimate']
    side = 1 if robot == 'robot3' else -1
    x = track['length'] / 2 - estimate['dock_back_clearance'] - 0.05 - 0.206
    y = estimate['dock_mid_y'] + side * track['dock_spacing'] / 2
    cos, sin = math.cos(fit['yaw_rad']), math.sin(fit['yaw_rad'])
    center_x, center_y = fit['track_center_in_map_m']

    localization = Path(get_package_share_directory('turtlebot4_navigation')) / 'config'
    amcl = yaml.safe_load((localization / 'localization.yaml').read_text(encoding='utf-8'))
    amcl_params = {
        **amcl['amcl']['ros__parameters'],
        'use_sim_time': True,
        'set_initial_pose': True,
        'initial_pose': {
            'x': center_x + cos * x - sin * y,
            'y': center_y + sin * x + cos * y,
            'z': 0.0,
            'yaw': fit['yaw_rad']},
    }
    remap_tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    here = Path(get_package_share_directory('amr_navigation')) / 'launch'
    return [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             namespace=robot, output='screen', parameters=[{
                 'use_sim_time': True,
                 'yaml_filename': str(slam_map)}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', namespace=robot,
             output='screen', parameters=[amcl_params], remappings=remap_tf),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', namespace=robot, output='screen',
             parameters=[{
                 'use_sim_time': True,
                 'autostart': True,
                 'node_names': ['map_server', 'amcl']}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(here / 'shoulder_keepout.launch.py')),
            launch_arguments={
                'semantic_map': LaunchConfiguration('semantic_map'),
                'namespace': robot,
                'camera_topic': 'rgbd_camera/image',  # 가상 카메라는 압축하지 않은 영상만 낸다
                'spin_overshoot_deg': '0.0',  # 가상 로봇은 명령이 늦지 않아 거의 더 돌지 않는다
                'curve_early': '0.05',  # 가상 로봇은 명령이 늦지 않아 조금만 일찍 돈다
                'seg_model': LaunchConfiguration('seg_model'),
                'curve_corners': LaunchConfiguration('curve_corners'),
                'patrol_laps': LaunchConfiguration('patrol_laps'),
                'pair_role': LaunchConfiguration('pair_role'),
                'peer_status_topic': LaunchConfiguration('peer_status_topic'),
                'mask_server': LaunchConfiguration('mask_server'),
                'use_sim_time': 'true'}.items()),
    ]


def generate_launch_description():
    """launch 인자를 선언하고 실행 항목을 구성한다."""
    return LaunchDescription([
        DeclareLaunchArgument('semantic_map', description='semantic_map.json 경로'),
        DeclareLaunchArgument('robot', default_value='robot11', choices=['robot3', 'robot11']),
        DeclareLaunchArgument('seg_model', default_value=''),
        DeclareLaunchArgument('curve_corners', default_value='false'),
        DeclareLaunchArgument('patrol_laps', default_value='0'),
        # 아래 셋은 sim_pair.launch.py가 두 대를 켤 때만 바꾼다.
        DeclareLaunchArgument('pair_role', default_value=''),
        DeclareLaunchArgument('peer_status_topic', default_value='peer_status'),
        DeclareLaunchArgument('mask_server', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
