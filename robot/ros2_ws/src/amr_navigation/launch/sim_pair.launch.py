"""
===============================================================================
[파일 역할]    Gazebo의 가상 로봇 두 대를 간격 2m로 함께 순찰시킨다. (실기 사용 금지)
[소속 파트]    robot
[핵심 로직]    sim_shoulder.launch.py를 로봇마다 한 번씩 켠다.
               robot3 = 앞(R1, leader), robot11 = 뒤(R2, follower)
[입출력 계약]  - Input : semantic_map:=<robot/maps/semantic_map.json 경로>
               - Output: 서로의 /<robot>/pair_status를 상대의 peer_status로 연결
[의존성/참고]  sim_shoulder.launch.py, config/fastdds_sim_pair.xml, amr_gazebo(sim_env.sh)
               실기는 두 PC의 ROS 도메인이 달라(계약서 1.1) 이 연결을 쓸 수 없다. PC 3가 상대의
               telemetry를 전달해 주는 기능이 먼저 필요하다.
===============================================================================
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """두 로봇의 실행 항목을 구성한다."""
    share = Path(get_package_share_directory('amr_navigation'))
    here = share / 'launch'
    robots = [('robot3', 'leader', 'robot11'), ('robot11', 'follower', 'robot3')]
    return LaunchDescription([
        DeclareLaunchArgument('semantic_map', description='semantic_map.json 경로'),
        DeclareLaunchArgument('seg_model', default_value=''),
        DeclareLaunchArgument('curve_corners', default_value='false'),
        # 두 대면 프로그램이 32개를 넘어, 기본 설정으로는 일부가 서로를 찾지 못한다.
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',
                               str(share / 'config' / 'fastdds_sim_pair.xml')),
        # 한 로봇의 launch 값이 다른 로봇으로 새어 나가지 않도록 묶음마다 따로 둔다.
        *[GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(here / 'sim_shoulder.launch.py')),
            launch_arguments={
                'semantic_map': LaunchConfiguration('semantic_map'),
                'robot': robot,
                'seg_model': LaunchConfiguration('seg_model'),
                'curve_corners': LaunchConfiguration('curve_corners'),
                'pair_role': role,
                'peer_status_topic': f'/{peer}/pair_status',
                'mask_server': str(role == 'leader').lower()}.items())])
          for robot, role, peer in robots],
    ])
