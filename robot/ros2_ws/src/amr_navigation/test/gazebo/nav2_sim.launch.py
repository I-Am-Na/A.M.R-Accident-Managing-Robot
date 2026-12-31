"""
===============================================================================
[파일 역할]    Gazebo의 robot3 한 대에 위치 추정(AMCL)과 Nav2를 연결하는 시험용 launch
[소속 파트]    robot (시험 전용)
[핵심 로직]    Nav2를 네임스페이스 없이 띄우고 센서·TF·속도만 /robot3/*로 연결
               -> 시험 대상 노드가 실제 로봇과 같은 토픽·액션 이름을 그대로 사용
[입출력 계약]  - Input : /robot3/scan, /robot3/odom, /robot3/tf, map 인자(지도 yaml)
               - Output: /navigate_to_pose, /amcl_pose, /robot3/cmd_vel
[의존성/참고]  nav2_bringup 기본 파라미터 + nav2_sim.yaml
===============================================================================
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

REMAPS = [(name, f'/robot3{name}') for name in ('/tf', '/tf_static', '/scan', '/odom', '/cmd_vel')]
SERVERS = [('nav2_map_server', 'map_server'), ('nav2_amcl', 'amcl'),
           ('nav2_controller', 'controller_server'), ('nav2_planner', 'planner_server'),
           ('nav2_behaviors', 'behavior_server'), ('nav2_bt_navigator', 'bt_navigator')]


def generate_launch_description():
    """복귀 주행에 필요한 Nav2 서버만 실행한다."""
    params = [
        str(Path(get_package_share_directory('nav2_bringup')) / 'params/nav2_params.yaml'),
        str(Path(__file__).with_name('nav2_sim.yaml')),  # 뒤에 온 값이 기본값을 덮어쓴다
        {'yaml_filename': LaunchConfiguration('map')}]
    return LaunchDescription([
        DeclareLaunchArgument('map'),
        *[Node(package=package, executable=name, name=name, parameters=params,
               remappings=REMAPS, arguments=['--ros-args', '--log-level', 'warn'])
          for package, name in SERVERS],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager', parameters=[{
                 'use_sim_time': True, 'autostart': True,
                 'node_names': [name for _, name in SERVERS]}])])
