"""
===============================================================================
[파일 역할] 팀 갓길 launch의 주행 실행 파일만 관제 대응 상속 노드로 교체한다.
[소속 파트] robot / amr_navigation
[핵심 로직] 원본 인자와 지도·Nav2·영상 구성을 재사용하고 주행 노드 하나만 선택한다.
[입출력 계약] namespace는 robot3(R1) 또는 robot11(R2). 기존 순찰 서비스와 TF를 유지한다.
             R2의 /cmd_audio는 해당 로봇의 cmd_audio로 연결한다.
[의존성/참고] shoulder_keepout.launch.py의 launch_setup, ROS 2 Jazzy
[실행 조건] 원본 실행 구성이 바뀌어 주행 노드를 특정할 수 없으면 실행을 중단한다.
===============================================================================
"""
from pathlib import Path
from runpy import run_path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, patrol_setup):
    """원본 동작 목록에서 순찰 노드 하나를 교체한다. 중복 주행은 허용하지 않는다."""
    def value(key):
        """팀 launch에 선언된 인자를 현재 로봇의 설정으로 해석한다."""
        return LaunchConfiguration(key).perform(context)

    namespace = value('namespace').strip('/')
    robot = {'robot3': 'R1', 'robot11': 'R2'}.get(namespace)
    if not robot:
        raise ValueError('관제 순찰에는 namespace:=robot3 또는 namespace:=robot11이 필요합니다.')
    actions = patrol_setup(context)
    indices = [i for i, action in enumerate(actions) if isinstance(action, Node)
               and action.node_package == 'amr_navigation'
               and action.node_executable == 'patrol_and_deploy_node']
    if len(indices) != 1:
        raise RuntimeError('팀 순찰 노드 한 개를 확인할 수 없습니다.')
    role = value('pair_role')
    actions[indices[0]] = Node(
        package='amr_navigation', executable='emergency_patrol_node', namespace=namespace,
        output='screen', parameters=[{
            'semantic_map': str(Path(value('semantic_map')).resolve()),
            'use_sim_time': value('use_sim_time') == 'true',
            'pair_role': role,
            'curve_corners': value('curve_corners') == 'true',
            'curve_early': float(value('curve_early')),
            'patrol_laps': int(value('patrol_laps')),
            'spin_overshoot_deg': float(value('spin_overshoot_deg')),
            'robot_id': robot,
            # 다른 로봇과 금지 지도를 공유하는 환경에서는 진입 통로를 열지 않는다.
            'incident_lane': robot == 'R1' and not role and value('mask_server') == 'true',
        }], remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'),
                        ('peer_status', value('peer_status_topic')), ('/cmd_audio', 'cmd_audio')])
    return actions


def generate_launch_description():
    """팀 인자 선언은 유지하고 원본과 확장 실행 함수가 함께 등록되는 것을 막는다."""
    team = run_path(str(Path(__file__).with_name('shoulder_keepout.launch.py')))
    entities = team['generate_launch_description']().entities
    if (not isinstance(entities[-1], OpaqueFunction)
            or not all(isinstance(item, DeclareLaunchArgument) for item in entities[:-1])):
        raise RuntimeError('팀 launch 구성을 다시 확인하세요.')
    return LaunchDescription([*entities[:-1], OpaqueFunction(
        function=launch_setup, args=[team['launch_setup']])])
