"""
===============================================================================
[파일 역할] 로봇 한 대당 기존 Nav2 구성, R2 갓길 회피, 복귀와 R1 대피·관측을 실행한다.
[소속 파트] robot / amr_navigation
[핵심 로직] 도메인·역할·좌표·팀 버전 점검 → 순찰 한 개 교체 → 승인 명령만 복귀로 전달
[입출력 계약] namespace, semantic_map, dock_pose=[x,y,yaw], R1 safe_xy=[x,y]
             두 대는 별도 도메인과 마스크, peer_ip 및 AMR_PAIR_KEY_FILE을 사용한다.
[의존성/참고] shoulder_keepout.launch.py, a114f9c, 계약 §1~3
[실행 조건] 위치 추정·언도킹 완료, 센서 정렬과 지도 검수 후 외부에서 순찰을 지시한다.
===============================================================================
"""
import json
import math
import os
from pathlib import Path
from runpy import run_path
import sys
from tempfile import TemporaryDirectory
import shutil

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from amr_navigation.evac_evade_core import EvacEvadeCore
from amr_navigation.mission_peer import settings
from amr_navigation.shoulder_zone import load_shoulder_zone


def point(text, size, zone):
    """현장 승인 위치를 map m·rad로 검사한다. 미입력이나 금지구역이면 기동하지 않는다."""
    values = json.loads(text)
    if (not isinstance(values, list) or len(values) != size
            or not all(type(v) in (int, float) and math.isfinite(v) for v in values)
            or (size == 3 and abs(values[2]) > math.pi) or not zone.fits_robot(*values[:2])):
        raise ValueError('갓길 안의 검수된 좌표가 필요합니다.')
    return list(map(float, values))


def setup(context, team):
    """완성된 팀 실행 목록의 주행 항목만 교체한다. 다중 마스크 공유는 허용하지 않는다."""
    def arg(name):
        """현재 로봇의 launch 인자 문자열을 반환한다."""
        return LaunchConfiguration(name).perform(context)

    ns = arg('namespace')
    if ns not in ('robot3', 'robot11'):
        raise ValueError('namespace는 robot3 또는 robot11이어야 합니다.')
    robot, domain, role = {'robot3': ('R1', '3', 'leader'),
                           'robot11': ('R2', '4', 'follower')}[ns]
    if os.environ.get('ROS_DOMAIN_ID') != domain or arg('mask_server') != 'true':
        raise ValueError('로봇 전용 도메인과 단독 mask_server가 필요합니다.')
    pair = arg('pair_role')
    if pair and (pair != role or arg('use_sim_time') == 'true'):
        raise ValueError('두 PC의 역할과 동기화된 실시간 시계를 확인하세요.')
    semantic = Path(arg('semantic_map')).resolve()
    if semantic.name != 'semantic_map.json':
        raise ValueError('교육장 semantic_map.json이 필요합니다.')
    zone = load_shoulder_zone(semantic)
    dock = point(arg('dock_pose'), 3, zone)
    if pair:
        settings(semantic, arg('peer_ip'))
    sim = arg('use_sim_time') == 'true'
    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    routed = [('/amr/ws_command', 'mission_command')]
    params = dict(robot_id=robot, semantic_map=str(semantic), use_sim_time=sim,
                  incident_lane=True, pair_role=pair,
                  patrol_laps=int(arg('patrol_laps')), curve_corners=arg('curve_corners') == 'true',
                  spin_overshoot_deg=float(arg('spin_overshoot_deg')), curve_early=float(arg('curve_early')))
    if pair:
        params['peer_ip'] = arg('peer_ip')
    extra = [Node(package='amr_navigation', executable='return_dock_node', namespace=ns,
                  parameters=[dict(robot_id=robot, dock_approach_pose=dock, use_sim_time=sim)],
                  remappings=routed, output='screen')]
    if robot == 'R1':
        if not hasattr(EvacEvadeCore, 'on_move_result'):
            raise RuntimeError('a114f9c의 대피 결과 수신부가 포함된 빌드가 필요합니다.')
        params['safe_xy'] = point(arg('safe_xy'), 2, zone)
        extra.append(Node(package='amr_navigation', executable='evac_evade_node', namespace=ns,
                          parameters=[{'use_sim_time': sim}], remappings=routed, output='screen'))
        if arg('observe') == 'true':
            yaw = float(arg('forward_yaw_rad'))
            if not arg('rgb_frame').strip() or not abs(yaw) <= math.pi:
                raise ValueError('R1 광학 프레임과 직선 구간 진행각이 필요합니다.')
            extra.append(Node(executable=sys.executable, namespace=ns, output='screen',
                              arguments=['-m', 'amr_navigation.mission_observer'],
                              parameters=[dict(rgb_frame=arg('rgb_frame'), forward_yaw_rad=yaw,
                                               use_sim_time=sim)],
                              remappings=tf + [('/oakd/stereo/image_raw', arg('depth_topic')),
                                               ('/oakd/camera_info', arg('info_topic'))]))
    # 팀 launch의 마스크 생성이 원본 maps 파일을 덮지 않게 실행별 지도 사본을 사용한다.
    temp = TemporaryDirectory(prefix='mission_maps_')
    cleanup = RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
        function=lambda context: temp.cleanup())]))
    copy = Path(temp.name) / 'maps'
    copy.mkdir()
    # 팀 실행에 필요한 지도 자산만 임시 경로로 복사한다.
    for name in ('semantic_map.json', 'shoulder_lines.yaml', 'shoulder_lines.png',
                 'AMR_Map.yaml', 'AMR_Map.pgm'):
        shutil.copyfile(semantic.parent / name, copy / name)
    context.launch_configurations['semantic_map'] = str(copy / semantic.name)
    try:
        actions = team(context)
    finally:
        context.launch_configurations['semantic_map'] = str(semantic)
    indices = [i for i, a in enumerate(actions) if isinstance(a, Node)
               and a.node_package == 'amr_navigation' and a.node_executable == 'patrol_and_deploy_node']
    if len(indices) != 1:
        raise RuntimeError('순찰 노드 한 개가 필요합니다.')
    actions[indices[0]] = Node(executable=sys.executable, arguments=['-m', 'amr_navigation.mission_node'],
                               namespace=ns, output='screen', parameters=[params],
                               remappings=tf + [('/cmd_audio', 'cmd_audio'),
                                                ('peer_status', arg('peer_status_topic'))])
    return [cleanup, *actions, *extra]


def generate_launch_description():
    """기존 launch 인자를 재사용하며 현장 좌표를 시험 좌표로 대체하지 않는다."""
    team = run_path(str(Path(__file__).with_name('shoulder_keepout.launch.py')))
    items = team['generate_launch_description']().entities
    if not isinstance(items[-1], OpaqueFunction) or not all(
            isinstance(a, DeclareLaunchArgument) for a in items[:-1]):
        raise RuntimeError('팀 launch 구조를 확인하세요.')
    args = [DeclareLaunchArgument(k, default_value='') for k in
            ('safe_xy', 'peer_ip', 'rgb_frame', 'forward_yaw_rad')]
    return LaunchDescription([*items[:-1], *args, DeclareLaunchArgument('dock_pose'),
        DeclareLaunchArgument('observe', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('depth_topic', default_value='oakd/stereo/image_raw'),
        DeclareLaunchArgument('info_topic', default_value='oakd/camera_info'),
        OpaqueFunction(function=setup, args=[team['launch_setup']])])
