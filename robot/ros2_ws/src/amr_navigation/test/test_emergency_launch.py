"""
===============================================================================
[파일 역할] 원본 순찰 launch와 상속 노드 launch의 주행 실행 구성을 비교한다.
[소속 파트] robot / amr_navigation
[핵심 로직] 팀 launch와 통합 launch를 각각 구성해 주행·영상·동료 필터의 중복을 검사한다.
[입출력 계약] 로봇 namespace와 마스크 공유 여부를 입력하고 실행 동작 목록을 확인한다.
[의존성/참고] launch_ros, pytest, 교육장 지도 사본
[실행 조건] 노드·Nav2를 실행하지 않는다. 패키지 경로만 시험용으로 대체한다.
===============================================================================
"""
from pathlib import Path
from runpy import run_path
import shutil

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
import pytest

PACKAGE = Path(__file__).resolve().parents[1]


def configure(name, args):
    """선언된 기본값과 호출 인자를 사용해 프로세스 실행 전의 동작 목록을 얻는다."""
    module = run_path(str(PACKAGE / 'launch' / name))
    context = LaunchContext()
    context.launch_configurations.update(args)
    actions = []
    for item in module['generate_launch_description']().entities:
        if isinstance(item, DeclareLaunchArgument):
            item.execute(context)
        elif isinstance(item, OpaqueFunction):
            actions.extend(item.execute(context))
    return [a.node_executable for a in actions if isinstance(a, Node)]


@pytest.mark.parametrize('namespace,role,mask', [
    ('robot3', '', 'true'), ('robot11', '', 'true'), ('robot3', 'leader', 'false'),
])
def test_one_patrol(tmp_path, monkeypatch, namespace, role, mask):
    """지도·차선·동료 감시 구성은 유지하고 원본 대신 확장 노드를 한 번만 실행한다."""
    maps = tmp_path / 'maps'
    shutil.copytree(PACKAGE.parents[2] / 'maps', maps)
    monkeypatch.setattr('ament_index_python.packages.get_package_share_directory',
                        lambda package: str(PACKAGE))
    monkeypatch.setattr('tempfile.tempdir', str(tmp_path))
    args = dict(namespace=namespace, semantic_map=str(maps / 'semantic_map.json'),
                pair_role=role, mask_server=mask)
    original = configure('shoulder_keepout.launch.py', args)
    extended = configure('emergency_patrol.launch.py', args)
    assert original.count('patrol_and_deploy_node') == 1
    assert extended.count('emergency_patrol_node') == 1
    assert extended == ['emergency_patrol_node' if x == 'patrol_and_deploy_node' else x
                        for x in original]


def test_unknown_robot():
    """지정되지 않은 로봇에서 통합 주행이 시작되지 않아야 한다."""
    with pytest.raises(ValueError, match='namespace'):
        configure('emergency_patrol.launch.py', dict(namespace='other', semantic_map='unused'))
