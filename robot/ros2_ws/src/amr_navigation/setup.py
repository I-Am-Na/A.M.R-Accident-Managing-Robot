"""
===============================================================================
[파일 역할]    amr_navigation 설치 목록과 실행 명령 등록
[소속 파트]    robot
[핵심 로직]    launch/config 설치 및 순찰·관제 배치·카메라 보정·상대 필터·대피·복귀 실행 명령 등록
[입출력 계약]  순찰 전용과 관제 통합 주행 중 하나만 선택해 실행한다.
[의존성/참고]  package.xml
[실행 조건]    colcon 빌드 후 작업공간 환경을 적용한다.
===============================================================================
"""

from glob import glob

from setuptools import find_packages, setup

package_name = 'amr_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Team A3B3 AMR',
    maintainer_email='todo@example.com',
    description='A.M.R 갓길 구간 주행 (Nav2)',
    license='TODO',
    entry_points={
        'console_scripts': [
            'emergency_patrol_node = amr_navigation.emergency_patrol_node:main',
            'line_tracker_node = amr_navigation.line_tracker_node:main',
            'peer_scan_filter_node = amr_navigation.peer_scan_filter_node:main',
            'patrol_and_deploy_node = amr_navigation.patrol_and_deploy_node:main',
            'evac_evade_node = amr_navigation.evac_evade_node:main',
            'return_dock_node = amr_navigation.return_dock_node:main',
        ],
    },
)
