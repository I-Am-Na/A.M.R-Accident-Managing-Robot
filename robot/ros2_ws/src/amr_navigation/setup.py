"""
===============================================================================
[파일 역할]    amr_navigation 설치 목록과 실행 명령 등록
[소속 파트]    robot
[핵심 로직]    launch/config 설치, 노드 4개(주행, 카메라 위치 보정, R1 대피 유도, 복귀·도킹) 실행 명령 등록
[입출력 계약]  없음
[의존성/참고]  package.xml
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
            'line_tracker_node = amr_navigation.line_tracker_node:main',
            'peer_scan_filter_node = amr_navigation.peer_scan_filter_node:main',
            'patrol_and_deploy_node = amr_navigation.patrol_and_deploy_node:main',
            'evac_evade_node = amr_navigation.evac_evade_node:main',
            'return_dock_node = amr_navigation.return_dock_node:main',
        ],
    },
)
