"""
===============================================================================
[파일 역할]    vision_r1 설치 목록과 실행 명령 등록
[소속 파트]    vision
[핵심 로직]    road_observation_node 실행 명령 등록
[입출력 계약]  없음
[의존성/참고]  package.xml. torch와 transformers(5 이상)는 pip으로 따로 설치
===============================================================================
"""

from setuptools import find_packages, setup

package_name = 'vision_r1'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Team A3B3 Vision',
    maintainer_email='todo@example.com',
    description='A.M.R R1 비전 (도로 인식)',
    license='TODO',
    entry_points={
        'console_scripts': [
            'road_observation_node = vision_r1.road_observation_node:main',
        ],
    },
)
