"""
===============================================================================
[파일 역할] AMR_Gazebo v1.2.0 교육장에 정지한 두 로봇과 접근 차량을 추가한다.
[소속 파트] 로컬 Gazebo 시나리오
[핵심 로직] 원본 SDF와 재질 로드 → OAK-D RGB-D 설정 → 차량 속도 제어기 추가
[입출력 계약] ROS 영상 및 카메라 정보, 시험 전용 /lab/ 차량 제어와 계측
             정답 위치는 R2의 위험 판정 입력으로 전달하지 않는다.
[의존성/참고] nav2_minimal_tb4_description, Harmonic, AMR_Gazebo v1.2.0
[실행 조건] 고정 WARN 장면, 좌표는 원본 트랙 좌표계(m)
===============================================================================
"""

import subprocess
import xml.etree.ElementTree as E
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

ROOT = Path(__file__).resolve().parents[2]
R2_X = 0.33
START_X = -3.52
LANE = -0.72


def put(parent, key, value):
    """SDF 속성 요소를 추가하거나 교체한다."""
    element = parent.find(key)
    if element is None:
        element = E.SubElement(parent, key)
    element.text = str(value)


def assemble(temp, case):
    """원본 월드의 도로 형상과 좌표는 유지하고 임시 실행 파일만 생성한다."""
    source = ROOT / "worlds/amr_track.sdf"
    doc = E.parse(source)
    world = doc.find("world")
    for tag in ("uri", "albedo_map", "roughness_map"):
        for x in world.iter(tag):
            if x.text.startswith("../"):
                x.text = str((source.parent / x.text).resolve())
    world.find(".//camera_pose").text = "0 -2.1 5.9 0 1.28 1.570796"
    desc = Path(get_package_share_directory("nav2_minimal_tb4_description"))
    robot = temp / "tb.urdf"
    robot.write_bytes(
        subprocess.check_output(
            ["xacro", str(desc / "urdf/standard/turtlebot4.urdf.xacro")]
        )
    )
    sdf = subprocess.check_output(["gz", "sdf", "-p", str(robot)])
    # 기존 기본 모델의 카메라 자세를 그대로 쓴다. R1은 수신 확인만 하므로 센서를 비활성화한다.
    for name, x in [("R1", 3.19), ("R2", R2_X)]:
        m = E.fromstring(sdf).find("model")
        m.set("name", name)
        put(m, "pose", f"{x} {LANE} .008 0 0 3.14159265")
        for u in m.iter("uri"):
            u.text = u.text.replace(
                "model://nav2_minimal_tb4_description/", str(desc) + "/"
            )
        for link in m.iter("link"):
            for sensor in link.findall("sensor"):
                if name == "R1" or sensor.get("type") != "rgbd_camera":
                    link.remove(sensor)
                    continue
                put(sensor, "topic", "/R2/oakd")
                put(sensor, "update_rate", 12)
                put(sensor, "visualize", "false")
                put(sensor, "gz_frame_id", "oakd_rgb_camera_optical_frame")
                c = sensor.find("camera")
                put(c.find("image"), "width", 640)
                put(c.find("image"), "height", 480)
                put(c.find("clip"), "near", 0.10)
                put(c.find("clip"), "far", 10)
                put(c, "visibility_mask", 1073741823)
        for plugin in m.findall("plugin"):
            m.remove(plugin)
        world.append(m)
    # 차량 앞면은 중심에서 +0.30 m. 접근 차량은 Gazebo 속도 제어기로 직진한다.
    for moving in (False, True):
        m = E.parse(ROOT / "models/incident_car.sdf").find("model")
        if moving:
            m.set("name", "approach")
            y = LANE if case != "adjacent" else -0.385
            put(m, "static", "false")
            put(m, "pose", f"{START_X} {y} .002 0 0 0")
            put(m.find("link"), "gravity", "false")
            system = E.SubElement(
                m,
                "plugin",
                name="gz::sim::systems::VelocityControl",
                filename="gz-sim-velocity-control-system",
            )
            put(system, "topic", "/lab/car_velocity")
            odom = E.SubElement(
                m,
                "plugin",
                name="gz::sim::systems::OdometryPublisher",
                filename="gz-sim-odometry-publisher-system",
            )
            put(odom, "odom_topic", "/lab/car_truth")
            put(odom, "odom_publish_frequency", 50)
            put(odom, "dimensions", 2)
        else:
            put(m, "pose", f"2.63 {LANE} .002 0 0 0")
            for z in m.findall('.//visual[@name="panel"]/material/*') + m.findall(
                './/visual[@name="roof"]/material/*'
            ):
                z.text = ".22 .43 .68 1"
        world.append(m)
    # 상공 카메라는 증빙 영상용이며 위험 추정기와 연결하지 않는다.
    observer = E.fromstring("""<model name="overview"><static>true</static><pose>0 0 5.4 0 1.57079632679 1.57079632679</pose>
    <link name="mount"><sensor name="record" type="camera"><always_on>true</always_on><topic>/lab/overview</topic>
    <update_rate>10</update_rate><camera><horizontal_fov>1.31</horizontal_fov><image><width>1280</width><height>540</height></image>
    <clip><near>0.1</near><far>12</far></clip></camera></sensor></link></model>""")
    world.append(observer)
    doc.write(temp / "scene.sdf", encoding="utf-8", xml_declaration=True)
    config = []
    for topic, ros, kind, msg in [
        ("/clock", "/clock", "rosgraph_msgs/msg/Clock", "Clock"),
        ("/R2/oakd/image", "/lab/rgb", "sensor_msgs/msg/Image", "Image"),
        (
            "/R2/oakd/depth_image",
            "/oakd/stereo/image_raw",
            "sensor_msgs/msg/Image",
            "Image",
        ),
        (
            "/R2/oakd/camera_info",
            "/oakd/camera_info",
            "sensor_msgs/msg/CameraInfo",
            "CameraInfo",
        ),
        ("/lab/overview", "/lab/overview", "sensor_msgs/msg/Image", "Image"),
        ("/lab/car_truth", "/lab/car_truth", "nav_msgs/msg/Odometry", "Odometry"),
        ("/lab/car_velocity", "/lab/car_velocity", "geometry_msgs/msg/Twist", "Twist"),
    ]:
        config.append(
            {
                "gz_topic_name": topic,
                "ros_topic_name": ros,
                "ros_type_name": kind,
                "gz_type_name": "gz.msgs." + msg,
                "direction": "ROS_TO_GZ" if msg == "Twist" else "GZ_TO_ROS",
                "publisher_queue": 2,
                "subscriber_queue": 2,
            }
        )
    (temp / "bridge.yaml").write_text(yaml.safe_dump(config))
