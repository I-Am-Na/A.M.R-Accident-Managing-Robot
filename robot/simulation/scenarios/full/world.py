"""
===============================================================================
[파일 역할] 한 Gazebo 월드에 독립된 사고 차량과 두 TurtleBot4와 센서 브리지를 배치한다.
[소속 파트] robot / 로컬 통합 시험
[핵심 로직] Xacro 변환 → 로봇별 Gazebo 토픽 분리 → ROS 도메인별 브리지 설정
[입출력 계약] 입력은 공통 월드와 시나리오의 로봇·차량 자세다.
             출력은 임시 월드, TF 및 브리지 설정 파일이다.
[의존성/참고] ROS 2 Jazzy, Gazebo Harmonic, nav2_minimal_tb4_description
[실행 조건] /clock만 공유하며 정답 위치는 시험 평가 전용이다.
===============================================================================
"""

import copy
import json
import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from incident_targets import incident_targets

ROOT = Path(__file__).resolve().parents[2]
SCENE = json.loads((ROOT / "scenarios/full.json").read_text())
for robot_id, target in incident_targets(**SCENE["incident"]).items():
    SCENE[robot_id]["dispatch"]["target_pose"] = target
START_X = -3.54
LANE = SCENE["incident"]["y"]
R2_X = SCENE["R2"]["dispatch"]["target_pose"]["x"]
DOMAINS = {"R1": 82, "R2": 83}


def tag(parent, name, value):
    """플러그인의 기존 설정은 덮어쓰고 없는 요소만 추가한다."""
    item = parent.find(name)
    if item is None:
        item = ET.SubElement(parent, name)
    item.text = str(value)


def assemble(temp):
    """설치된 Xacro에서 URDF와 물리 모델을 함께 생성해 TF와 센서 위치를 일치시킨다."""
    desc = Path(get_package_share_directory("nav2_minimal_tb4_description"))
    urdf = subprocess.check_output(
        ["xacro", str(desc / "urdf/standard/turtlebot4.urdf.xacro")], text=True
    )
    (temp / "tb4.urdf").write_text(urdf)
    sdf = subprocess.check_output(
        ["gz", "sdf", "-p", str(temp / "tb4.urdf")], text=True
    )
    model = ET.fromstring(sdf).find("model")
    for uri in model.iter("uri"):
        uri.text = uri.text.replace(
            "model://nav2_minimal_tb4_description/", str(desc) + "/"
        )
    # 두 로봇의 라이다를 유지하고 R2에만 원래 장착 위치의 RGB-D를 복원한다.
    for link in model.findall("link"):
        for sensor in link.findall("sensor"):
            if sensor.get("name") == "rplidar":
                tag(sensor, "topic", "/scan")
                tag(sensor, "update_rate", 10)
                tag(sensor, "visualize", "false")
            else:
                if sensor.get("type") == "rgbd_camera":
                    oak = (link.get("name"), copy.deepcopy(sensor))
                link.remove(sensor)
    drive = model.find("plugin[@name='gz::sim::systems::DiffDrive']")
    tag(drive, "topic", "/cmd_vel")
    tag(drive, "tf_topic", "/tf")
    tag(drive, "odom_topic", "/odom")
    tag(
        model.find("plugin[@name='gz::sim::systems::JointStatePublisher']"),
        "topic",
        "/joint_states",
    )
    # 별도 평가 토픽만 브리지한다. 월드 정답 TF가 ROS의 map→odom 체인에 섞이면 안 된다.
    truth = ET.SubElement(
        model,
        "plugin",
        name="gz::sim::systems::OdometryPublisher",
        filename="gz-sim-odometry-publisher-system",
    )
    for key, value in {
        "odom_frame": "world",
        "robot_base_frame": "base_link",
        "odom_topic": "/ground_truth",
        "tf_topic": "/truth_tf",
        "odom_publish_frequency": 30,
        "dimensions": 2,
    }.items():
        tag(truth, key, value)
    doc = ET.parse(ROOT / "worlds/amr_track.sdf")
    world = doc.find("world")
    for key in ("uri", "albedo_map", "roughness_map"):
        for item in world.iter(key):
            if item.text.startswith("../"):
                item.text = str((ROOT / "worlds" / item.text).resolve())
    # 정적 사고 차량의 실제 크기와 목표 산출용 길이를 한 설정으로 유지한다.
    car = SCENE["incident"]
    model_car = ET.parse(ROOT / "models/incident_car.sdf").getroot().find("model")
    tag(model_car, "pose", f"{car['x']} {car['y']} 0.0 0 0 {car['yaw']}")
    if not math.isclose(
        float(model_car.findtext(".//collision/geometry/box/size").split()[0]),
        car["length"],
    ):
        raise ValueError("차량 모델과 시나리오의 차체 길이가 다릅니다.")
    world.find(".//camera_pose").text = "0 -2.1 5.9 0 1.28 1.570796"
    for z in model_car.findall(
        './/visual[@name="panel"]/material/*'
    ) + model_car.findall('.//visual[@name="roof"]/material/*'):
        z.text = ".22 .43 .68 1"
    world.append(model_car)
    for robot in DOMAINS:
        body = copy.deepcopy(model)
        body.set("name", robot)
        x, y, yaw = SCENE[robot]["start"]
        tag(body, "pose", f"{x} {y} 0.008 0 0 {yaw}")
        for key in ("topic", "tf_topic", "odom_topic"):
            for item in body.iter(key):
                if item.text.startswith("/"):
                    item.text = "/" + robot + item.text
        # 카메라가 향하는 차체 +X를 보여 주는 시각 표식이다. 충돌 형상에는 넣지 않는다.
        color = "0.05 0.52 1 1" if robot == "R1" else "1 0.43 0.02 1"
        base = body.find("link[@name='base_link']")
        for label, x0, y0, angle, length in [
            ("shaft", 0.025, 0, 0, 0.31),
            ("left", 0.13, 0.047, -0.72, 0.15),
            ("right", 0.13, -0.047, 0.72, 0.15),
        ]:
            base.append(
                ET.fromstring(f"""<visual name="view_{label}">
                <pose>{x0} {y0} 0.455 0 0 {angle}</pose><cast_shadows>false</cast_shadows>
                <geometry><box><size>{length} 0.047 0.01</size></box></geometry>
                <material><ambient>{color}</ambient><emissive>{color}</emissive></material>
                </visual>""")
            )
        if robot == "R2":
            link_name, sensor = oak
            body.find(f"link[@name='{link_name}']").append(sensor)
            tag(sensor, "topic", "/R2/oakd")
            tag(sensor, "update_rate", 12)
            tag(sensor, "visualize", "false")
            tag(sensor, "gz_frame_id", "oakd_rgb_camera_optical_frame")
            c = sensor.find("camera")
            tag(c.find("image"), "width", 640)
            tag(c.find("image"), "height", 480)
            tag(c.find("clip"), "near", 0.10)
            tag(c.find("clip"), "far", 10)
            tag(c, "visibility_mask", 1073741823)
        world.append(body)
    # 접근 차량은 두 대가 모두 배치될 때까지 대기한다.
    m = ET.parse(ROOT / "models/incident_car.sdf").find("model")
    m.set("name", "approach")
    y = LANE
    tag(m, "static", "false")
    tag(m, "pose", f"{START_X} {y} .002 0 0 0")
    tag(m.find("link"), "gravity", "false")
    system = ET.SubElement(
        m,
        "plugin",
        name="gz::sim::systems::VelocityControl",
        filename="gz-sim-velocity-control-system",
    )
    tag(system, "topic", "/lab/car_velocity")
    odom = ET.SubElement(
        m,
        "plugin",
        name="gz::sim::systems::OdometryPublisher",
        filename="gz-sim-odometry-publisher-system",
    )
    tag(odom, "odom_topic", "/lab/car_truth")
    tag(odom, "odom_publish_frequency", 50)
    tag(odom, "dimensions", 2)
    world.append(m)
    # 상공 카메라는 증빙 영상용이며 위험 추정기와 연결하지 않는다.
    observer = ET.fromstring("""<model name="overview"><static>true</static><pose>0 -0.47 5.4 0 1.57079632679 1.57079632679</pose>
    <link name="mount"><sensor name="record" type="camera"><always_on>true</always_on><topic>/lab/overview</topic>
    <update_rate>12</update_rate><camera><horizontal_fov>1.345</horizontal_fov><image><width>1600</width><height>640</height></image>
    <clip><near>0.1</near><far>12</far></clip></camera></sensor></link></model>""")
    world.append(observer)
    doc.write(temp / "lab.sdf", encoding="utf-8", xml_declaration=True)
    rsp = {
        "/**": {"ros__parameters": {"robot_description": urdf, "use_sim_time": True}}
    }
    (temp / "rsp.yaml").write_text(yaml.safe_dump(rsp))
    bridges = []
    for topic, ros, gz in [
        ("clock", "rosgraph_msgs/msg/Clock", "Clock"),
        ("tf", "tf2_msgs/msg/TFMessage", "Pose_V"),
        ("joint_states", "sensor_msgs/msg/JointState", "Model"),
        ("scan", "sensor_msgs/msg/LaserScan", "LaserScan"),
        ("odom", "nav_msgs/msg/Odometry", "Odometry"),
        ("ground_truth", "nav_msgs/msg/Odometry", "Odometry"),
        ("cmd_vel", "geometry_msgs/msg/Twist", "Twist"),
    ]:
        bridges.append(
            {
                "ros_topic_name": "/" + topic,
                "gz_topic_name": "/" + topic,
                "ros_type_name": ros,
                "gz_type_name": "gz.msgs." + gz,
                "subscriber_queue": 2,
                "publisher_queue": 2,
                "direction": "ROS_TO_GZ" if topic == "cmd_vel" else "GZ_TO_ROS",
            }
        )
    for robot in DOMAINS:
        for bridge in bridges:
            topic = bridge["ros_topic_name"]
            bridge["gz_topic_name"] = (
                topic if topic == "/clock" else "/" + robot + topic
            )
        (temp / f"{robot}.yaml").write_text(yaml.safe_dump(bridges))
    config = []
    for topic, ros, kind, msg in [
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
