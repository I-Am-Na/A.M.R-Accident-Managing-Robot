#!/bin/bash
# ======================================================================
# [파일 역할] R1 센서 수신 확인
# [소속 파트] robot / amr_navigation 시험
# [핵심 로직] 후보 서버별로 발행자와 실제 수신 건수를 구분한다.
# [입출력 계약] 서버 선택 → 토픽별 건수 로그
# [의존성/참고] rclpy, Fast DDS
# [기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
# [실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
# [격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
# ======================================================================
# 01 현장 점검. 서버별로 별도 프로세스에서 센서 수신만 확인한다.
set -eo pipefail
cd "$(dirname "$(realpath "$0")")"
umask 077
export PATH=/usr/bin:/bin:$PATH TZ=Asia/Seoul PYTHONDONTWRITEBYTECODE=1
echo "기존 터미널 설정 ${ROS_DISCOVERY_SERVER:-없음}"
source /opt/ros/jazzy/setup.bash
source "$HOME/turtlebot4_ws/install/setup.bash"
if [[ $POINT_ISOLATED == 1 ]]; then
  [[ $(ip -o link | wc -l) == 1 && $ROS_DOMAIN_ID == 81 ]] || exit 2
  dest=$TEST_DIR
  servers=(127.0.0.1 127.0.0.2)
else
  if [[ $1 == robot3-only ]];then
    [[ $ROS_DISCOVERY_SERVER == ";;;192.168.107.103:11811;" && $ROS_DOMAIN_ID == 3 ]] || exit 2
    servers=(192.168.107.103)
  else
    source ./amr_env.bash
  amr_r1
  pc=${ROS_DISCOVERY_SERVER#;;;}
  servers=("${pc%%:*}" 192.168.107.103)
  fi
  dest="${AMR_RESULTS_DIR:-$HOME/.local/share/amr/실험결과}/실물테스트/$(date +%F)/$(date +%H%M%S_%N)_01_통신점검"
  mkdir -p "$dest"
fi
export ROS_SUPER_CLIENT=True RMW_IMPLEMENTATION=rmw_fastrtps_cpp
echo "저장 $dest"
date -Ins > "$dest/time"
sha256sum inspect01.sh > "$dest/version"
for ip in "${servers[@]}";do
  export ROS_DISCOVERY_SERVER=";;;$ip:11811;"
  echo "서버 $ip · 8초 수신 확인"
  timeout 15 /usr/bin/python3 -u - <<'PY' | tee "$dest/$ip.log"
import rclpy,time,os
from rclpy.qos import qos_profile_sensor_data as sensor,QoSProfile,DurabilityPolicy
from sensor_msgs.msg import LaserScan,BatteryState,CompressedImage
from nav_msgs.msg import Odometry,OccupancyGrid
from tf2_msgs.msg import TFMessage
rclpy.init()
n=rclpy.create_node('field3_read_only_01',enable_rosout=False,start_parameter_services=False)
topics={'map':OccupancyGrid,'scan':LaserScan,'odom':Odometry,'tf':TFMessage,'battery_state':BatteryState,'oakd/rgb/image_raw/compressed':CompressedImage}
counts=dict.fromkeys(topics,0)
def capture(k,m):
    """수신한 토픽의 표본 수를 한 건 늘린다."""
    counts[k]+=1
for k,t in topics.items():
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL) if k=='map' else sensor
    n.create_subscription(t,'/robot3/'+k,lambda m,k=k:capture(k,m),qos)
end=time.monotonic()+8
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
print(os.environ['ROS_DISCOVERY_SERVER'],'발행자 / 실제 수신 건수')
for k in topics:print(k,n.count_publishers('/robot3/'+k),'/',counts[k])
n.destroy_node()
rclpy.shutdown()
PY
done
date -Ins >> "$dest/time"
