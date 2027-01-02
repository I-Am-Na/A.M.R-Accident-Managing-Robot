"""
======================================================================
[파일 역할] 실물 주행 상태 감시
[소속 파트] robot / amr_navigation 시험
[핵심 로직] 센서 지연과 제어 수신자 이상을 확인한다.
[입출력 계약] ROS 관측값 → 중단 사유와 정지 명령
[의존성/참고] rclpy, Create 3
[기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
[실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
[격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
======================================================================
"""
import time,math,os,shutil
import numpy as np
from sensor_msgs.msg import BatteryState,LaserScan,CompressedImage,CameraInfo
from irobot_create_msgs.msg import DockStatus
from geometry_msgs.msg import TwistStamped,PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from tf2_msgs.msg import TFMessage
from rclpy.qos import qos_profile_sensor_data as sensor
from common import check_files

class Watch:
    """실물 센서와 제어 경로의 이상 여부를 추적한다."""
    def __init__(self,n,p,ns,rear,latched):
        """역할별 감시 대상과 비상 정지 발행기를 준비한다."""
        self.n=n;self.p=p;self.ns='/'+ns;self.rear=rear
        self.seen={};self.error={};self.check_at=0;self.path='제어 연결 대기'
        self.deadlines={'scan':.6,'odom':.6,'odom_tf':.6,'base_link_tf':.6,'battery_state':6.1,'dock_status':2.,'camera':1.5,'info':3.}
        im=check_files()[::-1]
        self.expected=np.where(im>=206,0,np.where(im<=89,100,-1)).astype('int8')
        self.zero=n.create_publisher(TwistStamped,'cmd_vel',1)
        for k,name,kind in [('scan','scan',LaserScan),('tf','tf',TFMessage),('map','map',OccupancyGrid),('pose','amcl_pose',PoseWithCovarianceStamped),('battery_state','battery_state',BatteryState),('dock_status','dock_status',DockStatus),('camera','oakd/rgb/image_raw/compressed',CompressedImage),('info','oakd/rgb/camera_info',CameraInfo)]:
            n.create_subscription(kind,name,lambda msg,key=k:self.receive(key,msg),latched if k in ('pose','map') else sensor)
    def receive(self,k,m):
        """수신 시각과 센서별 유효 상태를 갱신한다."""
        self.seen[k]=time.monotonic()
        if k=='tf':
            for t in m.transforms:
                if (t.header.frame_id,t.child_frame_id) in [('map','odom'),('odom','base_link')]:
                    self.seen[t.child_frame_id+'_tf']=time.monotonic()
        elif k=='map':
            i=m.info;q=i.origin.position
            self.error[k]=not (m.header.frame_id=='map' and (i.height,i.width)==self.expected.shape and abs(i.resolution-.05)<1e-6 and abs(q.x+8.085)<1e-5 and abs(q.y+1.79)<1e-5 and abs(i.origin.orientation.w-1)<1e-6 and m.data.tobytes()==self.expected.tobytes())
        elif k=='pose':
            c=m.pose.covariance
            self.error[k]=not (m.header.frame_id=='map' and all(math.isfinite(v) for v in (m.pose.pose.position.x,m.pose.pose.position.y)) and -1e-12<=c[0]<=.0225 and -1e-12<=c[7]<=.0225 and -1e-12<=c[35]<=.10)
        elif k=='scan':self.error[k]=not any(m.range_min<=v<=m.range_max and math.isfinite(v) for v in m.ranges)
        elif k=='battery_state':self.error[k]=not .25<=m.percentage<=1
        elif k=='dock_status':self.error[k]=m.is_docked
        elif k=='camera':self.error[k]=not len(m.data)
        elif k=='info':self.error[k]=m.width<=0 or m.height<=0
    def brake(self):
        """정지 명령을 발행한다."""
        m=TwistStamped();m.header.stamp=self.n.get_clock().now().to_msg()
        self.zero.publish(m)
    def problem(self):
        """이상이 있으면 중단 사유를 반환한다."""
        t=time.monotonic()
        if not (self.p/'alive').exists() or time.time()-(self.p/'alive').stat().st_mtime>1.5:return '기록기 또는 감독 종료'
        for k,limit in self.deadlines.items():
            if t-self.seen.get(k,-1)>limit or self.error.get(k):return k+' 상태 또는 수신 확인'
        for k in ('map','pose'):
            if self.error.get(k,True):return k+' 지도·위치 확인'
        if t>self.check_at:
            self.check_at=t+.4;self.path=''
            for topic in (['cmd_vel','cmd_audio'] if self.rear else ['cmd_vel']):
                full=self.ns+'/'+topic
                if not any(v.node_namespace==self.ns and v.node_name=='create3_repub' and v.topic_type==('geometry_msgs/msg/TwistStamped' if topic=='cmd_vel' else 'irobot_create_msgs/msg/AudioNoteVector') for v in self.n.get_subscriptions_info_by_topic(full)):
                    self.path=full+' create3_repub 수신자 확인'
                if topic=='cmd_audio' and self.n.count_publishers(full)!=1:self.path='부저 중복 발행'
            if self.n.count_publishers('/keepout_filter_mask')!=1:self.path='금지 지도 서버 확인'
            if shutil.disk_usage(self.p).free<1024**3:self.path='디스크 부족'
        return self.path
