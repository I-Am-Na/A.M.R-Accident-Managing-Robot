#!/usr/bin/python3
"""
===============================================================================
[파일 역할] Gazebo에서 사고 차로 진입과 비상 배치를 검증한다.
[소속 파트] robot / amr_navigation 시험
[핵심 로직] 차로별 통로 준비 → 배치 목표 전송 → 정지와 지도 복원 확인
[입출력 계약] CASE로 시험 조건을 선택하고 TEST_DIR에 events.jsonl을 기록한다.
[의존성/참고] 설치된 amr_navigation 패키지, 같은 폴더의 corridor, SDD §4.3
[실행 조건] 실제 로봇과 분리한 도메인 81에서만 실행한다.
===============================================================================
"""
import os,time,math,json,traceback
from pathlib import Path
from datetime import datetime,UTC
import rclpy
from amr_navigation.patrol_and_deploy_node import PatrolAndDeployNode
from amr_navigation.emergency_dispatch import EmergencyDispatch, validate_dispatch
import sys

# 설치 대상에서 빠진 모의 관제 좌표 계산기는 시험 폴더에서만 읽는다.
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from incident_targets import incident_targets
from amr_navigation.r2_warning import R2Warning
from nav_msgs.msg import Odometry,OccupancyGrid
from rclpy.qos import QoSProfile,DurabilityPolicy
from corridor import prepare
import hashlib
from nav2_msgs.srv import LoadMap
from std_srvs.srv import Trigger
from rclpy.qos import qos_profile_sensor_data
p=Path(os.environ['TEST_DIR'])
assert os.getenv('POINT_ISOLATED')=='1' and os.getenv('ROS_DOMAIN_ID')=='81' and not os.getenv('ROS_DISCOVERY_SERVER')
case=os.environ['CASE'];rear=case in ['02','04'];role='R2' if rear else 'R1'
lane=3 if case in ('01','02') else 2
a=-.09619039;c=math.cos(a);s=math.sin(a)
def xy(x,y):return (-3.701866+c*x-s*y,.2541+s*x+c*y)
def world(x,y):return (c*(x+3.701866)+s*(y-.2541),-s*(x+3.701866)+c*(y-.2541))
rclpy.init()
n=PatrolAndDeployNode()
now=lambda:n.get_clock().now().nanoseconds/1e9
def log(event,**kw):
 with open(p/'events.jsonl','a') as f: print(json.dumps(dict(event=event,t=now(),epoch=time.time(),**kw),ensure_ascii=False),file=f)
v=0;still=last=-100
def odom(m):
 global v,still,last
 v=m.twist.twist.linear.x;last=now()
 if abs(v)>=.02 or abs(m.twist.twist.angular.z)>=.05:still=last
n.create_subscription(Odometry,'odom',odom,qos_profile_sensor_data)
w=R2Warning(n) if rear else None
def wait(cond,timeout):
 start=time.monotonic()
 while not cond():
    if time.monotonic()-start>timeout:raise TimeoutError(str(cond))
    rclpy.spin_once(n,timeout_sec=.015)
def pause(t):
 end=now()+t;wait(lambda:now()>=end,10)
def stopped():return now()-last<.5 and now()-still>=1
mask=None
cost=None
restore=False
def received(grid):
 global mask
 mask=hashlib.sha256(bytes(grid.data)).hexdigest()
def update(grid):
 global cost
 cost=grid
def cell(grid,point):
 i=grid.info
 x=math.floor((point[0]-i.origin.position.x)/i.resolution)
 y=math.floor((point[1]-i.origin.position.y)/i.resolution)
 if not (0<=x<i.width and 0<=y<i.height):raise ValueError('지도 밖')
 return int(grid.data[x+y*i.width])
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(OccupancyGrid,'/keepout_filter_mask',received,q)
n.create_subscription(OccupancyGrid,'global_costmap/costmap',update,q)
def apply(file,opened):
 req=LoadMap.Request();req.map_url=str(p/'maps'/file)
 f=loader.call_async(req)
 wait(f.done,3)
 if f.result().result!=0:raise RuntimeError('지도 로드 거부')
 digest=hashlib.sha256(bytes(f.result().map.data)).hexdigest()
 if (digest==original)==opened:raise ValueError('지도 해시 불일치')
 wait(lambda:mask==digest and cost is not None and ((0<=cell(cost,target)<100) if opened else cell(cost,target)==100),3)
 log('opened' if opened else 'restored',digest=digest,cost=cell(cost,target))
from std_srvs.srv import SetBool
switch=n.create_client(SetBool,'incident_axes')
def axes(enabled):
 if not switch.wait_for_service(timeout_sec=2): raise RuntimeError('도착 판정 서비스 없음')
 f=switch.call_async(SetBool.Request(data=enabled))
 wait(f.done,2)
 if not f.result().success: raise RuntimeError('전환 거부')
 log('axis_on' if enabled else 'axis_off')
m=None
try:
 cl=n.create_client(Trigger,'~/start_patrol')
 loader=n.create_client(LoadMap,'/keepout_mask_server/load_map')
 wait(lambda:(p/'go').exists() and n._zone and n._robot_xy and n._nav.server_is_ready() and cl.service_is_ready() and stopped() and mask and cost is not None and loader.service_is_ready(),45)
 original=mask
 log("original",digest=original)
 pause(.6)
 f=cl.call_async(Trigger.Request());wait(f.done,4)
 log('patrol',ok=f.result().success,msg=f.result().message)
 assert f.result().success
 def rolling():
    x,y=world(*n._robot_xy)
    return n._patrolling and n._phase=='go' and n._goal_handle and v>.10 and y>.84 and x<=(2.05 if rear else -.85)
 wait(rolling,78)
 y=.685 if lane==3 else .375
 pos=xy(-1.15,y)
 g=incident_targets(*pos,a+math.pi,.60,0,.50)[role]
 eid=p.name
 cmd=dict(type='dispatch_emergency',target_robot=role,role='REAR_GUARD' if rear else 'FRONT_GUARD',event_id=eid,target_pose=g,enable_warning=rear)
 target=validate_dispatch(cmd,role,cmd['role'])
 h=n._goal_handle
 log('incident',case=case,lane=lane,cmd=cmd,incident=pos,vel=v,amcl=n._robot_xy,uuid=bytes(h.goal_id.uuid).hex(),mask_allowed=bool(n._zone.fits_robot(*target[:2])))
 n._end_patrol('모의 사고 배치 전환')
 m=EmergencyDispatch(n._nav,n.get_clock(),h,h.get_result_async(),cmd,target)
 # 선행 목표가 CANCELED가 될 때까지 지도 변경과 배치 전송을 보류한다.
 wait(lambda:m.cancel.done() and m.patrol_result.done(),2)
 if m.patrol_result.result().status!=5 or m.cancel.result().return_code!=0:
    raise RuntimeError('순찰 취소 미확인')
 log('canceled',elapsed=m.elapsed(),cost=cell(cost,target))
 if cell(cost,target)!=100 or mask!=original:raise RuntimeError('순찰 지도 확인 실패')
 count=prepare(p/'maps',n._robot_xy,target,pos,lane)
 log('prepared',cells=count)
 restore=True
 apply('incident.yaml',True)
 axes(True)
 wait(m.poll,32)
 log('nav_success',elapsed=m.elapsed(),cancel=m.canceled_s,accept=m.accepted_s)
 wait(stopped,5)
 log('settled',elapsed=m.elapsed(),amcl=n._robot_xy)
 if rear:
    assert w.start(cmd,m.ack('ARRIVED','stopped'))
    pause(2.2)
    log('risk')
    assert w.escalate(dict(type='evade_signal',event_id=eid,robot_id='R2',timestamp=datetime.now(UTC).isoformat(),ttc_sec=2.5,tte_sec=6.,approach_speed_mps=.5,confidence=.95))
    pause(2.6)
    assert w.approve(dict(type='return_dock',event_id=eid,timestamp=datetime.now(UTC).isoformat(),operator_id='test'))
    log('approve');pause(3.35)
 log('mission_end')
except Exception as e:
 traceback.print_exc()
 log('failure',error=repr(e),cancel=m.canceled_s if m else None,accept=m.accepted_s if m else None)
 if m and m.handle and m.handle.accepted:m.handle.cancel_goal_async()
 else:n.cancel_goal()
 pause(1.5)
finally:
 if restore:
    try:
        wait(stopped,4)
        try: axes(False)
        finally: apply('keepout_mask.yaml',False)
        pause(.4)
        if mask!=original or cell(cost,target)!=100 or not stopped():
            raise RuntimeError('복원 후 상태 불일치')
    except Exception as e:
        log('restore_failure',error=repr(e))
 log('end',stopped=stopped())
 (p/'end').touch()
 rclpy.spin(n)
