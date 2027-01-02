#!/usr/bin/python3
"""
======================================================================
[파일 역할] 시험용 순찰과 배치 연결
[소속 파트] robot / amr_navigation 시험
[핵심 로직] 취소 확인 후 통로를 열고 정지 후 복원한다.
[입출력 계약] 사고 조건 → Nav2 목표, 경고 명령과 이벤트
[의존성/참고] amr_navigation, AxisChecker
[기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
[실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
[격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
======================================================================
"""
import os,time,math,json,traceback
from pathlib import Path
from datetime import datetime,UTC
import rclpy
from amr_navigation.patrol_and_deploy_node import PatrolAndDeployNode
from amr_navigation.emergency_dispatch import EmergencyDispatch, validate_dispatch
from amr_navigation.incident_targets import incident_targets
from amr_navigation.r2_warning import R2Warning
from nav_msgs.msg import Odometry,OccupancyGrid
from rclpy.qos import QoSProfile,DurabilityPolicy
from corridor import prepare
import hashlib
from nav2_msgs.srv import LoadMap
from std_srvs.srv import Trigger
from rclpy.qos import qos_profile_sensor_data
p=Path(os.environ['TEST_DIR'])
from common import environment,targets,world,require
from watch import Watch
from rclpy.signals import SignalHandlerOptions
import sys,signal
case=os.environ['CASE'];sim=os.environ['MODE']=='sim'
require(sim or os.environ['MODE']=='field','모드 확인')
ns=environment(case,sim)
rear=case=='02';role='R2' if rear else 'R1';lane=3
pos,g=targets(case)
aborting=False
started=False
stop_request=False
def request_stop(*args):
 """중단 요청을 표시해 대기 루프에서 안전하게 처리한다."""
 global stop_request
 stop_request=True

# 외부 클릭이나 별도 시작 서비스가 시험 절차를 건너뛰지 못하게 한다.
class TrialPatrol(PatrolAndDeployNode):
 """시험 감독기 외부의 출발 요청을 차단하는 순찰 노드."""
 def _on_click(self,msg):
     """외부 목표 입력을 무시한다."""
     pass
 def _on_start_patrol(self,req,res):
    """외부 출발 요청에 실패 응답을 반환한다."""
    res.success=False;res.message='시험 터미널에서 시작하세요';return res
 def _on_stop_patrol(self,req,res):
    """중단 요청을 남기고 순찰 정지 응답을 반환한다."""
    request_stop()
    return super()._on_stop_patrol(req,res)

rclpy.init(args=sys.argv+['--ros-args','-r','/cmd_audio:=/'+ns+'/cmd_audio'],signal_handler_options=SignalHandlerOptions.NO)
signal.signal(signal.SIGTERM,request_stop)
signal.signal(signal.SIGINT,request_stop)
n=TrialPatrol()
require(n.get_namespace()=='/'+ns and n.get_parameter('use_sim_time').value==sim,'시계 또는 대상 불일치')
require(n.context.get_domain_id()==(81 if sim else 4 if rear else 3),'도메인 불일치')
guard=None
now=lambda:n.get_clock().now().nanoseconds/1e9
def log(event,**kw):
 """사건 시각과 관측값을 회차 로그에 추가한다."""
 with open(p/'events.jsonl','a') as f: print(json.dumps(dict(event=event,t=now(),epoch=time.time(),**kw),ensure_ascii=False),file=f)
v=0;still=last=-100
def odom(m):
 """속도와 연속 정지 시간을 갱신하고 수신 공백 시 정지 판정을 초기화한다."""
 global v,still,last
 if guard:guard.seen['odom']=time.monotonic()
 if now()-last>.5:still=now()
 v=m.twist.twist.linear.x;last=now()
 if abs(v)>=.02 or abs(m.twist.twist.angular.z)>=.05:still=last
n.create_subscription(Odometry,'odom',odom,qos_profile_sensor_data)
w=R2Warning(n) if rear else None
def wait(cond,timeout):
 """조건을 기다리며 중단 요청, 감시 오류, 시간 초과 시 예외를 발생시킨다."""
 start=time.monotonic()
 while True:
    if not aborting:
        if stop_request or (p/'stop').exists():raise RuntimeError('중지 요청')
        if started and guard:
            reason=guard.problem()
            if reason:raise RuntimeError(reason)
    if cond():return
    if time.monotonic()-start>timeout:raise TimeoutError(str(cond))
    rclpy.spin_once(n,timeout_sec=.015)
def pause(t):
 """지정 시간(초) 동안 감시와 콜백 처리를 유지한다."""
 end=now()+t;wait(lambda:now()>=end,10)
def stopped():
    """최근 속도 수신과 연속 정지가 모두 확인됐는지 반환한다."""
    return now()-last<.5 and now()-still>=1
mask=None
cost=None
restore=False
def received(grid):
 """수신한 금지 지도의 내용 해시를 저장한다."""
 global mask
 mask=hashlib.sha256(bytes(grid.data)).hexdigest()
def update(grid):
 """최신 비용지도를 보관한다."""
 global cost
 cost=grid
def cell(grid,point):
 """지정 좌표의 비용을 반환하고 지도 밖이면 거절한다."""
 i=grid.info
 x=math.floor((point[0]-i.origin.position.x)/i.resolution)
 y=math.floor((point[1]-i.origin.position.y)/i.resolution)
 if not (0<=x<i.width and 0<=y<i.height):raise ValueError('지도 밖')
 return int(grid.data[x+y*i.width])
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
if not sim:guard=Watch(n,p,ns,rear,q)
n.create_subscription(OccupancyGrid,'/keepout_filter_mask',received,q)
n.create_subscription(OccupancyGrid,'global_costmap/costmap',update,q)
def apply(file,opened):
 """지도 교체 뒤 해시와 목표 셀 비용이 일치할 때까지 기다린다."""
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
 """위치·방향 분리 판정을 전환하고 응답을 확인한다."""
 if not switch.wait_for_service(timeout_sec=2): raise RuntimeError('도착 판정 서비스 없음')
 f=switch.call_async(SetBool.Request(data=enabled))
 wait(f.done,2)
 if not f.result().success: raise RuntimeError('전환 거부')
 log('axis_on' if enabled else 'axis_off')
m=None
try:
 loader=n.create_client(LoadMap,'/keepout_mask_server/load_map')
 def status():
    """현재 출발을 막는 조건을 반환한다."""
    if not n._zone or not mask or cost is None or not loader.service_is_ready():return '금지 지도 또는 비용지도 대기'
    if not n._robot_xy or not n._nav.server_is_ready() or not switch.service_is_ready():return 'AMCL 또는 Nav2 전환 서비스 대기'
    if not stopped():return '정지 확인 대기'
    if not sim:
        reason=guard.problem()
        if reason:return reason
        x,y=world(*n._robot_xy)
        if not (2.35<x<3.78 and .98<y<1.36 and n._zone.fits_robot(*n._robot_xy)):return f'출발 구역 확인 X={x:.2f}, Y={y:.2f}'
    if cell(cost,(g['x'],g['y']))!=100:return '원래 금지 상태 불일치'
    return ''
 last_status=None
 def ready():
    """대기 사유의 변화를 기록하고 출발 준비 여부를 반환한다."""
    global last_status
    now_status=status()
    if last_status!=now_status:
        last_status=now_status
        log('waiting' if now_status else 'ready',reason=now_status)
    if now_status and (p/'go').exists():raise RuntimeError('시작 조건 변경')
    return not now_status and (p/'go').exists()
 wait(ready,180)
 original=mask
 log("original",digest=original)
 started=True
 require(not status(),'출발 조건 변경')
 reply=PatrolAndDeployNode._on_start_patrol(n,Trigger.Request(),Trigger.Response())
 log('patrol',ok=reply.success,msg=reply.message)
 require(reply.success,reply.message)
 def rolling():
    """순찰 중 전환 구간 진입을 확인하고 초과하면 중단한다."""
    x,y=world(*n._robot_xy)
    if not n._patrolling:raise RuntimeError('순찰 종료')
    if x<(-1.42 if not rear else 1.48) and y>.85:raise RuntimeError('전환 구간 초과')
    return n._phase=='go' and n._goal_handle and v>.10 and .85<y<1.50 and x<=(2.05 if rear else -.85)
 wait(rolling,78)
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
    if not w.start(cmd,m.ack('ARRIVED','stopped')):raise RuntimeError('일반음 거절')
    log('normal')
    pause(2.2)
    if not sim:log("risk_ready")
    if not sim:wait(lambda:(p/'risk').exists(),60)
    log('risk')
    if not w.escalate(dict(type='evade_signal',event_id=eid,robot_id='R2',timestamp=datetime.now(UTC).isoformat(),ttc_sec=2.5,tte_sec=6.,approach_speed_mps=.5,confidence=.95)):raise RuntimeError('긴급음 거절')
    pause(2.6)
    if not sim:log("ack_ready")
    if not sim:wait(lambda:(p/'approve').exists(),60)
    if not w.approve(dict(type='return_dock',event_id=eid,timestamp=datetime.now(UTC).isoformat(),operator_id='test')):raise RuntimeError('승인 거절')
    log('approve');pause(3.35)
 log('mission_end')
except Exception as e:
 traceback.print_exc()
 log('failure',error=repr(e),cancel=m.canceled_s if m else None,accept=m.accepted_s if m else None)
 aborting=True
 if w and w.timer:w.timer.cancel()
 if started:
    n.cancel_goal('시험 중지')
    if m and m.request:
        def cancel(f):
            """중단 뒤 늦게 수락된 목표도 취소한다."""
            try:
                if f.result().accepted:f.result().cancel_goal_async()
            except Exception:traceback.print_exc()
        m.request.add_done_callback(cancel)
    deadline=time.monotonic()+2
    while time.monotonic()<deadline:
        if guard:guard.brake()
        rclpy.spin_once(n,timeout_sec=.02)
finally:
 aborting=True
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
 n.destroy_node()
 rclpy.shutdown()
