"""
======================================================================
[파일 역할] 시험 감독과 MCAP 기록
[소속 파트] robot / amr_navigation 시험
[핵심 로직] 구독과 활성 상태 확인 후 시작하고 종료 시 프로세스를 회수한다.
[입출력 계약] 센서와 운영자 입력 → 주행 승인 및 bag
[의존성/참고] ROS 2 launch, rosbag2
[기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
[실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
[격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
======================================================================
"""
import os,sys,json,time,signal,subprocess,select
from pathlib import Path
from common import environment,require
p=Path(os.environ['TEST_DIR'])
case=os.environ['CASE'];sim=os.environ['MODE']=='sim'
ns=environment(case,sim)
stop=False
def interrupt(*_):
    """종료 신호를 중단 파일로 전달한다."""
    global stop
    stop=True
    (p/'stop').touch()
def launch(args,name):
    """출력 로그를 분리한 자식 프로세스를 반환한다."""
    with (p/name).open('w') as stream:
        return subprocess.Popen(args,stdout=stream,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
def close(proc,sig):
    """자식 그룹에 종료 신호를 보내고 지연 시 종료를 재요청한다."""
    if proc is None:return
    try:
        os.killpg(proc.pid,sig)
        proc.wait(timeout=12)
    except ProcessLookupError:pass
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid,signal.SIGTERM)
        proc.wait(timeout=6)
def events():
    """완성된 사건 행을 읽어 반환한다."""
    result=[]
    if (p/'events.jsonl').exists():
        for line in (p/'events.jsonl').read_text().splitlines():
            try:result.append(json.loads(line))
            except ValueError:pass
    return result
def loop():
    """구독과 입력을 확인하고 감독 실패 시 주행을 중단한다."""
    state='';last='';count=0;sent=set();start=time.monotonic()
    print('기록 준비 중. STOP 입력 또는 Ctrl+C로 중단. 독립 정지 장치를 준비하세요.',flush=True)
    while not (p/'end').exists():
        if stop:raise RuntimeError('운영자 중단')
        if rec.poll() is not None or nav.poll() is not None:raise RuntimeError('기록기 또는 launch 종료')
        log=(p/'nav.log').read_text(errors='replace')
        if 'process has died' in log:raise RuntimeError('ROS 프로세스 중단')
        if time.monotonic()-start>380:raise RuntimeError('시험 시간 초과')
        (p/'alive').touch()
        ev=events()
        for r in ev[count:]:
            state=r['event']
            print(state,r.get('reason',r.get('error',r.get('elapsed',''))),flush=True)
        count=len(ev)
        text=(p/'record.log').read_text(errors='replace')
        missing=[k for k in topics if not any('Subscribed to topic' in l and "'"+k+"'" in l for l in text.splitlines())]
        active='lifecycle_manager_navigation' in log and any('lifecycle_manager_navigation' in l and 'Managed nodes are active' in l for l in log.splitlines())
        key=''
        if state=='ready' and active and not missing and 'go' not in sent:key='START '+case
        if state=='risk_ready' and 'risk' not in sent:key='RISK'
        if state=='ack_ready' and 'approve' not in sent:key='ACK'
        if key!=last:
            if key and not sim:
                print('입력 대기 →',key,flush=True)
            last=key
        if int(time.monotonic()-start)%10==9 and missing and 'go' not in sent and time.monotonic()-start>8 and int(time.monotonic()-start) not in sent:
            sent.add(int(time.monotonic()-start));print('기록 대기',missing,flush=True)
        line=''
        if sim and key.startswith('START'):line=key
        elif not sim and select.select([sys.stdin],[],[],0)[0]:
            line=sys.stdin.readline()
            if not line or line.strip().upper()=='STOP':raise RuntimeError('운영자 중단')
            line=line.strip()
        if key and line==key:
            action={'START '+case:'go','RISK':'risk','ACK':'approve'}[key]
            sent.add(action);(p/action).touch()
        time.sleep(.06)
signal.signal(signal.SIGINT,interrupt);signal.signal(signal.SIGTERM,interrupt)
topics=['/'+ns+'/'+k for k in ('scan','odom','tf','tf_static','map','amcl_pose','cmd_vel','plan','global_costmap/costmap','navigate_to_pose/_action/status')]
topics+=['/keepout_filter_mask']
if sim:topics+=['/clock','/robot3/ground_truth','/robot3/rgbd_camera/image']
else:topics+=['/'+ns+'/'+k for k in ('battery_state','dock_status','oakd/rgb/image_raw/compressed','oakd/rgb/camera_info')]
if case=='02':topics+=['/'+ns+'/cmd_audio']
(p/'session.json').write_text(json.dumps(dict(case=case,ns=ns,sim=sim,topics=topics,epoch=time.time()),indent=2))
nav=rec=None
try:
    require(sim or sys.stdin.isatty(),'실물은 대화형 터미널에서만 실행')
    args=['sim_shoulder.launch.py','robot:=robot3'] if sim else ['shoulder_keepout.launch.py','namespace:='+ns,'use_sim_time:=false']
    nav=launch(['ros2','launch','amr_navigation',*args,'semantic_map:='+str(p/'maps/semantic_map.json')],'nav.log')
    time.sleep(2)
    options=[]
    if sim:
        (p/'qos.yaml').write_text('/clock: {history: keep_last, depth: 4096, reliability: best_effort, durability: volatile}\n')
        options=['--qos-profile-overrides-path',str(p/'qos.yaml')]
    rec=launch(['ros2','bag','record','-s','mcap','-o',str(p/'bag'),'--include-hidden-topics',*options,'--topics',*topics],'record.log')
    loop()
finally:
    if not (p/'end').exists():
        interrupt()
        print('중단 요청. 로봇 정지 여부를 직접 확인하세요.',flush=True)
        for _ in range(140):
            if (p/'end').exists():break
            time.sleep(.1)
    try:close(nav,signal.SIGINT)
    finally:
        close(rec,signal.SIGTERM)
        if (p/'bag').exists():
            with (p/'info.txt').open('w') as f:subprocess.run(['ros2','bag','info',str(p/'bag')],stdout=f,stderr=subprocess.STDOUT,timeout=15)
ev={r['event']:r for r in events()}
require('mission_end' in ev and 'restored' in ev and ev.get('end',{}).get('stopped') and 'restore_failure' not in ev,'임무·정지·복원 미확인. 로그 확인 필요')
