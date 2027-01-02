"""
======================================================================
[파일 역할] 공통 실행 조건 검사
[소속 파트] robot / amr_navigation 시험
[핵심 로직] 환경과 지도 해시를 검증하고 3차로 목표를 계산한다.
[입출력 계약] 역할과 지도 → map 목표 좌표
[의존성/참고] incident_targets, corridor
[기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
[실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
[격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
======================================================================
"""
import math,os,subprocess,json,ipaddress,shutil,hashlib
from pathlib import Path
import yaml,numpy as np
from PIL import Image
from corridor import world,A,S,C
import sys

# 설치 대상에서 빠진 모의 관제 좌표 계산기는 시험 폴더에서만 읽는다.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from incident_targets import incident_targets

ROOT=Path(__file__).resolve().parent
ROBOT=ROOT.parents[4]
MAPS=ROBOT/'maps'
ROLES={'01':('robot3','3','11811'),'02':('robot11','4','11812')}
def require(ok,reason):
    """조건 미충족 시 사유를 담은 예외로 실행을 차단한다."""
    if not ok: raise RuntimeError(reason)

def environment(case,sim):
    """역할과 시험 모드에 맞는 통신 환경만 허용하고 로봇 이름을 반환한다."""
    name,domain,port=ROLES[case]
    e=os.environ
    if sim:
        require(e.get('POINT_ISOLATED')=='1' and e.get('ROS_DOMAIN_ID')=='81' and e.get('ROS_AUTOMATIC_DISCOVERY_RANGE')=='LOCALHOST' and not e.get('ROS_DISCOVERY_SERVER') and subprocess.check_output(['ip','-o','link']).count(b'\n')==1,'격리 시험 환경 불일치')
        return 'robot3'
    require(not e.get('POINT_ISOLATED') and e.get('ROS_DOMAIN_ID')==domain and e.get('RMW_IMPLEMENTATION')=='rmw_fastrtps_cpp' and not e.get('ROS_STATIC_PEERS') and not e.get('ROS_NAMESPACE') and e.get('ROS_LOCALHOST_ONLY')!='1' and e.get('ROS_AUTOMATIC_DISCOVERY_RANGE') not in ('LOCALHOST','OFF'),'실물 ROS 환경 불일치')
    slots=e.get('ROS_DISCOVERY_SERVER','').rstrip(';').split(';')
    require(len(slots)==int(domain)+1 and not any(slots[:-1]) and slots[-1].endswith(':'+port),'Discovery 단일 서버와 슬롯 확인')
    ip=slots[-1].split(':')[0]
    if e.get('FIELD3_R1_SERVER'):
        # 현장에서 센서 수신을 확인한 R1 단독 구성만 허용한다.
        require(case=='01' and ip==e['FIELD3_R1_SERVER']=='192.168.107.103'
                and e.get('ROS_SUPER_CLIENT','').lower()=='true','R1 로봇 서버 불일치')
        route=json.loads(subprocess.check_output(['ip','-j','-4','route','get',ip]))[0]
        require('gateway' not in route and route.get('dev') not in (None,'lo')
                and route.get('prefsrc') not in (None,ip,'192.168.107.111'),'R1 직접 연결 확인')
    else:
        require(not ipaddress.IPv4Address(ip).is_loopback and ip not in ('192.168.107.103','192.168.107.111'),'담당 PC 주소 필요')
        dev=json.loads(subprocess.check_output(['ip','-j','-4','addr','show','up']))
        require(any(i.get('local')==ip for d in dev for i in d['addr_info']),'담당 PC IPv4 불일치')
    require(subprocess.check_output(['timedatectl','show','-p','NTPSynchronized','--value']).strip()==b'yes','PC 시간 동기화 필요')
    return name

def xy(x,y):
    """트랙 좌표를 map 좌표(m)로 변환한다."""
    return (-3.701866+C*x-S*y,.2541+S*x+C*y)

def targets(case):
    """역할에 해당하는 사고 지점과 배치 목표를 반환한다."""
    require(case in ROLES,'01 또는 02만 가능')
    pos=xy(-1.15,.685)
    role='R1' if case=='01' else 'R2'
    return pos,incident_targets(*pos,A+math.pi,.60,0,.50)[role]

def check_files():
    """해시와 목표 부근 점유 상태가 일치할 때만 지도 배열을 반환한다."""
    for line in (ROOT/'baseline.sha256').read_text().splitlines():
        digest,rel=line.split(maxsplit=1)
        require(hashlib.sha256((ROBOT/rel).read_bytes()).hexdigest()==digest,'기준 지도 또는 팀 소스 불일치 '+rel)
    cfg=yaml.safe_load((MAPS/'AMR_Map.yaml').read_text())
    im=np.array(Image.open(MAPS/cfg['image']))
    y,x=np.indices(im.shape)
    res=cfg['resolution'];ox,oy,_=cfg['origin']
    for case in ROLES:
        pos,g=targets(case)
        dist=np.hypot(ox+(x+.5)*res-g['x'],oy+(im.shape[0]-y-.5)*res-g['y'])
        require(np.all(im[dist<.189+.05+res*.71]>=206),'목표 부근 지도 점유 확인 필요')
        print(case,'3차로 사고 map',pos,'목표',g)
    return im

if __name__=='__main__':check_files()
