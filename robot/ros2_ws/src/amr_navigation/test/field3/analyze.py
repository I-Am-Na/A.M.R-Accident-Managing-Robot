"""
======================================================================
[파일 역할] 수집 자료 분석
[소속 파트] robot / amr_navigation 시험
[핵심 로직] 재생 없이 메시지와 영상 프레임을 대조한다.
[입출력 계약] MCAP과 이벤트 → CSV, 영상, 지표
[의존성/참고] rosbag2_py, OpenCV
[기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
[실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
[격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
======================================================================
"""
from pathlib import Path
import sys,math,json,re,collections,csv
import cv2,numpy as np
import rosbag2_py as bag
from rosidl_runtime_py.utilities import get_message
from rclpy.serialization import deserialize_message
from common import targets,world,A

def yaw(q):
    """자세 쿼터니언에서 방향각(rad)을 구한다."""
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def extract(p):
    """회차의 MCAP을 읽어 기록과 주행 지표를 저장하고 반환한다."""
    meta=json.loads((p/'session.json').read_text());case=meta['case']
    c=collections.Counter();frames=[];bad=0;audio=[];pose=[];speed=[];truth=[];mask=[];status={};ticks=collections.defaultdict(list)
    reader=bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(p/'bag'),storage_id='mcap'),bag.ConverterOptions('',''))
    types={t.name:get_message(t.type) for t in reader.get_all_topics_and_types()}
    writer=None
    try:
        while reader.has_next():
            k,b,received=reader.read_next();c[k]+=1
            key=k.split('/')[-1]
            if key not in ('compressed','image','cmd_audio','amcl_pose','odom','ground_truth','keepout_filter_mask','scan','status'):continue
            m=deserialize_message(b,types[k])
            if key=='status':
                for j in m.status_list:status[bytes(j.goal_info.goal_id.uuid).hex()]=j.status
                continue
            t=m.header.stamp.sec+1e-9*m.header.stamp.nanosec
            ticks[k].append(t)
            if key in ('compressed','image'):
                raw=np.frombuffer(m.data,np.uint8)
                if key=='compressed':im=cv2.imdecode(raw,cv2.IMREAD_COLOR) if len(raw) else None
                else:
                    im=raw.reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3)
                    if m.encoding=='rgb8':im=im[:,:,::-1].copy()
                if im is None:bad+=1;continue
                if writer is None:
                    size=im.shape[1],im.shape[0]
                    writer=cv2.VideoWriter(str(p/'camera.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),10,size)
                    if not writer.isOpened():raise RuntimeError('영상 저장기 초기화 실패')
                if im.shape[1::-1]!=size:bad+=1;continue
                writer.write(im);frames.append([len(frames),t,received/1e9])
            elif key=='keepout_filter_mask':
                import hashlib
                mask.append(hashlib.sha256(bytes(m.data)).hexdigest())
            elif key=='cmd_audio':
                audio.append([t,received/1e9,len(m.notes),[n.frequency for n in m.notes],[n.max_runtime.sec*1000+n.max_runtime.nanosec/1e6 for n in m.notes]])
            elif key=='odom':speed.append([t,m.twist.twist.linear.x,m.twist.twist.angular.z])
            elif key in ('ground_truth','amcl_pose'):
                q=m.pose.pose
                if key=='amcl_pose':
                    x,y=world(q.position.x,q.position.y);pose.append([t,x,y,math.remainder(yaw(q.orientation)-A,2*math.pi),received/1e9])
                else:truth.append([t,q.position.x,q.position.y,yaw(q.orientation),received/1e9])
    finally:
        if writer:writer.release()
    def save(name,header,data):
        """추출한 표를 CSV로 기록한다."""
        with (p/name).open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f);w.writerow(header.split());w.writerows(data)
    save('frames.csv','frame header_s receipt_s',frames)
    save('speed.csv','time_s linear_mps angular_radps',speed)
    save('audio.csv','header_s receipt_s notes frequencies_hz durations_ms',audio)
    save('pose.csv','time_s x_m y_m yaw_rad receipt_s',pose)
    if truth:save('truth.csv','time_s x_m y_m yaw_rad receipt_s',truth)
    count=0
    if frames:
        cap=cv2.VideoCapture(str(p/'camera.mp4'))
        while cap.grab():count+=1
        cap.release()
    e={}
    if (p/'events.jsonl').exists():
        for line in (p/'events.jsonl').read_text().splitlines():
            q=json.loads(line);e[q['event']]=q
    info=(p/'info.txt').read_text()
    check={n:int(v) for n,v in re.findall(r'Topic: (\S+) .*?Count: (\d+)',info)}
    lost=sum(map(int,re.findall('lost on the transport layer: ([0-9]+)',(p/'record.log').read_text())))
    restored=all(k in e for k in ('original','opened','restored','axis_off')) and mask==[e[k]['digest'] for k in ('original','opened','restored')] and mask[0]==mask[-1]!=mask[1]
    missing=[t for t in meta['topics'] if c[t]==0]
    result=dict(case=case,sim=meta['sim'],counts=c,missing=missing,checked=collections.Counter(check)==c,loss_warning_count=lost,frames=len(frames),decoded=count,bad_frames=bad,restored=restored,canceled=status.get(e.get('incident',{}).get('uuid'))==5,stopped=e.get('end',{}).get('stopped'),events=e,accepted_s=e.get('nav_success',{}).get('accept'),settled_s=e.get('settled',{}).get('elapsed'),gaps_s={k:float(max(np.diff(v))) for k,v in ticks.items() if len(v)>1})
    result['record_ok']=bool(not missing and result['checked'] and count==len(frames)>0 and not bad and not lost)
    log=(p/'nav.log').read_text(errors='replace') if (p/'nav.log').exists() else ''
    result['alignment_order']=0<=log.find('position_ok ')<log.find('axis_ok ')
    for tag in ('position_ok','axis_ok'):
        hit=re.search(tag+r' ([-.0-9]+) ([-.0-9]+) ([-.0-9]+)',log)
        if hit:result[tag+'_m_rad']=list(map(float,hit.groups()))
    result['procedure_ok']=bool(result['alignment_order'] and restored and result['canceled'] and result['stopped'] and 'mission_end' in e and 'failure' not in e and 'restore_failure' not in e and result['accepted_s'] is not None and result['accepted_s']<=2 and result['settled_s'] is not None and result['settled_s']<=20)
    _,goal=targets(case);gx,gy=world(goal['x'],goal['y'])
    if 'settled' in e:
        ev=e['settled'];x,y=world(*ev['amcl'])
        result.update(amcl_dx_cm=(x-gx)*100,amcl_dy_cm=(y-gy)*100)
        if pose:
            a=min(pose,key=lambda a:abs(a[4]-ev['epoch']))
            result.update(amcl_nearest_yaw_rad=a[3],amcl_time_gap_s=abs(a[0]-ev['t']))
        if truth:
            a=min(truth,key=lambda a:abs(a[0]-ev['t']))
            result.update(sim_dx_cm=(a[1]-gx)*100,sim_dy_cm=(a[2]-gy)*100,sim_yaw_rad=a[3])
    result['audio_count']=len(audio)
    if case=='02':
        result['audio_ok']=None
        if all(x in e for x in ('settled','risk','approve','end')) and audio:
            st,risk,ack,end=[e[k]['t'] for k in ('settled','risk','approve','end')]
            tones=list(range(760,1681,115))+list(range(1565,874,-115))
            normal=[a[0] for a in audio if st<=a[0]<risk and a[3]==[1040,680] and set(a[4])=={280}]
            urgent=[a[0] for a in audio if risk<=a[0]<ack and a[3]==tones and set(a[4])=={40}]
            after=sum(a[0]>=ack for a in audio)
            gap=max(np.diff([a[0] for a in audio]),default=0.)
            switch=(urgent[0]-risk)*1000 if urgent else None
            result.update(normal=len(normal),urgent=len(urgent),after=after,switch_ms=switch,max_audio_gap_s=float(gap),audio_ok=bool(normal and urgent and not after and len(normal)+len(urgent)==len(audio) and gap<=3 and switch<=500 and end-ack>=3.1))
    (p/'metrics.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print({k:v for k,v in result.items() if k not in ('events','counts','gaps_s')})
    return result

if __name__=='__main__':extract(Path(sys.argv[1]))
