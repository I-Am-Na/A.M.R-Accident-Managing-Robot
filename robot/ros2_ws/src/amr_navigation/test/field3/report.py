"""
======================================================================
[파일 역할] 회차별 판정
[소속 파트] robot / amr_navigation 시험
[핵심 로직] 정답 또는 실측 오차와 절차 및 기록을 나눠 판정한다.
[입출력 계약] 지표와 실측값 → HTML, 그래프, 판정 JSON
[의존성/참고] Matplotlib, common
[기준 문서] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
[실행 조건] 01은 R1 전방, 02는 R2 후방을 각각 단독 시험한다.
[격리 기준] Gazebo는 도메인 81, 실물은 역할별 환경을 사용한다.
======================================================================
"""
import sys,json,math,csv,html
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from common import targets,world,require
plt.rcParams.update({'font.family':['Noto Sans CJK JP','DejaVu Sans'],'axes.unicode_minus':False})
def read(p,name):
    """회차의 CSV를 행 목록으로 반환한다."""
    with (p/name).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def judge(x,y,h):
    """유한한 위치(cm)와 방향(rad) 오차가 모두 허용 범위인지 반환한다."""
    require(all(math.isfinite(z) for z in (x,y,h)),'유한한 측정값 필요')
    return abs(x)<=8 and abs(y)<=2 and abs(h)<=.12
def label(ok):
    """판정값을 미확인과 성공·실패로 구분한다."""
    return '미확인' if ok is None else '통과' if ok else '실패'
def fmt(v):
    """측정값에 부호를 표시하고 미측정은 별도로 표시한다."""
    return '—' if v is None else f'{v:+.2f}'
def render(p):
    """회차 지표와 실측값으로 판정 및 보고서를 생성한다."""
    m=json.loads((p/'metrics.json').read_text());case=m['case'];e=m['events'];sim=m['sim']
    pos=read(p,'pose.csv');speed=read(p,'speed.csv');audio=read(p,'audio.csv')
    _,g=targets(case);gx,gy=world(g['x'],g['y'])
    measured=None;heard=None
    if sim and 'sim_dx_cm' in m:measured=[m['sim_dx_cm'],m['sim_dy_cm'],m['sim_yaw_rad']]
    if not sim and (p/'field.json').exists():
        z=json.loads((p/'field.json').read_text())
        measured=[z['dx_cm'],z['dy_cm'],math.radians(z['yaw_deg'])];heard=z['heard']
    outcome=judge(*measured) if measured else None
    result={'position_ok':outcome,'procedure_ok':m['procedure_ok'],'record_ok':m['record_ok'],'audio_commands':m.get('audio_ok'),'heard':heard,'sim':sim}
    (p/'verdict.json').write_text(json.dumps(result,indent=2))
    fig,ax=plt.subplots(3,1,figsize=(10,8.6),layout='constrained',height_ratios=[1.5,1,1])
    a,b,c=ax
    a.axhspan(.54,.83,color='#e5f2ed');a.axhline(.685,color='#1c7056',ls='--')
    a.axhline(.84,color='#c35641')
    a.scatter([-1.15],[.685],marker='x',s=70,label='가상 사고 중심',c='#aa4531')
    a.scatter([gx],[gy],marker='+',s=160,c='black',label='목표')
    def trajectory(data,color,title):
        """주어진 위치 표본을 궤적으로 그린다."""
        a.plot([float(z['x_m']) for z in data],[float(z['y_m']) for z in data],lw=1.5,c=color,label=title)
    trajectory(pos,'#144975','AMCL 추정')
    if sim and (p/'truth.csv').exists():trajectory(read(p,'truth.csv'),'#bd892e','Gazebo 정답')
    if measured:a.scatter(gx+measured[0]/100,gy+measured[1]/100,facecolors='none',edgecolors='red',s=90,label='정지 측정')
    a.set(xlim=(-3.95,3.95),ylim=(-1.5,1.5),xlabel='트랙 X (m)',ylabel='트랙 Y (m)',title='갓길 순찰과 3차로 배치')
    a.legend(fontsize=8,ncol=3,loc='lower left')
    t=e.get('incident',{}).get('t',float(speed[0]['time_s']) if speed else 0)
    b.plot([float(z['time_s'])-t for z in speed],[float(z['linear_mps']) for z in speed],label='선속도 (m/s)')
    b.plot([float(z['time_s'])-t for z in speed],[float(z['angular_radps']) for z in speed],alpha=.7,label='각속도 (rad/s)')
    b.legend(fontsize=8,loc='upper left')
    c.axhspan(-2,2,color='#d4ebde')
    after=[z for z in pos if float(z['time_s'])>=t]
    c.plot([float(z['time_s'])-t for z in after],[(float(z['y_m'])-gy)*100 for z in after],'.-',label='AMCL 좌우 편차 (cm)')
    c.set_ylim(-10,12);c.set_title('목표 부근 ±2 cm 구간 · AMCL 추정')
    for panel in (b,c):
        panel.grid(alpha=.2);panel.set_xlabel('사고 신호 기준 경과 (초)')
        for key,col in [('incident','#aa4531'),('settled','#13604a'),('risk','#ed8036'),('approve','#697999')]:
            if key in e:panel.axvline(e[key]['t']-t,color=col,ls=':')
    if audio:
        c.scatter([float(z['header_s'])-t for z in audio],[6 if z['notes']=='2' else 9 for z in audio],c='#b13b1f',label='명령 표시 · 일반 6 / 긴급 9')
    c.legend(fontsize=8);fig.savefig(p/'charts.png',dpi=130);plt.close(fig)
    lines=[('실행',p.name),('절차 · 취소, 수락, 정지 시간, 복원',label(m['procedure_ok'])),('AMCL 정지 추정 앞뒤 / 좌우 (cm)',fmt(m.get('amcl_dx_cm'))+' / '+fmt(m.get('amcl_dy_cm'))),('정지 확인까지 (초)',m['settled_s']),('원래 금지 지도 해시 복원',label(m['restored'])),('정지 위치·방향 판정',label(outcome)),('측정 앞뒤 cm / 좌우 cm / 방향 °','—' if not measured else ' / '.join(fmt(v) for v in [*measured[:2],math.degrees(measured[2])])),('저장 토픽 수량·영상 대조',label(m['record_ok'])),('미수집 토픽',m['missing']),('전송 손실 경고 합계',m['loss_warning_count']),('저장 영상 프레임',m['frames'])]
    for tag,name in [('position_ok','위치 확보 시점'),('axis_ok','방향 정렬 완료 시점')]:
        if tag+'_m_rad' in m:
            x,y,h=m[tag+'_m_rad']
            lines.append(('Nav2 '+name+' (cm / cm / °)',f'{x*100:+.2f} / {y*100:+.2f} / {math.degrees(h):+.2f}'))
    if case=='02':lines.extend([('경보 명령 판정',label(m.get('audio_ok'))),('일반 / 긴급 / 승인 후 명령 수',' / '.join(str(m.get(k,'—')) for k in ['normal','urgent','after'])),('첫 긴급 명령까지 (ms)',m.get('switch_ms')),('실제 청취 확인',label(heard))])
    for k in ('failure','restore_failure'):
        if k in e:lines.append(('중단·오류',e[k].get('error')))
    links=' · '.join(f'<a href="{name}">{name}</a>' for name in ['camera.mp4','metrics.json','verdict.json','pose.csv','speed.csv','frames.csv','audio.csv','events.jsonl','info.txt','record.log','nav.log','field.json','bag/'] if (p/name).exists())
    title=('Gazebo 격리 검증' if sim else '실물 단독 시험')+' · '+case+' · 3차로 '+('R1 전방' if case=='01' else 'R2 후방')
    if (p/'SYNTHETIC').exists():title='합성 데이터 검증 전용'
    table=''.join(f'<tr><th>{html.escape(str(k))}</th><td>{html.escape(str(v))}</td></tr>' for k,v in lines)
    (p/'index.html').write_text(f'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>{title}</title><style>body{{font:16px/1.7 system-ui;max-width:950px;margin:auto;padding:4vw;color:#132e45}}h1,a{{color:#116b60}}table,img{{width:100%}}th,td{{text-align:left;padding:.4em;border-bottom:1px solid #cbd9dd;overflow-wrap:anywhere}}th{{width:48%}}</style><h1>{title}</h1><p>{links}</p><table>{table}</table><p>위치 기준은 앞뒤 ±8 cm, 좌우 ±2 cm, 방향 ±0.12 rad. 실물 판정에는 field.json 실측이 필요하다. 영상은 10 fps 확인용 무음 영상이며 원래 시각은 frames.csv와 MCAP에 있다. 전송 손실과 미수집 항목도 함께 확인한다.</p><img src="charts.png" alt="경로와 속도 및 횡오차"></html>''')
    print('보고서',p/'index.html',result)
if __name__=='__main__':
    p=Path(sys.argv[1]).resolve()
    if len(sys.argv)>2:
        require(sys.argv[2]=='measure' and not json.loads((p/'metrics.json').read_text())['sim'],'실물 회차만 입력 가능')
        x,y,h=[float(input(q)) for q in ('앞뒤 cm (목표 +X 방향 양수) > ','좌우 cm (갓길 방향 양수) > ','방향 오차 deg > ')]
        judge(x,y,math.radians(h))
        heard=None
        if json.loads((p/'metrics.json').read_text())['case']=='02':
            heard={'YES':True,'NO':False}.get(input('일반·긴급·종료 실제 청취 YES/NO > ').strip())
        with (p/'field.json').open('x') as f:json.dump(dict(dx_cm=x,dy_cm=y,yaw_deg=h,heard=heard),f,indent=2)
    render(p)
