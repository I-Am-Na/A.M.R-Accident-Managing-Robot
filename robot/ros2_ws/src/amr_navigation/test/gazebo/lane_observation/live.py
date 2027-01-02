"""ROS 제어권 없이 격리 임시 폴더의 최신 RGB 장면을 분류한다."""
from vision_r1.road_perception import Road
import time,json,os,sys,numpy as np,cv2
from pathlib import Path
out=Path(os.environ['TEST_DIR'])
m=Road(sys.argv[1])
last=-1
while not (out/'end').exists():
 try:
    with np.load('/tmp/front.npz') as z:t=float(z['t']);x=z['x']
 except FileNotFoundError:time.sleep(.04);continue
 if t==last:time.sleep(.02);continue
 last=t
 start=time.monotonic()
 state,seg,l=m(cv2.resize(x,(640,480)),t)
 with (out/'live.jsonl').open('a') as f:
    print(json.dumps(dict(t=t,state=state,n=l.n,road=float((seg==1).mean()),shoulder=float((seg==2).mean()),lanes=[l.lane(u,310) for u in (65,155,240,320)] if state=='OK' else None,ms=round((time.monotonic()-start)*1000,1)),default=int),file=f)
