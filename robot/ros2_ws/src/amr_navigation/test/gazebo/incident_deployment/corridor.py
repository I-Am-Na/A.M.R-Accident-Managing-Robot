"""격리된 교육장 모형에서 사고 배치 동안만 사용할 국소 금지 지도."""
from pathlib import Path
import math
import yaml
import numpy as np
from PIL import Image

A = -.09619039
C, S = math.cos(A), math.sin(A)
LANES = {3: (.54, .83), 2: (.235, .515)}


def world(x, y):
    """고정된 AMR_Map 좌표를 교육장 바닥 좌표(m)로 변환한다."""
    x, y = x + 3.701866, y - .2541
    return C*x + S*y, -S*x + C*y


def prepare(path, start, target, incident, lane):
    """갓길 출발점과 동일 차로 사고·목표가 유효한 경우에만 제한된 통로를 만든다."""
    low, high = LANES[lane]
    sx, sy = world(*start)
    tx, ty = world(*target[:2])
    ix, iy = world(*incident)
    if not (.85 < sy < 1.50 and abs(sx)<3 and abs(tx)<2.35 and abs(ix)<2.35
            and low < iy < high and low < ty < high and math.hypot(tx-sx,ty-sy)<2.5):
        raise ValueError('시험 구간 또는 차로 불일치')
    cfg = yaml.safe_load((path/'keepout_mask.yaml').read_text())
    im = np.array(Image.open(path/cfg['image']))
    row,col = np.ogrid[:im.shape[0],:im.shape[1]]
    res = cfg['resolution']
    x = cfg['origin'][0] + (col+.5)*res
    y = cfg['origin'][1] + (im.shape[0]-row-.5)*res
    X,Y = world(x,y)
    # 갓길에서 목표로 이어지는 선분 주변만 연다. 목표 안쪽은 로봇 반폭과 팽창 여유까지 허용한다.
    dx,dy = tx-sx,ty-sy
    fraction = np.clip(((X-sx)*dx+(Y-sy)*dy)/(dx*dx+dy*dy),0,1)
    dist2 = (X-sx-dx*fraction)**2 + (Y-sy-dy*fraction)**2
    change = (dist2 <= .40**2) & (Y >= ty-.30) & (Y < 1.3) & (im==0)
    if not change.any():
        raise ValueError('진입 셀 없음')
    im[change] = 254
    cfg['image']='incident.pgm'
    Image.fromarray(im).save(path/cfg['image'])
    (path/'incident.yaml').write_text(yaml.safe_dump(cfg))
    return int(change.sum())
