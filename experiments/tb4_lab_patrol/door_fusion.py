"""Match a D435i model vote to the mapped door, keeping the depth result independent."""
from pathlib import Path
import json
import os
import subprocess
import sys
import tempfile
import time
import numpy as np
import cv2

ROOT = Path(__file__).resolve().parent
MODELS = ROOT/'models'/'d435i'

def projection(xyz, intrinsics, depth_size, rgb_size):
    """Aligned depth optical pixels -> center-cropped OAK-D preview."""
    fx,fy,cx,cy = intrinsics
    w,h = depth_size
    rw,rh = rgb_size
    if not np.isfinite(xyz).all() or min(xyz[:,2])<0.30 or min(fx,fy)<=0:
        return None
    scale = max(rw/w,rh/h)
    u = (fx*xyz[:,0]/xyz[:,2]+cx-w/2)*scale+rw/2
    v = (fy*xyz[:,1]/xyz[:,2]+cy-h/2)*scale+rh/2
    x0,x1 = max(0,min(u)), min(rw,max(u))
    y0,y1 = max(0,min(v)), min(rh,max(v))
    if x1-x0<rw*.08 or y1-y0<rh*.04 or (x1-x0)<.25*np.ptp(u):
        return None
    return [float(a) for a in (x0,y0,x1,y1)]

def matches(target, box):
    if not target or not box:
        return False
    x,y,r,b = target
    a,c,d,e = box
    return (min(r,d)-max(x,a) >= .5*(r-x) and min(b,e)-max(y,c) >= .35*(b-y)
            and a <= (x+r)/2 <= d)

def combine(depth_state, detail, predictions, targets):
    votes = []
    for pred,target in zip(predictions,targets):
        pred['matched'] = matches(target,pred['box'])
        if pred['matched']:
            votes.append(pred['state'])
    if len(set(votes))>1:
        return 'unknown','连续画面门状态冲突','conflict'
    if len(votes)<2:
        return depth_state,detail,'depth' if depth_state!='unknown' else 'unknown'
    rgb = votes[0]
    if depth_state=='unknown':
        return rgb,'标定门区域内至少两帧 D435i 模型判断一致','rgb'
    if rgb==depth_state or (rgb=='open' and depth_state=='ajar'):
        return depth_state,detail+'，RGB 复核一致','rgb+depth'
    return 'unknown','D435i 视觉与深度判断冲突，需复查','conflict'

def classify(robot, frames, state, detail):
    result = dict(depth_state=state, method='depth' if state!='unknown' else 'unknown')
    if not (MODELS/'head.json').is_file() or len(frames)<2:
        result['rgb_status'] = 'no_model' if not (MODELS/'head.json').is_file() else 'insufficient_frames'
        return state,detail,result
    with tempfile.TemporaryDirectory(prefix='door-vote-') as tmp:
        try:
            paths = []
            for i,(image,target) in enumerate(frames):
                path = str(Path(tmp)/f'{i}.png')
                if not cv2.imwrite(path,image):
                    raise OSError('cannot save frame')
                paths.append(path)
            env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1',
                       PYTHONPATH=str(MODELS/'lib')+os.pathsep+os.environ.get('PYTHONPATH',''))
            cmd = ['nice','-n','8',sys.executable,'-B',str(ROOT/'door_infer.py'),str(MODELS),*paths]
            with subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True, env=env) as proc:
                try:
                    deadline = time.monotonic()+45
                    while proc.poll() is None:
                        robot.spin(0.05)
                        odom = robot.value('odom',0.5)
                        if (robot.current_health()!='clear' or odom is None or
                            abs(odom.twist.twist.linear.x)>.025 or abs(odom.twist.twist.angular.z)>.05):
                            result.update(method='unknown',rgb_status='interrupted')
                            return 'unknown','观察期间底盘或传感器状态变化',result
                        if time.monotonic()>deadline:
                            raise TimeoutError('RGB inference timeout')
                    if proc.returncode:
                        raise OSError('RGB inference exit '+str(proc.returncode))
                    votes = [json.loads(line) for line in proc.stdout]
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.wait()
            if len(votes)!=len(frames):
                raise ValueError('incomplete frame batch')
            targets = [t for _,t in frames]
            state,detail,method = combine(state,detail,votes,targets)
            result.update(method=method,rgb_status='ok',rgb_votes=votes,projected_regions=targets)
        except (OSError,ValueError,KeyError,TypeError,cv2.error) as exc:
            result.update(rgb_status='unavailable',rgb_error=str(exc))
    return state,detail,result
