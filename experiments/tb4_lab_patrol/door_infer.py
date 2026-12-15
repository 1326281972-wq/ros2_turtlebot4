"""Local ONNX implementation of D435i_Vision's selected single-target baseline."""
from pathlib import Path
import json
import math
import sys
import numpy as np
import cv2
from PIL import Image
import onnxruntime as ort

class DoorModel:
    def __init__(self, root):
        self.cfg = json.loads((root/'head.json').read_text())
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 2
        opts.inter_op_num_threads = 1
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        cv2.setNumThreads(1)
        def load(name):
            return ort.InferenceSession(str(root/name), sess_options=opts, providers=['CPUExecutionProvider'])
        self.det = load('door.onnx')
        self.encoder = load('features.onnx')
        self.mean = np.array(self.cfg['mean'], dtype=np.float32)
        self.std = np.array(self.cfg['std'], dtype=np.float32)

    @staticmethod
    def forward(net, pixels):
        x = np.ascontiguousarray(pixels.transpose(2,0,1)[None], dtype=np.float32)
        return net.run(None, {'image':x})[0][0]

    def predict(self, bgr):
        h,w = bgr.shape[:2]
        gain = 640/max(w,h)
        nw,nh = round(w*gain),round(h*gain)
        left,top = (640-nw)//2,(640-nh)//2
        canvas = np.full((640,640,3),114,np.uint8)
        rgb = cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)
        canvas[top:top+nh,left:left+nw] = cv2.resize(rgb,(nw,nh))
        raw = self.forward(self.det,canvas.astype(np.float32)/255)
        # One class, max_det=1. NMS cannot remove the highest scoring box.
        cx,cy,bw,bh,score = raw[:,raw[4].argmax()].astype(float)
        if not np.isfinite([cx,cy,bw,bh,score]).all():
            raise ValueError('nonfinite detection')
        x0,y0,x1,y1 = np.rint(np.clip([(cx-bw/2-left)/gain,(cy-bh/2-top)/gain,
                                        (cx+bw/2-left)/gain,(cy+bh/2-top)/gain],0,[w,h,w,h])).astype(int).tolist()
        result = dict(confidence=round(float(score),6), state='unknown', box=[], p_open=None)
        if score < self.cfg['confidence'] or x1<=x0 or y1<=y0:
            return result
        crop = Image.fromarray(rgb[y0:y1,x0:x1])
        ratio = min(512/crop.width,288/crop.height)
        size = tuple(max(1, round(k*ratio)) for k in crop.size)
        padded = Image.new('RGB',(512,288),tuple(int(round(x*255)) for x in self.mean))
        padded.paste(crop.resize(size, Image.BICUBIC),((512-size[0])//2,(288-size[1])//2))
        z = self.forward(self.encoder,(np.asarray(padded,dtype=np.float32)/255-self.mean)/self.std)
        z = z/max(np.linalg.norm(z),1e-12)
        logit = float(z.astype(float) @ self.cfg['weights'])+self.cfg['bias']
        if not math.isfinite(logit):
            raise ValueError('nonfinite classifier')
        p = 1/(1+math.exp(-max(-700,logit)))
        result.update(box=[x0,y0,x1,y1],p_open=round(p,8),
                      state='open' if p>=self.cfg['threshold'] else 'closed')
        return result

if __name__=='__main__':
    model = DoorModel(Path(sys.argv[1]))
    for path in sys.argv[2:]:
        print(json.dumps(model.predict(cv2.imread(path)),allow_nan=False),flush=True)
