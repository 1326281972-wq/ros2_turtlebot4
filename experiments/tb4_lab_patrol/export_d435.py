"""Export the selected local D435i_Vision baseline. Only use trusted training checkpoints."""
import argparse, sys, json, hashlib
from pathlib import Path
import torch
import onnx
from ultralytics import YOLO

def export(model, shape, path):
    x = torch.zeros(shape)
    model.eval()
    with torch.no_grad():
        model(x)
        torch.onnx.export(model, x, str(path), opset_version=17, input_names=['image'],
                          output_names=['output'], dynamo=False, do_constant_folding=True)
    net = onnx.load(path)
    onnx.checker.check_model(net)
    print(path, net.ir_version)

def main():
    p = argparse.ArgumentParser()
    p.add_argument('source', type=Path)
    p.add_argument('dest', type=Path)
    args = p.parse_args()
    root = args.source.resolve() / 'yue/zgyws/deepdoors2_dinov3_binary'
    sys.path.insert(0, str(root))
    from door_rgb import DoorClassifier
    base = root/'baseline/models'
    dest = args.dest
    dest.mkdir(exist_ok=True, parents=True)
    torch.set_num_threads(3)
    det = YOLO(base/'yolo11n.pt').model.float().eval()
    det.fuse()
    last = det.model[-1]
    assert last.nc == 1
    last.export, last.format, last.dynamic = True, 'onnx', False
    export(det, (1,3,640,640), dest/'door.onnx')
    ck = torch.load(base/'roi_head.pt', weights_only=True, map_location='cpu')
    assert ck['feature_norm']=='l2' and ck['input']=='reviewed_roi' and list(ck['input_width_height'])==[512,288]
    class Encoder(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.net = DoorClassifier.pretrained().backbone
        def forward(self,image):
            return self.net(pixel_values=image).pooler_output
    export(Encoder(), (1,3,288,512), dest/'features.onnx')
    prep = json.loads((base/'dinov3-convnext-tiny/preprocessor_config.json').read_text())
    cfg = dict(mean=prep['image_mean'], std=prep['image_std'], weights=ck['head']['weight'].flatten().tolist(),
               bias=ck['head']['bias'].item(), threshold=float(ck['threshold_p_open']),
               confidence=json.loads((base/'detection_threshold.json').read_text())['confidence'])
    (dest/'head.json').write_text(json.dumps(cfg))
    print('thresholds',cfg['confidence'], cfg['threshold'])
    with (dest/'SHA256SUMS').open('w') as f:
        for name in ['door.onnx','features.onnx','head.json']:
            print(hashlib.sha256((dest/name).read_bytes()).hexdigest(), name, file=f)
if __name__=='__main__':
    main()
