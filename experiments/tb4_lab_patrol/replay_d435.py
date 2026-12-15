"""Replay the original held-out RGB set or TB4 JPEGs without ROS or motion."""
from door_infer import DoorModel
from pathlib import Path
import argparse, json, csv, cv2, time
from collections import Counter
parser = argparse.ArgumentParser()
parser.add_argument('weights', type=Path)
parser.add_argument('--dataset', type=Path)
parser.add_argument('--images', nargs='+',type=Path)
args = parser.parse_args()
model = DoorModel(args.weights)
for p in args.images or []:
    t = time.monotonic()
    print(p.name,model.predict(cv2.imread(str(p))),round(time.monotonic()-t,3),flush=True)
if args.dataset:
    data = args.dataset/'data'
    with (data/'classifier.csv').open(encoding='utf-8-sig') as f:
        labels = {s['id']:s['binary_label'].lower() for s in csv.DictReader(f) if s['split'].startswith('test')}
    counts = Counter()
    for row in json.loads((data/'detector.json').read_text()):
        if row['split']!='test':
            continue
        actual = labels.get(row['id'],'other')
        pred = model.predict(cv2.imread(str(args.dataset/row['path'])))
        counts[actual,pred['state']] += 1
    print('Confusion:',counts)
    print('correct',sum(counts[s,s] for s in ('open','closed')),'/',len(labels))
