"""Offline acceptance checks. No ROS publishers, SSH or robot commands."""
from pathlib import Path
import sys
import json
import yaml
from xml.etree import ElementTree
import tempfile
import tarfile
import io

root = Path(__file__).resolve().parents[1]
patrol = root / 'experiments/tb4_lab_patrol'
sys.path.insert(0, str(patrol))
from patrol_config import Mission
from execute_task import archive_mission

for base in (root/'experiments', root/'robot', root/'scripts', root/'network'):
    for f in base.rglob('*'):
        if not f.is_file() or set(f.parts).intersection({'reports','logs','runtime','tasks'}):
            continue
        if f.suffix == '.py':
            compile(f.read_bytes(), str(f), 'exec')
        elif f.suffix == '.yaml':
            yaml.safe_load(f.read_bytes())
        elif f.suffix == '.xml':
            ElementTree.parse(f)
        elif f.suffix == '.json':
            json.loads(f.read_bytes())
for path in [root/'config/example.yaml', *sorted((root/'private/tasks').glob('*.yaml')), *map(Path, sys.argv[1:])]:
    mission = Mission.load(path)
    with tempfile.TemporaryDirectory() as tmp:
        with tarfile.open(fileobj=io.BytesIO(archive_mission(mission, path))) as archive:
            for member in archive:
                if member.name not in {'map.yaml','mission.yaml','map.pgm','map.png'}:
                    raise ValueError(member.name)
                (Path(tmp)/member.name).write_bytes(archive.extractfile(member).read())
        copy = Mission.load(Path(tmp)/'mission.yaml')
        if (mission.stops, mission.start, mission.doors) != (copy.stops, copy.start, copy.doors):
            raise ValueError('任务传输前后不一致')
    print(path.name, mission.grid.path.name, ' → '.join(s.name for s in mission.stops))
