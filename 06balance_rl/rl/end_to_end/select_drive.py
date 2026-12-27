"""Explicit selection only. Training never changes the simulator default."""
import hashlib,json,sys
from drive import ROOT, Drive, SCHEMA
path = (ROOT/'runs'/sys.argv[1]).resolve()
key = '_'.join(path.relative_to(ROOT/'runs').with_suffix('').parts)
report = ROOT/'results/drive'/(key+'.json')
data = json.loads(report.read_text())
assert data['path']==path.relative_to(ROOT).as_posix()
for mode in ['nominal','stress']:
    m = data[mode]
    if m['passed']!=m['total'] or m['total']<30:
        raise ValueError('Insufficient upright/contact checks')
model = Drive(path)
spec = dict(path=path.relative_to(ROOT).as_posix(),schema=SCHEMA,frames=model.h,
            sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            report=report.relative_to(ROOT).as_posix())
(ROOT/'rl/drive.json').write_text(json.dumps(spec,indent=2)+'\n')
print(spec)
