"""Replay the ONNX activation mask against the archived DRIVE frames."""
import argparse
import json
from hashlib import sha256
import numpy as np
import onnx
from drive import ROOT
from replay71 import CONTACT


def detector(path):
    graph=onnx.load(path).graph
    params={v.name:onnx.numpy_helper.to_array(v) for v in graph.initializer
            if v.name in ('detect6W','detect6B')}
    assert np.all(params['detect6W'][:,-3:]==0)
    return params['detect6W'][:,:-3],params['detect6B']


def audit():
    replay=json.loads(CONTACT.read_bytes())
    models=[ROOT/'runs/impact62/final.onnx']
    models.extend(sorted((ROOT/'runs').glob('rough71_[ab]/combo_*.onnx')))
    w,b=detector(models[0])
    for p in models[1:]:
        a,c=detector(p)
        assert np.array_equal(w,a) and np.array_equal(b,c)
    frames=[]
    for i,r in enumerate(replay[38:],38):
        x=np.array(r['drive_state']['frames'],dtype=np.float32).ravel()
        score=float(np.maximum(w@x+b,0.).sum().clip(0.,1.))
        frames.append(dict(frame=i,t=r['t'],gate=score,hit_ms=r['hit_ms'],guard=r['guard']))
    return dict(source_sha256=sha256(CONTACT.read_bytes()).hexdigest(),
                model_sha256={p.relative_to(ROOT).as_posix():sha256(p.read_bytes()).hexdigest() for p in models},
                first_hit=next(r for r in frames if r['hit_ms']>0.),
                first_active=next(r for r in frames if r['gate']>.001),
                post_guard_note='Computed mask only. Protected controller can select a different graph.',
                frames=frames)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--tag',required=True)
    a=p.parse_args()
    r=audit()
    with (ROOT/f'results/gate71_{a.tag}.json').open('x') as f:
        json.dump(r,f,indent=2,allow_nan=False)
    print(r['first_hit'],r['first_active'])
