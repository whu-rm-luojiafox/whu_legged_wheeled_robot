"""Tag the candidate graph with the existing V6.2 handoff configuration."""
import argparse
from hashlib import sha256
import json
import time

import onnx
from drive import ROOT
from explore6 import candidate


def pack(index,run='rough71_a'):
    src=ROOT/f'runs/{run}/drive_{index}.onnx'
    deadline=time.monotonic()+310.
    while not src.with_name(f'checkpoint_{index}.pt').exists():
        if time.monotonic()>deadline:
            raise FileNotFoundError(src)
        time.sleep(1.)
    parent=onnx.load(candidate(ROOT/'rl/drive62.json'))
    graph=onnx.load(src)
    props={m.key:m.value for m in parent.metadata_props}
    meta={m.key:m.value for m in graph.metadata_props}
    if meta['base_sha256']!=props['base_sha256']:raise ValueError('Mismatched drive parent')
    meta.update({k:v for k,v in props.items() if k not in meta})
    meta['source_sha256']=sha256(src.read_bytes()).hexdigest()
    meta['training_run']=run
    onnx.helper.set_model_props(graph,meta)
    onnx.checker.check_model(graph)
    dst=src.with_name(f'combo_{index}.onnx')
    with dst.open('xb') as f:
        f.write(graph.SerializeToString())
    print(dst,sha256(dst.read_bytes()).hexdigest(),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--tag',default='rough71_a')
    p.add_argument('--steps',nargs='+',type=int,default=[20,40,60])
    a=p.parse_args()
    for i in a.steps:pack(i,a.tag)
