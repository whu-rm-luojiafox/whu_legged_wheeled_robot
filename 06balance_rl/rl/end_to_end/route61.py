"""Optional simulation-only V6.1 dispatch. The network and its inputs stay unchanged."""
import argparse
import hashlib
from pathlib import Path
import onnx
from drive import ROOT

ROUTE = 'impact-aware-v2'

def mark(model,dest):
    model,dest=ROOT/model,ROOT/dest
    net=onnx.load(model)
    metadata={item.key:item.value for item in net.metadata_props}
    if 'base_sha256' not in metadata or metadata.get('route'):
        raise ValueError('Use the unmodified V6 residual graph')
    metadata.update(route=ROUTE,source_sha256=hashlib.sha256(model.read_bytes()).hexdigest())
    onnx.helper.set_model_props(net,metadata)
    onnx.checker.check_model(net)
    dest.parent.mkdir(parents=True,exist_ok=True)
    with dest.open('xb') as f:f.write(net.SerializeToString())

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('model')
    parser.add_argument('dest')
    a=parser.parse_args()
    mark(a.model,a.dest)
