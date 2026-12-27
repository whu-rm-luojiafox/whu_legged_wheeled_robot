"""Bind a new rough drive graph to the exact V6.2 skill metadata for comparison."""
from hashlib import sha256
import onnx
from drive import ROOT
from explore6 import candidate


def pack(index):
    original = onnx.load(candidate(ROOT/'rl/drive62.json'))
    props = {p.key:p.value for p in original.metadata_props}
    src = ROOT/f'runs/rough7_a/drive_{index}.onnx'
    data = onnx.load(src)
    metadata = {p.key:p.value for p in data.metadata_props}
    assert metadata['base_sha256'] == props['base_sha256']
    metadata.update({k:v for k,v in props.items() if k not in metadata})
    metadata['source_sha256'] = sha256(src.read_bytes()).hexdigest()
    onnx.helper.set_model_props(data,metadata)
    onnx.checker.check_model(data)
    with src.with_name(f'combo_{index}.onnx').open('xb') as f:
        f.write(data.SerializeToString())


if __name__=='__main__':
    for index in (20,40,60,80):
        pack(index)
