"""Package a simulation-only V6.2 policy pair. Never alter either source graph."""
import argparse,json,hashlib
import onnx
from drive import ROOT

def package(relative,name,scale,late=False,split=False,combined=False,bounded=False):
    dest=ROOT/'runs/impact62'/f'{name}.onnx'
    dest.parent.mkdir(exist_ok=True)
    if dest.exists():raise FileExistsError(dest)
    base=json.loads((ROOT/'rl/drive61.json').read_text())
    path=ROOT/base['path']
    assert hashlib.sha256(path.read_bytes()).hexdigest()==base['sha256']
    model=onnx.load(path)
    props={x.key:x.value for x in model.metadata_props}
    props.update(route='landing62',recovery_path=relative,recovery_scale=str(scale),
                 recovery_sha256=hashlib.sha256((ROOT/relative).read_bytes()).hexdigest())
    if combined:props['long_descent']='1'
    if bounded:props['long_descent']='bounded'
    if split:props['split_absorb']='1'
    if late:
        prior=ROOT/'runs/land62_fit/prior.json'
        props['late_prior']=hashlib.sha256(prior.read_bytes()).hexdigest()
    onnx.helper.set_model_props(model,props)
    onnx.checker.check_model(model)
    onnx.save(model,dest)
    print(dest,hashlib.sha256(dest.read_bytes()).hexdigest())

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('checkpoint')
    parser.add_argument('tag')
    parser.add_argument('--scale',type=float,default=1.)
    parser.add_argument('--late',action='store_true')
    parser.add_argument('--split',action='store_true')
    parser.add_argument('--combined',action='store_true')
    parser.add_argument('--bounded',action='store_true')
    args=parser.parse_args()
    package(args.checkpoint,args.tag,args.scale,args.late,args.split,args.combined,args.bounded)
