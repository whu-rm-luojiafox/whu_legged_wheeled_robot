"""Verify inference from the controller's actual observation through ONNX and ST host C."""
import argparse,json,subprocess
from pathlib import Path
import hashlib
import numpy as np
from drive import ROOT
from check_transition62 import cases,setup

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--model',required=True)
    p.add_argument('--tag',required=True)
    p.add_argument('--exe',type=Path,required=True)
    args=p.parse_args()
    dest=ROOT/'results'/args.tag
    dest.mkdir(exist_ok=False)
    obs=[]
    for c in list(cases())[::4]:
        s=setup(c,ROOT/args.model)
        for k in range(-c['drive_ticks']-c['idle_ticks'],48):
            if k==-c['drive_ticks']:
                if c['boost']:s.key('SHIFT')
                s.key('W')
            if k==0:s.key('7')
            if k==2:s.key('7',False)
            s.tick()
            if s.driver.land_active and s.driver.land_last==s.index-1:
                obs.append(s.driver.land_obs.copy())
    x=np.stack(obs)
    assert x.shape[1]==81 and len(x)>80 and np.isfinite(x).all()
    net=s.driver.recovery
    path=ROOT/s.driver.rough.get_modelmeta().custom_metadata_map['recovery_path']
    y=np.stack([net.run(None,{'proprio':v[None]})[0][0] for v in x])
    np.save(dest/'obs.npy',x)
    np.save(dest/'targets.npy',y)
    with (dest/'validate.log').open('wb') as fp:
        subprocess.run([args.exe,'validate','--target','stm32f4','-O','time','-m',path,
                        '-vi','obs.npy','-vo','targets.npy','-w','host','-o','validate'],
                       check=True,cwd=dest,stdout=fp,stderr=subprocess.STDOUT)
    z=np.load(dest/'validate/network_val_c_outputs_1.npy').reshape(y.shape)
    result=dict(model=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                samples=len(x),host_c_vs_ort_max_abs=float(np.max(np.abs(y-z))))
    print(result)
    (dest/'comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    np.testing.assert_allclose(z,y,atol=2e-5,rtol=0.)

if __name__=='__main__':main()
