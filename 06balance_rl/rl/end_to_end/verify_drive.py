"""Regression checks for the simulator, drive selection and deployed network."""
import json
from pathlib import Path
import numpy as np
import torch
from drive import Drive, ROOT, selected
from drive_env import envelope
from motor_limits import DEFAULT, limit
from live_control import Live


def limits():
    v = torch.linspace(-80.,80.,12001)[:,None].repeat(1,6)
    spec = DEFAULT.channels()
    u = envelope(v,torch.tensor([-1.,1.]),torch.tensor(spec).T[:,:,None]).numpy()
    expected = np.array([[[sign*limit(sign*float(s),k) for sign in [-1,1]]
                           for k in spec] for s in v[:,0]])
    assert np.max(abs(u-expected))<2e-5
    print('envelope max Nm error',abs(u-expected).max())


def deployment():
    test = ROOT/'results/st_validate'
    model = ROOT/'firmware/model'
    assert selected().read_bytes()==(model/'policy_f4.onnx').read_bytes()
    y = np.load(test/'network_val_c_outputs_1.npy').reshape(-1,6)
    target = np.load(model/'targets.npy')
    assert len(y)==len(target) and len(y)>=120
    assert abs(y-target).max()<1e-4
    print('host C runtime vs torch',len(y),'rows, maximum absolute error',abs(y-target).max())
    for h in [1,3,5]:
        report = json.loads((ROOT/f'results/drive/drive02_h{h}_drive_120.json').read_text())
        for mode in ('nominal','stress'):
            r=report[mode]
            assert r['passed']==r['total']==30 and r['drive_mae']<.10 and r['turn_mae']<.12
    print('native drive reports passed')


def window():
    for key in ['W','S','Q','E','X','C']:
        s=Live()
        s.key(key)
        if key in 'WS':s.key('SHIFT')
        for _ in range(240):s.tick()
        if key in 'WS':
            assert abs(s.p.d.qvel[0]-(2.2 if key=='W' else -2.2))<.12
        elif key in 'QE':
            assert abs(s.p.d.qvel[5]-(8. if key=='Q' else -8.))<.2
        else:
            assert abs(s.op.height-(.34 if key=='X' else .17))<.001
        s.key(key,False)
        for _ in range(180):s.tick()
        assert s.p.tilt()<6 and np.linalg.norm(s.p.d.qvel[:2])<.1
    print('keyboard press, release, spin, continuous height')
    for h in [.17,.22,.28,.34]:
        s=Live()
        s.op.length=h
        for _ in range(160):s.tick()
        s.key('7')
        s.key('7',False)
        assert s.phase==('JUMP' if h==.22 else 'PRELOAD')
        for _ in range(200):s.tick()
        assert s.phase=='DRIVE' and s.peak>.2 and s.p.tilt()<6
    for k in ['1','F']:
        s=Live(k)
        s.key('W')
        s.key('SHIFT')
        for _ in range(76):s.tick()
        s.key('7')
        s.key('7',False)
        assert s.flat_wait
        s.key('W',False)
        for _ in range(170):s.tick()
        assert s.jump_time is None and s.p.tilt()<6
    print('stationary 7 from four heights, early-release cancellation on 1/F')


if __name__=='__main__':
    limits()
    deployment()
    window()
