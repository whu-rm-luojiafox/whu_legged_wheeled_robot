"""Search the negative-hip side recovery offline, with bounded joint slew."""
from concurrent.futures import ProcessPoolExecutor
import json
import numpy as np
from train_rearm62 import source, branch, FOLDER
from recovery_search import interpolate
from righting5 import _suffix
from tipped_recovery import POINTS, PERIODS


def search(params):
    c, asym, width, wheel, hold, sweep = params
    s = branch(source(10))
    p = s.p
    points = [[c,width,wheel,asym,0.]]+list(POINTS[:4])+_suffix()
    s.path = interpolate(p, points, [hold, sweep]+list(PERIODS[1:]))
    s.recheck = len(s.path)+64
    travel = gyro = peak = 0.
    for i in range(len(s.path)+86):
        s.tick()
        travel += np.mean(abs(p.d.qvel[p.qv][[0,2,3,5]]))*.02
        gyro = max(gyro,np.linalg.norm(p.d.sensor('chassis_gyro').data))
        peak = max(peak,s.footing.worst)
        if s.phase == 'OFF':
            break
    ok = s.phase=='DRIVE' and not s.guard and p.tilt()<6. and not s.footing.frame_run
    loss = 20*int(not ok)+.2*p.tilt()+peak*.002+gyro*.75+travel*.35
    return dict(params=params, peak=peak, gyro=gyro, travel=travel, ok=bool(ok), loss=loss)


if __name__ == '__main__':
    FOLDER.mkdir(exist_ok=True)
    if (FOLDER/'side.json').exists():
        raise FileExistsError('Side fit already exists. Preserve the verified fit.')
    rng = np.random.default_rng(6259)
    jobs = [[-2.4,0.,.235,0.,8,38]]
    for _ in range(32):
        jobs.append([rng.uniform(-2.55,-1.55),rng.uniform(-.55,.55),
                     rng.uniform(-.10,.235),rng.uniform(-6.,6.),
                     int(rng.integers(5,15)),int(rng.integers(32,50))])
    with ProcessPoolExecutor(3) as executor:
        trials=sorted(executor.map(search,jobs), key=lambda x:x['loss'])
    with (FOLDER/'side.json').open('x') as f:
        json.dump(trials,f,indent=2)
    print(trials[:3])
