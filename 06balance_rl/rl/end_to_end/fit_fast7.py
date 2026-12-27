"""Velocity-matched compression anchors for fast, compact rolling takeoffs."""
from fit_stroke7 import fit_air, ROOT, ProcessPoolExecutor, json


if __name__=='__main__':
    dest=ROOT/'runs/fast7.json'
    if dest.exists():raise FileExistsError(dest)
    jobs=[(132,h,True,n) for n in (0,2,4,6) for h in (.17,.18,.19,.20,.21)]
    with ProcessPoolExecutor(4) as pool:
        rows=list(pool.map(fit_air,jobs))
    for row in rows:
        print(row['n'],row['height'],row['err'],row['after'][:5])
    with dest.open('x') as f:json.dump(rows,f,indent=2)
