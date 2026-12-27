"""Accelerate from a compact posture at cruise. Separate 2.0 and 2.2 m/s roll-ins."""
from fit_stroke7 import fit_air, ROOT, ProcessPoolExecutor, json


if __name__=='__main__':
    dest=ROOT/'runs/compact7.json'
    if dest.exists():raise FileExistsError(dest)
    jobs=[(139,h,boost,5) for boost in (False,True) for h in (.17,.18,.19,.20,.21)]
    with ProcessPoolExecutor(3) as pool:
        rows=list(pool.map(fit_air,jobs))
    for row in rows:
        print(row['speed'],row['height'],row['err'],row['after'][:5])
    with dest.open('x') as f:json.dump(rows,f,indent=2)
