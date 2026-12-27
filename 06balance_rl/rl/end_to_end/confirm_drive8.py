"""Fixed preview against V7.1. Two new 5 cm batches after freezing the preview."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from unittest.mock import patch
import check_blind8 as blind
from explore_terrain8 import PATH,DIGEST,TerrainPreview
from drive import ROOT


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cfg=cli.parse_args()
    out=ROOT/f'results/confirm_drive8_{cfg.tag}.json'
    if out.exists():raise FileExistsError(out)
    v=TerrainPreview()
    assert v.model==PATH
    cases=[]
    seeds=[852301,853407]
    for seed in seeds:
        with patch.object(blind,'SEED',seed):
            cases.extend(c for c in blind.cases() if c['name']=='up05')
    assert len(set(c['seed'] for c in cases))==64
    pairs=[('release',v.old),('off',PATH)]
    with ProcessPoolExecutor(5) as pool:
        rows=list(pool.map(blind.run,[(c,m,p) for c in cases for m,p in pairs]))
    groups={'v71':rows[::2],'b20':rows[1::2]}
    scores={k:blind.summary(g) for k,g in groups.items()}
    with out.open('x') as f:
        json.dump(dict(seeds=seeds,sha256=DIGEST,scores=scores,groups=groups),f,indent=2,allow_nan=False)
    print(scores)
