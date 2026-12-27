"""Native full Preview7 replays. Use the frozen V6.2 traces of each key sequence."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from unittest.mock import patch
from drive import ROOT
from explore7 import Preview7
import check_rearm7 as compare

TRIAL = ROOT/'runs/launch7_a/step_120.onnx'


def run(row):
    job = (row['case'], row['shift'], row['off'])
    live = Preview7(experiment=(TRIAL,1.))
    c = live.controller(*compare.base.CASES[job[0]][:2])
    assert c.version == 'preview7' and c.driver.rearm is compare.new
    hook = c.driver.rearm

    class Scene:
        @staticmethod
        def controller(course, seed):
            return c

    with patch.object(compare, 'Preview62', Scene):
        actual = compare.run(job, hook)
    return dict(case=row['case'],shift=row['shift'],off=row['off'],v62=row['v62'],v7=actual,
                same_approach=row['v62']['before']==actual['before'],
                same_pose=row['v62']['paths'][0]['pre']==actual['paths'][0]['pre'],
                same_isolated_result=actual==row['v7'])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('groups',nargs='+',choices=['nominal','stress','newtimes','extra'])
    parser.add_argument('--tag',required=True)
    args=parser.parse_args()
    if not args.tag.isalnum():parser.error('Use alphanumeric tag')
    folder = ROOT/'rl/end_to_end'
    deps = ['explore7.py','manual7.py','rearm7.py','descent7.py','landing7.py','support7.py']
    with ProcessPoolExecutor(3) as pool:
        for group in args.groups:
            original = ROOT/'results'/f'rearm7_{group}_a.json'
            out=ROOT/'results'/f'rearm7_live_{group}_{args.tag}.json'
            if out.exists():raise FileExistsError(out)
            ref=json.loads(original.read_bytes())
            assert ref['sha256']==sha256(Preview7(experiment=(TRIAL,1.)).model.read_bytes()).hexdigest()
            digest={n:sha256((folder/n).read_bytes()).hexdigest() for n in deps}
            rows=list(pool.map(run,ref['rows']))
            deep=[r for r in rows if r['v7']['paths'][0]['pre']['tilt']>=90]
            report=dict(sha256=digest, baseline_sha256=sha256(original.read_bytes()).hexdigest(),
                        trial=str(TRIAL.relative_to(ROOT)),group=group, summary=compare.summary(rows),
                        deep=compare.summary(deep), rows=rows, same_approach=sum(r['same_approach'] for r in rows),
                        same_pose=sum(r['same_pose'] for r in rows), same_isolated_result=sum(r['same_isolated_result'] for r in rows))
            with out.open('x') as f:
                json.dump(report,f,indent=2,allow_nan=False)
            print(group,report['summary'],report['deep']['new'],report['same_approach'],
                  report['same_pose'],report['same_isolated_result'],flush=True)


if __name__=='__main__':
    main()