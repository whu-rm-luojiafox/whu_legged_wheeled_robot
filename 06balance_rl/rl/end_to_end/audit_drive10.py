"""Frozen native blind drive tests, including post-crossing control. No geometry inputs."""
import argparse,json
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import lru_cache
from hashlib import sha256
from unittest.mock import patch
import audit_drive9 as old
from runtime9 import ROOT,install,Model
from geometry10 import geometry
from rollers10 import config

SEED=10495287

@lru_cache(None)
def selection(key):
    model,actor=old.Model.checked(),old.checked()
    if key!='v9':
        tag,idx=key.split('/')
        model=replace(model,drive=ROOT/f'runs/{tag}/combo_{idx}.onnx')
    return model,actor

def run(job):
    case,mode,key=job
    load=defaultdict(lambda:dict(peak=0.,impulse=0.,ms=0.))
    times={}
    def monitor(s,model,diagnose=False):
        install(s,model,True)
        advance=s.tick
        def tick():
            t=float(s.p.d.time)
            out=advance()
            if s.trace9.wheel_faces:times.setdefault('tyre_face_tick_s',t)
            if s.curb9.active:times.setdefault('curb_tick_s',t)
            for pair in s.trace9.pairs.values():
                label='guide' if pair['geom'].startswith('roller_') else 'body'
                times.setdefault(label+'_s',pair['first_s'])
                entry=load[label]
                entry['peak']=max(entry['peak'],pair['peak_n'])
                entry['impulse']+=sum(pair['normal_n'])*s.trace9.dt
                # Per-pair cumulative duration. May exceed elapsed time in multi-contact.
                entry['ms']+=sum(x>0 for x in pair['normal_n'])*s.trace9.dt*1000
            return out
        s.tick=tick
        return s
    with geometry(mode),patch.object(old,'weights',lambda:selection(key)),patch.object(old,'install',monitor):
        row=old.run((case,'V9'))
    row['contact_class']=dict(load)
    row['onsets']=times
    assert bool(load)==bool(row['whole_body_ms'])
    return row

def summary(rows):
    stats=old.summarize(rows)
    for name,it in stats.items():
        rows0=[r for r in rows if ('flat' if r['name'] in old.b.base.FLAT else r['name'])==name]
        for k in ['guide','body']:
            load=[r['contact_class'][k] for r in rows0 if k in r['contact_class']]
            it[k+'_count']=len(load)
            it[k+'_peak']=round(max((x['peak'] for x in load),default=0.),2)
            it[k+'_mean_Ns']=round(sum(x['impulse'] for x in load)/len(rows0),3)
        it['guide_only']=sum(set(r['contact_class'])=={'guide'} for r in rows0)
        it['stable_ignoring_guide']=sum(r['ok'] and all(k['ok'] for k in r.get('follow',[]))
                                        and 'body' not in r['contact_class'] for r in rows0)
    return stats

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--tag',required=True)
    p.add_argument('--geometry',nargs='+',choices=('v9','split','guides'),default=['guides'])
    p.add_argument('--model',default='v9')
    p.add_argument('--seed',type=int,default=SEED)
    p.add_argument('--workers',type=int,default=4)
    p.add_argument('--only',nargs='*')
    a=p.parse_args()
    path=ROOT/f'results/drive10_{a.tag}.json'
    if path.exists() or not a.tag.isalnum():raise ValueError('Choose a new alphanumeric tag')
    model,_=selection(a.model)
    out=dict(seed=a.seed,rollers=config(),models={k:dict(path=v.relative_to(ROOT).as_posix(),
             sha256=sha256(v.read_bytes()).hexdigest()) for k,v in vars(model).items()},sets={})
    cases=[c for c in old.scenarios(a.seed) if not a.only or c['name'] in a.only]
    with ProcessPoolExecutor(a.workers) as pool:
        for mode in a.geometry:
            rows=list(pool.map(run,[(c,mode,a.model) for c in cases]))
            stats=summary(rows)
            out['sets'][mode]=dict(stats=stats,rows=rows)
            print(mode,{k:[v[w] for w in ('n','pass_count','body_count','guide_only','guard')] for k,v in stats.items()},flush=True)
    with path.open('x') as f:json.dump(out,f,indent=2,allow_nan=False)
if __name__=='__main__':main()
