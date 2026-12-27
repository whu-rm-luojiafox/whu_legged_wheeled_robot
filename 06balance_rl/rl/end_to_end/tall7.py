"""Identify two bounded wheel corrections during long loaded acceleration."""
import json
from functools import lru_cache
import numpy as np
from drive import ROOT
from pitch7 import features

ARTIFACT=ROOT/'runs/tall7.json'


@lru_cache(None)
def gains():
    return json.loads(ARTIFACT.read_bytes())


def feedback(s):
    row=gains()
    y=(features(s)-row['mean'])@np.array(row['coef'])+row['offset']
    return np.clip(y,-5.,5.)


def fit():
    raw=json.loads((ROOT/'results/tall7_sensitivity.json').read_bytes())
    x,y=[],[]
    for a,b,c in zip(raw[::3],raw[1::3],raw[2::3]):
        assert a[2]==14
        # Remove the already applied late correction from the measured
        # response. Each segment has four identical wheel rate offsets.
        late=np.array([.009,-.23])
        early=(np.subtract(b[4:6],c[4:6])-late*(b[-1]-c[-1]))/3.
        e=[-.015,.178]-np.array(a[4:6])+late*a[-1]
        A=np.array([22.,3.])[:,None]*np.column_stack((early,late))
        x.append(a[3])
        y.append(np.linalg.solve(A.T@A+np.eye(2)*.02,A.T@(e*[22.,3.])))
    x=np.array(x)
    y=np.clip(y,-6.,6.)
    mean=x.mean(0)
    scale=np.maximum(x.std(0),[.01,.07,.01,.01,.2,.2,.06,.01,.1,1.])
    a=(x-mean)/scale
    coef=np.linalg.solve(a.T@a+np.eye(a.shape[1])*.2,a.T@(y-y.mean(0)))/scale[:,None]
    with ARTIFACT.open('x') as f:
        json.dump(dict(mean=mean.tolist(),coef=coef.tolist(),offset=y.mean(0).tolist()),f,indent=2)

if __name__=='__main__':fit()
