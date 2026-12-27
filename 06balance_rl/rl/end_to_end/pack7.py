"""Build the simulation manifest from existing, independently selected skills."""
from hashlib import sha256
import json
from drive import ROOT
from explore6 import candidate
from stroke7 import FILE, ACCEL, FAST
from manual7 import ManualV7
from pitch7 import ARTIFACT
from tall7 import ARTIFACT as TALL

if __name__=='__main__':
    meta=ROOT/'rl/v7.json'
    drive=ROOT/'rl/drive62.json'
    actor=ManualV7.model7
    paths=[drive,candidate(drive),actor,FILE,ACCEL,FAST,ARTIFACT,TALL,ROOT/'runs/landing7_a/policy.json',
           ROOT/'runs/descent7_a/policy.json',ROOT/'runs/rearm7/frontfold.json']
    digest={f.relative_to(ROOT).as_posix():sha256(f.read_bytes()).hexdigest() for f in paths}
    with meta.open('x',encoding='utf8') as stream:
        json.dump(dict(status='simulation-only',base='rl/drive62.json',period_ms=20,
                       actor=actor.relative_to(ROOT).as_posix(),gain=ManualV7.gain7,
                       observation=74,correction=3,sha256=digest),stream,indent=2)
