"""V9 simulation-only assembly. No terrain selection in the control path."""
from dataclasses import dataclass
from functools import lru_cache
from hashlib import sha256
import json
from pathlib import Path
import numpy as np
from drive import ROOT
from drive6_runtime import routing
from rearm7 import rearm
import climb9,curb9,recover9,trace9

CONFIG=ROOT/'rl/v9.json'

@dataclass(frozen=True)
class Model:
    drive: Path
    climb: Path
    curb: Path | None = None

    @classmethod
    def checked(cls,reference=False):
        spec=json.loads(CONFIG.read_bytes())
        if spec['status']!='simulation-only' or spec['allowed_loads']!=[]:
            raise ValueError('V9 preview has no approved chassis loads')
        def verified(key):
            ref=spec[key]
            if ref is None:return None
            path=(ROOT/ref['path']).resolve()
            if not path.is_relative_to(ROOT) or sha256(path.read_bytes()).hexdigest()!=ref['sha256']:
                raise ValueError('Model changed: '+key)
            return path
        model=cls(verified('reference' if reference else 'drive'),verified('climb'),
                  None if reference else verified('curb'))
        if routing(model.drive)!='landing62':raise ValueError('Missing recovery metadata')
        climb9.load(model.climb)
        return model

@lru_cache(maxsize=4)
def gains(path):
    return np.asarray(json.loads(path.read_bytes())['coef'],float)

def install(s,model,diagnose=True):
    s.version='experimental9'
    if s.driver is not None:
        s.driver.rearm=rearm
        if model.curb:curb9.attach(s,gains(model.curb))
        recover9.attach(s)
        weights=climb9.load(model.climb)
        climb9.attach(s,lambda x:climb9.predict(weights,x))
    if diagnose:
        s.trace9_models={key:str(file.relative_to(ROOT)) if file else ''
                         for key,file in vars(model).items()}
        trace9.attach(s)
    return s
