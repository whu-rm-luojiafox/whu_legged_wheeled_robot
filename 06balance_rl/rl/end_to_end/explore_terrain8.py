"""Isolated V8 blind drive candidate. The comparison menu reuses the same seed."""
import argparse
from hashlib import sha256
import explore
from drive import ROOT
from drive6_runtime import routing
from explore71 import Preview71,Trace71
from explore7 import Preview7

PATH=ROOT/'runs/terrain8_b/combo_20.onnx'
DIGEST='64713eac0be6289d2986c470e2b6a7c284e397257c7c43d78186782eb63c160d'


class TerrainPreview(Preview71):
    compact8='terrain'
    title='V8 B20 | blind driving test | simulation only'

    def __init__(self,reference=False):
        super().__init__(False)
        if sha256(PATH.read_bytes()).hexdigest()!=DIGEST or routing(PATH)!='landing62':
            raise ValueError('Invalid drive candidate')
        self.compare7=False
        self.old=self.trial
        self.trial=self.old if reference else PATH
        self.help='WASD Drive    X/C Height    7 Jump    Tab Menu'

    def switch(self):
        self.trial=PATH if self.trial==self.old else self.old

    def controller(self,course,seed,*,use_drive=True):
        if self.trial==self.old:
            return super().controller(course,seed,use_drive=use_drive)
        s=Preview7.controller(self,course,seed,use_drive=use_drive)
        s.version='experimental8b20'
        return s

    def trace(self):
        folder=ROOT/'results'/'preview8'/('b20' if self.trial==PATH else 'v71')
        folder.mkdir(exist_ok=True,parents=True)
        return Trace71(folder)

    def status(self,s,info):
        if self.trial==self.old:return 'Reference V7.1\n'+super().status(s,info)
        return 'V8 B20   Experimental DRIVE   |   no wall assist\n'+Preview7.status(self,s,info)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--course',type=str.upper,default='=',choices=[*Preview71.steps,*'012345689FJT'])
    p.add_argument('--v71',action='store_true')
    p.add_argument('--smoke',action='store_true')
    p.add_argument('--fpv',action='store_true')
    args=p.parse_args()
    explore.main(args.smoke,args.course,fpv=args.fpv,preview=TerrainPreview(args.v71))
