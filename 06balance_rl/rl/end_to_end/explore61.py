"""Simulation-only V6.1 vs original V6, identical initial seed on M."""
import argparse
from hashlib import sha256
import explore
from drive import ROOT
from drive6_runtime import routing, trial_drive
from explore6 import Preview, candidate
from motion_trace import MotionTrace

class Preview61(Preview):
    title='V6.1 | simulation only'

    def __init__(self, reference=False):
        super().__init__(reference,ROOT/'rl/drive61.json')
        self.reference=candidate(ROOT/'rl/drive6.json')
        if self.trial is None or routing(self.trial)!='impact-aware-v2':
            raise ValueError('Expected a V6.1 checkpoint with matching routing')
        self.help=self.help.replace('V6 / H5','V6.1 / V6')

    def trace(self):
        folder=ROOT/'results/preview61'/sha256(self.model.read_bytes()).hexdigest()[:12]
        folder.mkdir(exist_ok=True,parents=True)
        return MotionTrace(folder)

    def controller(self,course,seed,*,use_drive=True):
        s=super().controller(course,seed,use_drive=use_drive)
        if self.h5 and s.driver is not None:
            s.driver=trial_drive(s,self.reference)
        s.version='preview61-ref6' if self.h5 else 'preview61'
        return s

    def status(self,s,info):
        text=super().status(s,info).replace('H5 reference','V6 reference').replace('V6 experimental','V6.1 trial')
        if s.guard:
            note='TILT LOCK   |   Drive keys blocked   |   R off, wait until still, then R to stand'
        elif s.phase=='OFF':
            note='OFF   |   Wait until still, then R to stand'
        elif s.drop_index>=0:
            note='Descent recovery   |   7 unavailable until recovery completes'
        elif s.phase=='DRIVE' and s.footing.current:
            note='Body contact   |   Check clearance and wheel support'
        else:
            return text
        return note+'\n'+text

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--course',type=str.upper,default='Y',choices=list('KPLYUIO012345689FJT'))
    parser.add_argument('--v6',action='store_true')
    parser.add_argument('--fpv',action='store_true')
    parser.add_argument('--smoke',action='store_true')
    args=parser.parse_args()
    preview=Preview61(args.v6)
    print('Drive model:',preview.model.relative_to(ROOT),flush=True)
    explore.main(args.smoke,args.course,fpv=args.fpv,preview=preview)
