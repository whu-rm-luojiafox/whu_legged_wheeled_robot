"""V7.1 interactive simulator, manual 7, compare V7 with M, no hardware endpoints."""
import argparse
from drive import ROOT
from explore7 import Preview7,Trace7
from climb71 import attach,coefficients
import explore


class Trace71(Trace7):
    """Include the reflex state even in the final frame of an automatic flush."""
    in_frame=False
    deferred=False

    def flush(self):
        if self.in_frame:
            self.deferred=True
        else:
            self.deferred=False
            super().flush()

    def frame(self,s):
        self.in_frame=True
        try:
            super().frame(s)
            d=s.driver
            self.rows[-1]['climb71']=dict(action=getattr(d,'assist',''),
                capped=getattr(d,'capped',False),ax_min=getattr(d,'axmin',0.),
                operator_cm=round(float(s.op.length)*100,3),
                block_ticks=getattr(d,'block',0),hold=getattr(d,'brake',False))
        finally:
            self.in_frame=False
        if self.deferred:self.flush()


class Preview71(Preview7):
    title='V7.1 | impact response | simulation only'
    steps={**Preview7.steps,'=':.05}

    def __init__(self,reference=False):
        super().__init__(False)
        self.compare7=reference
        coefficients('B')
        self.help=self.help.replace('V7 / V6.2','V7.1 / V7')
        self.help+='    =  Up 5 cm'
        self.smoke_keys='='+self.smoke_keys

    def switch(self):
        self.compare7=not self.compare7

    def controller(self,course,seed,*,use_drive=True):
        s=super().controller(course,seed,use_drive=use_drive)
        if not self.compare7:
            attach(s,self.model,'release')
            s.version='preview71'
        return s

    def trace(self):
        folder=ROOT/'results/preview71'/('v7' if self.compare7 else 'v71')
        folder.mkdir(exist_ok=True,parents=True)
        return Trace71(folder)

    def status(self,s,info):
        text=super().status(s,info)
        if self.compare7:return text.replace('V7   |','V7 reference   |',1)
        text=text.replace('V7   |','V7.1   |',1)
        if s.phase!='DRIVE' or not s.driver or s.guard:return text
        d=s.driver
        state={'unload':'Hard impact - release W or reverse with S',
               'tuck':'Wheel impact - leg compression',
               'blocked':'Blocked - clearance recovery',
               'impact':'Impact detected'}.get(d.assist,'')
        if d.capped:state+='  |  odometry limited'
        return text+('\n'+state if state else '')


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--course',type=str.upper,default='F',choices=[*Preview71.steps,*'012345689FJT'])
    cli.add_argument('--v7',action='store_true')
    cli.add_argument('--fpv',action='store_true')
    cli.add_argument('--smoke',action='store_true')
    a=cli.parse_args()
    explore.main(a.smoke,a.course,fpv=a.fpv,preview=Preview71(a.v7))
