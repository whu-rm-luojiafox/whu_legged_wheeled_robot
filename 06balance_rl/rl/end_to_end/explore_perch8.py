"""Independent, manual high-stance trial. No terrain queries or jump request."""
import argparse
from hashlib import sha256
import explore
from drive import ROOT
from explore7 import Preview7,Trace7
from check_perch8 import Perch
from fit_perch8 import CUTS

SHA='8f981d750c21871b64b523fdf4063ec72a747ccb44b58f19c656538a0492a86b'

class ManualPerch(Perch):
    def __init__(self,s,reference):
        self.armed=False
        self.reference=reference
        self.key7=s.key
        super().__init__(s,'' if reference else 'perch8a')
        s.key=self.key

    def key(self,key,down=True):
        s=self.s
        if key=='F':
            if down:
                if self.armed:
                    self.armed=False
                    if not self.k:s.op.length=self.previous_length
                    return
                if (s.op.enabled and not s.guard and s.phase=='DRIVE' and not s.button.down
                        and not s.cooldown and s.drop_index<0 and not s.op.spin
                        and not s.op.held.intersection(('X','C','A','D','S','Q','E'))):
                    self.previous_length=s.op.length
                    self.armed_at=float(s.p.d.time)
                    s.op.length=.32
                    self.start=None
                    self.abort=False
                    self.armed=True
                    self.k=0
                else:
                    s.message('Climb unavailable  |  check power and balance')
            return
        if (down and key in ('7','R',' ','S','A','D','Q','E','X','C','Z')) or (key=='W' and not down):
            self.armed=False
        self.key7(key,down)

    def raised(self):
        """Display guidance only. Never delay an operator command."""
        return self.armed and self.s.op.height>=.315 and self.s.p.d.time-self.armed_at>=2.4

    def command(self):
        if not self.armed:return self.original()
        s=self.s
        if s.guard or not s.op.enabled or s.phase!='DRIVE' or s.button.down:
            self.armed=False
            return self.original()
        result=super().command()
        if self.abort or (self.start is not None and self.k>=len(self.seq)):self.armed=False
        return result


class PreviewPerch(Preview7):
    compact8='perch'
    steps={**Preview7.steps,'=':.05}
    title='Perch 8 | MUJOCO SIMULATION ONLY | Body contact experiment'
    def __init__(self):
        super().__init__()
        if sha256((ROOT/'runs/perch8a/iter_21.json').read_bytes()).hexdigest()!=SHA:
            raise ValueError('Unexpected perch parameters')
        self.compare=False
        self.smoke_keys='9@@9@ MM'
        self.help='F Climb    W Forward    7 Jump    Tab Menu'

    def switch(self):
        self.compare=not self.compare

    def controller(self,course,seed,*,use_drive=True):
        s=super().controller(course,seed,use_drive=use_drive)
        if s.driver is not None:s.perch=ManualPerch(s,self.compare)
        return s

    def trace(self):
        folder=ROOT/'results'/'perch8_preview'/('v7' if self.compare else 'perch8a')
        folder.mkdir(exist_ok=True,parents=True)
        return Trace7(folder)

    def status(self,s,info):
        txt=super().status(s,info)
        a=getattr(s,'perch',None)
        if a is None:return txt
        tag='V7 reference' if self.compare else 'Perch 8'
        state='F to raise for climb'
        if a.armed:
            state='Armed | W forward' if a.raised() else 'Raising to 32 cm'
            if a.k:state=f'Climb {a.k}/{CUTS[-1]}'
        elif a.k==CUTS[-1]:state='Drive resumed | Check balance'
        if s.guard:state='Tilt lock | R to disable'
        return f'SIM ONLY  {tag}   {state}\n'+txt

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--smoke',action='store_true')
    cli.add_argument('--fpv',action='store_true')
    args=cli.parse_args()
    explore.main(args.smoke,'9',fpv=args.fpv,preview=PreviewPerch())
