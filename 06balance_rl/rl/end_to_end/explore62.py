"""Manual V6.2 simulation with V6.1 as the same-seed reference."""
import argparse
from hashlib import sha256

import explore
from drive import ROOT
from drive6_runtime import routing
from explore6 import Preview, candidate
from explore61 import Preview61
from motion_trace import MotionTrace


class Trace62(MotionTrace):
    def frame(self,s):
        super().frame(s)
        d=s.driver
        row=self.rows[-1]
        active=bool(getattr(d,'land_active',False))
        row['landing62']=dict(active=active, count=getattr(d,'land_count',0),
            late=bool(getattr(d,'late',False)), descent=bool(getattr(d,'extend_active',False)),
            correction=d.land_delta.tolist() if active else None)


class Preview62(Preview61):
    title = 'V6.2 experimental | simulation only'
    steps = {**Preview.steps, ',': -.04, '.': -.15, '/': -.30}

    def __init__(self, reference=False, manifest=ROOT/'rl/drive62.json'):
        # Reuse the V6.1 controller and warnings with a different model pair.
        # The inherited h5 flag means "reference" in both comparison viewers.
        Preview.__init__(self, reference, manifest)
        self.reference = candidate(ROOT/'rl/drive61.json')
        if routing(self.reference) != 'impact-aware-v2':
            raise ValueError('Expected the V6.1 reference with matching routing')
        if self.trial and routing(self.trial)!='landing62':
            raise ValueError('Expected the V6.2 landing route')
        self.smoke_keys = ',./' + self.smoke_keys
        self.help = ('K P L  Up 2 / 3 / 4 cm    Y U  Stairs 4 x 2.5 / 5 x 3 cm\n'
                     'Down (hold W)    [,] 4 cm    I 10 cm    [.] 15 cm    O 20 cm    [/] 30 cm')
        if self.trial:
            self.help = 'M  V6.2 / V6.1 same seed    ' + self.help

    def trace(self):
        tag = 'v61_' if self.h5 else 'v62_'
        folder = ROOT/'results/preview62'/(tag + sha256(self.model.read_bytes()).hexdigest()[:12])
        folder.mkdir(exist_ok=True, parents=True)
        return Trace62(folder)

    def controller(self, course, seed, *, use_drive=True):
        # Preview61 selects trial_drive once, for either the trial or the reference.
        s = super().controller(course, seed, use_drive=use_drive)
        s.version = 'preview62-ref61' if self.h5 else 'preview62'
        return s

    def status(self, s, info):
        text = super().status(s, info)
        text = text.replace('V6 reference', 'V6.1 reference').replace('V6.1 trial', 'V6.2 trial')
        if self.h5 or s.driver is None:
            return text
        active = getattr(s.driver, 'land_active', False)
        count = getattr(s.driver, 'land_count', 0)
        state = 'ACTIVE' if active else 'idle'
        if getattr(s.driver,'late',False):state = 'late landing'
        if getattr(s.driver,'extend_active',False):state = 'drop extension'
        return text + f'\nLanding assist   {state}    |    Takeovers {count}'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--course', type=str.upper, default='F',
                        choices=[*Preview62.steps, *'012345689FJT'])
    parser.add_argument('--v61', action='store_true', help='Start on the V6.1 reference')
    parser.add_argument('--fpv', action='store_true')
    parser.add_argument('--smoke', action='store_true')
    args = parser.parse_args()
    if not args.v61 and not (ROOT/'rl/drive62.json').is_file():
        parser.error('V6.2 needs rl/drive62.json. Use --v61 for the reference.')
    preview = Preview62(args.v61)
    print('Drive model:', preview.model.relative_to(ROOT), flush=True)
    explore.main(args.smoke, args.course, fpv=args.fpv, preview=preview)
