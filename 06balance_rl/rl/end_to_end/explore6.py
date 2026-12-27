"""Manual V5 skills with a replaceable, simulation-only V6 drive actor."""
import argparse
import hashlib
import json
from pathlib import Path
from unittest.mock import patch
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

import arena
import explore
from drive import Drive, ROOT, SCHEMA, selected
from drive6_runtime import trial_drive
from manual_v5 import Arena5, ManualV5
from motion_trace import MotionTrace


def candidate(manifest):
    spec = json.loads(manifest.read_text(encoding='utf-8-sig'))
    if spec.get('schema') != SCHEMA or spec.get('frames') != 5:
        raise ValueError('Expected a drive06-v2 five-frame manifest')
    relative = Path(spec['path'])
    model = (ROOT / relative).resolve()
    if relative.anchor or not model.is_relative_to(ROOT) or model.suffix.lower() != '.onnx':
        raise ValueError('V6 checkpoint must be a project-relative ONNX path')
    if hashlib.sha256(model.read_bytes()).hexdigest() != spec['sha256']:
        raise ValueError('V6 checkpoint checksum mismatch')
    net = Drive(model).net
    io = [(t.name, t.shape, t.type) for t in net.get_inputs() + net.get_outputs()]
    if io != [('observation', [1, 128], 'tensor(float)'),
              ('motor_targets', [1, 6], 'tensor(float)')]:
        raise ValueError(f'Unexpected V6 observation/action interface: {io}')
    return model


STAIRS = {'Y': 4, 'U': 5}


def stair_arena(count, height, edge, *args, **kwargs):
    # Same boxes as check_drive6.setup('stairs03'). The native step is tread 1.
    original = arena.spring_model

    def terrain(source):
        xml = original(source)
        world = xml.find('worldbody')
        attrs = world.find("geom[@name='step']").attrib
        for i in range(1, count):
            lo = edge + .35*i
            hi = edge + (.35*(i+1) if i+1 < count else 4.)
            top = (i+1)*height
            ET.SubElement(world, 'geom', dict(attrs, name=f'riser{i}',
                size=f'{(hi-lo)/2} 1 {height/2*i}', pos=f'{(lo+hi)/2} 0 {(top+height)/2}'))
        return xml

    with patch.object(arena, 'spring_model', terrain):
        return Arena5(height, edge, *args, **kwargs)


class Preview:
    title = 'V6 experimental | simulation only'
    steps = {'K': .02, 'P': .03, 'L': .04, 'Y': .025, 'U': .03, 'I': -.10, 'O': -.20}

    def __init__(self, h5=False, manifest=ROOT/'rl/drive6.json'):
        self.h5 = h5
        self.reference = selected()
        self.trial = None if h5 and not manifest.is_file() else candidate(manifest)
        self.switch_key = 'M' if self.trial else None
        self.smoke_keys = 'IOKPLUYNMM' if self.trial else 'IOKPLUYN'
        self.help = 'K P L  Up 2 / 3 / 4 cm    Y U  Stairs 4 x 2.5 / 5 x 3 cm    I O  Down 10 / 20 cm'
        if self.trial:
            self.help += '    M  V6 / H5 same seed'

    def switch(self):
        self.h5 = not self.h5

    @property
    def model(self):
        return self.reference if self.h5 else self.trial

    def trace(self):
        # A comparison must never replace the existing V5 incident records.
        digest = hashlib.sha256(self.model.read_bytes()).hexdigest()
        folder = ROOT/'results'/'preview6'/(('h5_' if self.h5 else 'v6_') + digest[:12])
        folder.mkdir(exist_ok=True, parents=True)
        return MotionTrace(folder)

    def controller(self, course, seed, *, use_drive=True):
        cls = ManualV5
        edge = None
        if course in self.steps:
            # Start on top of the four-metre native box for a drop.
            # The entry only defines the world and keyframe before the first reset.
            height = self.steps[course]
            edge = 2.25 - (4. if height < 0. else 0.)

            class StepScene(ManualV5):
                @staticmethod
                def arena_type(_height, *args, **kwargs):
                    if course in STAIRS:
                        return stair_arena(STAIRS[course], height, *args, **kwargs)
                    p = Arena5(abs(height), *args, **kwargs)
                    if height < 0.:
                        p.m.key_qpos[0, 2] += abs(height)
                    return p

            cls = StepScene
        s = cls(course, seed, edge=edge, use_drive=use_drive)
        if course in STAIRS:
            s.footing.surfaces.update(s.p.m.geom(f'riser{i}').id for i in range(1, STAIRS[course]))
        if s.driver is not None and not self.h5:
            s.driver = trial_drive(s, self.model)
        s.version = 'preview6-h5' if self.h5 else 'preview6-v6'
        s.preview_seed = seed
        return s

    @staticmethod
    def add_geometry(s, scene):
        # The shared CAD scene draws the native tread only. Render the rest
        # directly from the colliders, in both orbit and first-person views.
        if s.course in STAIRS:
            m, d = s.p.m, s.p.d
            for i in range(1, STAIRS[s.course]):
                j = m.geom(f'riser{i}').id
                color = [.22, .46, .49, 1.] if i % 2 else [.26, .54, .56, 1.]
                mj.mjv_initGeom(scene.geoms[scene.ngeom], mj.mjtGeom.mjGEOM_BOX,
                                m.geom_size[j], d.geom_xpos[j], d.geom_xmat[j],
                                np.array(color, np.float32))
                scene.ngeom += 1

    def status(self, s, info):
        name = 'H5 reference' if self.h5 else 'V6 experimental'
        terrain = {'1': 'Flat', 'F': 'RMUC', 'J': 'Red road', 'T': 'Two steps'}.get(s.course, s.course)
        if s.course in STAIRS:
            terrain = '5 x 3 cm up' if s.course == 'U' else '4 x 2.5 cm up'
        elif s.p.height:
            direction = 'down' if self.steps.get(s.course, 0.) < 0. else 'up'
            terrain = f'{s.p.height*100:.0f} cm {direction}'
        title = f'{name}   |   {terrain}   |   seed {s.preview_seed}'
        text = info.removeprefix('V5   ').replace('DRIVE 06   H5', 'DRIVE 06   5 frames')
        return title + '\n' + text


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--course', type=str.upper, default='Y', choices=list('KPLYUIO012345689FJT'))
    parser.add_argument('--h5', action='store_true', help='Start on the original H5 drive actor')
    parser.add_argument('--fpv', action='store_true')
    parser.add_argument('--smoke', action='store_true')
    args = parser.parse_args()
    preview = Preview(args.h5)
    print('Drive model:', preview.model.relative_to(ROOT), flush=True)
    explore.main(args.smoke, args.course, fpv=args.fpv, preview=preview)
