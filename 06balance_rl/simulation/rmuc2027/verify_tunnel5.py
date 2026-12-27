"""CPU-only RMUC 2027 low passage regression, using the local CAD archive.

Run python -B simulation/rmuc2027/verify_tunnel5.py from the project root.
"""
from pathlib import Path
import sys
from types import SimpleNamespace
import xml.etree.ElementTree as ET
import zipfile

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rmuc2027 import build_field as build, field, tunnel5
from embreex.rtcore_scene import EmbreeScene
from embreex.mesh_construction import TriangleMesh


def collision(detailed=True, centre=True, lanes=True):
    xml = ET.fromstring('<mujoco><option gravity="0 0 0" timestep=".00125"/>'
                        '<worldbody><geom name="floor" size="1"/>'
                        '<geom name="step" size="1"/></worldbody></mujoco>')
    body = ET.SubElement(xml.find('worldbody'), 'body', name='probe')
    ET.SubElement(body, 'freejoint')
    for name, size in [('low', '.295 .07 .105'), ('tall', '.295 .07 .147'),
                       ('wide', '.410 .07 .105')]:
        ET.SubElement(body, 'geom', name=name, type='box', size=size, mass='1',
                      contype='1', conaffinity='2')
    field.configure(xml, detailed=detailed, centre=centre, lanes=lanes)
    tunnel5.configure(xml)
    m = mj.MjModel.from_xml_string(ET.tostring(xml, encoding='unicode'))
    p = SimpleNamespace(m=m, motors=object() if detailed else None)
    field.install(p, centre=centre, lanes=lanes)
    before = m.hfield_data.copy()
    previous = p.surfaces.copy()
    tunnel5.install(p)
    assert previous < p.surfaces and len(p.surfaces - previous) == 10
    changed = (before != m.hfield_data).reshape(field.terrain().shape)
    for sign in (1, -1):
        changed[np.ix_(800+sign*np.arange(466, 750), 1400+sign*np.arange(425, 519))] = False
    assert not changed.any(), 'Heights outside the two passage strips changed'
    m.geom_group[list(p.surfaces)] = 1
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    return p, d


def cad():
    scene = EmbreeScene()
    with zipfile.ZipFile(build.D / build.SOURCE.rsplit('/', 1)[1]) as library:
        data = library.read('rmuc2027/full-map-collision.glb')
    for _, _, v, f, _ in build.parse(data):
        TriangleMesh(scene, (v-build.OFFSET).astype('f'), f.astype('i'))
    return scene


def check_geometry(p, d, scene):
    # Restrict MuJoCo queries to the same geoms used for terrain contact.
    mask = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)
    ids = np.zeros(1, dtype=np.int32)

    def check(label, xs, ys, z, direction, tol=.0012):
        x, y = np.meshgrid(xs, ys)
        pos = np.c_[x.ravel(), y.ravel(), np.full(x.size, z)]
        pos = np.r_[pos, pos*[-1, -1, 1]]
        rays = np.broadcast_to(np.asarray(direction, dtype=float), pos.shape).copy()
        rays[len(rays)//2:, :2] *= -1
        ref = scene.run(pos.astype('f'), rays.astype('f'), query='DISTANCE')
        actual = np.array([mj.mj_ray(p.m, d, o, v, mask, True, -1, ids)
                           for o, v in zip(pos, rays)])
        err = abs(actual - ref)
        k = err.argmax()
        print(f'{label:<18} {len(pos):6} rays   max error {1000*err[k]:.5f} mm')
        assert err[k] < tol, (label, pos[k], ref[k], actual[k])

    # Sample cell interiors and the ±0.1 mm neighbourhood of the crest.
    across = np.linspace(4.287, 5.086, 40)
    down = (0, 0, -1)
    check('ramp / crest', across, np.r_[np.arange(4.6025, 5.842, .005),
          [4.659, 4.661, 5.4099, 5.4101, 5.4168, 5.4171]], .14, down)
    check('exit', across, np.r_[np.arange(5.843, 7.493, .01),
          [7.4991, 7.4994]], .14, down)
    check('entrance seams', [4.23, 4.239, 4.241, 4.2451, 4.2521, 5.176, 5.185],
          np.arange(4.613, 5.05, .005), .14, down)
    check('road seams', np.r_[np.arange(4.221, 4.26, .001), np.arange(5.18, 5.23, .001)],
          np.arange(5.422, 7.49, .03), .14, down)
    check('ceiling', across, np.arange(5.068, 5.416, .005), .14, (0, 0, 1), .0001)
    check('roof / chamfers', np.linspace(4.241, 5.185, 56),
          np.arange(5.07, 5.418, .005), 1., down, .0001)
    for direction in (-1, 1):
        check(f'wall {direction:+}', [4.68], np.arange(5.068, 5.411, .005),
              .14, (direction, 0, 0), .0001)
        y = 5.00 if direction == 1 else 5.55
        check(f'roof edge {direction:+}', across, [y], .38, (0, direction, 0), .0001)
        check(f'jambs {direction:+}', [4.25, 4.277, 5.088, 5.179], [y],
              .145, (0, direction, 0), .0001)


def check_probes(p, d):
    # Free horizontal sweeps at 2.2 m/s. Zero gravity isolates the opening
    # from wheel control, dynamic roll and approach-line errors.
    m = p.m
    for name, z in [('low', .19), ('tall', .23), ('wide', .19)]:
        for part in ('low', 'tall', 'wide'):
            m.geom(part).contype[0] = int(part == name)
            m.geom(part).conaffinity[0] = 2*int(part == name)
        for color, sign in tunnel5.SIDES:
            for direction in (1, -1):
                mj.mj_resetData(m, d)
                start, end = (4.80, 5.68) if direction == 1 else (5.68, 4.80)
                d.qpos[:3] = [sign*4.6864475, sign*start, z]
                d.qvel[1] = sign*direction*2.2
                for _ in range(320):
                    mj.mj_step(m, d)
                    if d.ncon:
                        break
                hits = {m.geom(int(g)).name for c in d.contact for g in c.geom
                        if g in p.surfaces}
                prefix = f'uc_tunnel_{color}_'
                if name == 'low':
                    assert not d.ncon and abs(d.qpos[1]-sign*end) < 1e-8, hits
                elif name == 'tall':
                    assert hits == {prefix+'roof'}, hits
                else:
                    assert hits == {prefix+'inner', prefix+'outer'}, hits
    print('PASS 12 sweeps: both directions at both portals, low / tall / wide')


def report_envelope():
    import chassis
    import body_proxy
    xml = chassis.model_xml()
    payload = xml.find(".//body[@name='link_015']")
    assert payload.find('joint') is None and payload.get('quat') == '1 0 0 0'
    vertices = np.fromstring(body_proxy.PAYLOAD_VERTICES, sep=' ').reshape(-1, 3)
    vertices += np.fromstring(payload.get('pos'), sep=' ')
    bottom = body_proxy.SECTIONS['belly_pad'][4]
    print(f'Fixed upright payload to belly span {1000*vertices[:,2].max()-bottom:.3f} mm')
    x0, x1, y0, y1, z0, _ = body_proxy.SECTIONS['belly_mid']
    x, y, z = 1000*vertices.T
    line = (x > x0) & (x < x1) & (y > y0) & (y < y1)
    print(f'Vertical span on one XY line {z[line].max()-z0:.3f} mm')
    # Two static snapshots verify the payload's actual collision mask and
    # the leading edge of the lintel. No controller or time step is run.
    field.configure(xml, lanes=True)
    tunnel5.configure(xml)
    m = mj.MjModel.from_xml_string(ET.tostring(xml, encoding='unicode'))
    p = SimpleNamespace(m=m, motors=object())
    field.install(p, lanes=True)
    tunnel5.install(p)
    d = mj.MjData(m)
    for color, sign in tunnel5.SIDES:
        pair = {m.geom(body_proxy.PAYLOAD_NAME).id, m.geom(f'uc_tunnel_{color}_roof').id}
        for y, expected in ((4.85, False), (4.86, True)):
            mj.mj_resetDataKeyframe(m, d, 0)
            d.qpos[:3] = [sign*4.6864475, sign*y, .152]
            d.qpos[3:7] = [2**-.5, 0, 0, sign*2**-.5]
            mj.mj_forward(m, d)
            assert any(set(c.geom) == pair for c in d.contact) == expected, (color, y)
    print('PASS static payload / lintel contact on both approaches')


if __name__ == '__main__':
    original = field.terrain().copy()
    p, d = collision()
    check_geometry(p, d, cad())
    check_probes(p, d)
    check_probes(*collision(centre=False, lanes=False))
    check_probes(*collision(detailed=False))
    np.testing.assert_array_equal(original, field.terrain())
    report_envelope()
