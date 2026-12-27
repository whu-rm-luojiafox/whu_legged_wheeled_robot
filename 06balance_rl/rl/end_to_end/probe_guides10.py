"""Read-only dimensional checks on the guide bracket STEP and base_link STL.

Print JSON by default. All distances are mm in the base_link frame.
One specific STEP export is supported. No simulation or control code is called.
"""
import argparse
from hashlib import sha256
from itertools import product
import json
from pathlib import Path
import re
import zipfile

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
BRACKET = ROOT.parents[1] / ('02RobotMaster/05robomaster_mechanical/串联腿机械开源/'
                            'whu_serial_balance_infantry/底盘总装/碳板step/底盘导轮支架.STEP')


def bracket_points(raw):
    """Extract measured arcs from the specific SolidWorks STEP export."""
    step = raw.decode('latin1')
    records = {int(i): val.strip() for i, val in
               re.findall(r'#(\d+)\s*=\s*(.*?);', step, re.S)}

    def refs(line):
        return [int(n) for n in re.findall(r'#(\d+)', line)]

    def nums(line):
        return np.array([float(n) for n in re.findall(r'-?\d+\.\d*(?:E[+-]\d+)?', line)])

    def circle(entity, radius):
        surface = records[entity]
        if not surface.startswith('CYLINDRICAL_SURFACE') or not np.isclose(nums(surface)[0], radius):
            raise ValueError(f'Unexpected surface at STEP entity #{entity}')
        point, axis, _ = refs(records[refs(surface)[0]])
        np.testing.assert_allclose(nums(records[axis]), [0, 0, -1], atol=1e-7)
        return nums(records[point])[:2]

    bores = np.array([circle(i, 3.05) for i in (210, 533)])
    ears = np.array([circle(i, 7.5) for i in (974, 1519)])
    np.testing.assert_allclose(bores, ears, atol=1e-7)
    anchors = np.array([circle(i, 1.6) for i in (1133, 82, 1331, 116)])
    return anchors, bores


def bottom_guides(raw, vertices):
    anchors, bores = bracket_points(raw)
    # Middle row of through holes. The STL retains the +X edge of each circle.
    sample = vertices[(abs(vertices[:, 1] - 98) < .001) &
                      (abs(vertices[:, 2] + 90.35) < .01) & (abs(vertices[:, 0]) < 23)]
    offsets = sample[:, [0, 2]] - anchors - [1.6, 0]
    offset = offsets.mean(axis=0)
    np.testing.assert_allclose(offsets, np.tile(offset, (4, 1)), atol=.001)
    centers = bores + offset
    matches = []
    for y in (-98, -93, 93, 98):
        face = vertices[abs(vertices[:, 1] - y) < .001][:, [0, 2]]
        for center in centers:
            residual = abs(np.linalg.norm(face - center, axis=1) - 7.5)
            hits = residual[residual < .002]
            if len(hits) < 2:
                raise ValueError(f'Bracket ear mismatch at {center}, Y={y}')
            matches.append(len(hits))
    return dict(step_to_xz_translation=offset.round(5).tolist(),
                bracket_faces_y=[[-98, -93], [93, 98]],
                bore_centers_xz=centers.round(5).tolist(), bore_axis='Y',
                bore_diameter=6.1, bracket_ear_radius=7.5,
                matching_outer_arc_vertices=sum(matches), tolerance=.002,
                unknown=['axial side and offset of rollers', 'roller width', 'bearing type and free rotation'])


def corner_plane(tri, x, y, z):
    """Probe the nominal hole pattern and the clear central slot of a plate."""
    t = tri[(abs(tri[:, :, 2] - z) < .001).all(1), :, :2] - [x, y]
    t = t[((t.min(1) < 14) & (t.max(1) > -14)).all(1)]
    edge = np.roll(t, -1, axis=1) - t

    def covered(points):
        p = np.array(points)[:, None, None, :] - t
        cross = edge[:, :, 0] * p[..., 1] - edge[:, :, 1] * p[..., 0]
        return ((cross.min(-1) >= -1e-7) | (cross.max(-1) <= 1e-7)).any(-1)

    holes = list(product([-10, 10], [-7.5, 7.5]))
    rim = [(a + np.sign(a) * 3, b) for a, b in holes]
    if covered(holes).any() or not covered(rim).all():
        raise ValueError(f'Hole pattern mismatch at ({x}, {y}, {z})')
    distances = np.arange(0., 9., .025)
    spans = []
    for axis in np.eye(2):
        limits = [distances[np.flatnonzero(covered(sign * distances[:, None] * axis))[0]]
                  for sign in (-1, 1)]
        spans.append(round(float(sum(limits)), 3))
    return spans


def probe(bracket):
    step = bracket.read_bytes()
    with zipfile.ZipFile(ROOT / 'simulation/light_visuals.zip') as archive:
        stl = archive.read('base_link.stl')
    tri = np.frombuffer(stl, dtype='<3f4,(3,3)<f4,<u2', offset=84)['f1'].astype(float) * 1000
    v = np.unique(tri.reshape(-1, 3), axis=0)
    corners = []
    for x, y in product((-249.025, 255.975), (-81.5, 81.5)):
        plate = v[(abs(v[:, 0] - x) < 18) & (abs(v[:, 1] - y) < 15) & (v[:, 2] < -60)]
        planes = np.unique(plate[:, 2].round(3))
        np.testing.assert_allclose(planes, [-67.375, -64.375], atol=.001)
        spans = [corner_plane(tri, x, y, z) for z in planes]
        corners.append(dict(candidate_pattern_center_xy=[x, y], plate_faces_z=planes.tolist(),
                            slot_spans_xy_by_face=spans))
    setup = json.loads((ROOT / 'rl/rollers10.json').read_text(encoding='utf-8'))
    corner_gap = -67.375 - setup['corner']['z'] - setup['diameter_mm'] / 2
    side_gap = setup['under']['abs_y'] - 98 - setup['width_mm'] / 2
    return dict(units='mm, base_link', step_path=str(bracket), step_sha256=sha256(step).hexdigest(),
                stl_sha256=sha256(stl).hexdigest(), bracket=bottom_guides(step, v),
                corners=corners, tested_corner_pitch_xy=[20, 15], slot_sample_step=.025,
                min_z_at_abs_x_over_175=round(float(v[abs(v[:, 0]) > 175, 2].min()), 4),
                corner_unknowns=['actual use of holes', 'axle position and direction',
                                 'roller width and free rotation'],
                user_estimate=dict(diameter=27, bottom_count=4, corner_count=4,
                                   orientation='横轴竖放'),
                simulation_config_snapshot=setup,
                nominal_gaps_mm=dict(corner_top_to_plate=corner_gap, under_side_to_bracket=side_gap),
                evidence_notes=[
                    '车底导轮支架的轴孔直径为 6.1 mm，耳板外圆半径为 7.5 mm。轮径约 27 mm 来自用户描述。',
                    '四角底板的上、下表面均检测到四孔和中心开槽。模型采用孔组中心估计安装位置，孔的用途和实车轴心尚待核对。',
                    '用户确认横轴竖放。四角具体朝向按 Y 轴估计，车底安装在支架外侧是仿真假设。',
                    '网格经简化，数值精度仅用于复核配准。轮宽、质量、轴承阻尼和能否自由转动尚无实测数据。'
                ])


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--bracket', type=Path, default=BRACKET)
    cli.add_argument('--out', type=Path)
    args = cli.parse_args()
    report = json.dumps(probe(args.bracket), indent=2, ensure_ascii=False) + '\n'
    if args.out is not None:
        with args.out.open('x', encoding='utf-8') as f:
            f.write(report)
    else:
        print(report, end='')
