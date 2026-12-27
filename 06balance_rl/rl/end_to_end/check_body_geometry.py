"""Audit the two collision models against the CAD rendered in Live.

Run with the project's MJLab interpreter, optionally adding --warp for a GPU
contact smoke test. All lengths in the JSON are mm unless marked otherwise.
The analytical orientation sweeps are static comparisons, not jump rollouts.
"""
import argparse
import itertools
import json
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from live_control import Live
from drive import ROOT
import body_proxy
import chassis
from light_view import visual_model


def verts(m, i):
    """Local vertices in the parent body frame, accounting for mesh centring."""
    kind = m.geom_type[i]
    if kind == mj.mjtGeom.mjGEOM_MESH:
        idx = m.geom_dataid[i]
        start = m.mesh_vertadr[idx]
        points = m.mesh_vert[start:start + m.mesh_vertnum[idx]]
    elif kind == mj.mjtGeom.mjGEOM_BOX:
        points = np.array(list(itertools.product([-1., 1.], repeat=3))) * m.geom_size[i]
    elif kind == mj.mjtGeom.mjGEOM_CYLINDER:
        # Only needed for the axis-aligned local AABB of these wheels.
        r, h = m.geom_size[i, :2]
        points = np.array([(x*r, y*r, z*h) for x,y in ((1,0),(-1,0),(0,1),(0,-1))
                           for z in (-1,1)])
    else:
        raise ValueError(f'Unexpected geom {i} type {kind}')
    rot = np.empty(9)
    mj.mju_quat2Mat(rot, m.geom_quat[i])
    return points @ rot.reshape(3, 3).T + m.geom_pos[i]


def triangles(m, i, points):
    mesh = m.geom_dataid[i]
    start = m.mesh_faceadr[mesh]
    return points[m.mesh_face[start:start + m.mesh_facenum[mesh]]]


def bounds(points):
    return np.array([points.min(0), points.max(0)])


def visual_id(m, name):
    return np.flatnonzero((m.geom_bodyid == m.body(name).id) & (m.geom_group == 2)).item()


def physical_points(m, name):
    return np.vstack([verts(m, i) for i in np.flatnonzero(m.geom_bodyid == m.body(name).id)]) * 1000


def clipped_bounds(tri, axis, lo, hi):
    # Extreme coordinates of each clipped triangle lie at original vertices
    # or at intersections of an edge with either boundary of the slab.
    v = tri.reshape(-1, 3)
    end = np.roll(tri, -1, axis=1).reshape(-1, 3)
    points = [v[(v[:,axis] >= lo) & (v[:,axis] <= hi)]]
    for plane in (lo, hi):
        mask = (v[:,axis] - plane) * (end[:,axis] - plane) < 0
        a = v[mask]
        ab = end[mask] - a
        points.append(a + ab * ((plane - a[:,axis])/ab[:,axis])[:,None])
    pts = np.concatenate(points)
    return bounds(pts)


def coverage(model, triangles):
    # Prove containment of the *surface*, not just of vertices. Every point
    # outside the main box is in one or more of these one-axis slabs.
    boxes = {k: bounds(verts(model, model.geom(k).id) * 1000)
             for k in body_proxy.SECTIONS}
    center = boxes[body_proxy.BASE_NAME]
    all_points = bounds(triangles.reshape(-1, 3))
    if all_points[0,0] < center[0,0]:
        raise AssertionError('Rear overhang is unprotected')
    proof = {}
    for axis, side, names in (
        (0, 1, ('front_probe',)),
        (1, 0, ('guard_right_mount', 'guard_right')),
        (1, 1, ('guard_left',)),
        (2, 0, ('belly_upper', 'belly_mid', 'belly_pad')),
        (2, 1, ('deck_upper', 'deck_mount')),
    ):
        edge = center[side,axis]
        for name in names:
            box = boxes[name]
            if abs(edge - box[1-side,axis]) > 1e-7:
                raise AssertionError(f'Gap at {name}')
            edge = box[side,axis]
            pts = clipped_bounds(triangles, axis, *box[:,axis])
            err = max((box[0]-pts[0]).max(), (pts[1]-box[1]).max())
            if err > 1e-7:
                raise AssertionError(f'{name} exceeds proxy by {err} mm\n{box}\n{pts}')
            proof[name] = {'clipped_visual_mm': pts.round(5).tolist(),
                           'box_mm': box.round(5).tolist()}
        if (2*side-1)*(edge - all_points[side,axis]) < 0:
            raise AssertionError(f'Incomplete slab on axis {axis}')
    return proof


def payload_coverage(m, visual):
    # A convex hull contains a triangle iff it contains all three vertices.
    g = m.geom(body_proxy.PAYLOAD_NAME).id
    hull = verts(m, g) * 1000
    faces = triangles(m, g, hull)
    a,b,c = faces.transpose(1, 0, 2)
    n = np.cross(b-a, c-a)
    n /= np.linalg.norm(n, axis=1)[:,None]
    n[(n * (hull.mean(0) - a)).sum(1) > 0] *= -1
    err = (visual @ n.T - (n*a).sum(1)).max()
    if not np.isfinite(err) or err > .0001:
        raise AssertionError(f'Unsupported payload surface by {err} mm')
    return dict(hull_vertices=len(hull), faces=len(faces), worst_outside_mm=float(err))


def normal(pitch, roll=0):
    p, r = np.deg2rad([pitch, roll])
    return np.array([-np.sin(p), np.sin(r)*np.cos(p), np.cos(r)*np.cos(p)])


def support(points, n, height=0):
    return np.array([height + (cloud @ n).min() for cloud in points])


def orientation_sweep(points, angles):
    errors = []
    for pitch, roll in angles:
        v, old, new = support(points, normal(pitch, roll))
        errors.append([pitch, roll, v-old, v-new])
    rows = np.array(errors)
    def worst(i):
        row = rows[np.abs(rows[:,i]).argmax()]
        return dict(pitch_deg=int(row[0]), roll_deg=int(row[1]), error_mm=round(row[i], 5))
    return dict(samples=len(rows), original=worst(2), segmented=worst(3))


def drive_pose(length, points):
    s = Live('1', seed=31)
    s.op.length = length
    for _ in range(180):
        s.tick()
    p = s.p
    d, m = p.d, p.m
    base = d.xpos[p.base]
    rot = d.xmat[p.base].reshape(3, 3)
    force = {}
    for k, c in enumerate(d.contact):
        if p.floor_id not in c.geom:
            continue
        wrench = np.zeros(6)
        mj.mj_contactForce(m, d, k, wrench)
        b = m.body(m.geom_bodyid[next(i for i in c.geom if i != p.floor_id)]).name
        force[b] = force.get(b, 0.) + round(wrench[0], 4)
    poses = []
    for pitch in (-25, -20, -15, -10, 0, 10, 15, 20, 25):
        # Freeze joint angles, then set root height so the lower tyre is
        # tangent. Use exact cylinder support for an arbitrary wheel axis.
        n = normal(pitch)
        bottoms = []
        for g in p.wheel_geoms:
            r, h = m.geom_size[g,:2]
            axis = d.geom_xmat[g].reshape(3,3)[:,2]
            axial = abs(axis @ rot @ n)
            radius = h*axial + r*np.sqrt(max(0., 1.-axial**2))
            bottoms.append((d.geom_xpos[g]-base) @ rot @ n - radius)
        z = -min(bottoms)*1000
        poses.append([pitch, *support(points, n, z).round(3)])
    return dict(command_m=length, time_s=round(d.time, 3), phase=s.phase,
                actual_pitch_deg=round(float(np.rad2deg(np.arcsin(-rot[2,0]))), 4),
                actual_base_z_mm=round(base[2]*1000, 4), ground_normal_N=force,
                actual_clearance_mm=support(points, rot[2], base[2]*1000).round(4).tolist(),
                static_wheel_tangent_sweep=poses)


def check_field():
    from rmuc2027 import field as uc
    s = Live('F')
    p, m, d = s.p, s.p.m, s.p.d
    # An unpatched planar part of the real F heightfield, away from lane
    # slabs and the centre. Place the named geom alone at known depth.
    patch = uc.terrain()[375:466, 755:846]  # centred on (-6, -3.8) m
    slope = uc.CENTRE_ANGLE
    err = np.abs(patch - (np.arange(-45, 46)[:,None]*.01 - 3.8)*np.tan(slope))
    assert err.max() < .00001
    tests = []
    for name, angle in [(body_proxy.PAYLOAD_NAME, 180), (body_proxy.PAYLOAD_NAME, 225),
                        (body_proxy.PAYLOAD_NAME, 135), ('belly_pad', 0),
                        (body_proxy.BASE_NAME, 25), ('front_probe', 90)]:
        g = m.geom(name).id
        b = m.geom_bodyid[g]
        phi = np.deg2rad(angle)
        normal = np.array([-np.sin(phi), 0., np.cos(phi)])
        # base_link and link_015 are fixed, with the same axes.
        pos = np.zeros(3) if b == p.base else m.body_pos[b]
        support = ((verts(m, g) + pos) @ normal).min()
        mj.mju_mulQuat(d.qpos[3:7], np.array([np.cos(slope/2),np.sin(slope/2),0.,0.]),
                      np.array([np.cos(phi/2), 0.,np.sin(phi/2), 0.]))
        for clearance in (-.001, .001):
            counts = []
            depths = []
            for delta in np.arange(5)*.002:
                y = -3.8 + delta
                d.qpos[:3] = [-6.0 + delta, y, y*np.tan(slope) + (clearance-support)/np.cos(slope)]
                mj.mj_forward(m, d)
                hits = [c.dist for c in d.contact if g in c.geom and p.floor_id in c.geom]
                counts.append(len(hits))
                depths.extend(hits)
            assert all((n > 0) == (clearance < 0) for n in counts), (name, angle, counts)
            tests.append(dict(geom=name, pitch=angle, clearance_mm=clearance*1000,
                              hits=counts, min_dist_mm=round(min(depths)*1000, 5) if depths else None))
    return tests


def check_warp():
    from drive_env import DriveTask, torch
    torch.manual_seed(31)
    task = DriveTask(4, 3)
    w = task.w
    # Two pairs of root poses with positive and negative clearance,
    # one inverted and one upright. The latter tests the payload mesh itself on GPU.
    w.data.qpos[:] = w.nominal
    w.data.qvel[:] = 0.
    w.data.qpos[:2, 3:7] = torch.tensor([0., 0., 1., 0.], device='cuda')
    w.data.qpos[:2, 2] = torch.tensor([.32339, .33439], device='cuda')
    w.data.qpos[2:, 2] = torch.tensor([.10962, .3], device='cuda')
    w.sim.forward()
    body, _, duration = task.advance_frame(task.prev)
    torch.cuda.synchronize()
    payload = w.m.geom(body_proxy.PAYLOAD_NAME).id
    assert w.m.geom_type[payload] == mj.mjtGeom.mjGEOM_MESH
    assert torch.isfinite(w.data.qpos).all()
    assert body.tolist() == [True, False, True, False], body.tolist()
    return {'worlds': 4, 'payload_mesh_vertices': int(w.m.mesh_vertnum[w.m.geom_dataid[payload]]),
            'contact_fraction_20ms': duration.tolist(), 'body_contact': body.tolist()}


def report(warp):
    def compile_xml(x):
        return mj.MjModel.from_xml_string(ET.tostring(x, encoding='unicode'))
    xml = chassis.model_xml(segmented=False)
    old = compile_xml(xml)
    new = compile_xml(body_proxy.apply(xml))
    check = ET.tostring(xml)
    assert check == ET.tostring(body_proxy.apply(xml)) == ET.tostring(chassis.model_xml())
    for field in ('body_pos', 'body_quat', 'body_mass', 'body_inertia', 'body_ipos', 'body_iquat'):
        assert np.array_equal(getattr(old, field), getattr(new, field)), field
    assert (old.nbody, old.nq, old.nv) == (new.nbody, new.nq, new.nv)
    m = visual_model(Live('1').p)
    rows, clouds = {}, {}
    for i in range(1, old.nbody):
        name = old.body(i).name
        g = visual_id(m, name)
        pts = (verts(m, g)*1000, physical_points(old, name), physical_points(new, name))
        clouds[name] = pts
        rows[name] = dict(visual_vertices=len(pts[0]), bounds_mm=[bounds(a).round(5).tolist() for a in pts])
        if name in chassis.WHEELS:
            rows[name]['cad_max_radius_mm'] = round(float(np.hypot(*pts[0][:,:2].T).max()), 5)
            rows[name]['cylinder_radius_mm'] = new.geom_size[new.body(name).geomadr[0],0] * 1000
    base, load = clouds[chassis.BASE], clouds['link_015']
    tris = triangles(m, visual_id(m, chassis.BASE), base[0])
    assert new.body_parentid[new.body('link_015').id] == new.body(chassis.BASE).id
    result = dict(
        notes=[
            'Source is Live light_visuals.zip. This is a mesh comparison, not a chassis measurement.',
            'Bounds are [minimum xyz, maximum xyz] in each link frame. Order is CAD, old, new.',
            'Positive error means earlier ground contact. Positive pitch lowers the nose.',
            'Pose rows are [pitch deg, CAD mm, old mm, new mm]. Static rows use wheel tangency.',
            'An enclosing hull or box can contact an edge in a CAD recess. AABB equality alone does not verify concavity.',
            'Field tests are static contacts at a known height. They do not rule out dynamic tunnelling.',
        ],
        mujoco=mj.__version__, inertial_and_body_frames_identical=True,
        total_mass_kg=float(new.body_mass.sum()), geom_count=[old.ngeom, new.ngeom],
        link_local=rows, base_surface_triangles=len(tris), base_slabs=coverage(new, tris),
        payload=payload_coverage(new, load[0]),
        pitch=orientation_sweep(base, ((p, 0) for p in range(-25,26))),
        pitch_and_roll=orientation_sweep(base, itertools.product(range(-25,26), range(-20,21))),
        inverted_payload=orientation_sweep(load, ((p, 0) for p in range(90,271))),
        drive_poses=[drive_pose(length, base) for length in (.17, .22, .34)],
        field=check_field(),
    )
    if warp:
        result['warp'] = check_warp()
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--warp', action='store_true', help='also verify the CUDA training task')
    data = report(parser.parse_args().warp)
    dest = ROOT / 'results/body_geometry.json'
    dest.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print(dest, data['pitch'], data['payload'])
