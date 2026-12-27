"""Counterfactual simulation only. Veto only re-entry to DESCENT."""
import json
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
from probe_drop63 import episode, ROOT, viewer, base, sha256
from landing62 import LandingDrive


def run(old):
    c = {k: old[k] for k in ('course', 'seed', 'idle_ticks', 'boost', 'release_tick', 'leg_cm', 'drop_cm')}
    saved = LandingDrive.defer_descent
    vetoed = []
    def block(driver, unloaded):
        if saved(driver, unloaded):
            return True
        s = driver.owner
        if s.drop_count:
            vetoed.append(round(float(s.p.d.time)-.02*c['idle_ticks'], 6))
            return True
        return False
    with patch.object(LandingDrive, 'defer_descent', block):
        row, _ = episode(c, False)
    if row['takeovers_s'] != old['takeovers_s'][:1]:
        raise RuntimeError('First descent mismatch')
    assert old['takeovers_s'][1:2] == vetoed[:1]
    if not vetoed:
        assert old['command_sha256'] == row['command_sha256']
    return dict(**c, original=old, blocked=row, first_veto_s=next(iter(vetoed), None),
                veto_ticks=len(vetoed))


def stats(rows):
    old, new = [r['original'] for r in rows], [r['blocked'] for r in rows]
    return dict(original=base.summary(old), blocked=base.summary(new),
                vetoed=sum(bool(r['veto_ticks']) for r in rows),
                gained=sum(not a['ok'] and b['ok'] for a,b in zip(old,new)),
                lost=sum(a['ok'] and not b['ok'] for a,b in zip(old,new)))


if __name__ == '__main__':
    src = ROOT/'results/probe_drop63_v62.json'
    prior = json.loads(src.read_text())
    dest = ROOT/'results/probe_drop63_veto.json'
    assert not dest.exists()
    assert prior['sha256'] == sha256(viewer().model.read_bytes()).hexdigest()
    cases = [r['v62'] for r in prior['pairs'] if r['leg_cm'] in (30,34) and r['drop_cm'] in (30,35)]
    with ProcessPoolExecutor(3) as pool:
        rows = list(pool.map(run, cases))
    groups = {'all': stats(rows), 'repeated': stats([r for r in rows if r['veto_ticks']])}
    for h in (30,35):
        groups[str(h)] = stats([r for r in rows if r['drop_cm'] == h])
    out = dict(source=src.name, model_sha256=prior['sha256'],
               criteria='Paired V6.2 offline replay. Only defer_descent vetoes attempts to re-enter '
                        'after an initial DESCENT. Original unloading counter still updates. '
                        'No cooldown change. Same driver logic. Without a second DESCENT, '
                        'DRIVE remains active and does not hand over to the H5 descent path.',
               summary=groups, rows=rows)
    dest.write_text(json.dumps(out, indent=2, allow_nan=False))
    print(groups)
    for r in rows:
        print(r['drop_cm'], r['leg_cm'], r['seed'], r['first_veto_s'],
              [(r[k]['ok'], r[k]['first_body_s'],r[k]['guard_s'],r[k]['peak_tilt']) for k in ('original','blocked')])
