"""GPU regression for short chassis contact during one 50 Hz control interval.

Run with the MJLab Python interpreter. Reads the selected actors, never writes weights.
"""
import json
from unittest.mock import patch

import numpy as np
import torch

from drive_env import DriveTask, SUBSTEPS, wp
from drive import ROOT
from train_step import Steps, SEGMENTS
from train_double import Double, COUNT


class Rebound(Double):
    rebound = True


def contact_oracle(env, log):
    """Synchronize only in this test, checking every raw MuJoCo Warp contact."""
    data = env.w.data.struct
    count = int(data.nacon.numpy()[0])
    assert count <= len(data.contact.geom), 'Contact buffer overflow'
    body = np.zeros(env.n, dtype=np.float32)
    wheels = np.zeros((env.n, 2), dtype=np.float32)
    surfaces = {env.ground, *getattr(env, 'step_ids', [])}
    c = data.contact
    for (a, b), i, dist in zip(c.geom.numpy()[:count], c.worldid.numpy()[:count],
                               c.dist.numpy()[:count]):
        if dist > 0:
            continue
        if b in surfaces:
            a,b = b,a
        if a not in surfaces:
            continue
        if b in env.tires:
            if a != env.ground:
                wheels[i, env.tires.index(b)] = 1
        else:
            body[i] = 1
    log.append((body,wheels))


def force_short_contact(env):
    """Lift the chassis away after a 3 mm initial ground or step penetration."""
    w = env.w
    q,v = w.data.qpos,w.data.qvel
    deck = isinstance(env, Steps)
    if deck:
        env.initialize(1)
        env.contact.zero_()
    w.sim.reset(env.ids)
    q[:] = w.nominal
    q[:,0] = -.9
    v.zero_()
    # First two worlds graze the ground. World 1 touches the narrow CAD probe.
    # Worlds 2 and 3 graze a step and upper deck when those surfaces exist.
    for i in range(4):
        probe = i % 2
        theta = 1.1 if probe else .8
        bottom = (.37217*np.sin(theta)-.0749*np.cos(theta) if probe
                  else .27368*np.sin(theta)+.06738*np.cos(theta))
        upper = i == 3 and isinstance(env,Double)
        height = 0.
        if deck and i >= 2:
            q[i,0] = 1.5 if upper else .25
            height = .30 if upper else .20
        q[i,2] = height+bottom-.003
        q[i,3] = np.cos(theta*.5)
        q[i,5] = np.sin(theta*.5)
        v[i,2] = 1.6
    # Leave one chassis in longer contact, one in free flight and two
    # upright on wheels. A support sample cannot leak between worlds.
    q[4] = q[0]
    q[5,2] += .4
    if deck:
        q[7,0] = .34
        q[7,2] += .20
    targets = q[:,w.qp].clone()
    w.data.ctrl[:,:6] = targets
    w.sim.forward()
    log = []
    step = w.sim.step

    def checked_step():
        step()
        contact_oracle(env, log)

    with patch.object(w.sim, 'step', checked_step):
        if deck:
            reward = env.step_frame(targets,0)
            seen = env.contact
        else:
            reward, done, metrics = env.step(targets)
            seen = metrics[:,-1]
            assert done[0] and not done[6]

    assert len(log) == SUBSTEPS
    hits = np.stack([row[0] for row in log],axis=1)
    reference = np.concatenate([hits,log[-1][1]],axis=1)
    np.testing.assert_array_equal(env.samples.cpu().numpy(),reference)
    np.testing.assert_array_equal(seen.cpu().numpy(),hits.max(axis=1))
    assert np.all(hits[:4].sum(1)>0) and not hits[:4,-1].any(), hits
    assert not hits[5:].any()
    assert not log[-1][1][6].any()
    if deck:
        assert log[-1][1][7].all()
    assert torch.isfinite(reward).all()
    return dict(contact_substeps=hits.sum(1).astype(int).tolist(),
                end_only_misses=int(((hits.max(1)>0)&(hits[:,-1]==0)).sum()),
                pulse_reward=round(reward[0].item(),5))


def smoke(env):
    if isinstance(env, Steps):
        env.initialize(1)
        x, critic = env.state(0)
        action = torch.zeros(env.n,3,device='cuda')
        count = env.enc.shape[0]
        assert count == (14 if isinstance(env,Rebound) else COUNT if isinstance(env,Double) else SEGMENTS)
        before = env.contact.clone()
        env.contact.copy_(1.-before)
        x2, critic2 = env.state(0)
        assert torch.equal(x, x2) and not torch.equal(critic, critic2)
        env.contact.copy_(before)
        rewards = [env.apply(k,action) for k in range(count)]
        assert torch.isfinite(env.metrics).all()
    else:
        env.reset(env.ids)
        x, critic = env.obs(1)
        rewards = [env.step(env.prev.clone())[0]]
        assert not env.samples[:,:SUBSTEPS].any()
    total = torch.stack(rewards).sum(dim=0)
    assert torch.isfinite(total).all()
    return dict(actor_dim=x.shape[1], priv_dim=critic.shape[1]-(x.shape[1] if isinstance(env,Steps) else 0),
                reward_mean=round(total.mean().item(),5))


@torch.no_grad()
def main():
    torch.set_num_threads(2)
    torch.manual_seed(768)
    wp.config.quiet = True
    result = dict(device=torch.cuda.get_device_name(),worlds=8,substeps=SUBSTEPS,tests={})
    for cls in (DriveTask, Steps, Double, Rebound):
        env = cls(8,5) if cls is DriveTask else cls(8)
        stats = dict(tires=env.tires,ngeom=env.w.m.ngeom)
        stats.update(force_short_contact(env))
        stats.update(smoke(env))
        result['tests'][cls.__name__] = stats
        print(cls.__name__,stats,flush=True)
        del env
    (ROOT/'results/contact_training.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
