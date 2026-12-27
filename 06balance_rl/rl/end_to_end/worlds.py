"""Batched MJLab physics shared by PPO rollouts."""
import xml.etree.ElementTree as ET

import torch
from mjlab.sim.sim import Simulation, SimulationCfg, MujocoCfg
from chassis import model_xml


def spring_plant_xml():
    root = model_xml()
    root.find("worldbody/geom[@name='step']").set("pos", "3 0 -.102")
    for side in ("L", "R"):
        name = "gas_push_" + side
        tendon = ET.SubElement(root.find("tendon"), "spatial", name=name)
        for link in ("thigh", "shank"):
            ET.SubElement(tendon, "site", site=f"gas_{side}_{link}")
        ET.SubElement(root.find("actuator"), "general", name=name, tendon=name,
                      gainprm="0", biastype="affine", biasprm="100 0 0")
    return ET.tostring(root, encoding="unicode")


class Worlds:
    def __init__(self, count, njmax, nconmax, model):
        self.m = model
        self.qp = model.jnt_qposadr[model.actuator_trnid[:6, 0]].tolist()
        self.qv = model.jnt_dofadr[model.actuator_trnid[:6, 0]].tolist()
        self.home = model.key_qpos[0, self.qp].copy()
        cfg = SimulationCfg(nconmax=nconmax, njmax=njmax, mujoco=MujocoCfg(timestep=.00125))
        self.sim = Simulation(count, cfg, model, 'cuda:0')
        self.data = self.sim.data
        self.nominal = torch.tensor(model.key_qpos[0], device='cuda', dtype=torch.float32)

    def advance(self, action):
        self.data.ctrl[:, :6] = action
        for _ in range(16):
            self.sim.step()
