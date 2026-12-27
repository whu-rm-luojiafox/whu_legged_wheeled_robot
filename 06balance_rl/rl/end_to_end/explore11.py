"""V11 native simulation. V10 reference on the same eight-roller geometry."""
import argparse
from hashlib import sha256
import json
import numpy as np
from drive import ROOT
from explore10 import Preview10, checked, geometry, explore, Trace9
from runtime9 import Model,routing
import climb11, recover11, cushion11, transition11, rise11

CONFIG=ROOT/'rl/v11.json'

def verify(chain_test=False):
    cfg=json.loads(CONFIG.read_bytes())
    if cfg['status']!='simulation-only' or cfg['allowed_loads']!=[] or cfg['base']!='v10':
        raise ValueError('Invalid V11 preview configuration')
    paths={}
    for key,entry in cfg['weights'].items():
        if key=='climb_feedback' and not chain_test:continue
        path=(ROOT/entry['path']).resolve()
        if not path.is_relative_to(ROOT) or sha256(path.read_bytes()).hexdigest()!=entry['sha256']:
            raise ValueError('Changed V11 file: '+key)
        paths[key]=path
    if routing(paths['drive'])!='landing62':raise ValueError('Unknown drive contract')
    return cfg,paths

class Preview11(Preview10):
    title='V11 | MuJoCo | Simulation only'

    def __init__(self,reference=False,chain_test=False):
        super().__init__(False)
        self.chain_test=chain_test
        self.compare=reference
        self.select()

    def select(self):
        self.config=checked(False)
        if not self.compare:
            self.spec,self.paths=verify(self.chain_test)
            self.config=Model(self.paths['drive'],self.config.climb,self.config.curb)
        self.trial=self.config.drive

    def switch(self):
        self.compare=not self.compare
        self.select()

    def controller(self,course,seed,*,use_drive=True):
        s=super().controller(course,seed,use_drive=use_drive)
        if self.compare:return s
        s.version='experimental11'
        if s.driver is not None:
            climb11.attach(s,self.paths.get('climb_feedback'))
            if self.paths['recover']!=ROOT/'runs'/self.paths['recover'].parent.name/'policy.json':
                raise ValueError('Unexpected recovery path')
            recover11.attach(s,recover11.policy(self.paths['recover'].parent.name))
            transition11.attach(s)
            if 'rise' in self.paths:
                rise11.attach(s,np.array(json.loads(self.paths['rise'].read_bytes())['best']))
            cushion11.attach(s,cushion11.load(self.paths['cushion'],self.spec['weights']['cushion']['sha256']))
            s.trace9_models.update({k:str(f.relative_to(ROOT)) for k,f in self.paths.items()})
        return s

    def trace(self):
        return Trace9(ROOT/'results/preview11'/('reference10' if self.compare else 'candidate'))

    @staticmethod
    def ui_text(text):
        return Preview10.ui_text(text).replace('切换行驶模型','切换 V11 / V10')

    def operator_panel(self,s,lines):
        tag,label,hint,enabled,visible=super().operator_panel(s,lines)
        if self.compare:return 'V10 对照',label,hint,enabled,visible
        if s.driver is not None and s.op.enabled:
            a=s.perch
            r=s.recovery9
            if r.active:
                hint='导轮辅助恢复中    空格停止    R 失能' if s.side11.engaged else hint
            elif s.guard:
                if s.landing11=='FAULT':hint='着地估计异常，保持锁定    R 失能'
                elif s.severe:hint='严重过倾，行驶锁定    R 失能'
                elif r.latched:hint='恢复未完成，行驶锁定    R 失能'
                elif s.landing11=='NO_TOUCH':hint='未检测到可靠触地，已停止连跳    R 失能'
                elif s.landing11=='UNSTABLE':hint='已触地，姿态未稳，松开行驶键    R 失能'
                else:hint='倾角保护，松开行驶键等待恢复    R 失能'
            elif s.phase=='LAND':
                hint='已触地，正在恢复平衡' if s.support.landed else '正在确认触地'
            elif a.armed:
                label='F   取消攀爬'
                if a.cool:hint='首级已交接，保持 W 尝试接续，松 W 退出'
                elif a.state=='active':hint='正在攀爬，保持 W    松 W 或再按 F 取消'
                else:hint='已授权，保持 W 接近，可微调方向    F 取消'
            elif a.lowering:hint='已交接，站稳后缓降至 22 cm'
            elif a.state=='handoff':hint='已交还行驶控制    F 可再次授权'
        return ('V11 · 二级试验' if self.chain_test else 'V11 · 八导轮'),label,hint,enabled,visible

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--course',type=str.upper,default='=',choices=[*Preview11.steps,*'012345689FJT'])
    cli.add_argument('--fpv',action='store_true')
    cli.add_argument('--smoke',action='store_true')
    cli.add_argument('--v10',action='store_true')
    cli.add_argument('--chain-test',action='store_true',help='Experimental F residual for two risers. Simulation only.')
    opt=cli.parse_args()
    preview=Preview11(opt.v10,opt.chain_test)
    with geometry('guides'):
        explore.main(opt.smoke,opt.course,fpv=opt.fpv,preview=preview)
