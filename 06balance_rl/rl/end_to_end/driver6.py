"""Frozen 06 H5 plus a bounded proprioceptive residual. No map inputs or contact flags."""
from hashlib import sha256
from pathlib import Path
import numpy as np
import onnx
import torch
from torch import nn
from drive import ROOT,selected,SCHEMA
from history_policy import Actor

BASE=ROOT/'runs/drive02/h5/checkpoint_120.pt'

class Driver6(nn.Module):
    def __init__(self):
        super().__init__()
        self.base=Actor(5)
        self.base.load_state_dict(torch.load(BASE,weights_only=True,map_location='cpu')['actor'])
        self.base.requires_grad_(False)
        self.backbone=nn.Sequential(nn.Linear(128,48),nn.Tanh(),nn.Linear(48,32),nn.Tanh())
        self.action=nn.Linear(32,6)
        nn.init.zeros_(self.action.weight)
        nn.init.zeros_(self.action.bias)
        self.aux=nn.Linear(32,5)
        norm=self.base.norm.clone()
        norm[-3:]=torch.tensor([.6,.5,.05])
        norm[:-3].view(5,25)[:,[3,5]]*=4.
        self.register_buffer('norm',norm)
        # Activation depends only on recent pitch/roll, angular rates and leg rates.
        # Small inputs have exactly zero correction, so retain H5 at rest.
        rows=[];bias=[]
        for offset in (100,75,50,25,0):
            for idx,limit,slope in [(0,.68,1.5),(1,.52,1.5),(3,.072,18.),(5,.06,16.)]+[(i,2.1,.32) for i in (10,12,13,15)]:
                for sign in [-1.,1.]:
                    w=torch.zeros(128)
                    w[offset+idx]=sign*slope
                    rows.append(w)
                    bias.append(-limit*slope)
        self.register_buffer('detect',torch.stack(rows))
        self.register_buffer('deadband',torch.tensor(bias))
        # Sum/difference of front and rear motor pairs and left/right wheel targets.
        self.register_buffer('mix',torch.tensor([[.18,.22,0,.08,.08,0],
            [0,0,12.,0,0,5.],[.18,-.22,0,.08,-.08,0],
            [.18,.22,0,-.08,-.08,0],[0,0,12.,0,0,-5.],[.18,-.22,0,-.08,.08,0]]))

    def distribution(self,x):
        z=self.backbone(x*self.norm)
        return self.action(z),self.aux(z)

    def gate(self,x):
        return nn.functional.linear(x,self.detect,self.deadband).relu().sum(-1,keepdim=True).clamp(max=1.)

    def targets(self,x,a,g):
        return self.base(x)+g*(a.tanh()@self.mix.T)

    def forward(self,x):
        return self.targets(x,self.distribution(x)[0],self.gate(x))

    def export(self,path):
        # Append to the exact deployed H5 graph so the zero-gate path stays identical.
        from onnx import helper as oh,numpy_helper as nh
        import onnxruntime as ort
        model=onnx.load(selected())
        graph=model.graph
        assert graph.input[0].name=='observation' and graph.node[-1].output[0]=='motor_targets'
        graph.node[-1].output[0]='h5_out'
        def op(kind,inputs,out,**kw):
            graph.node.append(oh.make_node(kind,inputs,[out],**kw))
        def init(name,w):
            graph.initializer.append(nh.from_array(w.detach().cpu().contiguous().numpy(),name))
        def dense(src,dst,w,b):
            init(dst+'W',w);init(dst+'B',b)
            op('Gemm',[src,dst+'W',dst+'B'],dst,transB=1)
        dense('observation','detect6',self.detect,self.deadband)
        op('Relu',['detect6'],'excess6')
        op('ReduceSum',['excess6'],'sum6',axes=[1],keepdims=1)
        init('one6',torch.ones(1))
        op('Min',['sum6','one6'],'gate6')
        src='observation'
        for i,layer in enumerate((self.backbone[0],self.backbone[2],self.action)):
            dst=f'feat6_{i}'
            dense(src,dst,layer.weight*self.norm if i==0 else layer.weight,layer.bias)
            src=dst+'t'
            op('Tanh',[dst],src)
        dense(src,'adjust6',self.mix,self.mix.new_zeros(6))
        op('Mul',['gate6','adjust6'],'delta6')
        op('Add',['h5_out','delta6'],'motor_targets')
        oh.set_model_props(model,{'schema':SCHEMA,'history':'5','version':'rough6',
                                  'base_sha256':sha256(selected().read_bytes()).hexdigest()})
        onnx.checker.check_model(model)
        opts=ort.SessionOptions();opts.intra_op_num_threads=1
        session=ort.InferenceSession(model.SerializeToString(),opts,providers=['CPUExecutionProvider'])
        rng=np.random.default_rng(61060)
        x=rng.normal(0.,.35,(64,128)).astype('f')
        x[0]=0.
        x[1:8]*=.1
        ref=self(torch.from_numpy(x).to(self.mix.device)).detach().cpu().numpy()
        out=np.stack([session.run(None,{'observation':row[None]})[0][0] for row in x])
        error=float(np.max(abs(out-ref)))
        if not np.isfinite(error) or error>2e-4:raise ValueError(f'ONNX parity error {error}')
        onnx.save(model,path)
        return error
