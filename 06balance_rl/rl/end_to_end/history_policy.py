"""PPO actor and supervised history estimator. No true velocities in actor input."""
from pathlib import Path
import numpy as np
import onnx
import torch
from torch import nn
from drive import WIDTH, EXTRA, R, SCHEMA

class Actor(nn.Module):
    def __init__(self, h):
        super().__init__()
        assert h in (1,3,5)
        self.h = h
        self.width = h*WIDTH + EXTRA
        old = onnx.load(Path(__file__).parent/'run/policy_4150.onnx')
        p = {v.name: onnx.numpy_helper.to_array(v) for v in old.graph.initializer}
        self.register_buffer('center', torch.tensor(p['center'].ravel()))
        self.register_buffer('scale', torch.tensor(np.tile(p['scale'],2)))
        self.est = nn.Sequential(nn.Linear(self.width,32),nn.Tanh(),nn.Linear(32,3))
        self.register_buffer('norm', torch.tensor(([.3,.3,.2,1.,1.,1.] + [1.]*4 +
            [.1,R,.1]*2 + [.5,.2,4.] + [1.,.04,1.]*2)*h+[0.,0.,0.]))
        # Features of each side are an affine transform of the latest frame,
        # three command errors/flags, and three estimated velocity components.
        self.net = nn.Sequential(nn.Linear(24,48), nn.Tanh(), nn.Linear(48,48), nn.Tanh(), nn.Linear(48,3))
        for k,i in enumerate((0,2,4)):
            a = self.net[i]
            a.weight.data.zero_()
            w = torch.tensor(p['onnx::MatMul_'+str(241+k)].T)
            a.weight.data[:,:w.shape[1]] = w
            a.bias.data.copy_(torch.tensor(p[f'net.{i}.bias']))
        # Preserve source response at rest. Move the velocity origin to v_ref.
        self.net[0].weight.data[:,4] = 0.
        self.net[0].weight.data[:,6] = 0.
        proj = torch.zeros(2,24,31)
        bias = torch.zeros(2,24)
        for side,sign in enumerate((-1,1)):
            T = proj[side]
            for j,col,v in [(0,3,5),(1,4,1),(2,1,.4),(3,25,2),(4,16,2),(5,18,8),(6,27,1),
                            (7,5,3*sign),(8,0,.4*sign),(9,2,.072*sign),(10,26,sign),(11,17,.18*sign),
                            (20,28,.5),(21,29,sign),(22,30,1),(23,17,.125*sign)]:
                T[j,col] = v
            bias[side,5] = -2.
            for k in (0,1):
                leg = side^k
                j = 12+5*k
                T[j,6+2*leg] = T[j+1,7+2*leg] = 1.
                bias[side,j:j+2] = -self.center[[3*leg,3*leg+2]]
                if k==0:
                    T[j+2,10+3*leg] = T[j+3,12+3*leg] = .15
                idx = 19 if k else 16
                T[idx,11+3*leg] = R
                T[idx,16] = -1.
                T[idx,17] = (.229 if leg==0 else -.229)
        self.register_buffer('proj',proj)
        self.register_buffer('bias',bias)
        feed = torch.zeros(6,28)
        feed[1::3,16] = 1/R
        feed[1,17], feed[4,17] = -.229/R, .229/R
        self.register_buffer('feed',feed)

    def predict(self,x):
        vel = self.est(x*self.norm)
        inputs = torch.cat((x[:,-28:],vel.detach()),1)
        features = nn.functional.linear(inputs,self.proj.view(48,31),self.bias.view(48)).view(-1,2,24)
        return self.net(features).flatten(1), vel

    def targets(self,x,a):
        return self.center + self.scale*a.tanh() + nn.functional.linear(x[:,-28:],self.feed)

    def forward(self,x):
        return self.targets(x,self.predict(x)[0])

    def export(self,path):
        # Fold normalization and fixed transforms, keep only supported F4 ops.
        from onnx import helper as oh, numpy_helper as nh, TensorProto as tp
        nodes, init = [], []
        def dense(src,dst,w,b):
            for tag,tensor in [('w',w),('b',b)]:
                init.append(nh.from_array(tensor.detach().cpu().contiguous().numpy(),dst+tag))
            nodes.append(oh.make_node('Gemm',[src,dst+'w',dst+'b'],[dst],transB=1))
        def tanh(src,dst):
            nodes.append(oh.make_node('Tanh',[src],[dst]))
        a,b = self.est[0],self.est[2]
        dense('observation','hidden',a.weight*self.norm,a.bias)
        tanh('hidden','encoded')
        dense('encoded','velocity',b.weight,b.bias)
        current = 'observation'
        if self.h>1:
            for tag,val in [('start',self.width-28),('end',self.width),('axes',1)]:
                init.append(nh.from_array(np.array([val],dtype=np.int64),tag))
            nodes.append(oh.make_node('Slice',['observation','start','end','axes'],['current']))
            current = 'current'
        nodes.append(oh.make_node('Concat',[current,'velocity'],['features'],axis=1))
        a,b,c = self.net[0],self.net[2],self.net[4]
        for i,side in enumerate(['l','r']):
            dense('features',side+'1',a.weight@self.proj[i],a.bias+a.weight@self.bias[i])
            tanh(side+'1',side+'2')
            dense(side+'2',side+'3',b.weight,b.bias)
            tanh(side+'3',side+'4')
            dense(side+'4',side+'5',c.weight,c.bias)
            tanh(side+'5',side+'6')
        nodes.append(oh.make_node('Concat',['l6','r6'],['raw'],axis=1))
        init.append(nh.from_array(self.scale.cpu().numpy()[None,:],'scale'))
        nodes.append(oh.make_node('Mul',['raw','scale'],['residual']))
        dense(current,'ref',self.feed,self.center)
        nodes.append(oh.make_node('Add',['ref','residual'],['motor_targets']))
        info = lambda n,d: oh.make_tensor_value_info(n,tp.FLOAT,[1,d])
        graph = oh.make_graph(nodes,'drive06',[info('observation',self.width)],[info('motor_targets',6)],init)
        model = oh.make_model(graph,opset_imports=[oh.make_opsetid('',12)],ir_version=8)
        oh.set_model_props(model,{'schema':SCHEMA,'history':str(self.h)})
        onnx.checker.check_model(model)
        onnx.save(model,path)
