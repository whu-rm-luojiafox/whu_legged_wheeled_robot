"""Two measured keyboard traces. No policy changes in the installed controller."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from drive import ROOT
from live_control import Live

def balance(legacy):
    s=Live('1')
    s.key('W')
    s.key('SHIFT')
    for _ in range(150):s.tick()
    s.key('SHIFT',False)
    if legacy:
        # Isolate the old switch timing, with no automatic tuck in this comparison.
        s.downshift=-10.
        s.tuck_attempted=True
    for _ in range(4):s.tick()
    s.key('7')
    s.key('7',False)
    samples=[]
    for i in range(214):
        s.tick()
        samples.append([.02*(i+1),s.p.tilt(),s.footing.frame_run])
    return np.array(samples)

def step():
    s=Live('9')
    s.key('W')
    while s.gap>.99:s.tick()
    s.key('7')
    s.key('7',False)
    samples=[]
    for i in range(90):
        if s.phase=='JUMP' and s.index==6:s.key('W',False)
        s.tick()
        samples.append([.02*(i+1),s.gap,s.wheel_bottom,s.p.d.qvel[0],s.p.tilt()])
    assert s.event=='TOP' and not s.footing.impact
    return np.array(samples)

if __name__=='__main__':
    prev=balance(True)
    now=balance(False)
    data=step()
    assert prev[-1,1]>20 and prev[-1,2]>0 and now[-1,1]<3 and not now[:,2].any()
    np.savetxt(ROOT/'results/rolling_tail.csv',np.c_[prev,now[:,1:]],delimiter=',',fmt='%.6f',
               header='t,old_tilt_deg,old_run_substeps,new_tilt_deg,new_run_substeps',comments='')
    np.savetxt(ROOT/'results/rolling_step.csv',data,delimiter=',',fmt='%.6f',
               header='t,tire_gap_m,tire_bottom_m,forward_m_s,tilt_deg',comments='')
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','DejaVu Sans'],
                         'axes.unicode_minus':False,'font.size':10,'text.color':'#18384A',
                         'axes.labelcolor':'#365369','xtick.color':'#365369','ytick.color':'#365369'})
    fig,(a,b)=plt.subplots(1,2,figsize=(10.4,3.9),dpi=150)
    fig.subplots_adjust(left=.066,right=.97,bottom=.18,top=.73,wspace=.26)
    fig.text(.061,.90,'松 Shift 后 80 ms 按 7',size=14,weight='bold')
    fig.text(.57,.90,'以约 2 m/s 接近 20 cm 台阶',size=14,weight='bold')
    fig.text(.061,.805,'平地复现，旧触发时机关闭自动回正',color='#456476')
    fig.text(.57,.805,'9 场景，点按 7 后继续按住 W 至起跳',color='#456476')
    for ax in (a,b):
        ax.spines[:].set_visible(False)
        ax.grid(axis='y',color='#DEE7EB',lw=.8)
        ax.tick_params(length=0,pad=5)
    a.plot(prev[:,0],prev[:,1],lw=2,color='#C15D32',label='旧触发时机')
    a.plot(now[:,0],now[:,1],lw=2,color='#007770',label='修正后')
    a.set(xlim=(0,4.2),ylim=(0,max(39,prev[:,1].max()+10)),ylabel='机身倾角（°）',xlabel='按 7 后的时间（秒）')
    a.legend(frameon=False,ncol=2,loc='upper right')
    b.set(xlim=(0,1.5),ylim=(-1,36),ylabel='轮底高度（cm）',xlabel='按 7 后的时间（秒）')
    t=data[np.where(data[:,1]<-.068)[0][0],0]
    b.fill_between([t,1.5],0,20,color='#D6E4E9')
    b.text(.98,8,'20 cm 台阶',ha='center')
    b.plot(data[:,0],100*data[:,2],color='#007770',lw=2.3)
    fig.savefig(ROOT/'results/rolling_step.png')
