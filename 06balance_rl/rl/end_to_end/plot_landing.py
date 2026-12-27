"""Plot captured vs reconstructed blue road. Use probe_nose.py --tag current --detail."""
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from drive import ROOT

out=ROOT/'results'
def data(name):
    return json.loads((out/name).read_text('utf-8'))
if __name__=='__main__':
    old=data('jump_1747.json')
    old=old[next(i for i,r in enumerate(old) if '+7' in r['keys']):]
    new=data('probe_nose_current.json')
    history=new['history']
    assert len(old)==len(history) and new['ok'] and not new['body']
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','DejaVu Sans'],
                         'axes.unicode_minus':False,'font.size':10,'text.color':'#18384A',
                         'axes.labelcolor':'#365369','xtick.color':'#365369','ytick.color':'#365369'})
    t=np.arange(1,len(old)+1)*.02
    fig,ax=plt.subplots(figsize=(9,3.4),dpi=150)
    fig.subplots_adjust(left=.085,right=.965,bottom=.21,top=.77)
    fig.text(.07,.88,'蓝方公路斜向起跳后的机身倾角',size=14,weight='bold')
    ax.spines[:].set_visible(False)
    ax.grid(axis='y',color='#DEE7EB',lw=.8)
    ax.tick_params(length=0,pad=5)
    ax.axvline(.86,ls='--',color='#819DA9',lw=1)
    ax.text(.82,30,'轮胎落地',ha='right',va='center',color='#456476')
    ax.plot(t,[r['tilt'] for r in old],color='#B95027',lw=2,label='原始操作日志')
    ax.plot(t,[r['tilt'] for r in history],color='#007770',lw=2,label='修正后按键重建')
    ax.legend(frameon=False,ncol=2,loc='upper right',bbox_to_anchor=(1.,1.37))
    ax.set(xlim=(0,3.8),ylim=(-.5,33),ylabel='机身倾角（°）',xlabel='按下 7 后的时间（秒）')
    fig.savefig(out/'landing_replay.png')
