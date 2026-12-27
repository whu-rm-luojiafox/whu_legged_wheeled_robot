"""One isolated MuJoCo V9 entry. No CAN or board deployment."""
import argparse
from drive import ROOT
import explore
from explore7 import Preview7
from runtime9 import Model,install
from trace9 import Trace9

# Keep the internal V8 scene codes, translate display labels only.
CN=str.maketrans(dict(zip('開場賽級階區連續後側對與顯換組態氣彈視細節擇會點選鍵駛轉復長按跳閉單僅擬稱關',
                          '开场赛级阶区连续后侧对与显换组态气弹视细节择会点选键驶转复长按跳闭单仅拟称关')))

class Preview9(Preview7):
    title='V9 | MuJoCo | Simulation only'
    compact8='perch'
    steps={**Preview7.steps,'=':.05}

    def __init__(self,reference=False,config=None):
        super().__init__()
        self.compare=reference
        self.config=config or Model.checked(reference)
        self.trial=self.config.drive
        self.smoke_keys='9@@9@ MM=0L'
        self.help='WASD Drive   F Climb   7 Jump   Tab Menu'

    @staticmethod
    def ui_text(text):
        return (text.translate(CN).replace('空白键','空格').replace('仅供模拟','仅限仿真')
                .replace('躍','跃').replace('檔','档').replace('車','车')
                .replace('切换对照版本','切换行驶模型')
                .replace('動','动'))

    def switch(self):
        self.compare=not self.compare
        self.config=Model.checked(self.compare)
        self.trial=self.config.drive

    def controller(self,course,seed,*,use_drive=True):
        s=super().controller(course,seed,use_drive=use_drive)
        return install(s,self.config)

    def trace(self):
        name='b20_control' if self.compare else 'candidate'
        return Trace9(ROOT/'results'/'preview9'/name)

    def operator_panel(self,s,lines):
        tag='V9 · B20 对照' if self.compare else 'V9 试验'
        a=getattr(s,'perch',None)
        r=getattr(s,'recovery9',None)
        enabled=a is not None and (a.armed or a.available())
        label='F   取消准备' if a and a.armed else 'F   借力攀爬'
        hint='W 行驶过小阶     7 手动跳跃     F 授权攀爬'
        if not s.op.enabled:
            hint='已失能，静止后按 R 起立'
        elif r and r.active:
            hint='正在卸载机身，空格停止，R 失能' if r.state=='UNLOAD' else '正在恢复平衡，请松开行驶键'
        elif s.guard:
            if s.severe:hint='严重过倾，行驶已锁定    R 失能'
            elif r and r.unconfirmed:hint='落地未确认，松开行驶键等待恢复    R 失能'
            else:hint='倾角保护，松开行驶键等待恢复    R 失能'
        elif s.phase in ('RISE','SETTLING','RIGHTING'):
            hint='等待姿态稳定，R 可失能'
        elif s.driver is None:hint='自救测试    Tab 切换场景'
        elif s.phase=='PRELOAD':
            why={'posture':'等待姿态稳定','speed':'等待轮速稳定','boost settling':'等待加速结束'}
            reason=why.get(s.wait7,'正在准备')
            hint=f'已收到跳跃请求，{reason}    空格取消'
        elif s.phase=='JUMP':hint='跳跃中    松开 7 取消后续连跳'
        elif s.phase=='LAND' or s.drop_index>=0:hint='正在缓冲，等待恢复平衡'
        elif a and a.armed:
            if a.state=='active':
                label='F   取消攀爬'
                hint='攀爬中，保持 W    松开 W 退出'
            elif not a.raised():hint='正在升腿，建议静置约 3 秒'
            elif abs(s.p.d.sensor('chassis_gyro').data[1])>.35:hint='等待姿态稳定'
            else:hint='已授权，按住 W 接近台阶，可微调方向'
        elif getattr(s.driver,'brake',False):hint='撞击保护，请松开行驶键等待恢复'
        elif a and a.state=='handoff':hint='已交还行驶控制，检查接触记录    Z 恢复默认腿长'
        elif a and a.state in ('aborted','rejected'):hint='攀爬已中止或暂不可用，请检查车身姿态和输入'
        elif a and a.state=='cancelled':hint='攀爬已取消    W 行驶    7 跳跃    F 重新授权'
        data=s.trace9
        status=('OFF' if not s.op.enabled else r.state if r and r.active else 'LOCKED' if s.guard
                else 'CLIMB' if a and a.state=='active' else s.phase)
        visible=[]
        for line in lines:
            if line.startswith('Body now'):continue
            if line.startswith(('MANUAL','FPV')):line=line.replace(s.phase,status,1)
            visible.append(line)
        if data.part:
            when='Contact (unapproved)' if data.active else 'Last contact (unapproved)'
            visible.append(f'{when}  {data.part} / {data.surface}   {data.peak_n:.0f} N   {data.duration_ms:.1f} ms')
        return tag,label,hint,enabled,visible


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--course',type=str.upper,default='=',choices=[*Preview9.steps,*'012345689FJT'])
    parser.add_argument('--smoke',action='store_true')
    parser.add_argument('--fpv',action='store_true')
    parser.add_argument('--b20',action='store_true')
    opt=parser.parse_args()
    explore.main(opt.smoke,opt.course,fpv=opt.fpv,preview=Preview9(opt.b20))
