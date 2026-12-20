"""Integrasi tanpa perangkat. USB, waktu, MJPEG dan tombol disimulasikan."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import sys
import tempfile
from unittest.mock import patch
import numpy as np
import robot_bbox_fixed as r
import mulai_estimasi as est


class Sim:
    def __init__(self, case):
        self.case=case
        self.ticks=np.zeros(2)
        self.rate=np.zeros(2)
        self.seq=0
        self.buf=b''
        self.step=0
        self.now=0.
        self.cam=1500 if case in ('jam','keys','swap','manual_pick','home','cancel','encoder_loss') else 2000
        self.goal=self.cam
        self.door=2333
        self.moves=[]
        self.insert=None
        self.durations=[]
        self.picks=[]
        self.last=-10
        self.last_tilt=-10
        self.seen_home=False
        self.finish=False
        self.log=[]
        self.events=[]
        self.velocity_count=0
        self.frames={}
        for name,box in [('blank',None),('cube',(139,179,46,38)),('edge',(153,170,9,13)),('off',(78,179,46,38))]:
            f=np.zeros((240,320,3),np.uint8)
            if box:
                x,y,w,h=box
                f[y:y+h,x:x+w]=[10,10,200]
            self.frames[name]=r.cv2.imencode('.jpg',f)[1].tobytes()

    @property
    def in_waiting(self):
        if not self.buf:
            self.ticks+=self.rate*.02
            l,h=np.rint(self.ticks).astype(int)
            if self.cam!=self.goal and self.case not in ('jam','v7'):
                self.cam+=int(np.sign(self.goal-self.cam))*10
                self.last_tilt=self.now
            if self.case=='tilt_loss' and self.insert is not None and self.now-self.insert>.3:
                self.cam=self.goal=1950
            ready=int(self.door==2333 and self.case!='home')
            stamp=round(self.now*1000)
            if self.case=='encoder_loss' and self.seen_home: stamp=0
            self.buf=(f'ROBOT {self.seq} 2 {ready}\nENC {stamp} 7 0 {l} {h} '
                      f'{self.cam} {self.door} 1300 500 0 0 0 0\n').encode()
        return len(self.buf)

    def read(self,n):
        buf,self.buf=self.buf[:n],self.buf[n:]
        return buf

    def write(self,s):
        a=s.decode().split()
        k=a[0]
        if k=='V':
            self.velocity_count+=1
            self.rate=np.array(list(map(int,a[1:3])))
        elif k=='M' and len(a)==3:
            self.rate=np.array(list(map(int,a[1:3])))*4
            if self.case not in ('home','cancel','encoder_loss','keys','off') and all(self.rate>0):
                assert self.cam==r.CAM_PICK_US and self.now-self.last_tilt>=r.CAM_SETTLE
                if self.case in ("edge","mission"): assert a[1:3]==["122","122"]
                if self.insert is None: self.insert=self.now
            if self.insert is not None and not any(self.rate):
                self.stop_at=self.now
                self.durations.append(self.now-self.insert)
                self.insert=None
        elif self.seq!=int(a[1]):
            assert not any(self.rate),('Roda aktif',k)
            self.seq=int(a[1])
            self.events.append(k)
            if k in ('T','F'):
                assert self.case in ('keys','manual_pick','swap')
                self.moves.append(k)
                self.goal=max(1500,min(2000,self.goal+(50 if k=='T' else -50)))
                if self.case=='v7':
                    assert self.now-self.last_tilt>=.10
                    self.cam=self.goal
                    self.last_tilt=self.now
            if k=='P':
                assert self.cam==r.CAM_PICK_US
                if self.case!='manual_pick':
                    assert len(self.durations)==len(self.picks)+1
                    assert .99999<=self.durations[-1]<=1.021
                    assert self.now==self.stop_at, "Perintah grip harus dikirim saat STOP"
                if self.case=='edge': assert self.now<=1.521
                self.last=self.now
                self.picks.append(len(self.moves))
            if k=='N':
                assert self.finish or self.case in ('keys','swap')
                self.door=500
            if k=='M': self.door=2333

    def start(self): return self
    def close(self): pass

    def snapshot(self):
        if self.case in ('home','cancel','encoder_loss','keys'): return None,''
        if self.case=='video_loss' and self.insert is not None and self.now-self.insert>.3:
            return None,''
        name='blank' if self.now-self.last<.65 else ('off' if self.case=='off' else 'cube')
        if self.case=='edge':
            name='edge' if self.step==25 else 'blank'
        return (self.step,self.now,self.frames[name]),''

    def key(self,*args):
        self.step+=1
        self.now=self.step*.02
        if self.step>4000: return ord('q')
        if self.finish:
            return ord('n') if self.case in ('mission','v7') and self.door==2333 else ord('q')
        if self.case in ('home','cancel','encoder_loss'):
            if self.case=='cancel' and self.log[-1][0]=='HOME' and self.velocity_count>5:
                return 32
            if self.seen_home and self.log[-1][0]=='PAUSE': return ord('q')
            # Simulasi didorong lurus dari Z sampai 1 m dengan encoder aktif.
            if 16<=self.step<=115: self.ticks+=94
            return {1:ord('2'),4:ord('h'),10:ord('z'),140:ord('H')}.get(self.step,255)
        if self.case in ('keys','swap'):
            return {1:ord('2'),5:ord('N'),15:ord('M'),25:ord('t'),60:ord('f'),100:ord('q')}.get(self.step,255)
        if self.case=='manual_pick':
            if self.step==1:return ord('2')
            if self.step==4:return ord('e')  # harus ditolak saat di atas
            if self.step in range(10,310,30):return ord('f')
            if self.step==320:return ord('e')
            if self.step>600:return ord('q')
            return 255
        if self.case not in ('mission','v7') and self.step>500:return ord('q')
        return {4:ord('z'),12:ord('b'),25:ord('1')}.get(self.step,255)

    def draw(self,view,arena,odom,link,mode,picks,message,route):
        self.log.append((mode,message))
        if mode=='HOME': self.seen_home=True
        if message.startswith(('BASE MERAH - cek posisi','HOME GMPC selesai')):
            assert np.linalg.norm(odom.pose[:2])<=.05
            assert self.cam==(1500 if self.case=='home' else 2000)
            assert picks==(3 if self.case in ('mission','v7') else 0)
            if self.case=='home': assert mode=='MANUAL'
            self.finish=True
        return view

    def run(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)
            folder=path/'preset_estimasi'
            folder.mkdir()
            arena={'gate_distance_m':dict(merah=.45),'gate_width_m':.45,
                   'robot_width_m':None,'approach_m':.40,'auto_exit':self.case in ('mission','v7')}
            (folder/'arena.json').write_text(json.dumps(arena))
            (folder/'zona_merah.json').write_text('{}')  # preset V7 lama diabaikan
            argv=['run','--color','merah','--encoder-log',str(path/'log')]
            if self.case=='swap': argv.append('--swap-tf')
            output=io.StringIO()
            with (patch.object(sys,'argv',argv), patch.object(est,'__file__',str(path/'mulai_estimasi.py')),
                  patch.object(r,'open_remote',lambda k:self),patch.object(r,'LatestStream',lambda url:self),
                  patch.object(r.Dashboard,'draw',self.draw),patch.object(r.time,'monotonic',lambda:self.now),
                  patch.object(r,'ManualKeys',lambda:fake_keys()),
                  patch.multiple(r.cv2,namedWindow=lambda *a:None,resizeWindow=lambda *a:None,
                        imshow=lambda *a:None,getWindowProperty=lambda *a:1,waitKey=self.key),
                  redirect_stdout(output)):
                assert est.main()==0,output.getvalue()
            assert (folder/'zona_merah.json').read_text()=='{}'
            assert not any(self.rate)
            assert self.step<=4000,(output.getvalue(),self.log[-4:])
        return self


Keys=r.ManualKeys
def fake_keys():
    k=Keys()
    k.user32=None
    return k


if __name__=='__main__':
    a=Sim('edge').run()
    assert len(a.picks)==1 and not a.moves
    print('Lulus warna di tepi zona pada satu frame, maju langsung dan minta grip')
    a=Sim('mission').run()
    assert a.finish and len(a.picks)==3 and a.events[-1]=='N'
    assert not a.moves,a.moves
    print('Lulus misi 3 balok, kamera tetap 2000 us dan GMPC kembali. INSERT (s)',np.round(a.durations,3))
    a=Sim('home').run()
    assert a.seen_home and a.finish and not a.events
    assert not any(m=='HOME' for m,_ in a.log[:135])
    print('Lulus H tanpa pickup dan tanpa video, kembali ke MANUAL. H sebelum Z ditolak.')
    for name in ['cancel','encoder_loss']:
        a=Sim(name).run()
        assert a.seen_home and not a.finish and a.log[-1][0]=='PAUSE'
        assert not a.events
        print('Lulus',name,a.log[-1])
