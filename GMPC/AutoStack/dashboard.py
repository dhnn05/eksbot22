"""Laptop dashboard. Local coordinates in metres: forward is up, left is left."""
from collections import deque
import cv2
import time, math
import numpy as np


class Dashboard:
    def __init__(self):
        self.tilt_hint='F turun T naik'
        self.reset()
        self.speeds=deque(maxlen=250)

    def reset(self):
        self.trail=deque(maxlen=8000)
        self.picks=[]
        self.reference=[]

    def draw(self,view,arena,odom,link,mode,picks,message,route):
        panel=np.full((540,520,3),(37,29,22),np.uint8)
        def label(x,y,s,c=(230,232,236),scale=.47):
            cv2.putText(panel,str(s),(x,y),cv2.FONT_HERSHEY_SIMPLEX,scale,c,1,cv2.LINE_AA)
        def point(x,y):
            return round(260-y*125),round(368-x*125)
        label(14,23,f'{mode}  /  {picks} dari 3   |   '+('USB + RADIO' if link and link.online(time.monotonic()) else 'OFFLINE'),(95,218,244),.52)
        if arena:
            col={'merah':(70,70,230),'hijau':(70,200,80),'biru':(250,160,40)}[arena.team]
            d=arena.d
            for r in (1,.8):
                cv2.circle(panel,point(d+1,0),round(r*125),(97,81,70),1,cv2.LINE_AA)
            cv2.rectangle(panel,point(d,.35),point(d-.9,-.35),col,1)
            for y in (-arena.gate/2,arena.gate/2):
                cv2.line(panel,point(d-.08,y),point(d+.08,y),col,3)
            cv2.line(panel,point(0,0),point(arena.stage,0),(80,85,92),1)
            label(12,50,'Base '+arena.team,col)
        else:
            label(12,52,'Z di base, Y saat diam di gerbang')
        cv2.drawMarker(panel,point(0,0),(240,245,245),cv2.MARKER_CROSS,12,2)
        if route:
            self.reference=route.reference
        if odom and odom.has_base:
            x,y,a=odom.pose
            pt=point(x,y)
            if not self.trail or self.trail[-1]!=pt:
                self.trail.append(pt)
            while len(self.picks)<picks:
                self.picks.append(pt)
            for path,c in ((self.trail,(210,192,75)),([point(*p) for p in self.reference],(42,197,252))):
                if len(path)>1:
                    cv2.polylines(panel,[np.int32(path)],False,c,2,cv2.LINE_AA)
            for i,(px,py) in enumerate(self.picks,1):
                label(px+4,py-5,i,(155,248,156))
            cv2.circle(panel,pt,7,(238,245,248),-1)
            cv2.arrowedLine(panel,pt,point(x+.19*math.cos(a),y+.19*math.sin(a)),(134,233,78),2)
            label(12,397,f'X {x:+.3f} m   Y {y:+.3f} m   arah {math.degrees(a):+.1f} deg')
        else:
            label(12,397,'Pose belum aktif  |  kalibrasi dan tekan Z')
        label(12,418,'Jejak',(210,192,75))
        label(83,418,'Referensi GMPC',(42,197,252))
        label(260,418,'Nomor = siklus pickup')
        if link:
            door,grip,arm,l,r,phase,lift=link.actuators
            label(12,442,f'PWM {l:+d} / {r:+d}    Lift {lift}   Pickup {phase}   Pintu {door} us')
            label(12,463,f'Encoder {link.ticks[0]} / {link.ticks[1]}    L/R tick/s')
        if len(self.speeds)>1:
            values=np.array(self.speeds)
            for i,c in enumerate(((112,225,164),(237,157,93))):
                pts=np.column_stack((np.arange(len(values))*2+12,500-26*values[:,i]/max(100,np.abs(values).max())))
                cv2.polylines(panel,[np.int32(pts)],False,c,1)
        canvas=np.zeros((600,1240,3),np.uint8)
        scale=min(720/view.shape[1],540/view.shape[0])
        camera=cv2.resize(view,None,fx=scale,fy=scale)
        h,w=camera.shape[:2]
        canvas[(540-h)//2:(540-h)//2+h,(720-w)//2:(720-w)//2+w]=camera
        canvas[:540,720:]=panel
        cv2.putText(canvas,message,(16,565),cv2.FONT_HERSHEY_SIMPLEX,.60,(255,242,170),1,cv2.LINE_AA)
        cv2.putText(canvas,f'1 AUTO   2 MANUAL   Z base   Y gerbang   H pulang GMPC   B siap   G zona   M tutup N buka   {self.tilt_hint}   Space/X stop   Q keluar',(16,589),cv2.FONT_HERSHEY_SIMPLEX,.49,(190,190,190),1,cv2.LINE_AA)
        return canvas
