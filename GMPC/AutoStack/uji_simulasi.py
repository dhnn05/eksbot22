"""Uji tanpa ESP32. Nilai tick sintetis hanya untuk pengujian."""
from pathlib import Path
import tempfile
import json
import numpy as np
from navigation import Calibration, Odometry, GateRoute, Arena
from kalibrasi import pwm_rates, revolution_counts
from robot_bbox_fixed import RobotLink
from dashboard import Dashboard


class Port:
    def __init__(self):
        self.buf=b'ROBOT 9 2 1\nENC 120 44 0 100 -120 1500 2333 1300 500 70 -75 0 0\n'
        self.in_waiting=len(self.buf)

    def read(self,n):
        return self.buf[:n]

    def write(self,cmd):
        self.cmd=cmd


def simulate(cal,arena,start,outbound):
    odo=Odometry(cal)
    odo.update([(0,42,0,0,0,0.)])
    assert odo.set_base(0.)
    odo.pose[:]=start
    route=GateRoute(cal,0.,odo.pose,arena,outbound)
    ticks=np.zeros(2)
    crossing=[]
    for i in range(1,4501):
        cmd,done=route.update(odo,(i-1)*.02)
        if done:
            break
        ticks+=np.array(cmd[:2])*.02
        l,r=np.rint(ticks).astype(int)
        odo.update([(20*i,42,0,int(l),int(r),i*.02)])
        if abs(odo.pose[0]-arena.d)<.025:
            crossing.append(abs(odo.pose[1]))
    assert done and crossing and max(crossing)<arena.margin
    goal=np.array([arena.stage if outbound else 0.,0.])
    err=float(np.linalg.norm(odo.pose[:2]-goal))
    assert err<=.05
    print(arena.team,'keluar' if outbound else 'pulang',start,'galat akhir cm',round(err*100,2),'simpangan gerbang cm',round(max(crossing)*100,2))
    odo.update([(20*i,43,0,0,0,i*.02)])
    assert not odo.has_base


def main():
    folder=Path(__file__).resolve().parent
    hp=json.loads((folder/'kalibrasi_odometri.json').read_text())
    counts=revolution_counts((5000,5100),1.,hp)
    rows=[dict(pwm_l=140,pwm_r=140,mode='MANUAL',boot_id=42,epoch=0,board_ms=20*i,
               left_ticks=i*24,right_ticks=i*25) for i in range(120)]
    rates=pwm_rates(rows,140)
    assert rates==[1200.,1250.]
    hp.update(left_ticks_per_rev=counts[0],right_ticks_per_rev=counts[1],
              measured_pwm=140,left_ticks_per_second_at_pwm=rates[0],right_ticks_per_second_at_pwm=rates[1])
    with tempfile.TemporaryDirectory() as td:
        path=Path(td)/'uji.json'
        path.write_text(json.dumps(hp))
        c=Calibration(path)
    config=json.loads((folder/'arena.json').read_text())
    for team,d,pose in [('merah',.45,(1.9,.45,1.2)),('hijau',.50,(1.4,-.47,-2.)),('biru',.40,(1.8,0.,0.))]:
        a=Arena(dict(config,team=team,start_to_gate_m=d))
        simulate(c,a,(0,0,0),True)
        simulate(c,a,pose,False)
    link=RobotLink(Port())
    link.poll(0)
    assert link.feedback==(9,2,True) and link.ticks==(100,-120) and link.actuators[3:5]==(70,-75)
    link.send(pending=('N',10))
    assert link.serial.cmd==b'N 10\n'
    assert Dashboard().draw(np.zeros((240,320,3),np.uint8),a,None,link,'MANUAL',0,'test',None).shape==(600,1240,3)
    print('Lulus. Simulasi ideal, tanpa slip, inersia, beban motor dan latensi jaringan.')


if __name__=='__main__':
    main()
