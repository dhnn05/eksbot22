"""Differential-drive odometry and SE(2) geometric MPC for return to base."""
import json
import math

import numpy as np
from scipy.optimize import Bounds, LinearConstraint, minimize

DT = .10
HORIZON = 8
ENCODER_TIMEOUT = .40
GOAL_RADIUS = .05
RETURN_TIMEOUT = 90.


def angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def signed_delta(a, b):
    return (a - b + 2**31) % 2**32 - 2**31


class Calibration:
    def __init__(self, path):
        values = json.loads(path.read_text())
        fields = ('left_diameter_m', 'right_diameter_m', 'wheelbase_m',
                  'left_ticks_per_rev', 'right_ticks_per_rev',
                  'left_ticks_per_second_at_pwm', 'right_ticks_per_second_at_pwm',
                  'measured_pwm')
        for name in fields:
            value = values.get(name)
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError(f'Isi {name} pada {path.name} dari hasil pengukuran')
        self.step = np.pi*np.array([values['left_diameter_m'], values['right_diameter_m']]) / [
            values['left_ticks_per_rev'], values['right_ticks_per_rev']]
        self.track = values['wheelbase_m']
        if values['measured_pwm'] > 185:
            raise ValueError('Gunakan PWM pengukuran antara 1 dan 185')
        self.pwm_per_tick = values['measured_pwm'] / np.array([
            values['left_ticks_per_second_at_pwm'], values['right_ticks_per_second_at_pwm']])
        self.max_rate = np.minimum(12000, 150 / self.pwm_per_tick)
        self.wheel_limit = self.max_rate*self.step
        self.mix = np.array([[1, -self.track/2], [1, self.track/2]])
        self.v_max = min(.12, float(min(self.wheel_limit)))
        self.w_max = min(1.2, float(min(self.wheel_limit))*2/self.track)

    def commands(self, u):
        rates = np.rint(np.clip((self.mix @ u) / self.step, -self.max_rate, self.max_rate)).astype(int)
        pwm = np.rint(rates*self.pwm_per_tick).astype(int)
        return (*map(int, rates), *map(int, pwm))


class Odometry:
    def __init__(self, calibration):
        self.calibration = calibration
        self.pose = np.zeros(3)
        self.sample = None
        self.last_seen = float('-inf')
        self.has_base = False
        self.fault = ''

    def fresh(self, now):
        return self.sample is not None and now-self.last_seen <= ENCODER_TIMEOUT

    def set_base(self, now):
        if not self.fresh(now):
            return False
        self.pose[:] = 0
        self.has_base = True
        self.fault = ''
        return True

    def update(self, samples):
        for stamp, boot, epoch, left, right, seen in samples:
            new = (stamp, boot, epoch, left, right)
            if self.sample is not None:
                prev_stamp, prev_boot, prev_epoch, prev_left, prev_right = self.sample
                dt_ms = (stamp-prev_stamp) % 2**32
                if boot!=prev_boot or epoch!=prev_epoch:
                    self.has_base=False
                    self.fault='Encoder direset atau ESP32 restart'
                elif not 0<dt_ms<2**31:
                    continue
                elif dt_ms>500:
                    self.has_base=False
                    self.fault='Jeda sampel encoder terlalu panjang'
                else:
                    delta=np.array([signed_delta(left,prev_left),signed_delta(right,prev_right)])
                    if np.any(np.abs(delta) > np.maximum(50, self.calibration.max_rate*3*dt_ms/1000)):
                        self.has_base=False
                        self.fault='Lonjakan tick encoder'
                    else:
                        ds_l,ds_r=self.calibration.step*delta
                        yaw=(ds_r-ds_l)/self.calibration.track
                        step=(ds_l+ds_r)/2*np.sinc(yaw/(2*np.pi))
                        middle=self.pose[2]+yaw/2
                        self.pose += (step*math.cos(middle),step*math.sin(middle),yaw)
                        self.pose[2]=angle(self.pose[2])
            self.sample=new
            self.last_seen=seen


def se2_error(reference, pose):
    """Log of reference pose inverse multiplied by the measured pose."""
    dx,dy=pose[:2]-reference[:2]
    c,s=math.cos(reference[2]),math.sin(reference[2])
    theta=angle(pose[2]-reference[2])
    half=theta/2
    diagonal=half/math.tan(half) if abs(theta)>1e-8 else 1.
    x,y=c*dx+s*dy,-s*dx+c*dy
    return np.array([diagonal*x+half*y,-half*x+diagonal*y,theta])


class GeometricMPC:
    def __init__(self, calibration):
        self.calibration=calibration
        self.wheel_rows=np.kron(np.eye(HORIZON),calibration.mix)
        self.wheel_limits=np.tile(calibration.wheel_limit,HORIZON)
        self.weights=np.array([60.,180.,12.])
        self.effort=np.tile([3.,.15],HORIZON)
        self.B=DT*np.array([[1.,0.],[0.,0.],[0.,1.]])

    def control(self, pose, reference, nominal, rotate):
        # e[k+1] = (I - dt ad(u_ref)) e[k] + dt B (u[k]-u_ref[k]).
        bias=se2_error(reference,pose)
        response=np.zeros((3,HORIZON*2))
        hessian=np.diag(self.effort)
        linear=np.zeros(HORIZON*2)
        for i,(v,w) in enumerate(nominal):
            A=np.eye(3)+DT*np.array([[0,w,0],[-w,0,v],[0,0,0]])
            bias=A@bias
            response=A@response
            response[:,2*i:2*i+2]+=self.B
            weighted=response.T*(self.weights*(3 if i==HORIZON-1 else 1))
            hessian+=weighted@response
            linear+=weighted@bias
        nominal=nominal.ravel()
        cap=self.calibration
        low=np.tile([0,-cap.w_max],HORIZON)-nominal
        high=np.tile([0 if rotate else cap.v_max,cap.w_max],HORIZON)-nominal
        feed=self.wheel_rows@nominal
        constraint=LinearConstraint(self.wheel_rows,-self.wheel_limits-feed,self.wheel_limits-feed)
        result=minimize(lambda z:.5*z@hessian@z+linear@z,np.zeros(HORIZON*2),
            jac=lambda z:hessian@z+linear,method='SLSQP',bounds=Bounds(low,high),
            constraints=[constraint],options={'maxiter':35,'ftol':1e-7})
        if not result.success or not np.all(np.isfinite(result.x)):
            raise RuntimeError('Optimasi GMPC gagal')
        return (nominal+result.x)[:2]


class Leg:
    def __init__(self, calibration, now, pose, goal, radius, axis=None):
        self.mpc=GeometricMPC(calibration)
        self.started=now
        self.last_stamp=None
        self.command=(0,0,0,0)
        self.goal=np.array(goal,dtype=float)
        self.radius=radius
        self.axis=axis
        self.origin=pose[:2]-self.goal
        self.heading=math.atan2(-self.origin[1],-self.origin[0])
        if axis is not None:
            self.origin[1]=0.
            self.heading=axis
        self.rotating=True
        self.stable=0

    def update(self, odom, now):
        if not odom.has_base or not odom.fresh(now):
            raise RuntimeError(odom.fault or 'Telemetri encoder terputus')
        if now-self.started>RETURN_TIMEOUT:
            raise RuntimeError('Batas waktu GMPC')
        stamp=odom.sample[0]
        if stamp==self.last_stamp:
            return self.command,False
        if self.last_stamp is not None and (stamp-self.last_stamp)%2**32<90:
            return self.command,False
        self.last_stamp=stamp
        pose=odom.pose.copy()
        pose[:2]-=self.goal
        distance=float(np.linalg.norm(pose[:2]))
        if distance<=self.radius:
            self.stable+=1
            self.command=(0,0,0,0)
            return self.command,self.stable>=3
        self.stable=0
        if self.axis is not None:
            if float(pose[:2] @ self.direction())>=0:
                raise RuntimeError('Melewati target koridor')
            if abs(angle(self.heading-pose[2]))>.40:
                self.rotating=True
        elif abs(angle(self.heading-pose[2]))>.50 or float(pose[:2] @ self.direction())>0:
            self.origin=pose[:2].copy()
            self.heading=math.atan2(-pose[1],-pose[0])
            self.rotating=True
        yaw=angle(self.heading-pose[2])
        if self.rotating and abs(yaw)<.07:
            self.rotating=False
        nominal=np.zeros((HORIZON,2))
        cap=self.mpc.calibration
        if self.rotating:
            ref=pose.copy()
            for i in range(HORIZON):
                w=float(np.clip(3*yaw,-.75*cap.w_max,.75*cap.w_max))
                nominal[i,1]=w
                yaw-=DT*w
        else:
            direction=self.direction()
            length=float(np.linalg.norm(self.origin))
            progress=float(np.clip((pose[:2]-self.origin)@direction,0,length))
            ref=np.r_[self.origin+progress*direction,self.heading]
            remaining=length-progress
            for i in range(HORIZON):
                v=min(.8*cap.v_max,2*remaining)
                nominal[i,0]=v
                remaining-=DT*v
        u=self.mpc.control(pose,ref,nominal,self.rotating)
        self.command=cap.commands(u)
        return self.command,False

    def direction(self):
        return np.array([math.cos(self.heading),math.sin(self.heading)])


class Arena:
    """Z sets the axle midpoint to (0,0), with +x through the team's gate."""
    def __init__(self, data):
        self.team = data['team']
        if self.team not in ('biru','merah','hijau'):
            raise ValueError('team harus biru, merah atau hijau')
        for name in ('start_to_gate_m','gate_width_m','approach_m'):
            n = data.get(name)
            if type(n) not in (int,float) or not math.isfinite(n) or n <= 0:
                raise ValueError(f'Isi {name} di arena.json dalam meter')
        self.d = data['start_to_gate_m']
        self.width = data['robot_width_m']
        self.gate = data['gate_width_m']
        if self.width is not None and (type(self.width) not in (float,int) or not math.isfinite(self.width) or self.width<=0):
            raise ValueError('Lebar robot tidak valid')
        self.margin = .03 if self.width is None else min(.045,(self.gate-self.width)/2-.015)
        if self.margin < .02:
            raise ValueError('Ruang gerbang terlalu sempit untuk toleransi program')
        self.stage = self.d + data['approach_m']
        self.auto_exit = data['auto_exit']
        if type(self.auto_exit)!=bool:
            raise ValueError('auto_exit harus true/false')


class GateRoute:
    """Go to a staging point, then follow the gate centre line to Z."""
    def __init__(self, calibration, now, pose, arena, outbound=False):
        self.arena=arena
        self.outbound=outbound
        self.started=now
        self.last_progress=now
        self.anchor=pose.copy()
        self.waypoints=[(arena.stage,0.)] if outbound else [(0.,0.)]
        if not outbound and pose[0]>arena.d+.10:
            self.waypoints.insert(0,(arena.stage,0.))
        self.reference=[tuple(pose[:2])]+self.waypoints.copy()
        self.leg=None
        self.calibration=calibration
        self.name='KELUAR' if outbound else 'PULANG'

    def update(self,odom,now):
        pose=odom.pose
        if not odom.has_base or not odom.fresh(now):
            raise RuntimeError('Pose atau telemetri hilang')
        if now-self.started>RETURN_TIMEOUT:
            raise RuntimeError('Waktu rute habis')
        if np.linalg.norm(pose[:2]-self.anchor[:2])>.008 or abs(angle(pose[2]-self.anchor[2]))>.05:
            self.anchor=pose.copy()
            self.last_progress=now
        if now-self.last_progress>3.:
            raise RuntimeError('Tidak bergerak, cek encoder dan motor')
        if self.leg is None:
            corridor=len(self.waypoints)==1
            axis=(0. if self.outbound else math.pi) if corridor else None
            self.name='KELUAR' if self.outbound else ('MASUK BASE' if corridor else 'KE DEPAN GERBANG')
            self.leg=Leg(self.calibration,now,pose,self.waypoints[0],
                         GOAL_RADIUS if corridor else min(.025,self.arena.margin*.7),axis)
        if self.leg.axis is not None:
            if abs(pose[1])>self.arena.margin:
                raise RuntimeError('Keluar garis tengah gerbang')
            if abs(pose[0]-self.arena.d)<.15 and abs(angle(self.leg.axis-pose[2]))>.18:
                raise RuntimeError('Arah di gerbang melenceng')
        elif pose[0]<self.arena.d+.075:
            raise RuntimeError('Terlalu dekat gerbang sebelum sejajar')
        command,done=self.leg.update(odom,now)
        if done:
            self.waypoints.pop(0)
            self.leg=None
            self.last_progress=now
        return command,not self.waypoints
