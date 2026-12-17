"""Kalibrasi roda tanpa mengetahui rasio gearbox atau PPR motor."""
import argparse
import csv
import json
import math
import time
from pathlib import Path
from navigation import Calibration, signed_delta


def measure_roll(port):
    from robot_bbox_fixed import open_remote, RobotLink
    with open_remote(port) as ser:
        link=RobotLink(ser)
        def stationary():
            ser.reset_input_buffer()
            link.buffer=b''
            link.samples.clear()
            until=time.monotonic()+1.2
            while time.monotonic()<until:
                link.send()
                time.sleep(.04)
                link.poll(time.monotonic())
                if len(link.samples)>=12:
                    recent=link.samples[-12:]
                    if all(a[0][1:5]==recent[0][0][1:5] and a[2][3:5]==(0,0) for a in recent):
                        return recent[-1][0]
            raise ValueError('Sampel belum stabil. Cek radio, MAC dan pastikan roda diam.')
        input('Tandai titik awal poros roda. Roda diam, tekan Enter. ')
        first=stationary()
        input('Dorong lurus ke depan sejauh jarak ukur. Berhenti lalu tekan Enter. ')
        last=stationary()
        if first[1:3]!=last[1:3]:
            raise ValueError('ESP reset selama pengukuran')
        return tuple(signed_delta(last[i],first[i]) for i in (3,4))


def revolution_counts(ticks,metres,values):
    if not math.isfinite(metres) or metres<=0 or min(ticks)<=0:
        raise ValueError('Jarak dan tick maju harus positif. Cek kabel dan LEFT_SIGN/RIGHT_SIGN.')
    return [round(t*math.pi*values[side+'_diameter_m']/metres,3)
            for t,side in zip(ticks,('left','right'))]


def pwm_rates(rows,pwm):
    if not 1<=pwm<=185:
        raise ValueError('PWM pengukuran harus 1..185')
    runs=[]
    run=[]
    for row in rows:
        valid=int(row['pwm_l'])==int(row['pwm_r'])==pwm and row['mode']=='MANUAL'
        if run and (not valid or any(row[k]!=run[-1][k] for k in ('boot_id','epoch'))
                    or not 0<int(row['board_ms'])-int(run[-1]['board_ms'])<150):
            runs.append(run)
            run=[]
        if valid:
            run.append(row)
    runs.append(run)
    def duration(r):
        return int(r[-1]['board_ms'])-int(r[0]['board_ms']) if r else 0
    best=max(runs,key=duration)
    if duration(best)<1800:
        raise ValueError(f'Perlu W pada PWM {pwm} minimal 1,8 detik berturut-turut')
    steady=[r for r in best if int(r['board_ms'])-int(best[0]['board_ms'])>=650]
    rates=[round(signed_delta(int(steady[-1][k]),int(steady[0][k]))*1000/duration(steady),2)
           for k in ('left_ticks','right_ticks')]
    if min(rates)<=0 or max(rates)>12000:
        raise ValueError('Tick/s tidak valid. Periksa encoder dan tanda arah.')
    return rates


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',type=Path,default=Path(__file__).with_name('kalibrasi_odometri.json'))
    options=p.add_mutually_exclusive_group(required=True)
    options.add_argument('--port',help='Ukur tick saat didorong lurus')
    options.add_argument('--csv',type=Path,help='Gunakan log jalan manual untuk kalibrasi PWM')
    options.add_argument('--ticks',nargs=2,type=int,metavar=('KIRI','KANAN'),help='Delta tick maju sejumlah --putaran')
    p.add_argument('--jarak',type=float,help='Meter pengukuran lurus. Untuk --port default 1 m.')
    p.add_argument('--putaran',type=int,default=1)
    p.add_argument('--pwm',type=int,default=140)
    a=p.parse_args()
    values=json.loads(a.config.read_text())
    if a.csv:
        with a.csv.open(newline='',encoding='utf-8-sig') as f:
            rows=list(csv.DictReader(f))
            rates=pwm_rates(rows,a.pwm)
        if a.jarak is not None:
            if len({(r['boot_id'],r['epoch']) for r in rows})!=1:
                raise ValueError('ESP restart atau encoder reset. Ulangi uji lurus.')
            if any((int(r['pwm_l']),int(r['pwm_r'])) not in ((0,0),(a.pwm,a.pwm)) for r in rows):
                raise ValueError('Log tercampur perintah lain. Ulangi hanya dengan W.')
            seq=[int(r['pwm_l'])>0 for r in rows]
            if seq[0] or seq[-1] or sum(b and not a for a,b in zip(seq,seq[1:]))!=1:
                raise ValueError('Rekam satu kali jalan W dengan jeda diam sebelum dan sesudah.')
            ticks=[]
            for field in ('left_ticks','right_ticks'):
                if any(len({r[field] for r in chunk})!=1 for chunk in (rows[:8],rows[-8:])):
                    raise ValueError('Roda belum diam di awal/akhir log')
                ticks.append(signed_delta(int(rows[-1][field]),int(rows[0][field])))
            counts=revolution_counts(ticks,a.jarak,values)
            values['left_ticks_per_rev'],values['right_ticks_per_rev']=counts
            print('Tick/putaran kiri dan kanan',counts)
        values['measured_pwm']=a.pwm
        values['left_ticks_per_second_at_pwm'],values['right_ticks_per_second_at_pwm']=rates
        print('Tick/s kiri dan kanan',rates)
    else:
        if a.port:
            ticks=measure_roll(a.port)
            print('Delta tick kiri dan kanan',ticks)
            counts=revolution_counts(ticks,1. if a.jarak is None else a.jarak,values)
        else:
            if a.putaran<1 or min(a.ticks)<=0:
                p.error('Tick maju dan jumlah putaran harus positif')
            counts=[v/a.putaran for v in a.ticks]
        values['left_ticks_per_rev'],values['right_ticks_per_rev']=counts
        print('Tick/putaran roda kiri dan kanan',counts)
    temp=a.config.with_suffix('.tmp')
    temp.write_text(json.dumps(values,indent=2)+'\n')
    temp.replace(a.config)
    print('Disimpan ke',a.config)
    try:
        c=Calibration(a.config)
        print('Kalibrasi lengkap. Batas kecepatan GMPC',round(c.v_max,3),'m/s')
    except ValueError as e:
        print('Langkah berikutnya:',e)


if __name__=='__main__':
    main()
