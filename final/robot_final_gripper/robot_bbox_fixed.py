"""
ROBOT FOLLOW BOUNDING BOX - PWM 0..255, maju default 178, pivot 140
Satu file Python, tanpa import file proyek lain.
Install: py -m pip install opencv-python numpy pyserial
Jalankan: py robot_bbox_fixed.py
Atur ESP_IP, SERIAL_PORT, TARGET_COLOR di bawah atau gunakan --url/--port/--color.
Preview tanpa motor: py robot_bbox_fixed.py --dry-run

Memerlukan kedua firmware FOLLOW_V2 dari paket ini.
Python -> USB ESP32 transmitter -> ESP-NOW -> robot.
Kamera memakai firmware stream terakhir. Tutup browser/preview lain.

C: buka/tutup kalibrasi (robot berhenti). P: simpan HSV saat kalibrasi.
G: saat pause, rekam balok di posisi pengambilan sebagai acuan berhenti.
B: konfirmasi lift ada di bawah dan lengan menghadap depan, lalu buka gripper.
1 / R: cari balok, dekati, dan ambil otomatis saat posisinya sesuai.
2: mode manual. W/A/S/D: maju/putar kiri/mundur/putar kanan. E: ambil manual.
Space/X: stop roda dan batalkan pickup. Q: keluar.
Kalibrasi dapat disimpan sebagai JSON lokal otomatis; file JSON tidak wajib
untuk memulai. Angka HSV default harus disesuaikan dengan balok dan arena.
Gunakan --test-motors untuk langsung membuka mode manual dengan pulsa WASD 150 ms.

Belum ada navigasi pulang, encoder/PID atau deteksi batas/robot lain.
Titik tengah bounding box menentukan arah. Luas bounding box menentukan
perlambatan dan berhenti. Tekan 1 lagi untuk balok berikutnya.
Ukuran tampak hanya acuan berhenti, bukan jarak pasti. Home sewarna dapat
terdeteksi. Umur setelah frame diterima laptop bukan latency kamera total.
"""
import argparse
import json
import math
import secrets
import threading
import time
import urllib.request
from pathlib import Path
import cv2
import numpy as np
import serial

ESP_IP = "192.168.0.167"
SERIAL_PORT = "COM7"
TARGET_COLOR = "biru"
STREAM_URL = f"http://{ESP_IP}/stream"
MIN_AREA = 100
CONFIG_FILE = Path(__file__).with_name("kalibrasi_warna.json")
DEFAULT_HSV = {
    "merah": [170, 10, 90, 255, 50, 255],
    "hijau": [35, 85, 70, 255, 40, 255],
    "biru": [92, 142, 57, 255, 50, 255],
}
SLIDERS = ["H min", "H max", "S min", "S max", "V min", "V max"]
RADIO_TIMEOUT = .8
WHEEL_SETTLE = .30
ALIGN_TIMEOUT = 2.0
PICKUP_ALIGN_X = .08
SEARCH_TIMEOUT = 10.0
SEARCH_TURN_TIME = .30
MANUAL_PULSE = .15
RUNNING, DONE, REJECTED, ABORTED = range(1, 5)

def read_exact(response, size):
    data = bytearray()
    while len(data) < size:
        chunk = response.read(size - len(data))
        if not chunk:
            raise EOFError("Stream berhenti di tengah frame")
        data.extend(chunk)
    return bytes(data)

def mjpeg_frames(response):
    """Parse multipart with Content-Length (firmware robot). urllib de-chunks HTTP.

    Limits keep damaged streams from causing unbounded allocation.
    Not a universal parser for cameras that omit Content-Length.
    """
    while True:
        for _ in range(32):
            line = response.readline(1025)
            if not line:
                raise EOFError("Stream kamera ditutup")
            if len(line) > 1024:
                raise ValueError("Baris multipart terlalu panjang")
            if line.startswith(b"--"):
                if line.strip().endswith(b"--"):
                    return
                break
        else:
            raise ValueError("Boundary MJPEG tidak ditemukan")
        headers = {}
        for _ in range(24):
            line = response.readline(1025)
            if not line or len(line) > 1024:
                raise ValueError("Header frame terputus/terlalu panjang")
            if not line.strip():
                break
            key, sep, value = line.partition(b":")
            if sep:
                headers[key.strip().lower()] = value.strip()
        else:
            raise ValueError("Header frame terlalu banyak")
        size = int(headers.get(b"content-length", b"0"))
        if not 4 <= size <= 2_000_000:
            raise ValueError("Content-Length frame hilang/tidak valid")
        payload = read_exact(response, size)
        if not payload.startswith(b"\xff\xd8") or not payload.endswith(b"\xff\xd9"):
            raise ValueError("Frame bukan JPEG lengkap")
        yield payload

class LatestStream:
    """Continuously drain ONE HTTP connection; retain only newest JPEG.

    received_at is laptop monotonic time after full frame reception. It is NOT
    camera exposure time, and frame age here is NOT end-to-end video latency.
    """
    def __init__(self, url):
        self.url = url
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.latest = None
        self.sequence = 0
        self.message = "Menghubungkan kamera..."
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()
        return self

    def snapshot(self):
        with self.lock:
            return self.latest, self.message

    def _run(self):
        while not self.stop_event.is_set():
            try:
                request = urllib.request.Request(self.url, headers={"Cache-Control": "no-cache"})
                # No proxy for local hotspot IP; socket read/connect timeout 2s.
                opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
                with opener.open(request, timeout=2) as response:
                    if "multipart/x-mixed-replace" not in response.headers.get("Content-Type", "").lower():
                        raise ValueError("URL bukan stream MJPEG. Gunakan /stream")
                    for jpeg in mjpeg_frames(response):
                        if self.stop_event.is_set():
                            return
                        with self.lock:
                            self.sequence += 1
                            self.latest = (self.sequence, time.monotonic(), jpeg)
                            self.message = "Stream aktif"
            except (OSError, ValueError, EOFError) as exc:
                with self.lock:
                    self.latest = None
                    self.message = f"Koneksi: {exc} | mencoba ulang..."
            self.stop_event.wait(0.6)

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=3)

def hsv_mask(hsv, limits):
    h_low, h_high, s_low, s_high, v_low, v_high = limits
    if h_low <= h_high:
        return cv2.inRange(hsv, (h_low, s_low, v_low), (h_high, s_high, v_high))
    # Circular hue, e.g. red 170..179 plus 0..10.
    return cv2.bitwise_or(
        cv2.inRange(hsv, (h_low, s_low, v_low), (179, s_high, v_high)),
        cv2.inRange(hsv, (0, s_low, v_low), (h_high, s_high, v_high)),
    )

def nothing(_):
    pass

def set_sliders(values):
    for name, value in zip(SLIDERS, values):
        cv2.setTrackbarPos(name, "Kalibrasi", value)

def read_sliders():
    values = [cv2.getTrackbarPos(name, "Kalibrasi") for name in SLIDERS]
    # H min > H max diperbolehkan: misalnya merah 170..179 + 0..10.
    # S/V tidak melingkar; naikkan max jika slider min melewatinya.
    for low, high in [(2, 3), (4, 5)]:
        if values[low] > values[high]:
            values[high] = values[low]
            cv2.setTrackbarPos(SLIDERS[high], "Kalibrasi", values[high])
    return values

def save_thresholds(thresholds, color, values):
    thresholds[color] = values[:]
    try:
        CONFIG_FILE.write_text(json.dumps(thresholds, indent=2) + "\n", encoding="utf-8")
        print(f"Tersimpan di {CONFIG_FILE.name}: {color} = {values}")
        return True
    except OSError as error:
        print(f"Gagal menyimpan konfigurasi: {error}")
        return False

def process_frame(frame, limits, min_area=MIN_AREA):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = hsv_mask(hsv, limits)
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    res = cv2.bitwise_and(frame, frame, mask=mask)
    preview = frame.copy()
    # EXTERNAL mencegah lubang pada satu objek dihitung sebagai balok kedua.
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    objects = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < min_area:
            continue
        moments = cv2.moments(contour)
        if not moments["m00"]:
            continue
        cx = int(moments["m10"] / moments["m00"])
        cy = int(moments["m01"] / moments["m00"])
        x, y, w, h = cv2.boundingRect(contour)
        objects.append({"x": cx, "y": cy, "area": round(area, 1), "bbox": [x, y, w, h]})
        cv2.drawContours(preview, [contour], -1, (0, 255, 0), 2)
        cv2.circle(preview, (cx, cy), 4, (255, 255, 255), -1)
    objects.sort(key=lambda item: item["area"], reverse=True)
    # Terbesar di gambar hanya kandidat, bukan pasti terdekat atau pasti balok.
    if objects:
        target = objects[0]
        cv2.circle(preview, (target["x"], target["y"]), 8, (0, 255, 255), 2)
    return preview, mask, res, objects

def iou(a,b):
    x,y,w,h=a; X,Y,W,H=b
    area=max(0,min(x+w,X+W)-max(x,X))*max(0,min(y+h,Y+H)-max(y,Y))
    return area/max(1,w*h+W*H-area)


def bbox_geometry(target):
    x,y,w,h=target['bbox']
    return x+(w-1)/2, y+(h-1)/2, w*h


def decide(target, width, height, stop, speed, turn, stable):
    if target is None or stable < 3:
        return 0,0,"WAIT TARGET"
    cx,cy,box_area=bbox_geometry(target)
    if box_area/(width*height) >= stop['area_fraction']:
        return 0,0,"ARRIVED"
    error=cx/width-stop['aim_x']
    if abs(error) > .16:
        return (turn,-turn,"TURN RIGHT") if error>0 else (-turn,turn,"TURN LEFT")
    base=round(speed*(.65 if box_area/(width*height) > stop['area_fraction']*.5 else 1))
    correction=round(error*speed*2.5) if abs(error)>.025 else 0
    return max(0,min(255,base+correction)),max(0,min(255,base-correction)),"APPROACH"


def open_remote(port):
    link=serial.Serial(port,115200,timeout=.1,write_timeout=.2)
    try:
        # Opening USB can reset ESP. HELLO only sends STOP, never movement.
        deadline=time.monotonic()+6
        while time.monotonic()<deadline:
            link.write(b'HELLO\n')
            for _ in range(3):
                if link.readline().strip()==b'READY FOLLOW_V2':
                    link.write(b'M 0 0\n')
                    return link
        raise RuntimeError('Transmitter tidak merespons FOLLOW_V2. Cek firmware dan COM.')
    except Exception:
        link.close()
        raise


class RobotLink:
    def __init__(self, serial_port):
        self.serial = serial_port
        self.buffer = b''
        self.last_feedback = float('-inf')
        self.feedback = (0, 0, False)
        self.request_id = secrets.randbelow(0xffffffff)

    def new_request(self):
        self.request_id = self.request_id % 0xffffffff + 1
        return self.request_id

    def online(self, now):
        return now - self.last_feedback <= RADIO_TIMEOUT

    def send(self, left=0, right=0, pending=None):
        if pending:
            kind, request_id = pending
            command = f'{kind} {request_id}\n'
        else:
            command = f'M {left} {right}\n'
        self.serial.write(command.encode('ascii'))

    def poll(self, now):
        if not self.serial.in_waiting:
            return None
        data = self.buffer + self.serial.read(min(self.serial.in_waiting, 2048))
        *lines, self.buffer = data.split(b'\n')
        if len(self.buffer) > 128:
            self.buffer = b''
        error = None
        for line in lines:
            parts = line.split()
            if len(parts) == 4 and parts[0] == b'ROBOT' and all(x.isdigit() for x in parts[1:]):
                request_id, result, ready = map(int, parts[1:])
                if request_id <= 0xffffffff and 0 <= result <= ABORTED and ready in (0, 1):
                    self.feedback = (request_id, result, bool(ready))
                    self.last_feedback = now
            elif parts and parts[0] in (b'ERR', b'READY'):
                error = line.decode(errors='replace')
                self.last_feedback = float('-inf')
        return error


def load_stop(path,color):
    if not path.exists(): return None
    data=json.loads(path.read_text())
    if data.get('color') != color: return None
    if data.get('metric') != 'bbox_v1':
        print('Acuan lama memakai kontur. Tekan G untuk kalibrasi bounding box ulang.')
        return None
    if not all(isinstance(data.get(k),(int,float)) and math.isfinite(data[k]) for k in ('aim_x','area_fraction')):
        raise ValueError('Kalibrasi berhenti tidak valid')
    if not (0<=data['aim_x']<=1 and 0<data['area_fraction']<1):
        raise ValueError('Kalibrasi berhenti di luar rentang')
    return data


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--url',default=STREAM_URL)
    ap.add_argument('--port',default=SERIAL_PORT,help='COM ESP32 USB transmitter, misalnya COM5')
    ap.add_argument('--color',choices=['merah','hijau','biru'],default=TARGET_COLOR)
    ap.add_argument('--config',type=Path,default=Path(__file__).with_name('kalibrasi_warna.json'))
    ap.add_argument('--stop-config',type=Path,default=Path(__file__).with_name('posisi_berhenti.json'))
    ap.add_argument('--speed',type=int,default=178)
    ap.add_argument('--turn',type=int,default=140)
    ap.add_argument('--dry-run',action='store_true',help='Preview keputusan tanpa koneksi motor')
    ap.add_argument('--test-motors',action='store_true',help='Buka program langsung di mode manual')
    args=ap.parse_args()
    if not args.dry_run and not args.port: ap.error('--port diperlukan, atau gunakan --dry-run')
    if not (1<=args.speed<=255 and 1<=args.turn<=255): ap.error('PWM harus 1..255')
    try:
        raw=json.loads(args.config.read_text()) if args.config.exists() else {k:v[:] for k,v in DEFAULT_HSV.items()}
        if not args.config.exists(): print('HSV default aktif. Tekan C untuk kalibrasi sebelum R.')
        limits=raw[args.color]
        if len(limits)!=6 or any(type(v) is not int for v in limits): raise ValueError('HSV harus 6 integer')
        h0,h1,s0,s1,v0,v1=limits
        if not(0<=h0<=179 and 0<=h1<=179 and 0<=s0<=s1<=255 and 0<=v0<=v1<=255): raise ValueError('Rentang HSV salah')
        stop=load_stop(args.stop_config,args.color)
    except (OSError,ValueError,KeyError,TypeError) as exc: ap.error(str(exc))
    link=stream=None
    armed=False
    calibrating=False
    global CONFIG_FILE
    CONFIG_FILE=args.config
    try:
        if not args.dry_run: link=RobotLink(open_remote(args.port))
        cv2.namedWindow('Follow warna',cv2.WINDOW_NORMAL)
        cv2.resizeWindow('Follow warna',800,600)
        stream=LatestStream(args.url).start()
        frame=None;target=None;previous=None;stable=0;last_seq=-1
        last_send=0.;last_frame_time=None;manual_until=0.;manual=(0,0)
        pending=None;request_due=0.;arrived_at=None;aligned_frames=0;search_started=None
        mode='MANUAL' if args.test_motors else 'PAUSE'
        message='B posisi ambil | 1 autonomous | 2 manual'
        manual_controls={
            ord('w'):(args.speed,args.speed), ord('s'):(-args.speed,-args.speed),
            ord('a'):(-args.turn,args.turn), ord('d'):(args.turn,-args.turn),
        }
        print('1=autonomous | 2=manual (W/A/S/D, E=ambil) | B=posisi ambil')
        print('G=rekam acuan stop | R=sama dengan 1')
        print('C=kalibrasi | P=simpan HSV | SPACE/X=stop | Q=keluar')
        while True:
            if calibrating:
                limits=read_sliders()
                raw[args.color]=limits[:]
                stable=0;previous=None
            item,stream_msg=stream.snapshot()
            now=time.monotonic()
            fresh=item is not None and now-item[1]<.20
            new_frame=False
            if fresh and item[0]!=last_seq:
                new=cv2.imdecode(np.frombuffer(item[2],np.uint8),cv2.IMREAD_COLOR)
                if new is None:
                    fresh=False
                else:
                    frame=new
                    new_frame=True
                    _,_,_,candidates=process_frame(frame,limits)
                    candidates.sort(key=lambda obj: obj['bbox'][2]*obj['bbox'][3],reverse=True)
                    if previous and candidates:
                        match=max(candidates,key=lambda c:iou(c['bbox'],previous['bbox']))
                        if iou(match['bbox'],previous['bbox'])>=.2:
                            target=match;stable+=1
                        else:
                            target=candidates[0];stable=1
                    else:
                        target=candidates[0] if candidates else None
                        stable=1 if target else 0
                    if last_frame_time is not None and item[1]-last_frame_time>.20: stable=1 if target else 0
                    previous=target;last_seq=item[0];last_frame_time=item[1]
            # Re-check freshness AFTER decoding/processing.
            now=time.monotonic()
            fresh=fresh and now-item[1]<.20 if item else False
            if not fresh:
                target=previous=None;stable=0
                if armed or arrived_at is not None:
                    armed=False;arrived_at=None
                    message='KAMERA TERPUTUS - tekan 1 untuk mulai lagi'
                    if link: link.send()
            left=right=0
            error=link.poll(now) if link else None
            if error:
                armed=False;manual_until=0;pending=None;arrived_at=None
                message='REMOTE RESET/ERROR - periksa terminal';print(error)
                link.send()
            elif link and (armed or arrived_at is not None or pending or now<manual_until) and not link.online(now):
                armed=False;manual_until=0;pending=None;arrived_at=None
                message='RADIO PUTUS - cek posisi gripper'
                print(message);link.send()
            elif pending:
                request_id,result,gripper_ready=link.feedback
                if request_id==pending[1] and result==DONE and gripper_ready:
                    message=('GRIPPER SIAP' if pending[0]=='B' else
                             'PICKUP DONE - tekan 1 untuk balok berikutnya')
                    print(message);pending=None
                elif (request_id==pending[1] and result in (REJECTED,ABORTED)) or now>=request_due:
                    pending=None;message='GRIPPER BERHENTI - cek posisi lalu B'
                    print(message);link.send()
                elif request_id==pending[1] and result==RUNNING:
                    message='PICKUP BERJALAN - roda berhenti'
            elif arrived_at is not None:
                if now-arrived_at>=ALIGN_TIMEOUT:
                    arrived_at=None
                    message='POSISI AMBIL BELUM PAS - cek balok, lalu 1 atau kalibrasi G'
                    print(message)
                elif new_frame and fresh and item[1]>=arrived_at+WHEEL_SETTLE:
                    h,w=frame.shape[:2]
                    if target and stable>=3:
                        cx,_,area=bbox_geometry(target)
                        aligned=(abs(cx/w-stop['aim_x'])<=PICKUP_ALIGN_X and
                                 area/(w*h)>=stop['area_fraction'])
                    else:
                        aligned=False
                    aligned_frames=aligned_frames+1 if aligned else 0
                    if aligned_frames>=3:
                        arrived_at=None
                        if link:
                            pending=('P',link.new_request());request_due=now+40
                            message='BALOK SEJAJAR - minta pickup'
                        else:
                            message='DRY RUN - posisi pickup sesuai'
            elif armed and stop and fresh and frame is not None:
                if target is None or stable < 3:
                    if search_started is None: search_started=now
                    elapsed=now-search_started
                    if elapsed>=SEARCH_TIMEOUT:
                        armed=False
                        message='KOTAK BELUM DITEMUKAN - tekan 1 untuk cari lagi'
                        if link: link.send()
                    elif target is not None:
                        message='CEK TARGET'
                    else:
                        message='MENCARI KOTAK'
                        if elapsed%(SEARCH_TURN_TIME+WHEEL_SETTLE)<SEARCH_TURN_TIME:
                            left,right=args.turn,-args.turn
                else:
                    search_started=None
                    h,w=frame.shape[:2]
                    left,right,message=decide(target,w,h,stop,args.speed,args.turn,stable)
                    if message=='ARRIVED':
                        armed=False;arrived_at=now;aligned_frames=0
                        if link: link.send()
                        message='ARRIVED - roda berhenti, cek posisi balok'
            elif mode=='MANUAL' and now<manual_until:
                left,right=manual;message='MANUAL - arah roda'
            # Send from main vision loop only: a hung loop cannot renew commands.
            if now-last_send>=.05:
                if link:
                    link.send(left,right,pending)
                last_send=now
            if frame is not None and fresh:
                view=frame.copy()
                if target:
                    x,y,w,h=target['bbox'];cv2.rectangle(view,(x,y),(x+w-1,y+h-1),(0,255,0),2)
                    cx,cy,box_area=bbox_geometry(target)
                    cv2.drawMarker(view,(round(cx),round(cy)),(0,255,255),cv2.MARKER_CROSS,12,2)
                    aim=stop['aim_x'] if stop else .5
                    cv2.line(view,(round(aim*view.shape[1]),round(cy)),(round(cx),round(cy)),(0,255,255),1)
                    detail=f'BOX {w}x{h} err={cx/view.shape[1]-aim:+.3f}'
                    cv2.putText(view,detail,(5,view.shape[0]-8),cv2.FONT_HERSHEY_SIMPLEX,.36,(255,255,255),1)
                if stop:
                    x=round(stop['aim_x']*view.shape[1]);cv2.line(view,(x,0),(x,view.shape[0]-1),(255,255,0),1)
            else: view=np.zeros((240,320,3),np.uint8)
            status='PICKUP' if pending and pending[0]=='P' else mode
            label=('DRY ' if args.dry_run else '')+status+f' {args.color} L={left} R={right}'
            cv2.putText(view,label,(5,15),cv2.FONT_HERSHEY_SIMPLEX,.38,(255,255,255),1)
            cv2.putText(view,message,(5,33),cv2.FONT_HERSHEY_SIMPLEX,.32,(255,255,255),1)
            cv2.imshow('Follow warna',view)
            if calibrating:
                sample=frame if fresh and frame is not None else np.zeros((240,320,3),np.uint8)
                preview,mask,res,_=process_frame(sample,limits)
                cv2.imshow('Kalibrasi',preview);cv2.imshow('mask',mask);cv2.imshow('res',res)
            key=cv2.waitKey(5)&0xff
            if key in (ord('q'),27) or cv2.getWindowProperty('Follow warna',cv2.WND_PROP_VISIBLE)<1: break
            if key in (32,ord('x')):
                armed=False;manual_until=0;pending=None;arrived_at=None;message='BERHENTI'
                if link: link.send()
            elif key==ord('2'):
                armed=False;manual_until=0;pending=None;arrived_at=None
                mode='MANUAL';message='MANUAL - W/A/S/D, E ambil'
                if link: link.send()
            elif key in (ord('1'),ord('r')):
                if pending and pending[0]=='B':
                    message='Tunggu GRIPPER SIAP, lalu tekan 1'
                    continue
                if mode=='AUTO' and (armed or pending or arrived_at is not None):
                    continue
                interrupted_pickup=pending is not None and pending[0]=='P'
                mode='AUTO';manual_until=0;pending=None;arrived_at=None;search_started=None
                if link: link.send()
                if interrupted_pickup:
                    message='PICKUP DIBATALKAN - cek posisi gripper lalu B'
                elif calibrating:
                    message='Tutup kalibrasi dengan C sebelum mulai'
                elif link and not link.online(now):
                    message='RADIO BELUM TERHUBUNG'
                elif link and not link.feedback[2]:
                    message='GRIPPER BELUM SIAP - cek posisi bawah/depan, lalu B'
                elif stop is None:
                    message='Rekam posisi ambil dengan G sebelum mulai'
                elif not fresh:
                    message='Tunggu kamera aktif, lalu tekan 1'
                else:
                    armed=True;message='AUTO - cari kotak'
            elif key==ord('b'):
                if pending or armed or calibrating or arrived_at is not None or now<manual_until:
                    print('Hentikan gerakan sebelum konfirmasi posisi ambil.')
                elif link and link.online(now):
                    pending=('B',link.new_request());request_due=now+8
                    message='MENGONFIRMASI POSISI AMBIL'
                elif args.dry_run:
                    message='DRY RUN - pratinjau tanpa robot'
                else:
                    message='RADIO BELUM TERHUBUNG'
            elif pending or arrived_at is not None:
                continue
            elif key==ord('g') and not armed and now>=manual_until:
                if fresh and target and stable>=3:
                    cx,cy,box_area=bbox_geometry(target)
                    stop={'color':args.color,'metric':'bbox_v1','aim_x':cx/frame.shape[1],
                          'area_fraction':.85*box_area/(frame.shape[0]*frame.shape[1])}
                    args.stop_config.write_text(json.dumps(stop,indent=2)+'\n')
                    message='Posisi stop tersimpan';print(message,stop)
                else: message='Perlu target stabil untuk G'
            elif key==ord('c'):
                armed=False;manual_until=0
                if link: link.send()
                calibrating=not calibrating
                stable=0;previous=None
                if calibrating:
                    cv2.namedWindow('Kalibrasi',cv2.WINDOW_NORMAL)
                    for name,maximum in zip(SLIDERS,[179,179,255,255,255,255]):
                        cv2.createTrackbar(name,'Kalibrasi',0,maximum,nothing)
                    set_sliders(limits)
                    message='KALIBRASI - P simpan, C selesai'
                else:
                    cv2.destroyWindow('Kalibrasi');cv2.destroyWindow('mask');cv2.destroyWindow('res')
                    message='1 autonomous | 2 manual'
            elif key==ord('p') and calibrating:
                save_thresholds(raw,args.color,limits)
            elif mode=='MANUAL' and not calibrating and key in manual_controls:
                if link and not link.online(now):
                    message='RADIO BELUM TERHUBUNG'
                else:
                    manual=manual_controls[key]
                    manual_until=time.monotonic()+MANUAL_PULSE
                    message='MANUAL - arah roda'
            elif mode=='MANUAL' and not calibrating and key==ord('e'):
                manual_until=0
                if link: link.send()
                if args.dry_run:
                    message='DRY RUN - pickup manual'
                elif not link.online(now):
                    message='RADIO BELUM TERHUBUNG'
                elif not link.feedback[2]:
                    message='GRIPPER BELUM SIAP - cek posisi bawah/depan, lalu B'
                else:
                    pending=('P',link.new_request());request_due=now+40
                    message='MANUAL - minta pickup'
    except (OSError,ValueError,RuntimeError,serial.SerialException,cv2.error) as exc:
        print('Berhenti:',exc)
        return 1
    except KeyboardInterrupt: pass
    finally:
        if link:
            try: link.send()
            except (OSError,serial.SerialException): pass
            link.serial.close()
        if stream: stream.close()
        try: cv2.destroyAllWindows()
        except cv2.error: pass
    return 0

if __name__=='__main__': raise SystemExit(main())
