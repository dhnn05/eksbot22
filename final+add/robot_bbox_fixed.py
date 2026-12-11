"""
ROBOT FOLLOW BOUNDING BOX - PWM 0..255, maju default 178, pivot 140
Satu file Python, tanpa import file proyek lain.
Install: py -m pip install opencv-python numpy pyserial
Jalankan: py robot_bbox_fixed.py
Atur ESP_IP, SERIAL_PORT, TARGET_COLOR di bawah atau gunakan --url/--port/--color.
Preview tanpa motor: py robot_bbox_fixed.py --dry-run

Memerlukan kedua firmware FOLLOW_V4 dari paket ini.
Python -> USB ESP32 transmitter -> ESP-NOW -> robot.
Kamera memakai firmware stream terakhir. Tutup browser/preview lain.

C: buka/tutup kalibrasi (robot berhenti). P: simpan HSV saat kalibrasi.
G: saat pause, rekam balok di posisi pengambilan sebagai acuan berhenti.
B: konfirmasi lift ada di bawah dan lengan menghadap depan, lalu buka gripper.
1 / R: cari balok, dekati, dan ambil otomatis saat posisinya sesuai.
2: mode manual. W/A/S/D: maju/putar kiri/mundur/putar kanan. E: ambil manual.
[ / ]: turunkan/naikkan PWM maju dan putar. Tombol arah bisa ditahan/digabung.
Tahan I/K untuk naik/turun lift (lepas untuk berhenti). J/L: jepit/buka.
U/O: lengan depan/belakang (mode manual).
T/F: kamera naik/turun satu langkah (mode manual). Z: nol-kan tampilan encoder.
Space/X: stop roda dan batalkan pickup. Q: keluar.
Kalibrasi dapat disimpan sebagai JSON lokal otomatis; file JSON tidak wajib
untuk memulai. Angka HSV default harus disesuaikan dengan balok dan arena.
Gunakan --test-motors untuk langsung membuka mode manual.

Belum ada navigasi pulang, PID atau deteksi batas/robot lain. Encoder baru ditampilkan.
Setelah sudut kamera diubah, rekam ulang zona jepit dengan G.
Titik tengah bounding box menentukan arah. Pickup otomatis memakai posisi
horizontal, tepi bawah bounding box, dan luas relatif. Tekan 1 lagi untuk balok berikutnya.
Ukuran tampak hanya acuan berhenti, bukan jarak pasti. Home sewarna dapat
terdeteksi. Umur setelah frame diterima laptop bukan latency kamera total.
"""
import argparse
import json
import math
import os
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
PICKUP_ADVANCE_SECONDS = .50
NEAR_SPEED_FACTOR = .65
PICKUP_ALIGN_X = .08
PICKUP_ALIGN_Y = .06
STOP_METRIC = 'bbox_v2'
SEARCH_TIMEOUT = 10.0
SEARCH_TURN_TIME = .30
KEY_REPEAT_WINDOW = .25
WINDOW = 'Follow warna'
COMPONENT_KEYS = {
    ord('j'): ('J', 'Jepit'), ord('l'): ('L', 'Buka'),
    ord('u'): ('U', 'Lengan ke depan'), ord('o'): ('O', 'Lengan ke belakang'),
    ord('t'): ('T', 'Kamera naik'), ord('f'): ('F', 'Kamera turun'),
}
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


def pickup_metrics(target, width, height, stop):
    cx,_,area=bbox_geometry(target)
    _,y,_,h=target['bbox']
    return cx/width-stop['aim_x'], (y+h)/height-stop['aim_bottom'], area/(width*height)


def in_pickup_zone(metrics, stop):
    error_x,error_y,area=metrics
    return (abs(error_x)<=PICKUP_ALIGN_X and abs(error_y)<=PICKUP_ALIGN_Y
            and area>=stop['area_fraction'])


class ManualKeys:
    def __init__(self):
        self.keys = tuple(map(ord, 'wasdik'))
        self.until = {}
        self.blocked = False
        self.user32 = None
        if os.name == 'nt':
            import ctypes
            user32 = ctypes.windll.user32
            user32.FindWindowW.argtypes = [ctypes.c_wchar_p, ctypes.c_wchar_p]
            user32.FindWindowW.restype = ctypes.c_void_p
            user32.GetForegroundWindow.restype = ctypes.c_void_p
            user32.GetAsyncKeyState.argtypes = [ctypes.c_int]
            user32.GetAsyncKeyState.restype = ctypes.c_short
            self.user32 = user32

    def feed(self, key, now):
        if self.user32 is None and key in self.keys:
            self.until[key] = now + KEY_REPEAT_WINDOW

    def require_release(self):
        self.blocked = True

    def motion(self, now, speed, turn):
        if self.user32 is not None:
            window = self.user32.FindWindowW(None, WINDOW)
            if not window or self.user32.GetForegroundWindow() != window:
                self.require_release()
                return (0, 0), None
            pressed = [bool(self.user32.GetAsyncKeyState(key - 32) & 0x8000)
                       for key in self.keys]
        else:
            pressed = [now < self.until.get(key, 0) for key in self.keys]
        if self.blocked:
            self.blocked = any(pressed)
            return (0, 0), None
        w, a, s, d, up, down = pressed
        if up or down:
            lift = None if up and down else ('I' if up else 'K')
            return (0, 0), lift
        forward, rotate = w - s, d - a
        if not forward:
            return (rotate * turn, -rotate * turn), None
        slow = round(speed * .4)
        wheels = forward * (slow if rotate < 0 else speed), forward * (slow if rotate > 0 else speed)
        return wheels, None


def decide(target, width, height, stop, speed, turn, stable):
    if target is None or stable < 3:
        return 0,0,"WAIT TARGET"
    metrics=pickup_metrics(target,width,height,stop)
    error,error_y,area=metrics
    if in_pickup_zone(metrics,stop):
        return 0,0,"ARRIVED"
    if error_y>PICKUP_ALIGN_Y:
        return 0,0,"OVERSHOT"
    close=error_y>=-PICKUP_ALIGN_Y or area>=stop['area_fraction']
    if abs(error)>(PICKUP_ALIGN_X if close else .16):
        return (turn,-turn,"TURN RIGHT") if error>0 else (-turn,turn,"TURN LEFT")
    base=max(1,round(speed*(NEAR_SPEED_FACTOR if close or area>stop['area_fraction']*.5 else 1)))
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
                if link.readline().strip()==b'READY FOLLOW_V4':
                    link.write(b'M 0 0\n')
                    return link
        raise RuntimeError('Transmitter tidak merespons FOLLOW_V4. Upload sketch baru dan cek COM.')
    except Exception:
        link.close()
        raise


class RobotLink:
    def __init__(self, serial_port):
        self.serial = serial_port
        self.buffer = b''
        self.last_feedback = float('-inf')
        self.feedback = (0, 0, False)
        self.ticks = (0, 0)
        self.tick_zero = (0, 0)
        self.cam_us = 0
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
            elif len(parts) == 4 and parts[0] == b'ENC':
                try:
                    self.ticks = (int(parts[1]), int(parts[2]))
                    self.cam_us = int(parts[3])
                except ValueError:
                    pass
            elif parts and parts[0] in (b'ERR', b'READY'):
                error = line.decode(errors='replace')
                self.last_feedback = float('-inf')
        return error


def load_stop(path,color):
    if not path.exists(): return None
    data=json.loads(path.read_text())
    if data.get('color') != color: return None
    if data.get('metric') != STOP_METRIC:
        print('Acuan lama belum menyimpan posisi vertikal. Rekam ulang posisi jepit dengan G.')
        return None
    if not all(type(data.get(k)) in (int,float) and math.isfinite(data[k])
               for k in ('aim_x','aim_bottom','area_fraction')):
        raise ValueError('Kalibrasi berhenti tidak valid')
    if not (0<=data['aim_x']<=1 and 0<data['aim_bottom']<=1 and 0<data['area_fraction']<1):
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
        cv2.namedWindow(WINDOW,cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW,800,600)
        stream=LatestStream(args.url).start()
        frame=None;target=None;previous=None;stable=0;last_seq=-1
        last_send=0.;last_frame_time=None
        pending=None;request_due=0.;arrived_at=None;aligned_frames=0;search_started=None
        advance_until=None;advance_pwm=0
        mode='MANUAL' if args.test_motors else 'PAUSE'
        message='B posisi ambil | 1 autonomous | 2 manual'
        keys=ManualKeys()
        speed,turn=args.speed,args.turn
        print('1=autonomous | 2=manual (W/A/S/D, E=ambil) | B=posisi ambil')
        print('[ / ]=PWM turun/naik | Tahan I/K=lift | J/L=rahang | U/O=lengan')
        print('T/F=kamera naik/turun (manual) | Z=nol encoder')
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
                if armed or arrived_at is not None or advance_until is not None:
                    armed=False;arrived_at=None;advance_until=None
                    message='KAMERA TERPUTUS - tekan 1 untuk mulai lagi'
                    if link: link.send()
            left=right=0
            if mode=='MANUAL' and not calibrating:
                manual,lift=keys.motion(now,speed,turn)
            else:
                manual,lift=(0,0),None
            error=link.poll(now) if link else None
            if error:
                armed=False;pending=None;arrived_at=None;advance_until=None;keys.require_release()
                message='REMOTE RESET/ERROR - periksa terminal';print(error)
                link.send()
            elif link and not link.online(now) and (
                    armed or arrived_at is not None or advance_until is not None or
                    pending or any(manual) or lift):
                armed=False;pending=None;arrived_at=None;advance_until=None;keys.require_release()
                message='RADIO PUTUS - cek posisi gripper'
                print(message);link.send()
            elif pending:
                request_id,result,gripper_ready=link.feedback
                kind=pending[0]
                if kind in ('I','K') and lift!=kind:
                    pending=None;message='LIFT BERHENTI'
                    if any(manual): keys.require_release()
                    link.send()
                elif request_id==pending[1] and result==DONE:
                    if kind in ('B','P') and not gripper_ready:
                        message='GRIPPER BELUM SIAP - cek posisi lalu B'
                    elif kind=='B':
                        message='GRIPPER SIAP'
                    elif kind=='P':
                        message='PICKUP DONE - tekan 1 untuk balok berikutnya'
                    elif kind in ('T','F'):
                        message=f'KAMERA {link.cam_us} us - rekam ulang zona jepit (G) bila sudut berubah'
                    elif kind in ('I','K'):
                        message='BATAS LIFT 3,75 DETIK - lepas tombol'
                    else:
                        message='GERAK GRIPPER SELESAI'
                        if not gripper_ready: message+=' - cek posisi sebelum B'
                    keys.require_release()
                    print(message);pending=None
                elif (request_id==pending[1] and result in (REJECTED,ABORTED)) or now>=request_due:
                    pending=None;message=('KAMERA DITOLAK - tunggu gripper selesai' if kind in ('T','F')
                                          else 'GRIPPER BERHENTI - cek posisi lalu B')
                    keys.require_release()
                    print(message);link.send()
                elif request_id==pending[1] and result==RUNNING:
                    message='PICKUP BERJALAN - roda berhenti' if kind=='P' else 'GRIPPER BERGERAK - roda berhenti'
            elif advance_until is not None:
                if now>=advance_until:
                    advance_until=None
                    if link:
                        link.send()
                        pending=('P',link.new_request());request_due=now+40
                        message='RODA BERHENTI - minta pickup'
                    else:
                        message='DRY RUN - maju selesai, siap pickup'
                else:
                    left=right=advance_pwm
            elif arrived_at is not None:
                if now-arrived_at>=ALIGN_TIMEOUT:
                    arrived_at=None
                    message='POSISI AMBIL BELUM PAS - cek balok, lalu 1 atau kalibrasi G'
                    print(message)
                elif new_frame and fresh and item[1]>=arrived_at+WHEEL_SETTLE:
                    h,w=frame.shape[:2]
                    aligned=(target is not None and stable>=3 and
                             in_pickup_zone(pickup_metrics(target,w,h,stop),stop))
                    aligned_frames=aligned_frames+1 if aligned else 0
                    if aligned_frames>=3:
                        arrived_at=None
                        advance_until=now+PICKUP_ADVANCE_SECONDS
                        advance_pwm=max(1,round(speed*NEAR_SPEED_FACTOR))
                        left=right=advance_pwm
                        message='MAJU 0,5 DETIK SEBELUM JEPIT'
                        if link:
                            link.send(left,right)
                            last_send=now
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
                            left,right=turn,-turn
                else:
                    search_started=None
                    h,w=frame.shape[:2]
                    left,right,message=decide(target,w,h,stop,speed,turn,stable)
                    if message=='ARRIVED':
                        armed=False;arrived_at=now;aligned_frames=0
                        if link: link.send()
                        message='ARRIVED - verifikasi zona jepit'
                    elif message=='OVERSHOT':
                        armed=False
                        if link: link.send()
                        message='LEWAT ZONA JEPIT - cek jarak, tekan 2'
            elif lift:
                message='LIFT NAIK' if lift=='I' else 'LIFT TURUN'
                if link:
                    link.send()
                    pending=(lift,link.new_request());request_due=now+6
            elif any(manual):
                left,right=manual;message='MANUAL - arah roda'
            # Send from main vision loop only: a hung loop cannot renew commands.
            if now-last_send>=.05:
                if link:
                    link.send(left,right,pending)
                last_send=now
            if frame is not None and fresh:
                view=frame.copy()
                height,width=view.shape[:2]
                if stop:
                    aim_x,aim_bottom=stop['aim_x'],stop['aim_bottom']
                    x_min=max(0,round((aim_x-PICKUP_ALIGN_X)*width))
                    x_max=min(width-1,round((aim_x+PICKUP_ALIGN_X)*width))
                    y_min=max(0,round((aim_bottom-PICKUP_ALIGN_Y)*height))
                    y_max=min(height-1,round((aim_bottom+PICKUP_ALIGN_Y)*height))
                    cv2.rectangle(view,(x_min,y_min),(x_max,y_max),(255,255,0),1)
                    cv2.putText(view,'ZONA JEPIT',(x_min,max(10,y_min-4)),
                                cv2.FONT_HERSHEY_SIMPLEX,.32,(255,255,0),1)
                if target:
                    x,y,w,h=target['bbox'];cv2.rectangle(view,(x,y),(x+w-1,y+h-1),(0,255,0),2)
                    cx,_,_=bbox_geometry(target)
                    cv2.drawMarker(view,(round(cx),min(height-1,y+h)),(0,255,255),
                                   cv2.MARKER_CROSS,12,2)
                    detail=f'BOX {w}x{h}'
                    if stop:
                        error_x,error_y,area=pickup_metrics(target,width,height,stop)
                        detail=f'X {error_x:+.2f} Y {error_y:+.2f} luas {area:.3f}/{stop["area_fraction"]:.3f}'
                    cv2.putText(view,detail,(5,height-8),cv2.FONT_HERSHEY_SIMPLEX,.36,(255,255,255),1)
            else: view=np.zeros((240,320,3),np.uint8)
            status='PICKUP' if pending and pending[0]=='P' else mode
            label=('DRY ' if args.dry_run else '')+status+f' {args.color} L={left} R={right}'
            cv2.putText(view,label,(5,15),cv2.FONT_HERSHEY_SIMPLEX,.38,(255,255,255),1)
            cv2.putText(view,message,(5,33),cv2.FONT_HERSHEY_SIMPLEX,.32,(255,255,255),1)
            cv2.putText(view,f'PWM maju {speed} | putar {turn}  [ / ]',(5,50),
                        cv2.FONT_HERSHEY_SIMPLEX,.36,(255,255,255),1)
            if link:
                enc_l=link.ticks[0]-link.tick_zero[0];enc_r=link.ticks[1]-link.tick_zero[1]
                cv2.putText(view,f'ENC L {enc_l} R {enc_r} | KAM {link.cam_us}us  (Z=nol)',(5,66),
                            cv2.FONT_HERSHEY_SIMPLEX,.36,(255,255,255),1)
            cv2.imshow(WINDOW,view)
            if calibrating:
                sample=frame if fresh and frame is not None else np.zeros((240,320,3),np.uint8)
                preview,mask,res,_=process_frame(sample,limits)
                cv2.imshow('Kalibrasi',preview);cv2.imshow('mask',mask);cv2.imshow('res',res)
            key=cv2.waitKey(5)&0xff
            keys.feed(key,time.monotonic())
            if key in (ord('q'),27) or cv2.getWindowProperty(WINDOW,cv2.WND_PROP_VISIBLE)<1: break
            if key in (32,ord('x')):
                armed=False;pending=None;arrived_at=None;advance_until=None;message='BERHENTI'
                keys.require_release()
                if link: link.send()
            elif key==ord('2'):
                armed=False;pending=None;arrived_at=None;advance_until=None
                keys.require_release()
                mode='MANUAL';message='MANUAL - W/A/S/D, E ambil'
                if link: link.send()
            elif key in (ord('1'),ord('r')):
                if pending and pending[0]=='B':
                    message='Tunggu GRIPPER SIAP, lalu tekan 1'
                    continue
                if mode=='AUTO' and (armed or pending or arrived_at is not None or advance_until is not None):
                    continue
                interrupted_gripper=pending is not None
                mode='AUTO';pending=None;arrived_at=None;advance_until=None;search_started=None
                keys.require_release()
                if link: link.send()
                if interrupted_gripper:
                    message='GRIPPER DIBATALKAN - cek posisi lalu B'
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
                if pending or armed or calibrating or arrived_at is not None or advance_until is not None or any(manual) or lift:
                    print('Hentikan gerakan sebelum konfirmasi posisi ambil.')
                elif link and link.online(now):
                    pending=('B',link.new_request());request_due=now+8
                    message='MENGONFIRMASI POSISI AMBIL'
                elif args.dry_run:
                    message='DRY RUN - pratinjau tanpa robot'
                else:
                    message='RADIO BELUM TERHUBUNG'
            elif key==ord('z') and link:
                link.tick_zero=link.ticks;message='ENCODER DINOLKAN (titik base)'
            elif key in (ord('['),ord(']')) and not calibrating:
                step=10 if key==ord(']') else -10
                speed=max(1,min(255,speed+step));turn=max(1,min(255,turn+step))
                print(f'PWM maju {speed} | putar {turn}')
            elif pending or arrived_at is not None or advance_until is not None:
                continue
            elif key==ord('g') and not armed and not any(manual):
                if fresh and target and stable>=3:
                    cx,_,box_area=bbox_geometry(target)
                    _,y,_,h=target['bbox']
                    height,width=frame.shape[:2]
                    stop={'color':args.color,'metric':STOP_METRIC,'aim_x':cx/width,
                          'aim_bottom':(y+h)/height,'area_fraction':.85*box_area/(height*width)}
                    args.stop_config.write_text(json.dumps(stop,indent=2)+'\n')
                    message='Zona jepit tersimpan';print(message,stop)
                else: message='Perlu target stabil untuk G'
            elif key==ord('c'):
                armed=False
                keys.require_release()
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
            elif mode=='MANUAL' and not calibrating and key in COMPONENT_KEYS:
                kind,description=COMPONENT_KEYS[key]
                keys.require_release()
                if args.dry_run:
                    message=f'DRY RUN - {description}'
                elif not link.online(now):
                    message='RADIO BELUM TERHUBUNG'
                else:
                    link.send()
                    pending=(kind,link.new_request());request_due=now+8
                    message=description
            elif mode=='MANUAL' and not calibrating and key==ord('e'):
                keys.require_release()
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
