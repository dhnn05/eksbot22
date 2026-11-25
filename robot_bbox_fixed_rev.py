"""
ROBOT SEMI-AUTONOMOUS - kamera -> laptop -> ESP-NOW -> robot (roda + lift + gripper)
Satu file Python. Install: py -m pip install opencv-python numpy pyserial
Jalankan : py robot_bbox_fixed.py --port COM7 --url http://<IP-kamera>/stream --color biru
Preview tanpa motor/robot: py robot_bbox_fixed.py --dry-run

Butuh firmware FOLLOW_V2: remote_sender.ino (transmitter USB) dan robot_receiver.ino
(robot: roda + lift + gripper). Firmware V1 lama tidak kompatibel.

MODE (pilih dengan tombol, robot selalu berhenti saat ganti mode)
  1 = MANUAL : WASD tahan tombol untuk menyetir, tombol gripper aktif.
  2 = AUTO   : robot mengikuti balok sesuai warna, lalu AMBIL otomatis.

TOMBOL MANUAL
  W/A/S/D  maju/kiri/mundur/kanan (kombinasi W+A, W+D, S+A, S+D = belok melengkung)
  [ ]      kecepatan manual turun/naik (langkah 10)
  I / K    lift naik / turun (pulsa 200 ms per tekan)
  J / L    penjepit jepit / buka
  U / O    lengan depan / belakang
  B        BAWAH_OK: konfirmasi lift di posisi ambil dan lengan menghadap depan
  T        AMBIL: satu siklus ambil dan simpan ke storage (sekitar 30 detik)
TOMBOL AUTO
  R        mulai AUTO (perlu acuan G, target stabil, link robot, posisi ambil siap)
  WASD     ambil alih: AUTO berhenti dan kembali ke MANUAL (kecuali saat siklus AMBIL)
SEMUA MODE
  C kalibrasi HSV (robot berhenti) | P simpan HSV saat kalibrasi
  G rekam acuan berhenti (saat tidak AUTO, balok di posisi ambil, target stabil)
  Space/X  STOP: roda berhenti dan siklus gripper dibatalkan (posisi ambil wajib dicek ulang)
  Q/Esc    keluar (roda berhenti; siklus gripper yang sedang jalan dilanjutkan robot)

Alur AUTO: ikuti balok -> ARRIVED -> kirim AMBIL -> tunggu robot selesai -> cari balok
berikutnya, sampai --max-picks tercapai. Roda dikunci selama siklus AMBIL (juga di firmware).
Posisi lift dihitung dari timer, bukan sensor: setelah STOP atau lift manual,
kirim BAWAH_OK lagi setelah memeriksa posisi fisik.
Keamanan: link robot dipantau lewat status ESP-NOW; AUTO tidak mau mulai tanpa status.
"""
import argparse
import json
import math
import os
import threading
import time
import urllib.request
from pathlib import Path
import cv2
import numpy as np
import serial

ESP_IP = "10.231.130.145"
SERIAL_PORT = "COM5"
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


# ===================== Bagian baru: kontrol, mode, gripper =====================
WINDOW = "Follow warna"
LINK_TIMEOUT = 1.0          # detik tanpa status robot -> link dianggap putus
PICK_REQUEST_TIMEOUT = 2.5  # AMBIL harus dimulai robot dalam waktu ini
PICK_ACTIVE_TIMEOUT = 75.0  # siklus normal sekitar 30 detik (hitungan dari timer firmware)
HOLD_FALLBACK = 0.25        # dipakai hanya bila status tombol asli tidak tersedia
FLAG_PICKUP_READY = 16
PICKUP_NAMES = ["IDLE", "CLOSE_GRIP", "RAISE_PICK", "ROTATE_BACK", "OPEN_GRIP",
                "ROTATE_FRONT", "OPEN_FRONT", "LOWER_HOME"]
FONT = cv2.FONT_HERSHEY_SIMPLEX


class Keys:
    """Status tombol WASD. Di Windows memakai status tombol asli (tahan/lepas) dan hanya
    saat jendela video aktif. Selain itu memakai pengulangan tombol dengan masa tahan pendek."""
    VK = {"w": 0x57, "a": 0x41, "s": 0x53, "d": 0x44}

    def __init__(self, window):
        self.window = window
        self.until = {}
        self.user32 = None
        if os.name == "nt":
            try:
                import ctypes
                u = ctypes.windll.user32
                u.FindWindowW.argtypes = [ctypes.c_wchar_p, ctypes.c_wchar_p]
                u.FindWindowW.restype = ctypes.c_void_p
                u.GetForegroundWindow.restype = ctypes.c_void_p
                u.GetAsyncKeyState.argtypes = [ctypes.c_int]
                u.GetAsyncKeyState.restype = ctypes.c_short
                self.user32 = u
            except (AttributeError, OSError):
                self.user32 = None

    def feed(self, ch, now):
        if ch in self.VK:
            self.until[ch] = now + HOLD_FALLBACK

    def down(self, ch, now):
        if self.user32 is not None:
            hwnd = self.user32.FindWindowW(None, self.window)
            if hwnd:
                return (self.user32.GetForegroundWindow() == hwnd and
                        bool(self.user32.GetAsyncKeyState(self.VK[ch]) & 0x8000))
        return now < self.until.get(ch, 0.0)


def manual_drive(keys, now, speed, turn):
    """WASD -> (kiri, kanan) PWM. Positif = maju. Putar di tempat memakai 'turn'."""
    fwd = int(keys.down("w", now)) - int(keys.down("s", now))
    rot = int(keys.down("d", now)) - int(keys.down("a", now))
    if fwd == 0 and rot == 0:
        return 0, 0
    if fwd == 0:
        return rot * turn, -rot * turn
    slow = round(speed * 0.4)
    if rot > 0:
        return fwd * speed, fwd * slow
    if rot < 0:
        return fwd * slow, fwd * speed
    return fwd * speed, fwd * speed


class LinkReader:
    """Membaca baris dari transmitter tanpa memblokir loop video."""
    def __init__(self, link):
        self.link = link
        self.buf = bytearray()

    def lines(self):
        if not self.link.in_waiting:
            return []
        self.buf += self.link.read(min(self.link.in_waiting, 2048))
        if len(self.buf) > 8192:
            self.buf.clear()
            return ["ERR buffer serial penuh"]
        parts = self.buf.split(b"\n")
        self.buf = bytearray(parts[-1])
        return [p.decode(errors="replace").strip() for p in parts[:-1] if p.strip()]


def text_block(img, lines, x, y0, dy=18, scale=0.5):
    for i, text in enumerate(lines):
        y = y0 + i * dy
        cv2.putText(img, text, (x, y), FONT, scale, (0, 0, 0), 3)
        cv2.putText(img, text, (x, y), FONT, scale, (255, 255, 255), 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--url', default=STREAM_URL)
    ap.add_argument('--port', default=SERIAL_PORT, help='COM ESP32 USB transmitter, misalnya COM7')
    ap.add_argument('--color', choices=['merah', 'hijau', 'biru'], default=TARGET_COLOR)
    ap.add_argument('--config', type=Path, default=Path(__file__).with_name('kalibrasi_warna.json'))
    ap.add_argument('--stop-config', type=Path, default=Path(__file__).with_name('posisi_berhenti.json'))
    ap.add_argument('--speed', type=int, default=178, help='PWM maju (AUTO dan awal MANUAL)')
    ap.add_argument('--turn', type=int, default=140, help='PWM putar di tempat')
    ap.add_argument('--mode', choices=['manual', 'auto'], default='manual')
    ap.add_argument('--max-picks', type=int, default=3, help='AUTO berhenti setelah sekian balok (sesuaikan kapasitas storage)')
    ap.add_argument('--no-gripper', action='store_true', help='Nonaktifkan gripper: AUTO berhenti di ARRIVED seperti versi lama')
    ap.add_argument('--dry-run', action='store_true', help='Tanpa koneksi motor; robot dan siklus AMBIL disimulasikan')
    args = ap.parse_args()
    if not args.dry_run and not args.port: ap.error('--port diperlukan, atau gunakan --dry-run')
    if not (1 <= args.speed <= 255 and 1 <= args.turn <= 255): ap.error('PWM harus 1..255')
    if args.max_picks < 1: ap.error('--max-picks minimal 1')
    try:
        raw = json.loads(args.config.read_text()) if args.config.exists() else {k: v[:] for k, v in DEFAULT_HSV.items()}
        if not args.config.exists(): print('HSV default aktif. Tekan C untuk kalibrasi sebelum R.')
        limits = raw[args.color]
        if len(limits) != 6 or any(type(v) is not int for v in limits): raise ValueError('HSV harus 6 integer')
        h0, h1, s0, s1, v0, v1 = limits
        if not (0 <= h0 <= 179 and 0 <= h1 <= 179 and 0 <= s0 <= s1 <= 255 and 0 <= v0 <= v1 <= 255): raise ValueError('Rentang HSV salah')
        stop = load_stop(args.stop_config, args.color)
    except (OSError, ValueError, KeyError, TypeError) as exc: ap.error(str(exc))
    gripper = not args.no_gripper
    link = reader = stream = None
    armed = False
    calibrating = False
    mode = args.mode.upper()
    m_speed, m_turn = args.speed, args.turn
    keys = Keys(WINDOW)
    robot = {'pickup': 0, 'flags': FLAG_PICKUP_READY if args.dry_run else 0, 'seen': None}
    pick_phase = None      # None | 'REQUEST' | 'ACTIVE'
    pick_t0 = 0.
    sim_end = None
    picks = 0
    moved_since_pick = True   # False sejak AMBIL selesai sampai roda bergerak lagi
    fail_streak = 0
    global CONFIG_FILE
    CONFIG_FILE = args.config

    def send_cmd(name, param=None):
        text = f'C {name}' + (f' {param}' if param is not None else '')
        if link: link.write((text + '\n').encode())
        else: print('DRY', text)

    def request_pick(now):
        nonlocal pick_phase, pick_t0, sim_end
        send_cmd('AMBIL')
        pick_phase = 'REQUEST'; pick_t0 = now
        if args.dry_run:
            robot['pickup'] = 1; sim_end = now + 3.

    def stop_everything():
        nonlocal armed, pick_phase
        armed = False; pick_phase = None
        if link:
            link.write(b'M 0 0\n')
        send_cmd('STOP')

    try:
        if not args.dry_run:
            link = open_remote(args.port)
            link.reset_input_buffer()
            reader = LinkReader(link)
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, 800, 600)
        stream = LatestStream(args.url).start()
        frame = None; target = None; previous = None; stable = 0; last_seq = -1
        last_send = 0.; last_frame_time = None
        message = 'MANUAL - WASD jalan. Tekan 2 untuk AUTO' if mode == 'MANUAL' else 'AUTO - G acuan, R mulai'
        print('1=manual 2=auto | WASD jalan | R=mulai auto | G=acuan | C=kalibrasi | SPACE/X=stop | Q=keluar')
        print('Satu stream saja. Status robot (link) dibaca dari transmitter; READY hanya mengonfirmasi USB.')
        while True:
            now = time.monotonic()
            if calibrating:
                limits = read_sliders()
                raw[args.color] = limits[:]
                stable = 0; previous = None
            # ---- status dari transmitter/robot
            if reader:
                for ln in reader.lines():
                    parts = ln.split()
                    if len(parts) == 3 and parts[0] == 'S':
                        try:
                            robot['pickup'] = int(parts[1]); robot['flags'] = int(parts[2]); robot['seen'] = now
                        except ValueError:
                            pass
                    elif ln.startswith('ERR') or ln.startswith('READY'):
                        link.write(b'M 0 0\n'); armed = False; pick_phase = None
                        message = 'REMOTE RESET/ERROR - periksa terminal'; print(ln)
            if args.dry_run:
                robot['seen'] = now
                if sim_end is not None and now >= sim_end:
                    robot['pickup'] = 0; sim_end = None
            link_ok = args.dry_run or (robot['seen'] is not None and now - robot['seen'] < LINK_TIMEOUT)
            pickup_state = robot['pickup']
            pickup_ready = bool(robot['flags'] & FLAG_PICKUP_READY)
            # ---- video
            item, stream_msg = stream.snapshot()
            fresh = item is not None and now - item[1] < .20
            if fresh and item[0] != last_seq:
                new = cv2.imdecode(np.frombuffer(item[2], np.uint8), cv2.IMREAD_COLOR)
                if new is None:
                    fresh = False
                else:
                    frame = new
                    _, _, _, candidates = process_frame(frame, limits)
                    candidates.sort(key=lambda obj: obj['bbox'][2] * obj['bbox'][3], reverse=True)
                    if previous and candidates:
                        match = max(candidates, key=lambda c: iou(c['bbox'], previous['bbox']))
                        if iou(match['bbox'], previous['bbox']) >= .2:
                            target = match; stable += 1
                        else:
                            target = candidates[0]; stable = 1
                    else:
                        target = candidates[0] if candidates else None
                        stable = 1 if target else 0
                    if last_frame_time is not None and item[1] - last_frame_time > .20: stable = 1 if target else 0
                    previous = target; last_seq = item[0]; last_frame_time = item[1]
            # Re-check freshness AFTER decoding/processing.
            fresh = fresh and time.monotonic() - item[1] < .20 if item else False
            if not fresh:
                target = previous = None; stable = 0
                if armed and pick_phase is None: armed = False; message = 'STREAM STALE - tekan R untuk mulai lagi'
            # ---- siklus AMBIL (dipantau di semua mode)
            if pick_phase == 'REQUEST':
                if pickup_state != 0:
                    pick_phase = 'ACTIVE'; pick_t0 = now
                elif now - pick_t0 > PICK_REQUEST_TIMEOUT:
                    pick_phase = None; armed = False
                    message = 'AMBIL tidak dimulai robot (cek posisi ambil, tekan B, dan link)'
            elif pick_phase == 'ACTIVE':
                if pickup_state == 0 and link_ok:
                    pick_phase = None; picks += 1; moved_since_pick = False
                    target = previous = None; stable = 0
                    message = f'PICKUP selesai ({picks}/{args.max_picks})'
                    if mode == 'AUTO' and armed and picks >= args.max_picks:
                        armed = False; message = f'AUTO selesai: {picks} balok. R untuk mulai lagi'
                elif now - pick_t0 > PICK_ACTIVE_TIMEOUT:
                    stop_everything(); message = 'PICKUP timeout - STOP. Periksa posisi lalu B'
                else:
                    message = f'PICKUP {PICKUP_NAMES[min(pickup_state, 7)]} - roda terkunci'
            # ---- ambil alih: tombol WASD saat AUTO berjalan
            drive_pressed = (not calibrating) and any(keys.down(c, now) for c in 'wasd')
            if mode == 'AUTO' and armed and pick_phase is None and drive_pressed:
                armed = False; mode = 'MANUAL'; message = 'TAKEOVER - mode MANUAL'
            # ---- keputusan gerak roda
            left = right = 0
            if pick_phase is not None or calibrating:
                pass
            elif mode == 'MANUAL':
                left, right = manual_drive(keys, now, m_speed, m_turn)
            elif armed and stop and fresh and frame is not None:
                h, w = frame.shape[:2]
                left, right, message = decide(target, w, h, stop, args.speed, args.turn, stable)
                if left or right: moved_since_pick = True
                if message == 'ARRIVED':
                    left = right = 0
                    if not gripper:
                        armed = False; message = 'ARRIVED - berhenti; R untuk mulai lagi'
                    else:
                        # ARRIVED tanpa sempat bergerak sejak AMBIL terakhir = balok yang sama masih di sana.
                        fail_streak = fail_streak + 1 if not moved_since_pick else 0
                        if fail_streak >= 2:
                            armed = False; message = 'Balok masih terdeteksi di posisi ambil setelah AMBIL - berhenti'
                        elif not pickup_ready:
                            armed = False; message = 'ARRIVED tapi posisi ambil belum siap - berhenti'
                        else:
                            request_pick(now); message = 'ARRIVED - AMBIL dikirim'
            # Send from main vision loop only: a hung loop cannot renew commands.
            if now - last_send >= .05:
                if link:
                    link.write(f'M {left} {right}\n'.encode())
                last_send = now
            # ---- tampilan
            if frame is not None and fresh:
                view = frame.copy()
                if target:
                    x, y, w, h = target['bbox']; cv2.rectangle(view, (x, y), (x + w - 1, y + h - 1), (0, 255, 0), 2)
                    cx, cy, box_area = bbox_geometry(target)
                    cv2.drawMarker(view, (round(cx), round(cy)), (0, 255, 255), cv2.MARKER_CROSS, 12, 2)
                    aim = stop['aim_x'] if stop else .5
                    cv2.line(view, (round(aim * view.shape[1]), round(cy)), (round(cx), round(cy)), (0, 255, 255), 1)
                if stop:
                    x = round(stop['aim_x'] * view.shape[1]); cv2.line(view, (x, 0), (x, view.shape[0] - 1), (255, 255, 0), 1)
            else: view = np.zeros((240, 320, 3), np.uint8)
            view = cv2.resize(view, None, fx=2, fy=2, interpolation=cv2.INTER_LINEAR)
            state = 'AUTO-ON' if armed else ('MANUAL' if mode == 'MANUAL' else 'AUTO-diam')
            head = ('DRY ' if args.dry_run else '') + f'{mode} | {state} | {args.color} L={left} R={right}'
            robot_line = (f"ROBOT {'OK' if link_ok else 'TIDAK ADA LINK'}"
                          f" | pickup={PICKUP_NAMES[min(pickup_state, 7)]} | picks={picks}/{args.max_picks}"
                          f" | pos-ambil={'SIAP' if pickup_ready else 'belum'}")
            if calibrating: legend = ['KALIBRASI - P simpan, C selesai']
            elif mode == 'MANUAL':
                legend = ['WASD jalan  [ ] speed  SPACE stop  2 auto  G acuan  C kalibrasi',
                          'I/K lift  J/L jepit/buka  U/O lengan  B pos-ambil  T ambil']
            else:
                legend = ['R mulai  G acuan  C kalibrasi  SPACE stop  1 manual',
                          'WASD = ambil alih (kembali ke manual)']
            text_block(view, [head, message, robot_line], 6, 18)
            text_block(view, legend, 6, view.shape[0] - 28)
            cv2.imshow(WINDOW, view)
            if calibrating:
                sample = frame if fresh and frame is not None else np.zeros((240, 320, 3), np.uint8)
                preview, mask, res, _ = process_frame(sample, limits)
                cv2.imshow('Kalibrasi', preview); cv2.imshow('mask', mask); cv2.imshow('res', res)
            # ---- tombol
            k = cv2.waitKey(5) & 0xff
            ch = chr(k).lower() if 32 <= k < 127 else ''
            keys.feed(ch, time.monotonic())
            if k in (ord('q'), 27) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1: break
            if k in (32, ord('x')):
                stop_everything(); message = 'STOP - posisi ambil wajib dicek, lalu B'
            elif ch in ('1', '2'):
                armed = False
                if link: link.write(b'M 0 0\n')
                mode = 'MANUAL' if ch == '1' else 'AUTO'
                message = 'MANUAL - WASD jalan' if mode == 'MANUAL' else 'AUTO - G acuan, R mulai'
            elif ch == 'c':
                armed = False
                if link: link.write(b'M 0 0\n')
                calibrating = not calibrating
                stable = 0; previous = None
                if calibrating:
                    cv2.namedWindow('Kalibrasi', cv2.WINDOW_NORMAL)
                    for name, maximum in zip(SLIDERS, [179, 179, 255, 255, 255, 255]):
                        cv2.createTrackbar(name, 'Kalibrasi', 0, maximum, nothing)
                    set_sliders(limits)
                    message = 'KALIBRASI - P simpan, C selesai'
                else:
                    cv2.destroyWindow('Kalibrasi'); cv2.destroyWindow('mask'); cv2.destroyWindow('res')
                    message = 'Kalibrasi selesai'
            elif ch == 'p' and calibrating:
                save_thresholds(raw, args.color, limits)
            elif ch == 'g' and not armed and pick_phase is None:
                if fresh and target and stable >= 3:
                    cx, cy, box_area = bbox_geometry(target)
                    stop = {'color': args.color, 'metric': 'bbox_v1', 'aim_x': cx / frame.shape[1],
                            'area_fraction': .85 * box_area / (frame.shape[0] * frame.shape[1])}
                    args.stop_config.write_text(json.dumps(stop, indent=2) + '\n')
                    message = 'Posisi stop tersimpan'; print(message, stop)
                else: message = 'Perlu target stabil untuk G'
            elif ch == 'r':
                if mode != 'AUTO': message = 'Pilih mode AUTO dulu (tekan 2)'
                elif calibrating: message = 'Selesaikan kalibrasi dulu (C)'
                elif pick_phase is not None: message = 'Tunggu siklus AMBIL selesai'
                elif not (stop and fresh and target and stable >= 3): message = 'Perlu G + target stabil sebelum R'
                elif not link_ok: message = 'Robot belum terhubung (tidak ada status). Cek robot dan transmitter'
                elif gripper and not pickup_ready: message = 'Posisi ambil belum siap: mode MANUAL, periksa fisik, tekan B, tunggu rahang terbuka'
                else:
                    armed = True; picks = 0; fail_streak = 0; message = 'AUTO'
            elif ch in ('[', ']') and mode == 'MANUAL':
                step = 10 if ch == ']' else -10
                m_speed = max(60, min(255, m_speed + step)); m_turn = max(60, min(255, m_turn + step))
                message = f'Kecepatan manual {m_speed} / putar {m_turn}'
            elif gripper and mode == 'MANUAL' and not calibrating and pick_phase is None and ch:
                if ch == 'b': send_cmd('BAWAH_OK'); message = 'BAWAH_OK dikirim - tunggu rahang terbuka'
                elif ch == 't':
                    if pickup_ready and link_ok: request_pick(now); message = 'AMBIL dikirim'
                    else: message = 'AMBIL ditolak: tekan B (setelah cek posisi) dan tunggu pos-ambil SIAP'
                elif ch == 'j': send_cmd('JEPIT')
                elif ch == 'l': send_cmd('BUKA')
                elif ch == 'u': send_cmd('DEPAN')
                elif ch == 'o': send_cmd('BELAKANG')
                elif ch == 'i': send_cmd('NAIK', 200)
                elif ch == 'k': send_cmd('TURUN', 200)
    except (OSError, ValueError, RuntimeError, serial.SerialException, cv2.error) as exc:
        print('Berhenti:', exc)
        return 1
    except KeyboardInterrupt: pass
    finally:
        if link:
            try: link.write(b'M 0 0\n')
            except (OSError, serial.SerialException): pass
            link.close()
        if stream: stream.close()
        try: cv2.destroyAllWindows()
        except cv2.error: pass
    return 0

if __name__=='__main__': raise SystemExit(main())
