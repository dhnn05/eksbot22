# AutoStack V8 untuk laptop · Firmware FOLLOW_V7

## Mulai dari instalasi V7

Ekstrak ZIP ke folder baru. Bila kedua ESP32 sudah menjalankan FOLLOW_V7 dari AutoStack V7 Full 165, biarkan firmware tetap terpasang. Kode ESP32, odometri, pengendali GMPC dan parameter lift tetap sama. Untuk memasang revisi pada salinan instalasi lama, perbarui tiga file laptop bersama-sama, yaitu `mulai_estimasi.py`, `robot_bbox_fixed.py` dan `dashboard.py`. Simpan salinan perubahan lokal terlebih dahulu.

Jika memakai mode estimasi, salin folder `preset_estimasi` lama agar kalibrasi warna, odometri dan gerbang tetap terbaca. Jika memakai program utama secara langsung, salin `kalibrasi_odometri.json`, `arena.json` dan `kalibrasi_warna.json` yang sudah dikalibrasi. Zona lama dibiarkan utuh karena sebelumnya didasarkan pada tepi bawah. Zona baru memakai pusat kotak.

Buka PowerShell di folder AutoStack. Ganti COM7 dan URL sesuai perangkat. Gunakan warna sesuai tim.

~~~powershell
py -m pip install -r requirements.txt
py mulai_estimasi.py --port COM7 --color merah --url http://192.168.0.167/stream
~~~

Mode estimasi membuat preset yang belum ada dengan asumsi 2.000 tick/putaran, 2.000 tick/detik pada PWM 140, dan jarak poros ke gerbang 45 cm. Periksa dengan hasil pengukuran sebelum memakai GMPC. Jika hanya ingin mengecek tampilan kamera tanpa USB, tambahkan `--dry-run`. Pratinjau ini tidak membaca sudut kamera robot.

### Posisi balok dan pengambilan

- Pada pemasangan kamera di foto, T menambah pulsa ke 2000 µs (turun, pickup) dan F menguranginya ke 1500 µs (naik, standby). Satu langkah 50 µs. Protokol V7 menggunakan nama CAM_UP untuk pulsa bertambah, sesuai nama lama di firmware. Dashboard mengikuti arah fisik di foto. Jika kamu ingin menukar fungsi kedua tombol secara fisik, tambahkan opsi `--swap-tf` agar T naik dan F turun. Opsi ini hanya menukar tombol manual, posisi otomatis tetap sama. Panduan selanjutnya memakai tombol bawaan.
- Target pusat kotak hijau berada di 50,5% lebar dan 82,3% tinggi gambar kamera, kira-kira (162, 198) pada 320 × 240. Toleransi awal ±4% lebar dan ±3,5% tinggi. Luas minimum 1,7% gambar. Nilai ini merupakan setelan awal dari foto yang menunjukkan luas sekitar 2,3%. Kotak sian menandai zona pemicu dan tanda silang kuning menunjukkan pusat balok.
- Untuk menyetel ulang, tekan 2, turunkan kamera dengan T hingga 2000 µs, diamkan, lalu letakkan satu balok di posisi awal sebelum gerak maju. Tekan G setelah deteksi stabil. Program menyimpan pusat dan 85% luas kotak sebagai ambang baru dalam `zona_v8_<warna>.json`. Mode estimasi menyimpannya di folder `preset_estimasi`. Rekam ulang G jika posisi kamera atau mekanik berubah.
- Tekan Z di base. Pastikan pintu tertutup, lift di bawah, lengan di depan dan jalur kosong. Tekan B, tunggu gripper siap, lalu 1. Kamera naik untuk mencari balok. Saat balok mendekat, robot berhenti, menurunkan kamera, menunggu target 2000 µs dan jeda stabil 0,30 detik, lalu menyelaraskan posisi. Setelah berhenti selama minimal 0,30 detik robot memeriksa tiga frame baru berturut-turut.
- Ketika posisi sesuai dan gripper siap, INSERT memerintahkan maju selama 1,00 detik dengan 65% PWM maju (116 pada PWM 178). Program mengirim stop lalu meminta pickup. Firmware menunggu roda tidak diperintah bergerak selama 250 ms sebelum menjalankan penjepitan. Durasi INSERT ada pada `PICKUP_ADVANCE_SECONDS` di `robot_bbox_fixed.py`. Waktu aktual di roda dipengaruhi komunikasi dan mekanik. Uji jarak dengan ruang cukup.
- Setelah balok dilepas ke bak robot dan mekanisme kembali, program memeriksa zona, menaikkan kamera ke standby dan mencari lagi. Jika zona tetap terisi atau video hilang saat pemeriksaan, kamera naik dan pencarian dijeda. Setelah siklus ketiga kamera juga naik, lalu GMPC pulang. Tekan N sendiri untuk membuka pintu di base. Pickup manual E mensyaratkan sudut bawah dan langsung menjalankan siklus gripper saat siap, tanpa INSERT. Setelah itu kamera naik dan mode tetap manual.
- KAM adalah target servo dari receiver. Jeda antarlangkah memperhitungkan laju firmware. Tanpa sensor posisi, perangkat lunak tidak bisa memastikan servo benar-benar mencapai sudut tersebut. Pastikan secara visual bahwa 2000 µs benar-benar posisi terbawah dan 1500 µs posisi pencarian.

### Pulang GMPC tanpa pickup

1. Tekan 2 untuk manual. Hadapkan robot lurus ke arah gerbang, diamkan di base lalu tekan Z. Jika jarak gerbang belum sesuai, jalankan robot lurus ke gerbang, berhenti, lalu tekan Y untuk menyimpan jarak. H sekarang dipakai untuk pulang.
2. Gerakkan robot dengan WASD ke area yang cukup lapang untuk berputar. Lepas tombol, tunggu setidaknya 0,30 detik, pastikan pintu tertutup dan tekan H. Tidak perlu menekan B, menyelesaikan tiga pickup atau membuka pintu. Jumlah siklus tetap.
3. Robot memakai rute GMPC yang sama menuju Z, berhenti dalam radius estimasi 5 cm dan kembali ke manual. Spasi atau X membatalkan. Setelah pembatalan, tekan 2 untuk manual. Bila odometri hilang, tempatkan robot kembali di base lalu rekam Z lagi. Rute bisa dihentikan jika posisi atau sudut di dekat gerbang melampaui toleransi.
4. Jalur harus kosong. GMPC memakai encoder dan dapat berjalan tanpa video. Robot belum mendeteksi rintangan saat pulang.

## Referensi pemasangan dan kalibrasi

Program ESP32 klasik dan laptop Windows untuk robot differential drive JGA25-370 12 V 130 rpm. Diameter kedua roda 0,068 m dan jarak pusat roda 0,22 m. Titik Z adalah tengah poros roda di base asal. Arah +X menghadap pusat gerbang dan +Y ke kiri. Robot kembali ke Z dengan muka mengarah ke base. Robot berhenti, lalu operator membuka trapdoor dengan N.

## 1. Siapkan perangkat

1. Ekstrak seluruh ZIP. Unggah robot_receiver/robot_receiver.ino beserta header di foldernya ke ESP32 robot. Pilih ESP32 Dev Module. Versi acuan Arduino-ESP32 3.3.6.
2. Baca Robot MAC pada Serial Monitor receiver 115200 baud. Cocokkan robotMac di remote_sender/remote_sender.ino dengan MAC tersebut. Alamat bawaan dari proyek lama perlu diverifikasi. Unggah ke ESP32 USB laptop. Kedua sisi ESP-NOW menggunakan kanal 1, protokol V7 harus sama. Tutup Serial Monitor transmitter sebelum membuka Python.
3. Gunakan firmware ESP32-CAM yang sudah berjalan. Video terpisah melalui Wi-Fi, format MJPEG multipart dengan Content-Length tiap frame. Ganti COM7 dan URL contoh di bawah sesuai perangkat. Tutup preview video lain.
4. Buka PowerShell di folder yang memuat robot_bbox_fixed.py. Gunakan Python 3.12 dengan OpenCV desktop. Tiga uji berikut tidak menggerakkan robot.

~~~powershell
py -m pip install -r requirements.txt
py uji_simulasi.py
py uji_misi.py
py uji_tilt.py
~~~

## 2. Kalibrasi encoder tanpa mengetahui rasio gearbox

Lakukan di tempat lapang, jauh dari tepi meja. Cek roda satu per satu lebih dulu dalam mode 2. Kedua tick harus bertambah saat maju. Bila salah arah, cek LEFT_SIGN atau RIGHT_SIGN di encoder.h. Bila posisi roda tertukar, periksa wiring. Ulangi upload setelah mengubah firmware.

Cara praktis memakai satu sesi jalan lurus di lantai. Pilih nama CSV yang belum dipakai setiap kali mengulang.

~~~powershell
py robot_bbox_fixed.py --port COM7 --test-motors --speed 140 --encoder-log lurus.csv
~~~

1. Tandai posisi tengah poros roda di lantai. Biarkan robot diam 1 detik saat log dimulai.
2. Fokuskan jendela Follow warna. Tahan W sekali selama 3–4 detik di jalur kosong. Lepas, tunggu robot benar-benar diam selama 1 detik, lalu Q. Jangan belok, ubah PWM, atau geser robot selama pengukuran. Ulangi jika robot melengkung jelas atau selip.
3. Ukur perpindahan poros awal ke akhir dalam meter. Ganti 0.72 di bawah dengan hasil pengukuran nyata. Script menyimpan tick per putaran dan tick/detik kedua roda pada PWM 140 ke kalibrasi_odometri.json.

~~~powershell
py kalibrasi.py --csv lurus.csv --jarak 0.72
~~~

Keliling roda = π × 0,068 = 0,21363 m. Tick/putaran efektif = delta tick × keliling / jarak terukur. Hitungan sudah mencakup gearbox dan quadrature x4. Jangan dikali empat lagi. Kecepatan motor nominal 130 rpm tidak menentukan CPR encoder.

Alternatif untuk mengukur langsung, gunakan perubahan tick setelah jumlah putaran roda yang diketahui. Contoh sintaks dengan angka ilustrasi saja, ganti kedua tick dan jumlah putaran. Sesudah itu gunakan log W untuk mengisi laju tanpa mengubah CPR.

~~~powershell
py kalibrasi.py --ticks 5000 5100 --putaran 5
py kalibrasi.py --csv lurus.csv
~~~

Jika roda dapat berputar bebas, tersedia juga pengukuran dengan mendorong robot lurus memakai perintah py kalibrasi.py --port COM7 --jarak 1. Jangan paksa gearbox yang berat diputar. Tutup program utama dahulu. Periksa hasil dengan uji lurus kedua dan rotasi satu putaran penuh. Sesuaikan wheelbase_m efektif bila galat rotasi konsisten.

## 3. Ajari posisi gerbang dan zona ambil

~~~powershell
py robot_bbox_fixed.py --port COM7 --base merah --color merah --url http://192.168.0.167/stream
~~~

- Pilihan --base adalah merah, hijau atau biru. --color menentukan warna balok, bisa berbeda dari base. Jika --base dihilangkan, warnanya mengikuti --color. Posisi asal ditetapkan operator. Tidak ada pengenalan warna base otomatis.
- Sebelum bergerak, periksa lebar terluar robot termasuk roda, gripper dan muatan terhadap bukaan 45 cm. Bila sudah diukur, isi robot_width_m di arena.json. Jarak pusat roda 22 cm tidak menunjukkan lebar total. Selama nilainya null, batas simpangan lateral estimasi di koridor adalah 3 cm. Batas ini tidak menjamin robot muat.
- Letakkan robot pada tanda start yang tetap, tepat di sumbu gerbang dan menghadap lurus ke arena. Tekan Z ketika diam. Ini mengatur pose (0,0,0) dan mereset hitungan. Jangan tekan Z di lokasi lain saat misi.
- Tekan 2 dan jalankan W perlahan sampai tengah poros roda tepat di tengah bukaan gerbang pada batas base dengan arena. Lepas W, tunggu roda diam setidaknya 0,5 detik lalu tekan Y. Jarak tersimpan per warna di arena.json. Jika Y menolak, cek arah awal dan kalibrasi. Lakukan sekali untuk setiap base atau setiap kali tanda start berubah. Untuk uji pertama bisa lanjut dari gerbang. Untuk mulai kembali dari base, tempatkan robot di tanda awal dan tekan Z lagi.
- Tekan C untuk kalibrasi HSV warna, P untuk menyimpan, C untuk kembali. Tekan T hingga kamera mencapai 2000 µs (135°), tunggu stabil, lalu letakkan satu balok di posisi pemicu sebelum maju ekstra 1,0 detik. Tekan G saat deteksi stabil. Angkat balok uji dari jalur. Ulangi G pada 135° setelah mengubah dudukan kamera atau warna.
- Pastikan lift di bawah, lengan menghadap depan, storage kosong, trapdoor tertutup. Tekan B lalu tunggu GRIPPER SIAP. Tekan 1. Bila auto_exit aktif, GMPC membawa robot keluar menuju titik 40 cm di sisi arena dari gerbang. Pastikan titik ini memiliki ruang untuk berputar. Ubah approach_m jika perlu.

## 4. Misi dan kontrol

Robot mencari balok berdasarkan HSV, mengoreksi arah lalu mengecek titik pusat dan luas bounding box. Setelah berhenti dan lolos verifikasi tiga frame, robot maju 1,0 detik. Rahang menjepit 180°, lift naik 3,75 detik, lengan berputar 180°, rahang membuka 90° dari atas storage, lengan kembali 0°, rahang dibuka kembali dan lift turun 3,75 detik.

Setelah tiga siklus otomatis selesai, GMPC menuju titik di depan gerbang, meluruskan robot dan masuk menuju Z. Sasaran berhenti dalam radius estimasi 5 cm selama tiga pembaruan kontrol. Periksa posisi robot, lalu N membuka trapdoor 165°. M menutupnya ke 0°. Tidak ada pelepasan otomatis atau start ulang. Pindahkan kembali robot ke orientasi start sebelum menekan Z untuk misi baru.

| Tombol | Fungsi |
|---|---|
| 1 atau R / 2 | Autonomous / manual |
| Spasi atau X / Q | Hentikan perintah dan batalkan misi / keluar |
| W A S D / [ ] | Tahan atau kombinasikan arah / kurangi atau tambah PWM |
| I / K | Tahan naik / turun, maksimum 3,75 detik per penekanan |
| J / L | Jepit / buka rahang |
| U / O | Lengan depan / belakang |
| E | Pickup manual tanpa menambah hitungan misi |
| T / F | Kamera turun ke pickup / naik ke standby |
| M / N | Tutup / buka pintu dalam mode manual atau setelah tiba |
| H | Pulang GMPC dari manual |
| B / Z / Y | Konfirmasi gripper / rekam base / simpan gerbang |
| G / C / P | Rekam zona / kalibrasi HSV / simpan HSV |

Perintah manual yang memindahkan robot setelah Z ikut dihitung odometri. Jika radio terputus, receiver reboot, atau encoder direset, hentikan dan rekam ulang Z di base. Jika lift terhenti di tengah siklus, pulihkan posisinya manual sebelum B. Tombol stop perangkat lunak bergantung pada komunikasi. Siapkan pemutus daya fisik saat pengujian.

## 5. Data dan batas pengujian

- ESP32 mengirim status dengan target interval 20 ms. Radio dan loop aktual dapat lebih lambat. Transmitter meneruskan data USB 115200. Laptop mencatat CSV otomatis setiap sesi. Kolom board_ms memakai waktu receiver, laptop_monotonic_s memakai jam monotonik laptop. Tick/s berasal dari selisih tick dan waktu receiver. Kolom PWM adalah keluaran perintah driver. Sudut servo, status lift dan tahap pickup berasal dari perintah firmware tanpa sensor posisi.
- Dashboard menampilkan video, jejak odometri, titik pickup, garis referensi GMPC dan grafik tick/s. Peta lokal memakai lingkaran diameter 2,00 dan 1,60 m, base 0,90 × 0,70 m serta gerbang 0,45 m. Letak garis gerbang terhadap lingkaran adalah ilustrasi. Pad kuning 0,40 × 0,40 m tidak dijadikan target. Ukuran spanduk 3,50 × 2,80 m tidak menentukan koordinat Z.
- navigation.py menghitung odometri differential drive, log galat SE(2), dan optimasi horizon 8 langkah dengan interval nominal 100 ms. Laptop mengirim target tick/detik dan feedforward PWM. ESP32 melakukan PI roda tiap 50 ms. Batas kecepatan linear program 0,12 m/s. Parameternya perlu diuji dan disetel pada motor sebenarnya.
- Simulasi mengasumsikan roda mengikuti target tanpa slip. Periksa kesalahan aktual kembali ke Z sebelum mengikuti pertandingan. Tidak ada penghindaran rintangan, pelacakan posisi absolut atau sensor isi storage. Warna lantai atau base dapat mengganggu HSV. Tiga siklus selesai tidak memastikan tiga balok masuk. Awasi rute, terutama saat robot lain memasuki jalur.

## Receiver ESP32 klasik • FOLLOW_V7

| Fungsi | GPIO |
|---|---|
| Servo 1 rahang / 2 rotasi | 16 / 17 |
| Servo 3 tilt / 4 trapdoor | 4 / 0 |
| Encoder kanan A / B | 34 / 36 (asumsi SP = S_VP, cek papan) |
| Encoder kiri A / B | 35 / 32 |
| Roda kanan ENA, IN1, IN2 | 33, 25, 26 |
| Roda kiri ENB, IN3, IN4 | 12, 27, 14 |
| Lift ENA, IN1, IN2 | 15, 2, 5 |

GPIO13 bebas. Pastikan GPIO0 tidak ditarik LOW saat reset karena ESP32 akan masuk bootloader. Gunakan catu servo terpisah sesuai spesifikasi dengan GND bersama. Sinyal encoder 3,3 V. Periksa arah tick tiap roda saat maju sebelum memakai GMPC.

Saat boot kamera 90° dan pintu tertutup 0°. Di mode 2, T/F mengubah tilt ±4,5° per langkah (90–135°). Di mode 1, kamera mengikuti balok dengan langkah T/F dan turun ke 135° sebelum menjepit. N membuka pintu 165°, M menutup 0°. Tunggu sekitar 5 detik hingga gerakan dan jeda selesai. Pintu dibuka manual setelah pulang. Pickup mensyaratkan target tertutup dan gerakan pintu selesai. Posisi fisik tidak diukur.

Serial langsung di receiver saat diam: C90, C135, D0, D90, D165, STATUS. Uji tanpa beban dahulu. Rentang nominal servo 3 dan 4 memakai 500–2500 µs untuk 0–180°. Cek batas mekanis dan sesuaikan kalibrasi di gripper.h bila perlu. Untuk pemasangan baru gunakan kedua sketch FOLLOW_V7 dari paket ini.

