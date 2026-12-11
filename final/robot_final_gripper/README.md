# Robot versi terintegrasi

Program kamera menyediakan mode autonomous dan manual. Mode autonomous mencari balok sesuai warna pilihan, mendekatinya, lalu menjalankan satu siklus pickup.

## Pasang firmware

Gunakan paket board **Arduino-ESP32 3.x**. Unggah kedua sketch dari folder masing-masing agar berkas header ikut dikompilasi.

| Folder | Unggah ke |
| --- | --- |
| robot_receiver | ESP32 di robot yang mengendalikan roda, lift, dan servo |
| remote_sender | ESP32 transmitter yang terhubung USB ke laptop |

Unggah kedua sketch dari paket ini untuk menggunakan **FOLLOW_V4** di kanal ESP-NOW **1**. Jika board robot diganti, ambil alamat **Robot MAC** dari Serial Monitor receiver dan perbarui array robotMac di transmitter. ESP32-CAM menggunakan firmware stream yang sudah terpasang.

| Bagian pada ESP32 robot | GPIO |
| --- | --- |
| Roda kiri ENA / IN1 / IN2 | 33 / 25 / 26 |
| Roda kanan ENB / IN3 / IN4 | 12 / 27 / 14 |
| Lift ENA / IN1 / IN2 | 15 / 2 / 5 |
| Servo penjepit / servo putar | 16 / 17 |

## Jalankan dari laptop

Biarkan kedua berkas JSON berada satu folder dengan Python. Rekam zona jepit untuk warna yang sedang dipakai dengan **G**. Acuan lama perlu direkam ulang karena versi ini menyimpan tinggi tepi bawah bounding box.

~~~powershell
py -m pip install opencv-python numpy pyserial
py robot_bbox_fixed.py --port COM7 --color biru --speed 178 --turn 140
~~~

Jika alamat kamera berubah, tambahkan opsi misalnya **--url http://192.168.0.167/stream**. Gunakan **--dry-run** untuk melihat keputusan kamera tanpa menghubungkan motor melalui USB. Tutup Serial Monitor transmitter sebelum membuka COM7 dari Python.

1. Setelah menyala, pastikan lift berada di posisi ambil dan lengan menghadap depan. Tekan **B** pada jendela **Follow warna** untuk membuka rahang dan mengonfirmasi posisi. Tunggu **GRIPPER SIAP**.
2. Saat robot diam, letakkan balok tepat di antara rahang pada posisi yang bisa dijepit. Tunggu bounding box stabil lalu tekan **G**. Perekaman ini dibutuhkan saat pertama memakai versi ini, setelah mengganti warna target, atau setelah mengubah posisi kamera atau gripper. Gunakan **C** dan **P** untuk mengatur serta menyimpan batas HSV.
3. Tekan **1** pada jendela **Follow warna** untuk mulai autonomous. Jika balok belum terlihat, robot berputar di tempat secara bertahap hingga 10 detik. Gunakan pencarian di area dengan ruang putar yang cukup. Robot menampilkan **ARRIVED** saat penanda tepi bawah kotak masuk **ZONA JEPIT** dan luasnya memenuhi acuan. Roda berhenti untuk verifikasi selama tiga frame baru, lalu robot maju lurus selama **0,5 detik** dengan PWM pendekatan (65% PWM maju). Roda berhenti kembali sebelum gripper menjepit. Jika balok melewati zona sebelum terverifikasi, robot berhenti untuk dikoreksi di mode manual. Setelah **PICKUP DONE**, tekan **1** lagi untuk balok berikutnya.
4. Tekan **2** untuk beralih ke manual. Robot berhenti dan membatalkan pickup yang sedang berjalan. Di Windows, tahan **W/S** untuk maju/mundur dan **A/D** untuk putar kiri/kanan. Gabungkan **W/S** dengan **A/D** untuk belok melengkung. Kontrol tahan tombol di Windows aktif selama jendela **Follow warna** punya fokus. Di platform lain, status arah mengikuti pengulangan tombol dari OpenCV. Tekan **E** untuk menjalankan satu siklus pickup setelah kamu sejajarkan balok dengan gripper.
5. **Space** atau **X** menghentikan roda dan membatalkan pickup. **Q** keluar. Jika pickup terhenti di tengah siklus, periksa dan kembalikan posisi lift serta lengan sebelum menekan **B** lagi.

## PWM dan gripper manual

Gunakan **[** untuk menurunkan dan **]** untuk menaikkan PWM maju dan putar masing-masing sebesar 10. Nilai aktif terlihat di preview dan berlaku di manual maupun autonomous. Atur nilai awal secara terpisah dengan **--speed** dan **--turn**.

| Tombol di mode manual | Gerakan |
| --- | --- |
| Tahan I / K | Lift naik / turun. Lepas untuk berhenti. Maksimum 3,75 detik per tahan. |
| J / L | Jepit **G180** / buka **G90** |
| U / O | Putar lengan ke depan **A0** / ke belakang **A180** |

Roda berhenti sebelum komponen bergerak. Di Windows, tahan tombol saat jendela **Follow warna** aktif. Lepas tombol sebelum lift mencapai ujung mekanis karena posisi lift dihitung dengan timer. Tekan **B** lagi setelah mengembalikan lift ke posisi ambil dan lengan ke depan. Pastikan lift memberi ruang sebelum memutar lengan.

Untuk pemulihan manual, USB pada ESP32 robot menerima perintah seperti **STATUS**, **STOP**, **NAIK 300**, **TURUN 300**, **DEPAN**, dan **BUKA** pada **115200 baud**. Putar lengan saat lift berada cukup tinggi untuk memberi ruang gerak.

## Urutan pickup

1. Jepit dengan **G180**.
2. Angkat **3,75 detik** dan putar lengan ke belakang dengan **A180**.
3. Lepas dari posisi atas dengan **G90**. Lift tetap diam selama pelepasan.
4. Putar lengan ke depan dengan **A0**, pastikan rahang terbuka dengan **G90**, lalu turun **3,75 detik**.

Status **PICKUP DONE** berarti urutan motor selesai berdasarkan timer. Keberhasilan balok masuk storage perlu diperiksa saat uji fisik.
