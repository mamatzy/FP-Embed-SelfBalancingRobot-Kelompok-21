# Self-Balancing Robot — Kelompok [Nomor Kelompok]

## 1. Identitas Kelompok
* **Judul Proyek:** Perancangan dan Implementasi *Self-Balancing Robot* Berbasis ESP32 dengan Kendali PID dan *WebApp Remote Control*
* **Nomor Kelompok:** Kelompok [Isi Nomor Kelompok]
* **Anggota Kelompok:**
  1. Aisyah Nuurii W.               — `5024241008`
  2. Rahmat Maulana Ansori          — `5024241011`
  3. Muhammad Alvin Nafisal Abror   — `5024241098`

---

## 2. Latar Belakang & Tujuan
### Latar Belakang
*Self-Balancing Robot* merupakan robot beroda dua yang bekerja berdasarkan prinsip *inverted pendulum* (bandul terbalik). Secara alami, sistem ini bersifat tidak stabil dan akan segera terjatuh ke depan atau ke belakang apabila tidak diberikan gaya koreksi secara terus-menerus. Untuk mempertahankan keseimbangannya secara mandiri baik saat diam maupun bergerak, dibutuhkan sistem kendali umpan balik (*closed-loop feedback control*) secara *real-time* yang mengintegrasikan pembacaan sensor orientasi (IMU), pemrosesan data (*filtering*), algoritma kendali (PID), serta penggerak motor DC.

### Tujuan & Target Performa
1. Mengimplementasikan sistem kendali keseimbangan mandiri berbasis mikrokontroler ESP32 tanpa penyangga eksternal.
2. Menerapkan *sensor filtering* untuk meredam *noise* dan *drift* pada pembacaan sudut kemiringan robot.
3. Mengintegrasikan antarmuka kendali jarak jauh berbasis Wi-Fi (*WebApp Remote Control*) untuk menggerakkan robot maju, mundur, dan berbelok.
4. **Target Performa:** Robot mampu berdiri seimbang secara stabil di titik start dan menempuh lintasan pengujian hingga melewati *Check Point 3* dengan kecepatan stabil tanpa terjatuh maupun keluar batas lintasan.

---

## 3. Spesifikasi Hardware & Bill of Materials (BOM)
Berikut adalah daftar komponen aktual yang digunakan dalam perancangan prototipe *Self-Balancing Robot*:

| No. | Komponen | Spesifikasi Teknis | Jumlah | Sumber / Status | Estimasi Biaya (Rp) |
| :---: | :--- | :--- | :---: | :--- | :---: |
| 1 | Mikrokontroler | ESP32 DevKit V1 (30 Pin, Dual-Core, Wi-Fi/BLE) | 1 | Milik Kelompok | [Isi Harga] |
| 2 | Motor Driver | Dual H-Bridge L298N | 1 | Milik Kelompok | [Isi Harga] |
| 3 | Motor DC Gearbox | TT Motor Gearbox Kuning (Rasio 1:48, 3V–6V) + Roda | 2 | Milik Kelompok | [Isi Harga] |
| 4 | Sensor IMU | MPU6050 / MPU6500 (6-DOF Accelerometer & Gyroscope, I2C) | 1 | Milik Kelompok | [Isi Harga] |
| 5 | Sumber Daya Utama | 3× Baterai Li-Ion 18650 (3,7V seri $\rightarrow$ 11,1V–12,6V) + Holder 3S | 1 set | Milik Kelompok | [Isi Harga] |
| 6 | Regulator Daya | Step Down Converter DC-DC (12V ke 5V) | 1 | Pinjam Lab B401 | 0 |
| 7 | Chassis / Rangka | Rangka 3D Print Custom (Maks. Lebar 20 cm × Tinggi 30 cm) | 1 | Fabrikasi Kelompok | [Isi Harga] |
| 8 | Kabel & Konektor | Kabel Jumper (F-F, M-F), Kabel Serabut Power, Saklar ON/OFF | 1 set | Milik Kelompok | [Isi Harga] |
| **Total Biaya Riil** | | | | | **Rp [Total Biaya]** |

---

## 4. Arsitektur Sistem & Wiring Diagram

### 4.1 Diagram Blok Sistem
```text
+-------------------+       +-----------------------+       +--------------------+
|  WebApp Remote    | ----> |    Mikrokontroler     | ----> |  Motor Driver      |
|  (Wi-Fi ESP32 AP) |       |    ESP32 DevKit V1    |       |  L298N (PWM)       |
+-------------------+       +-----------------------+       +--------------------+
                                  ^           |                       |
                                  |           |                       v
                       +----------+           |             +--------------------+
                       |                      |             |  2x Motor DC       |
            +---------------------+           |             |  Gearbox Kuning    |
            |  Complementary      |           |             +--------------------+
            |  Filter (Sudut)     |           |                       |
            +---------------------+           |                       v
                       ^                      |             +--------------------+
                       |                      |             |  Gerak Fisik       |
            +---------------------+           |             |  Robot (Pitch)     |
            |  Sensor IMU         | <---------+             +--------------------+
            |  (MPU6050/MPU6500)  |     (I2C: SDA/SCL)
            +---------------------+
```

### 4.2 Skema Power Management (Pemisah Daya Logika & Motor)
Untuk mencegah gangguan *noise* elektromagnetik dan penurunan tegangan sesaat (*voltage sag*) yang dapat menyebabkan ESP32 mengalami *brownout* (restart tiba-tiba) saat motor berbalik arah secara cepat, jalur daya dipisahkan sebagai berikut:
* **Jalur Daya Motor (11,1V–12,6V):** Output langsung dari baterai 3S melewati saklar utama menuju terminal `12V` dan `GND` pada modul driver L298N. Tegangan ke motor kuning dibatasi melalui perangkat lunak (*PWM Clamping* maksimal `165/255`) agar setara dengan tegangan kerja aman motor (~6V).
* **Jalur Daya Logika (5V & 3,3V):** Output baterai 3S diturunkan menggunakan modul **Step Down Converter 12V ke 5V** untuk menyuplai pin `VIN` (5V) pada ESP32 DevKit V1. Sensor IMU disuplai dari pin `3V3` ESP32. Seluruh jalur `GND` (Baterai, Step Down, L298N, ESP32, dan IMU) terhubung dalam satu titik referensi (*common ground*).

### 4.3 Tabel Pinout Lengkap (ESP32 DevKit V1)
Pemilihan pin difokuskan pada satu sisi GPIO yang aman (menghindari *strapping pin* seperti GPIO 12 dan *input-only pin* seperti GPIO 34/35):

| Komponen | Pin Modul | Pin ESP32 DevKit V1 | Keterangan Fungsi |
| :--- | :---: | :---: | :--- |
| **Driver L298N (Kiri)** | `IN1` | `GPIO 27` | Sinyal PWM arah maju motor kiri |
| **Driver L298N (Kiri)** | `IN2` | `GPIO 26` | Sinyal PWM arah mundur motor kiri |
| **Driver L298N (Kanan)** | `IN3` | `GPIO 25` | Sinyal PWM arah maju motor kanan |
| **Driver L298N (Kanan)** | `IN4` | `GPIO 33` | Sinyal PWM arah mundur motor kanan |
| **Driver L298N** | `ENA` & `ENB` | *Jumper Terpasang* | Kontrol kecepatan diatur langsung via PWM pada `IN1`–`IN4` |
| **Sensor IMU** | `SDA` | `GPIO 13` | Jalur data serial I2C (`Wire.begin(13, 14)`) |
| **Sensor IMU** | `SCL` | `GPIO 14` | Jalur clock serial I2C (`Wire.begin(13, 14)`) |
| **Sensor IMU** | `VCC` / `GND` | `3V3` / `GND` | Catu daya logika 3,3V dan *common ground* |

### 4.4 Dokumentasi Perakitan & Pengujian Awal Hardware
Berikut adalah dokumentasi proses penyolderan kabel pada motor DC gearbox kuning serta rangkaian pengujian awal subsistem penggerak (ESP32, Driver L298N, dan Baterai 3S):

| Penyolderan Motor DC Gearbox | Rangkaian Pengetesan Motor DC & WebApp |
| :---: | :---: |
| ![Solder Motor DC](assets/solder.jpeg) | ![Rangkaian Pengetesan Motor DC](assets/rangkaian.jpeg) |

---

## 5. Implementasi Metode (Inti Teknis)

### 5.1 Data Akuisisi & Filtering Sensor IMU
Pembacaan sudut kemiringan (*pitch*) diperoleh dengan menggabungkan data mentah dari *accelerometer* dan *gyroscope* melalui komunikasi I2C:
* **Sudut Accelerometer ($\theta_{\text{acc}}$):** Dihitung menggunakan fungsi trigonometri $\text{atan2}$ dari sumbu percepatan gravitasi. Data ini akurat dalam jangka panjang namun sangat sensitif terhadap getaran mekanis motor.
* **Kecepatan Sudut Gyroscope ($\omega_{\text{gyro}}$):** Diintegrasikan terhadap waktu sampling ($\Delta t$) untuk mendapatkan perubahan sudut yang cepat dan mulus, namun mengalami pergeseran nilai (*drift*) seiring waktu.
* **Complementary Filter:** Digunakan untuk menggabungkan keunggulan kedua sensor dengan persamaan:
  $$\theta_{\text{filtered}} = \alpha \cdot (\theta_{\text{filtered}} + \omega_{\text{gyro}} \cdot \Delta t) + (1 - \alpha) \cdot \theta_{\text{acc}}$$
  dengan nilai konstanta filter $\alpha = 0.98$ pada periode sampling tetap $\Delta t$ menggunakan penjadwalan non-blocking berbasis `micros()`/`millis()`.

### 5.2 Sistem Kontrol PID & Penggerak Aktuator
Algoritma kendali **PID (Proportional-Integral-Derivative)** menghitung sinyal koreksi kecepatan motor berdasarkan selisih (*error*) antara sudut *setpoint* ($\theta_{\text{sp}}$) dan sudut aktual robot ($\theta_{\text{filtered}}$):

$$e(t) = \theta_{\text{sp}} - \theta_{\text{filtered}}$$

$$u(t) = K_p \cdot e(t) + K_i \int e(t)\,dt + K_d \frac{de(t)}{dt}$$

Untuk menyesuaikan karakteristik motor DC gearbox kuning dengan suplai baterai 3S:
* **Kompensasi Deadzone:** Sinyal PWM minimum ditetapkan sebesar `50` untuk mengatasi gesekan statis awal pada *gearbox* plastik.
* **PWM Clamping:** Sinyal PWM maksimum dibatasi pada nilai `165` (dari `255`) agar tegangan efektif motor tetap aman di kisaran 6V.
* **Kendali Jarak Jauh (Wi-Fi AP WebApp):** ESP32 beroperasi sebagai *Access Point* (`192.168.4.1`) yang melayani halaman web kontrol arah (menggeser nilai *setpoint* sudut untuk maju/mundur serta selisih PWM kiri-kanan untuk berbelok) dan *live tuning* parameter PID.

#### Parameter Akhir Hasil Tuning *(Lengkapi Setelah Uji Coba Penuh)*
* **Setpoint Sudut Keseimbangan ($\theta_{\text{sp}}$):** `[Isi nilai, misal: -1.5°]`
* **Konstanta Proporsional ($K_p$):** `[Isi nilai akhir]`
* **Konstanta Integral ($K_i$):** `[Isi nilai akhir]`
* **Konstanta Derivatif ($K_d$):** `[Isi nilai akhir]`

---

## 6. Hasil Pengujian & Data Eksperimen

### 6.1 Pengujian Subsistem Motor, Deadzone, & Wi-Fi Remote
Sebelum integrasi IMU dan sasis selesai, dilakukan pengujian subsistem aktuator dan komunikasi Wi-Fi:
* **Hasil Uji Gerak WebApp:** Perintah *Maju, Mundur, Belok Kiri, Belok Kanan,* dan *Stop* dari antarmuka web (`192.168.4.1`) merespons secara *real-time* tanpa jeda (*non-blocking*).
* **Karakterisasi Deadzone Motor:** Ditemukan fenomena histeresis mekanis; saat roda sudah berputar, motor masih dapat bergerak lambat hingga PWM `16` (disertai suara denging frekuensi PWM), namun dari kondisi diam total motor membutuhkan PWM minimal **`50`** untuk melawan gesekan statis awal *gearbox*.

### 6.2 Grafik Serial Plotter (Sudut Raw vs. Filtered) *(Lengkapi Setelah IMU Terpasang)*
> *[Sisipkan screenshot grafik Serial Plotter dari folder `assets/` di sini, misalnya: `![Grafik Serial Plotter](assets/serial_plotter.png)`]*

### 6.3 Tabel Pengujian Performa di Lintasan *(Lengkapi Setelah Uji Lintasan)*

| Percobaan Ke- | Target / Segmen Lintasan | Jarak Tempuh (m) | Waktu Tempuh (s) | Status (Berhasil / Jatuh) | Keterangan |
| :---: | :--- | :---: | :---: | :---: | :--- |
| 1 | Berdiri di Titik Start | 0,0 | [Isi] | [Berhasil/Jatuh] | [Catatan] |
| 2 | Menuju Check Point 1 | [Isi] | [Isi] | [Berhasil/Jatuh] | [Catatan] |
| 3 | Menuju Check Point 2 | [Isi] | [Isi] | [Berhasil/Jatuh] | [Catatan] |
| 4 | Menuju Check Point 3 (Finish) | [Isi] | [Isi] | [Berhasil/Jatuh] | [Catatan] |

---

## 7. Analisis Kendala & Evaluasi
Selama proses perancangan dan pengujian awal, beberapa kendala teknis berhasil diidentifikasi dan diselesaikan:

1. **Kesesuaian Tegangan Baterai 3S (11,1V–12,6V) dengan Motor DC 6V:**
   * *Kendala:* Motor gearbox kuning memiliki batas tegangan kerja 3V–6V, sedangkan paket baterai yang tersedia berkonfigurasi 3 sel seri (~12V) yang berisiko merusak kumparan dan *gear* plastik jika diberi daya penuh.
   * *Solusi:* Menerapkan pembatasan sinyal PWM maksimal (*PWM Clamping*) sebesar `165` (~65% *duty cycle*) pada firmware sehingga tegangan efektif rata-rata yang diterima motor tetap berada pada batas aman.
2. **Histeresis Gesekan Statis (*Deadzone*) pada Gearbox Plastik:**
   * *Kendala:* Motor tidak merespons pada nilai PWM kecil (di bawah `50`) saat mulai bergerak dari kondisi berhenti, yang berpotensi menimbulkan jeda koreksi saat robot mulai miring.
   * *Solusi:* Menambahkan fungsi pemetaan kompensasi *deadzone* minimum sebesar `50` pada fungsi penggerak motor setiap kali keluaran PID bernilai non-nol.
3. **Konektivitas Jumper & Pemetaan Pin Output:**
   * *Kendala:* Sempat terjadi kabel jumper putus di bagian dalam pada jalur `IN2` serta ketidaksesuaian urutan pin arah putar motor kiri dan kanan saat pengujian awal.
   * *Solusi:* Melakukan pengujian individual per pin GPIO dan memverifikasi kontinuitas kabel jumper serta menyesuaikan definisi pin (`IN1=27, IN2=26, IN3=25, IN4=33`).
4. **Potensi *Brownout* ESP32 Akibat Lonjakan Arus Motor:**
   * *Kendala:* Perubahan arah putaran motor secara cepat dapat menyebabkan penurunan tegangan sesaat pada jalur daya.
   * *Solusi:* Memisahkan jalur suplai mikrokontroler melalui modul *Step Down Converter* 12V ke 5V secara terpisah dari jalur daya motor driver L298N.

---

## 8. Kesimpulan & Video Demonstrasi
### Kesimpulan
1. Subsistem penggerak (ESP32 DevKit V1, Driver L298N, dan motor DC gearbox kuning) serta antarmuka kendali jarak jauh berbasis *Wi-Fi Access Point WebApp* telah berhasil diimplementasikan dan diuji fungsinya dengan baik.
2. Pembatasan PWM maksimal (`165`) dan kompensasi *deadzone* (`50`) berhasil mengadaptasi karakteristik baterai 3S agar aman dan responsif pada motor DC gearbox kuning.
3. *[Tambahkan kesimpulan akhir terkait performa keseimbangan dan pencapaian Check Point setelah pengujian penuh selesai dilakukan].*

### Video Demonstrasi
* **Tautan Video Uji Coba Robot:** `[Masukkan Link Google Drive / YouTube Unlisted Video Demonstrasi di Sini]`