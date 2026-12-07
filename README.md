# Kompensator Fixed-Inverse Dead-Zone (FIDZ) pada Pengendali PID untuk Backlash Aktuator Kemudi Add-On Retrofit

Repositori program skripsi S1 Elektronika dan Instrumentasi, FMIPA Universitas Gadjah Mada.

**Penulis:** Billy Rizky Ramadhan (23/517224/PA/22162)
**Pembimbing:** Oskar Natan, S.ST., MTr.T., Ph.D.
**Tahun:** 2026

---

## Ringkasan

Repositori ini berisi firmware pengendali sudut kemudi (ESP32), node ROS 2 navigasi *Pure Pursuit* (Jetson AGX Orin), alat bantu penalaan PID dan kalibrasi FIDZ, serta skrip pengolahan data pengujian. Kompensator FIDZ menambahkan offset PWM searah gerak untuk "melompati" celah *backlash* roda gigi (j_t = 2,0 mm) sehingga waktu tunda pembalikan arah kemudi berkurang.

## Struktur Repositori

```
.
├── firmware/                  
│   ├── control_pid_fidz/
│   ├── control_pid_pure/
│   ├── kalibrasi_fidz/
│   ├── transien_pid_fidz/
│   ├── transien_pid_pure/
│   └── tuning_pid/
├── ros2_ws/
│   └── turn_path_controller/
├── tools/
│   ├── gui_transien/
│   ├── gui_tuning_pid/
│   └── gui_kalibrasi_fidz/
├── analysis/           
│   ├── olahdata_ujidinamis_inner-loop/
│   ├── olahdata_ujidinamis_outer-loop/
│   └── olahdata_ujistatis_transien/
└── hardware/
    ├── mechanical/
    ├── electrical/
```

## Perangkat Keras

|       Komponen        |                            Spesifikasi                          |
|-----------------------|-----------------------------------------------------------------|
| Inner-loop controller |           ESP32 DevKit V1, loop 50 Hz (Ts = 20 ms)              |
| Outer-loop & navigasi |         NVIDIA Jetson AGX Orin, ROS 2, GNSS u-blox RTK          |
|        Aktuator       |                   Motor DC brushed MY1016 24 V                  |
|         Driver        |                 IBT-2 (BTS7960), PWM 1 kHz 8-bit                |
|         Transmisi     | Spur gear PETG 1:7,5 (z1 = 16, z2 = 120), backlash j_t = 2,0 mm |
|      Sensor sudut     |       Omron E6B2-CWZ6C 2000 PPR (quadrature 4x, 0,045°/pulsa)   |
|        Komunikasi     |           TWAI CAN-Bus 500 kbps, transceiver SN65HVD230         |
|          Daya         |           LiFePO4 8S2P 24 V + buck converter 5 V                |

### Pinout ESP32

|       Fungsi      |          GPIO         |
|-------------------|-----------------------|
|   Encoder A / B   | 4 / 16 (INPUT_PULLUP) |
| IBT-2 RPWM / LPWM |        26 / 25        |
|    CAN TX / RX    |        18 / 17        |

### Pesan CAN

|       ID      |      Arah      |                   Isi                     |
|---------------|----------------|-------------------------------------------|
|     0x120     | Jetson → ESP32 | Target sudut ternormalisasi + enable flag |
|     0x121     | ESP32 → Jetson |          spDeg, actDeg (float)            |
| 0x122 / 0x123 | ESP32 → Jetson |              Telemetri gain               |

## Parameter Final

|     Parameter    |       Nilai      |
|------------------|------------------|
|    Kp, Ki, Kd    | 15,0; 0,001; 0,6 |
|    b_cw, b_ccw   | 8,0 PWM; 8,0 PWM |
|       e_db       |       2,0°       |
| Batas sudut aman |      ±360°       |
|    Watchdog CAN  |      500 ms      |

## Cara Menjalankan

### 1. Firmware ESP32 (PlatformIO)
1. Instal VS Code dan ekstensi **PlatformIO IDE**.
2. Buka folder `firmware/control_pid_fidz/` (folder yang berisi `platformio.ini`) melalui **File → Open Folder**.
3. Klik **Build** (✓) lalu **Upload** (→) di status bar PlatformIO, atau lewat terminal:
```bash
pio run -t upload
pio device monitor
```
Konfigurasi board, framework, dan pustaka tercantum di `platformio.ini`.

### 2. Node ROS 2 (Jetson)
```bash
cd ros2_ws
colcon build --packages-select turn_path_controller
source install/setup.bash
ros2 run turn_path_controller turn_path_controller   # sesuaikan dengan entry_points di setup.py
```

### 3. Analisis Data (PC)
```bash
pip install -r requirements.txt
python analysis/uji_jalan_outer_loop/perbandingan_grafik_outer_loop.py
```

Video uji tersedia di: 