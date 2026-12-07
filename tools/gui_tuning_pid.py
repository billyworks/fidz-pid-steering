import csv
import os
import time
from collections import deque
from datetime import datetime

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button, TextBox
import numpy as np

try:
    import serial
except ImportError:
    serial = None

# ==============================================================================
# KONFIGURASI KONEKSI & GRAFIK
# ==============================================================================
OFFLINE_MODE = False         # True = Simulasi tanpa ESP32 | False = Terhubung ke ESP32
SERIAL_PORT  = "COM3"        # Ganti sesuai port COM ESP32 Anda (misal "COM16" atau "/dev/ttyUSB0")
BAUD_RATE    = 115200
WINDOW_SEC   = 12.0
MAX_POINTS   = int(WINDOW_SEC * 50)  # 600 titik @ 50 Hz


class OfflinePIDPlantSimulator:
    """Simulator ringan plant kemudi DC (50 Hz) jika dijalankan tanpa ESP32."""
    def __init__(self):
        self.kp, self.ki, self.kd = 1.0, 0.0, 0.0
        self.sp = 0.0
        self.angle = 0.0
        self.vel = 0.0
        self.total_err = 0.0
        self.prev_err = 0.0
        self.tune_enabled = False
        self.sim_ms = 0.0

    def send_cmd(self, cmd):
        cmd = cmd.strip().upper()
        if cmd == "TUNE=1":
            self.tune_enabled = True
            self.total_err = 0.0
            self.prev_err = 0.0
        elif cmd in ("TUNE=0", "STOP"):
            self.tune_enabled = False
            self.total_err = 0.0
            self.prev_err = 0.0
        elif cmd == "ZERO":
            self.angle = 0.0
            self.vel = 0.0
            self.sp = 0.0
            self.total_err = 0.0
            self.prev_err = 0.0
        elif cmd.startswith("KP="):
            self.kp = float(cmd[3:])
            self.total_err = 0.0
        elif cmd.startswith("KI="):
            self.ki = float(cmd[3:])
            self.total_err = 0.0
        elif cmd.startswith("KD="):
            self.kd = float(cmd[3:])
        elif cmd.startswith("SP="):
            self.sp = max(-300.0, min(300.0, float(cmd[3:])))

    def step(self, dt=0.02):
        self.sim_ms += dt * 1000.0
        pwm = 0
        if self.tune_enabled:
            err = self.sp - self.angle
            self.total_err = max(-1000.0, min(1000.0, self.total_err + err * dt))
            d_err = (err - self.prev_err) / dt
            self.prev_err = err
            sig = (self.kp * err) + (self.ki * self.total_err) + (self.kd * d_err)
            pwm = int(max(-255, min(255, round(sig))))
            accel = (22.0 * pwm) - (14.0 * self.vel)
        else:
            accel = -14.0 * self.vel

        self.vel += accel * dt
        self.angle += self.vel * dt
        noise = float(np.random.normal(0.0, 0.03))
        return self.sim_ms, self.sp, self.angle + noise, pwm


# ==============================================================================
# INISIALISASI KONEKSI (ESP32 ATAU SIMULATOR OFFLINE)
# ==============================================================================
ser = None
sim = OfflinePIDPlantSimulator()
is_offline = OFFLINE_MODE

if not is_offline and serial is not None:
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.02)
        time.sleep(1.2)
        ser.reset_input_buffer()
    except Exception as e:
        print(f"[INFO] Port {SERIAL_PORT} tidak ditemukan ({e}). Beralih otomatis ke MODE OFFLINE.")
        is_offline = True
else:
    is_offline = True


def send_cmd(cmd_str):
    if is_offline:
        sim.send_cmd(cmd_str)
    elif ser and ser.is_open:
        ser.write((cmd_str.strip() + "\n").encode("utf-8"))


# ==============================================================================
# BUFFER DATA & STATE TUNING
# ==============================================================================
t_buf    = deque(maxlen=MAX_POINTS)
sp_buf   = deque(maxlen=MAX_POINTS)
act_buf  = deque(maxlen=MAX_POINTS)
err_buf  = deque(maxlen=MAX_POINTS)
pwm_buf  = deque(maxlen=MAX_POINTS)
full_log = []

state = {
    "t0_ms": None,
    "kp": 1.0, "ki": 0.0, "kd": 0.0, "sp": 0.0,
    "ku": 30.0, "tu": 0.288,
    "zn_rule": "Classic PID",
    "tune_active": False,
    "last_step_t": 0.0,
    "peak_t": [], "peak_y": [],
    "status": f"{'[OFFLINE SIM]' if is_offline else f'[ESP32 {SERIAL_PORT}]'} Siap Tuning PID & Ziegler-Nichols"
}

# ==============================================================================
# SETUP GRAFIK 3 PANEL (SUDUT, ERROR, PWM)
# ==============================================================================
fig = plt.figure(figsize=(11.5, 9.0))
plt.subplots_adjust(left=0.08, right=0.97, top=0.92, bottom=0.31, hspace=0.25)

ax1 = fig.add_subplot(3, 1, 1)
ax2 = fig.add_subplot(3, 1, 2, sharex=ax1)
ax3 = fig.add_subplot(3, 1, 3, sharex=ax1)

# Panel 1: Setpoint vs Sudut Aktual + Titik Puncak ZN
line_sp,  = ax1.plot([], [], "r--", lw=1.6, label="Setpoint (°)")
line_act, = ax1.plot([], [], "b-",  lw=1.8, label="Aktual Encoder (°)")
pts_peak, = ax1.plot([], [], "go",  ms=6,   label="Puncak Osilasi (Pu)")
ax1.set_ylabel("Sudut (°)")
ax1.grid(True, ls=":", alpha=0.7)
ax1.legend(loc="upper right", fontsize=8.5)

# Panel 2: Error Sudut
line_err, = ax2.plot([], [], color="#d95f02", lw=1.5, label="Error = SP - Aktual (°)")
ax2.axhline(0, color="k", lw=0.8)
ax2.set_ylabel("Error (°)")
ax2.grid(True, ls=":", alpha=0.7)
ax2.legend(loc="upper right", fontsize=8.5)

# Panel 3: Sinyal PWM Aktuator (-255 s.d. +255)
line_pwm, = ax3.plot([], [], color="#2b6cb0", lw=1.6, label="Sinyal PWM (-255 s.d. +255)")
ax3.axhline(255,  color="r", ls=":", lw=0.8)
ax3.axhline(-255, color="r", ls=":", lw=0.8)
ax3.axhline(0,    color="k", lw=0.8)
ax3.set_ylim(-275, 275)
ax3.set_ylabel("PWM")
ax3.set_xlabel("Waktu (detik)")
ax3.grid(True, ls=":", alpha=0.7)
ax3.legend(loc="upper right", fontsize=8.5)

# ==============================================================================
# PANEL KONTROL DI BAGIAN BAWAH (4 BARIS RAPI)
# ==============================================================================
# --- BARIS 1: Parameter PID Live & Mode P-Only ZN ---
tb_kp = TextBox(plt.axes([0.11, 0.225, 0.10, 0.036]), "Kp ", initial="1.0")
tb_ki = TextBox(plt.axes([0.26, 0.225, 0.10, 0.036]), "Ki ", initial="0.0")
tb_kd = TextBox(plt.axes([0.41, 0.225, 0.10, 0.036]), "Kd ", initial="0.0")
btn_send_pid = Button(plt.axes([0.53, 0.225, 0.18, 0.036]), "Kirim KP, KI, KD", color="#e3f2fd")
btn_p_only   = Button(plt.axes([0.73, 0.225, 0.24, 0.036]), "Mode P-Only ZN (Ki=0, Kd=0)", color="#fff3e0")

# --- BARIS 2: Uji Step Setpoint ---
tb_sp     = TextBox(plt.axes([0.11, 0.172, 0.10, 0.036]), "SP (°) ", initial="30.0")
btn_sp    = Button(plt.axes([0.22, 0.172, 0.11, 0.036]), "Kirim SP", color="#e8f5e9")
btn_m45   = Button(plt.axes([0.36, 0.172, 0.11, 0.036]), "Step -45°")
btn_m30   = Button(plt.axes([0.48, 0.172, 0.11, 0.036]), "Step -30°")
btn_0     = Button(plt.axes([0.60, 0.172, 0.11, 0.036]), "Step 0°")
btn_p30   = Button(plt.axes([0.72, 0.172, 0.11, 0.036]), "Step +30°")
btn_p45   = Button(plt.axes([0.84, 0.172, 0.13, 0.036]), "Step +45°")

# --- BARIS 3: Detektor & Kalkulator Ziegler-Nichols (ZN) ---
tb_ku       = TextBox(plt.axes([0.11, 0.118, 0.09, 0.036]), "Ku ", initial="30.0")
tb_tu       = TextBox(plt.axes([0.26, 0.118, 0.09, 0.036]), "Pu (s) ", initial="0.288")
btn_det_pu  = Button(plt.axes([0.37, 0.118, 0.17, 0.036]), "Deteksi Pu Grafik", color="#f3e5f5")
btn_zn_pid  = Button(plt.axes([0.55, 0.118, 0.14, 0.036]), "ZN Classic PID", color="#bbdefb")
btn_zn_no   = Button(plt.axes([0.70, 0.118, 0.14, 0.036]), "ZN No-Overshoot", color="#e1f5fe")
btn_zn_pi   = Button(plt.axes([0.85, 0.118, 0.12, 0.036]), "ZN PI Only", color="#e0f7fa")

# --- BARIS 4: Kontrol Utama & Simpan Bukti ---
btn_tune  = Button(plt.axes([0.08, 0.045, 0.21, 0.042]), "TUNE=1 (Aktifkan)", color="#c8e6c9")
btn_stop  = Button(plt.axes([0.31, 0.045, 0.21, 0.042]), "STOP / TUNE=0", color="#ffcdd2")
btn_zero  = Button(plt.axes([0.54, 0.045, 0.20, 0.042]), "ZERO & Clear")
btn_save  = Button(plt.axes([0.76, 0.045, 0.21, 0.042]), "Simpan CSV & PNG", color="#d1c4e9")

# ==============================================================================
# FUNGSI AKSI TOMBOL & PERHITUNGAN ZIEGLER-NICHOLS
# ==============================================================================
def parse_float(txt, default):
    try:
        return float(txt)
    except ValueError:
        return default


def apply_pid(kp, ki, kd):
    state["kp"], state["ki"], state["kd"] = float(kp), float(ki), float(kd)
    tb_kp.set_val(f"{state['kp']:.4g}")
    tb_ki.set_val(f"{state['ki']:.4g}")
    tb_kd.set_val(f"{state['kd']:.4g}")
    send_cmd(f"KP={state['kp']}")
    send_cmd(f"KI={state['ki']}")
    send_cmd(f"KD={state['kd']}")
    state["status"] = f"PID Terkirim: Kp={state['kp']:.4g}, Ki={state['ki']:.4g}, Kd={state['kd']:.4g}"


def send_step(deg):
    sp = max(-300.0, min(300.0, float(deg)))
    state["sp"] = sp
    tb_sp.set_val(f"{sp:.1f}")
    if not state["tune_active"]:
        send_cmd("TUNE=1")
        state["tune_active"] = True
    send_cmd(f"SP={sp:.2f}")
    state["last_step_t"] = t_buf[-1] if t_buf else 0.0
    state["peak_t"], state["peak_y"] = [], []
    state["status"] = f"Step Setpoint: {sp:+.1f}°"


def detect_pu_from_plot(event):
    if len(t_buf) < 25:
        state["status"] = "Data kurang: jalankan step osilasi minimal 1-2 detik."
        return

    t_arr = np.array(t_buf, dtype=float)
    y_arr = np.array(act_buf, dtype=float)
    mask = t_arr >= state["last_step_t"]
    if np.sum(mask) < 20:
        mask = np.ones_like(t_arr, dtype=bool)

    t_seg, y_seg = t_arr[mask], y_arr[mask]
    y_mean = np.mean(y_seg)
    peaks = []
    for i in range(1, len(y_seg) - 1):
        if y_seg[i] > y_seg[i - 1] and y_seg[i] >= y_seg[i + 1] and y_seg[i] > y_mean:
            if not peaks or (i - peaks[-1]) >= 4:
                peaks.append(i)

    if len(peaks) < 2:
        state["status"] = "Puncak osilasi < 2. Naikkan Kp (mode P-Only) hingga berosilasi."
        return

    pk_t, pk_y = t_seg[peaks], y_seg[peaks]
    tu_est = float(np.mean(np.diff(pk_t)))
    ku_est = parse_float(tb_kp.text, state["kp"])

    state["ku"], state["tu"] = ku_est, tu_est
    state["peak_t"], state["peak_y"] = pk_t.tolist(), pk_y.tolist()
    tb_ku.set_val(f"{ku_est:.4g}")
    tb_tu.set_val(f"{tu_est:.4f}")
    state["status"] = f"ZN Terdeteksi: Ku={ku_est:.4g}, Pu={tu_est:.4f} s ({len(peaks)} puncak). Klik tombol ZN!"


def apply_zn_rule(rule_type):
    ku = parse_float(tb_ku.text, state["ku"])
    tu = parse_float(tb_tu.text, state["tu"])
    if ku <= 0 or tu <= 0:
        state["status"] = "Error ZN: Nilai Ku dan Pu harus > 0."
        return

    if rule_type == "CLASSIC":
        kp, ki, kd = 0.60 * ku, (1.20 * ku) / tu, 0.075 * ku * tu
        label = "Classic PID"
    elif rule_type == "NO_OVERSHOOT":
        kp, ki, kd = 0.20 * ku, (0.40 * ku) / tu, (0.20 / 3.0) * ku * tu
        label = "No-Overshoot PID"
    else:
        kp, ki, kd = 0.45 * ku, (0.54 * ku) / tu, 0.0
        label = "PI Controller"

    apply_pid(kp, ki, kd)
    state["status"] = f"ZN [{label}] diterapkan -> Kp={kp:.3f}, Ki={ki:.3f}, Kd={kd:.3f}"


def clear_all(event):
    send_cmd("ZERO")
    t_buf.clear(); sp_buf.clear(); act_buf.clear(); err_buf.clear(); pwm_buf.clear()
    full_log.clear()
    state["t0_ms"] = None
    state["last_step_t"] = 0.0
    state["peak_t"], state["peak_y"] = [], []
    state["status"] = "Encoder di-ZERO & grafik dibersihkan."


def save_data(event):
    if not full_log:
        state["status"] = "Belum ada data untuk disimpan."
        return
    base_dir = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd()
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    tag = "offline" if is_offline else "esp32"
    csv_path = os.path.join(base_dir, f"tuning_pid_zn_{tag}_{ts}.csv")
    png_path = os.path.join(base_dir, f"tuning_pid_zn_{tag}_{ts}.png")

    fig.savefig(png_path, dpi=300)
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["waktu_s", "setpoint_deg", "aktual_deg", "error_deg", "pwm", "Kp", "Ki", "Kd"])
        w.writerows(full_log)
    state["status"] = f"Tersimpan: {os.path.basename(csv_path)} & .png"
    print(f"[SAVED] {csv_path}\n[SAVED] {png_path}")


# Hubungkan Event Widget
btn_send_pid.on_clicked(lambda _: apply_pid(
    parse_float(tb_kp.text, state["kp"]),
    parse_float(tb_ki.text, state["ki"]),
    parse_float(tb_kd.text, state["kd"])
))
btn_p_only.on_clicked(lambda _: apply_pid(parse_float(tb_kp.text, state["kp"]), 0.0, 0.0))

btn_sp.on_clicked(lambda _: send_step(parse_float(tb_sp.text, state["sp"])))
btn_m45.on_clicked(lambda _: send_step(-45.0))
btn_m30.on_clicked(lambda _: send_step(-30.0))
btn_0.on_clicked(lambda _: send_step(0.0))
btn_p30.on_clicked(lambda _: send_step(30.0))
btn_p45.on_clicked(lambda _: send_step(45.0))

btn_det_pu.on_clicked(detect_pu_from_plot)
btn_zn_pid.on_clicked(lambda _: apply_zn_rule("CLASSIC"))
btn_zn_no.on_clicked(lambda _: apply_zn_rule("NO_OVERSHOOT"))
btn_zn_pi.on_clicked(lambda _: apply_zn_rule("PI"))

btn_tune.on_clicked(lambda _: (send_cmd("TUNE=1"), state.update({"tune_active": True, "status": "TUNE=1 AKTIF"})))
btn_stop.on_clicked(lambda _: (send_cmd("TUNE=0"), state.update({"tune_active": False, "status": "STOP / TUNE=0"})))
btn_zero.on_clicked(clear_all)
btn_save.on_clicked(save_data)

# ==============================================================================
# LOOP UPDATE REAL-TIME (50 Hz)
# ==============================================================================
def append_sample(t_ms, sp, act, pwm):
    if state["t0_ms"] is None:
        state["t0_ms"] = t_ms
    t_sec = (t_ms - state["t0_ms"]) / 1000.0
    err = sp - act

    t_buf.append(t_sec)
    sp_buf.append(sp)
    act_buf.append(act)
    err_buf.append(err)
    pwm_buf.append(pwm)
    full_log.append([round(t_sec, 3), round(sp, 2), round(act, 2), round(err, 2), pwm, state["kp"], state["ki"], state["kd"]])


def update_plot(frame):
    if is_offline:
        t_ms, sp, act, pwm = sim.step(0.02)
        append_sample(t_ms, sp, act, pwm)
    elif ser and ser.is_open:
        while ser.in_waiting > 0:
            try:
                raw = ser.readline().decode("utf-8", errors="ignore").strip()
                parts = raw.split(",")
                if len(parts) in (3, 4):
                    t_ms = float(parts[0])
                    sp = float(parts[1])
                    act = float(parts[2])
                    # Jika ESP32 mengirim 4 kolom gunakan PWM asli, jika 3 kolom estimasi dari P+I
                    if len(parts) == 4:
                        pwm = int(float(parts[3]))
                    else:
                        pwm = int(max(-255, min(255, round(state["kp"] * (sp - act))))) if state["tune_active"] else 0
                    append_sample(t_ms, sp, act, pwm)
            except ValueError:
                pass

    if len(t_buf) > 1:
        line_sp.set_data(t_buf, sp_buf)
        line_act.set_data(t_buf, act_buf)
        line_err.set_data(t_buf, err_buf)
        line_pwm.set_data(t_buf, pwm_buf)
        pts_peak.set_data(state["peak_t"], state["peak_y"])

        t_end = t_buf[-1]
        ax1.set_xlim(max(0.0, t_end - WINDOW_SEC), t_end + 0.3)

        y_min = min(min(sp_buf), min(act_buf)) - 8.0
        y_max = max(max(sp_buf), max(act_buf)) + 8.0
        ax1.set_ylim(y_min, y_max)

        e_max = max(5.0, max(abs(min(err_buf)), abs(max(err_buf))) * 1.15)
        ax2.set_ylim(-e_max, e_max)

        ax1.set_title(
            f"PID(Kp={state['kp']:.3g}, Ki={state['ki']:.3g}, Kd={state['kd']:.3g}) | "
            f"SP: {sp_buf[-1]:.1f}° | Aktual: {act_buf[-1]:.2f}° | Err: {err_buf[-1]:.2f}° | PWM: {pwm_buf[-1]}",
            fontsize=9.5, fontweight="bold"
        )

    fig.suptitle(state["status"], fontsize=9.5, color="#1565c0", y=0.97)
    return line_sp, line_act, line_err, line_pwm, pts_peak


ani = FuncAnimation(fig, update_plot, interval=20, blit=False, cache_frame_data=False)
plt.show()

if ser and ser.is_open:
    send_cmd("TUNE=0")
    ser.close()