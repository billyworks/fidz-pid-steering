import os
import csv
import time
import threading
from collections import deque
from datetime import datetime
import numpy as np
import serial
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import TextBox, Button

# ==========================================
# KONFIGURASI PORT SERIAL ESP32
# ==========================================
SERIAL_PORT = "COM9"        # Ganti sesuai port ESP32 Anda (misal "COM4" atau "/dev/ttyUSB0")
BAUD_RATE   = 115200
WINDOW_SEC  = 12.0
MAX_POINTS  = int(WINDOW_SEC * 50)

ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.02)
serial_lock = threading.Lock()
time.sleep(2.0)  # Tunggu ESP32 selesai boot & setup()

t_start   = time.time()
t_buf     = deque(maxlen=MAX_POINTS)
sp_buf    = deque(maxlen=MAX_POINTS)
act_buf   = deque(maxlen=MAX_POINTS)
err_buf   = deque(maxlen=MAX_POINTS)
upid_buf  = deque(maxlen=MAX_POINTS)
vcomp_buf = deque(maxlen=MAX_POINTS)
full_log  = []

state = {
    "sp": 0.0, "act": 0.0, "ticks": 0, "err": 0.0,
    "upid": 0.0, "vcomp": 0.0, "bcw": 25.0, "bccw": 25.0,
    "edb": 0.35, "mode": 0, "status_msg": "Siap Kalibrasi FIDZ"
}

def send_cmd(cmd_str):
    with serial_lock:
        if ser.is_open:
            ser.write((cmd_str.strip() + "\n").encode("utf-8"))

# ==========================================
# SETUP GRAFIK 3 PANEL
# ==========================================
fig = plt.figure(figsize=(11.2, 8.8))
plt.subplots_adjust(left=0.09, right=0.96, top=0.91, bottom=0.33, hspace=0.28)

ax1 = fig.add_subplot(3, 1, 1)
ax2 = fig.add_subplot(3, 1, 2, sharex=ax1)
ax3 = fig.add_subplot(3, 1, 3, sharex=ax1)

line_sp,  = ax1.plot([], [], "r--", lw=1.6, label="Target Setpoint (°)")
line_act, = ax1.plot([], [], "b-",  lw=1.8, label="Sudut Aktual Encoder (°)")
ax1.set_ylabel("Sudut (°)"); ax1.grid(True, ls=":"); ax1.legend(loc="upper right")

line_err, = ax2.plot([], [], color="#d95f02", lw=1.5, label="Error Sudut (°)")
ax2.axhline(0, color="k", lw=0.8)
band_poly = ax2.axhspan(-0.35, 0.35, color="#7fc97f", alpha=0.28, label="Pita Deadband ±e_db")
ax2.set_ylabel("Error (°)"); ax2.grid(True, ls=":"); ax2.legend(loc="upper right")

line_upid,  = ax3.plot([], [], color="#999999", ls="--", lw=1.3, label="u_PID (Sebelum FIDZ)")
line_vcomp, = ax3.plot([], [], color="#7570b3", lw=1.6, label="v_comp (Sesudah FIDZ ±b)")
ax3.axhline(0, color="k", lw=0.8)
ax3.set_ylabel("PWM (0-255)"); ax3.set_xlabel("Waktu (detik)"); ax3.grid(True, ls=":"); ax3.legend(loc="upper right")

# ==========================================
# PANEL KONTROL KHUSUS KALIBRASI & TUNING FIDZ
# ==========================================
# Baris 1: Auto-Kalibrasi Open-Loop (Mencari b_cw dan b_ccw)
btn_ramp_cw  = Button(plt.axes([0.09, 0.24, 0.21, 0.04]), "1A. Auto Cari b_cw (CW)", color="#fff3e0")
btn_ramp_ccw = Button(plt.axes([0.32, 0.24, 0.22, 0.04]), "1B. Auto Cari b_ccw (CCW)", color="#fff3e0")
tb_pwm       = TextBox(plt.axes([0.62, 0.24, 0.08, 0.04]), "PWM ", initial="20")
btn_mcw      = Button(plt.axes([0.71, 0.24, 0.12, 0.04]), "Tes +CW")
btn_mccw     = Button(plt.axes([0.84, 0.24, 0.12, 0.04]), "Tes -CCW")

btn_ramp_cw.on_clicked(lambda e: (state.update({"status_msg": "Mencari ambang gerak CW..."}), send_cmd("RAMP_CW")))
btn_ramp_ccw.on_clicked(lambda e: (state.update({"status_msg": "Mencari ambang gerak CCW..."}), send_cmd("RAMP_CCW")))
btn_mcw.on_clicked(lambda e: send_cmd(f"PWM_CW {tb_pwm.text}"))
btn_mccw.on_clicked(lambda e: send_cmd(f"PWM_CCW {tb_pwm.text}"))

# Baris 2: Input & Penyesuaian Nilai FIDZ (b_cw, b_ccw, e_db) + PID Terkunci
tb_bcw  = TextBox(plt.axes([0.11, 0.18, 0.09, 0.04]), "b_cw ", initial="25.0")
tb_bccw = TextBox(plt.axes([0.27, 0.18, 0.09, 0.04]), "b_ccw ", initial="25.0")
tb_edb  = TextBox(plt.axes([0.43, 0.18, 0.09, 0.04]), "e_db ", initial="0.35")
tb_kp   = TextBox(plt.axes([0.59, 0.18, 0.08, 0.04]), "Kp ", initial="18.0")
tb_ki   = TextBox(plt.axes([0.73, 0.18, 0.08, 0.04]), "Ki ", initial="0.0")
tb_kd   = TextBox(plt.axes([0.87, 0.18, 0.09, 0.04]), "Kd ", initial="0.649")

def sync_params():
    """Kirim seluruh isi TextBox ke ESP32 otomatis agar tidak lupa tekan Enter."""
    param_map = [
        ("BCW", tb_bcw.text),
        ("BCCW", tb_bccw.text),
        ("EDB", tb_edb.text),
        ("KP", tb_kp.text),
        ("KI", tb_ki.text),
        ("KD", tb_kd.text),
    ]
    for prefix, raw_val in param_map:
        try:
            val = float(raw_val.strip())
            send_cmd(f"{prefix} {val}")
        except ValueError:
            pass

tb_bcw.on_submit(lambda v: sync_params())
tb_bccw.on_submit(lambda v: sync_params())
tb_edb.on_submit(lambda v: sync_params())
tb_kp.on_submit(lambda v: sync_params())
tb_ki.on_submit(lambda v: sync_params())
tb_kd.on_submit(lambda v: sync_params())

# Sinkronisasi nilai awal saat skrip pertama kali dijalankan
sync_params()

# Baris 3: Uji Reversal Closed-Loop (Untuk Validasi & Fine-Tuning)
btn_rev  = Button(plt.axes([0.09, 0.11, 0.25, 0.04]), "2. Uji Reversal (+30° ↔ -30°)", color="#e3f2fd")
btn_p30  = Button(plt.axes([0.36, 0.11, 0.13, 0.04]), "Step +30°")
btn_m30  = Button(plt.axes([0.50, 0.11, 0.13, 0.04]), "Step -30°")
btn_p45  = Button(plt.axes([0.64, 0.11, 0.13, 0.04]), "Step +45°")
btn_0    = Button(plt.axes([0.78, 0.11, 0.18, 0.04]), "Step 0° (Tengah)")

def send_step_with_sync(deg):
    sync_params()
    send_cmd(f"SP {deg}")

def run_reversal_test(event):
    def worker():
        state["status_msg"] = "Uji Reversal (+30° -> -30° -> 0°) berjalan..."
        sync_params()
        send_cmd("ZERO")
        time.sleep(0.25)
        send_cmd("FIDZ_ON")
        time.sleep(0.5)
        send_cmd("SP 30")
        time.sleep(2.5)
        send_cmd("SP -30")
        time.sleep(2.5)
        send_cmd("SP 0")
        time.sleep(2.5)
        state["status_msg"] = "Uji Reversal selesai. Cek grafik & simpan jika sudah halus."
    threading.Thread(target=worker, daemon=True).start()

btn_rev.on_clicked(run_reversal_test)
btn_p30.on_clicked(lambda e: send_step_with_sync(30))
btn_m30.on_clicked(lambda e: send_step_with_sync(-30))
btn_p45.on_clicked(lambda e: send_step_with_sync(45))
btn_0.on_clicked(lambda e: send_step_with_sync(0))

# Baris 4: Kontrol Utama & Simpan Bukti Kalibrasi
btn_on   = Button(plt.axes([0.09, 0.04, 0.20, 0.042]), "Aktifkan PID+FIDZ", color="#e8f5e9")
btn_off  = Button(plt.axes([0.31, 0.04, 0.20, 0.042]), "STOP Motor", color="#ffebee")
btn_zero = Button(plt.axes([0.53, 0.04, 0.20, 0.042]), "ZERO Encoder")
btn_save = Button(plt.axes([0.75, 0.04, 0.21, 0.042]), "3. Simpan Bukti CSV/PNG", color="#f3e5f5")

def activate_fidz(event):
    sync_params()
    send_cmd("FIDZ_ON")
    state["status_msg"] = "PID + FIDZ Aktif."

def save_calibration(event):
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    png_name = f"kalibrasi_fidz_bcw{state['bcw']:.0f}_bccw{state['bccw']:.0f}_{ts}.png"
    csv_name = f"kalibrasi_fidz_bcw{state['bcw']:.0f}_bccw{state['bccw']:.0f}_{ts}.csv"

    # Prioritas 1: Subfolder 'hasil_kalibrasi' di direktori skrip berada
    # Prioritas 2 (Fallback): Folder profil user jika folder skrip diblokir Windows Security/OneDrive
    candidate_dirs = [
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "hasil_kalibrasi"),
        os.path.join(os.path.expanduser("~"), "hasil_kalibrasi_fidz"),
    ]

    for out_dir in candidate_dirs:
        try:
            os.makedirs(out_dir, exist_ok=True)
            png_path = os.path.join(out_dir, png_name)
            csv_path = os.path.join(out_dir, csv_name)

            fig.savefig(png_path, dpi=300)
            with open(csv_path, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["waktu_s", "sp_deg", "actual_deg", "encoder_ticks", "error_deg", "u_pid", "v_comp", "b_cw", "b_ccw", "e_db"])
                w.writerows(full_log)

            state["status_msg"] = f"Tersimpan: {csv_path}"
            print(f"[TERSIMPAN] PNG: {png_path}")
            print(f"[TERSIMPAN] CSV: {csv_path}")
            return
        except PermissionError as err:
            print(f"[PERINGATAN IZIN] Gagal menulis ke {out_dir}: {err}")

    state["status_msg"] = "Gagal simpan: Semua direktori tujuan ditolak sistem."

btn_on.on_clicked(activate_fidz)
btn_off.on_clicked(lambda e: (state.update({"status_msg": "Motor dihentikan (STOP)."}), send_cmd("STOP")))
btn_zero.on_clicked(lambda e: (state.update({"status_msg": "Encoder di-nolkan (ZERO)."}), send_cmd("ZERO")))
btn_save.on_clicked(save_calibration)

# ==========================================
# PEMBARUAN REAL-TIME & DETEKSI CHATTERING
# ==========================================
def update_plot(frame):
    global band_poly
    while ser.in_waiting > 0:
        try:
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            if raw.startswith("EVENT,"):
                _, ev_name, ev_val = raw.split(",")
                if ev_name == "FOUND_BCW":
                    val = float(ev_val)
                    tb_bcw.set_val(f"{val:.1f}")
                    state["status_msg"] = f"Ditemukan b_cw = {val:.1f} PWM! Sekarang klik Auto Cari b_ccw."
                elif ev_name == "FOUND_BCCW":
                    val = float(ev_val)
                    tb_bccw.set_val(f"{val:.1f}")
                    state["status_msg"] = f"Ditemukan b_ccw = {val:.1f} PWM! Lanjut klik Uji Reversal."
                elif "TIMEOUT" in ev_name:
                    state["status_msg"] = "Timeout: Motor tidak bergerak hingga PWM 120. Cek daya baterai/IBT-2!"
            elif raw.startswith("DATA,"):
                parts = raw.split(",")[1:]
                if len(parts) == 10:
                    t_now = time.time() - t_start
                    sp, act = float(parts[0]), float(parts[1])
                    ticks   = int(parts[2])
                    err, upid, vcomp = float(parts[3]), float(parts[4]), float(parts[5])
                    bcw, bccw, edb   = float(parts[6]), float(parts[7]), float(parts[8])
                    mode = int(parts[9])

                    state.update({
                        "sp": sp, "act": act, "ticks": ticks, "err": err,
                        "upid": upid, "vcomp": vcomp, "bcw": bcw, "bccw": bccw,
                        "edb": edb, "mode": mode
                    })
                    t_buf.append(t_now); sp_buf.append(sp); act_buf.append(act)
                    err_buf.append(err); upid_buf.append(upid); vcomp_buf.append(vcomp)
                    full_log.append([round(t_now, 3), sp, act, ticks, err, upid, vcomp, bcw, bccw, edb])
        except ValueError:
            pass

    chat_warn = ""
    if len(t_buf) > 10:
        line_sp.set_data(t_buf, sp_buf); line_act.set_data(t_buf, act_buf)
        line_err.set_data(t_buf, err_buf)
        line_upid.set_data(t_buf, upid_buf); line_vcomp.set_data(t_buf, vcomp_buf)

        ax1.set_xlim(max(0, t_buf[-1] - WINDOW_SEC), t_buf[-1] + 0.3)
        ax1.set_ylim(min(min(sp_buf), min(act_buf)) - 8, max(max(sp_buf), max(act_buf)) + 8)
        e_max = max(3.0, max(abs(min(err_buf)), abs(max(err_buf))) + 2.0)
        ax2.set_ylim(-e_max, e_max)
        p_max = max(50.0, max(abs(min(vcomp_buf)), abs(max(vcomp_buf))) + 15.0)
        ax3.set_ylim(-p_max, p_max)

        band_poly.remove()
        band_poly = ax2.axhspan(-state["edb"], state["edb"], color="#7fc97f", alpha=0.28)

        # Deteksi otomatis jika terjadi chattering (perubahan tanda v_comp >= 8x dalam 1 detik terakhir)
        recent_v = np.array(list(vcomp_buf)[-50:])
        sign_flips = np.sum(np.diff(np.sign(recent_v)) != 0)
        if state["mode"] == 1 and sign_flips >= 8:
            chat_warn = " [PERINGATAN: CHATTERING! Turunkan b atau naikkan e_db]"

    ax1.set_title(
        f"b_cw={state['bcw']:.1f} | b_ccw={state['bccw']:.1f} | e_db=±{state['edb']:.2f}° | "
        f"Sudut: {state['act']:.2f}° ({state['ticks']} ticks) | Err: {state['err']:.2f}°{chat_warn}",
        fontsize=9.5, fontweight="bold", color=("red" if chat_warn else "black")
    )
    fig.suptitle(state["status_msg"], fontsize=9.5, color="#1b5e20", y=0.97)
    return line_sp, line_act, line_err, line_upid, line_vcomp

ani = FuncAnimation(fig, update_plot, interval=30, blit=False, cache_frame_data=False)

try:
    plt.show()
finally:
    send_cmd("STOP")
    ser.close()