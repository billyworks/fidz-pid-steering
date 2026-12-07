import csv
import os
import threading
import time
from collections import deque
from datetime import datetime

import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib.widgets import Button, TextBox
import numpy as np
import serial

# Mencegah jendela grafik merebut fokus keyboard dari terminal di Windows
mpl.rcParams["figure.raise_window"] = False

# ==============================================================================
# KONFIGURASI EKSPERIMEN (IDENTIK UNTUK PID_PURE & PID_FIDZ)
# ==============================================================================
SERIAL_PORT = "COM9"            # Sesuaikan dengan port COM ESP32 di Device Manager
SERIAL_BAUD = 115200
WINDOW_SAMPLES = 1800            # Menampilkan 36 detik terakhir (memuat penuh 1 siklus auto-seq @ 50 Hz)

SAFE_STEER_LIMIT_DEG = 300.0     # Batas aman sudut kemudi (±derajat)

# Skema Zero-Crossing Step Reversal:
# 0 -> (+30) -> (-30) -> (+60) -> (-60) -> (+90) -> (-90) -> (+150) -> (-150) -> 0
ZERO_CROSSING_SEQUENCE = (
    30.0, -30.0,
    60.0, -60.0,
    90.0, -90.0,
    150.0, -150.0,
    0.0,
)
HOLD_SEC = 3.5                   # Durasi tahan tiap step (detik)
PRE_SEQ_SETTLE_SEC = 1.2         # Jeda awal setelah ZERO sebelum step pertama

# Parameter awal (sesuaikan agar identik dengan nilai default di firmware ESP32)
DEFAULT_KP = 15.0
DEFAULT_KI = 0.001
DEFAULT_KD = 0.6

DEFAULT_BCW = 10.0
DEFAULT_BCCW = 11.0
DEFAULT_EDB = 0.45
DEFAULT_EFULL = 2.50


def compute_transient_metrics(t_rel, y_seg, pwm_seg, target_sp, y0):
    """
    Menghitung metrik respon transien & backlash untuk langkah positif maupun
    pembalikan arah melintasi nol (zero-crossing step reversal).
    """
    step_amp = target_sp - y0
    if abs(step_amp) < 1.0 or len(t_rel) < 15:
        return None

    direction = 1.0 if step_amp > 0 else -1.0

    # Normalisasi respon undak: 0.0 pada posisi awal y0, 1.0 pada target_sp
    u = (y_seg - y0) / step_amp

    # 1. Reversal / Dead-Time Delay: waktu hingga sudut bergerak >= 0.25 deg ke arah target
    idx_move = np.where(direction * (y_seg - y0) >= 0.25)[0]
    rev_delay = float(t_rel[idx_move[0]]) if len(idx_move) > 0 else float("nan")

    # 2. Rata-rata 20% sampel akhir sebagai nilai kondisi tunak (steady-state)
    n_ss = max(5, int(0.2 * len(u)))
    u_ss = float(np.mean(u[-n_ss:]))
    y_ss = float(np.mean(y_seg[-n_ss:]))

    # 3. Puncak & Maximum Overshoot (absolut derajat & % terhadap |step_amp|)
    idx_peak = int(np.argmax(u))
    y_peak = float(y_seg[idx_peak])
    t_peak = float(t_rel[idx_peak])
    overshoot_deg = max(0.0, direction * (y_peak - target_sp))
    overshoot_pct = (overshoot_deg / abs(step_amp)) * 100.0

    # 4. Rise Time (10% ke 90% dari respon tunak)
    ref_u = u_ss if abs(u_ss) > 0.5 else 1.0
    idx_10 = np.where(u >= 0.10 * ref_u)[0]
    idx_90 = np.where(u >= 0.90 * ref_u)[0]
    if len(idx_10) > 0 and len(idx_90) > 0 and idx_90[0] >= idx_10[0]:
        rise_time = float(t_rel[idx_90[0]] - t_rel[idx_10[0]])
    else:
        rise_time = float("nan")

    # 5. Settling Time pita toleransi ±2% terhadap |step_amp|
    outside_2pct = np.where(np.abs(u - 1.0) > 0.02)[0]
    if len(outside_2pct) == 0:
        ts_2pct = 0.0
        settled = True
    elif outside_2pct[-1] >= len(u) - 1:
        ts_2pct = float(t_rel[-1])
        settled = False
    else:
        ts_2pct = float(t_rel[outside_2pct[-1] + 1])
        settled = True

    # 6. Settling Time pita toleransi absolut ±1.0 deg
    outside_1deg = np.where(np.abs(y_seg - target_sp) > 1.0)[0]
    if len(outside_1deg) == 0:
        ts_1deg = 0.0
    elif outside_1deg[-1] >= len(u) - 1:
        ts_1deg = float(t_rel[-1])
    else:
        ts_1deg = float(t_rel[outside_1deg[-1] + 1])

    ess_deg = abs(target_sp - y_ss)
    mae_deg = float(np.mean(np.abs(target_sp - y_seg)))
    tv_pwm = int(np.sum(np.abs(np.diff(pwm_seg)))) if len(pwm_seg) > 1 else 0

    return {
        "y0_deg": round(float(y0), 2),
        "target_sp_deg": round(float(target_sp), 2),
        "step_amp_deg": round(float(step_amp), 2),
        "rev_delay_s": round(rev_delay, 3) if not np.isnan(rev_delay) else None,
        "rise_time_s": round(rise_time, 3) if not np.isnan(rise_time) else None,
        "t_peak_s": round(t_peak, 3),
        "y_peak_deg": round(float(y_peak), 2),
        "overshoot_deg": round(overshoot_deg, 2),
        "overshoot_pct": round(overshoot_pct, 2),
        "settling_time_2pct_s": round(ts_2pct, 3),
        "settling_time_1deg_s": round(ts_1deg, 3),
        "settled": settled,
        "y_ss_deg": round(y_ss, 2),
        "ess_deg": round(ess_deg, 3),
        "mae_deg": round(mae_deg, 3),
        "tv_pwm": tv_pwm,
    }


class Esp32UniversalTransientLogger:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.02)
        time.sleep(1.5)  # Tunggu ESP32 selesai inisialisasi
        self.ser.reset_input_buffer()

        self.lock = threading.Lock()
        self.running = True
        self.seq_running = False
        self._updating_ui = False
        self._ui_dirty = False

        # Mode operasi: "PID_PURE" atau "PID_FIDZ"
        self.mode_name = "PID_PURE"
        self.run_no = "1"

        # Buffer grafik real-time
        self.t_buf = deque(maxlen=WINDOW_SAMPLES)
        self.sp_buf = deque(maxlen=WINDOW_SAMPLES)
        self.act_buf = deque(maxlen=WINDOW_SAMPLES)
        self.err_buf = deque(maxlen=WINDOW_SAMPLES)
        self.pwm_buf = deque(maxlen=WINDOW_SAMPLES)

        # Penyimpanan penuh (lossless) & metadata tiap step
        self.all_records = []
        self.step_summaries = []
        self.t0_ms = None
        self.current_step_id = 0
        self.last_step_time = 0.0
        self.last_step_y0 = 0.0
        self.last_step_target = 0.0

        # Parameter PID & FIDZ
        self.kp_base = DEFAULT_KP
        self.ki_base = DEFAULT_KI
        self.kd_base = DEFAULT_KD
        self.b_cw = DEFAULT_BCW
        self.b_ccw = DEFAULT_BCCW
        self.e_db = DEFAULT_EDB
        self.e_full = DEFAULT_EFULL
        self.sp = 0.0
        self.tune_active = False

        # Widget UI
        self.tb_kp = None
        self.tb_ki = None
        self.tb_kd = None
        self.tb_bcw = None
        self.tb_bccw = None
        self.tb_edb = None
        self.tb_efull = None
        self.tb_sp = None
        self.tb_run = None
        self.btn_mode_pure = None
        self.btn_mode_fidz = None

    def send_raw(self, cmd_str):
        with self.lock:
            if self.ser and self.ser.is_open:
                self.ser.write((cmd_str.strip() + "\n").encode("utf-8"))

    def set_mode(self, mode_str):
        mode_upper = mode_str.strip().upper()
        if mode_upper not in ("PID_PURE", "PID_FIDZ"):
            return
        self.mode_name = mode_upper
        if self.mode_name == "PID_PURE":
            self.send_raw("FIDZ=0")
            print("\n[MODE] PID_PURE aktif (FIDZ=0). Pastikan firmware PID Pure / FIDZ=0 siap.")
        else:
            self.send_raw("FIDZ=1")
            self.send_raw(f"BCW={self.b_cw}")
            self.send_raw(f"BCCW={self.b_ccw}")
            self.send_raw(f"EDB={self.e_db}")
            self.send_raw(f"EFULL={self.e_full}")
            print(
                f"\n[MODE] PID_FIDZ aktif (FIDZ=1 | BCW={self.b_cw}, BCCW={self.b_ccw}, "
                f"EDB={self.e_db}°, EFULL={self.e_full}°)."
            )
        self._sync_textboxes()

    def enable_tune_mode(self):
        self.tune_active = True
        self.sp = 0.0
        self.send_raw("TUNE=1")
        self.send_raw(f"KP={self.kp_base}")
        self.send_raw(f"KI={self.ki_base}")
        self.send_raw(f"KD={self.kd_base}")
        if self.mode_name == "PID_FIDZ":
            self.send_raw("FIDZ=1")
            self.send_raw(f"BCW={self.b_cw}")
            self.send_raw(f"BCCW={self.b_ccw}")
            self.send_raw(f"EDB={self.e_db}")
            self.send_raw(f"EFULL={self.e_full}")
        else:
            self.send_raw("FIDZ=0")
        self._sync_textboxes()
        print(f"\n[AKTIF] TUNE=1 ({self.mode_name}) aktif, CAN 0x120 diabaikan sementara.")

    def stop_motor(self):
        self.seq_running = False
        self.tune_active = False
        self.sp = 0.0
        self.send_raw("STOP")
        self._sync_textboxes()
        print("\n[SAFE] STOP dikirim (Motor mati, urutan uji dihentikan).")

    def zero_encoder(self):
        self.seq_running = False
        self.sp = 0.0
        self.send_raw("ZERO")
        with self.lock:
            self.t_buf.clear()
            self.sp_buf.clear()
            self.act_buf.clear()
            self.err_buf.clear()
            self.pwm_buf.clear()
            self.all_records.clear()
            self.step_summaries.clear()
            self.t0_ms = None
            self.current_step_id = 0
            self.last_step_time = 0.0
            self.last_step_y0 = 0.0
            self.last_step_target = 0.0
        self._sync_textboxes()
        print("\n[ZERO] Posisi encoder dinolkan & buffer log sesi dibersihkan.")

    def set_kp(self, val):
        self.kp_base = float(val)
        self.send_raw(f"KP={self.kp_base}")
        self._sync_textboxes()
        print(f"\n[SET] Kp = {self.kp_base}")

    def set_ki(self, val):
        self.ki_base = float(val)
        self.send_raw(f"KI={self.ki_base}")
        self._sync_textboxes()
        print(f"\n[SET] Ki = {self.ki_base}")

    def set_kd(self, val):
        self.kd_base = float(val)
        self.send_raw(f"KD={self.kd_base}")
        self._sync_textboxes()
        print(f"\n[SET] Kd = {self.kd_base}")

    def set_pid(self, kp, ki, kd):
        self.kp_base, self.ki_base, self.kd_base = float(kp), float(ki), float(kd)
        self.send_raw(f"KP={self.kp_base}")
        self.send_raw(f"KI={self.ki_base}")
        self.send_raw(f"KD={self.kd_base}")
        self._sync_textboxes()
        print(f"\n[SET] PID -> Kp={self.kp_base}, Ki={self.ki_base}, Kd={self.kd_base}")

    def set_bcw(self, val):
        self.b_cw = float(val)
        self.send_raw(f"BCW={self.b_cw}")
        self._sync_textboxes()
        print(f"\n[SET] b_cw = {self.b_cw}")

    def set_bccw(self, val):
        self.b_ccw = float(val)
        self.send_raw(f"BCCW={self.b_ccw}")
        self._sync_textboxes()
        print(f"\n[SET] b_ccw = {self.b_ccw}")

    def set_edb(self, val):
        self.e_db = float(val)
        self.send_raw(f"EDB={self.e_db}")
        self._sync_textboxes()
        print(f"\n[SET] e_db = {self.e_db}°")

    def set_efull(self, val):
        self.e_full = max(self.e_db + 0.1, float(val))
        self.send_raw(f"EFULL={self.e_full}")
        self._sync_textboxes()
        print(f"\n[SET] e_full = {self.e_full}°")

    def set_sp(self, val):
        if not self.tune_active:
            self.enable_tune_mode()
        target = max(-SAFE_STEER_LIMIT_DEG, min(SAFE_STEER_LIMIT_DEG, float(val)))
        with self.lock:
            self.current_step_id += 1
            self.last_step_time = self.t_buf[-1] if self.t_buf else 0.0
            self.last_step_y0 = self.act_buf[-1] if self.act_buf else 0.0
            self.last_step_target = target
            self.sp = target
        self.send_raw(f"SP={self.sp}")
        self._sync_textboxes()
        print(f"\n[STEP #{self.current_step_id}] {self.last_step_y0:.2f}° -> {self.sp:.2f}°")

    def _sync_textboxes(self):
        if threading.current_thread() is not threading.main_thread():
            self._ui_dirty = True
            return

        if self._updating_ui:
            return
        self._updating_ui = True
        self._ui_dirty = False
        try:
            if self.tb_kp is not None:
                self.tb_kp.set_val(f"{self.kp_base:g}")
            if self.tb_ki is not None:
                self.tb_ki.set_val(f"{self.ki_base:g}")
            if self.tb_kd is not None:
                self.tb_kd.set_val(f"{self.kd_base:g}")
            if self.tb_bcw is not None:
                self.tb_bcw.set_val(f"{self.b_cw:g}")
            if self.tb_bccw is not None:
                self.tb_bccw.set_val(f"{self.b_ccw:g}")
            if self.tb_edb is not None:
                self.tb_edb.set_val(f"{self.e_db:g}")
            if self.tb_efull is not None:
                self.tb_efull.set_val(f"{self.e_full:g}")
            if self.tb_sp is not None:
                self.tb_sp.set_val(f"{self.sp:g}")
            if self.btn_mode_pure is not None and self.btn_mode_fidz is not None:
                if self.mode_name == "PID_PURE":
                    self.btn_mode_pure.color = "#bbdefb"
                    self.btn_mode_fidz.color = "#f1f5f9"
                else:
                    self.btn_mode_pure.color = "#f1f5f9"
                    self.btn_mode_fidz.color = "#c8e6c9"
        finally:
            self._updating_ui = False

    def serial_reader_worker(self):
        """Membaca data 4-kolom dari ESP32: currentMillis,setPoint,currentAngle,appliedPwm"""
        while self.running:
            try:
                raw_line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                if not raw_line or raw_line.startswith("#"):
                    continue

                parts = raw_line.split(",")
                if len(parts) not in (3, 4):
                    continue

                t_ms = float(parts[0])
                sp_val = float(parts[1])
                act_val = float(parts[2])
                pwm_val = int(float(parts[3])) if len(parts) == 4 else 0
                err_val = sp_val - act_val

                bcw_log = self.b_cw if self.mode_name == "PID_FIDZ" else 0.0
                bccw_log = self.b_ccw if self.mode_name == "PID_FIDZ" else 0.0
                edb_log = self.e_db if self.mode_name == "PID_FIDZ" else 0.0
                efull_log = self.e_full if self.mode_name == "PID_FIDZ" else 0.0

                with self.lock:
                    if self.t0_ms is None:
                        self.t0_ms = t_ms
                    t_sec = (t_ms - self.t0_ms) / 1000.0
                    step_elapsed = max(0.0, t_sec - self.last_step_time)

                    self.t_buf.append(t_sec)
                    self.sp_buf.append(sp_val)
                    self.act_buf.append(act_val)
                    self.err_buf.append(err_val)
                    self.pwm_buf.append(pwm_val)

                    self.all_records.append(
                        (
                            self.mode_name,
                            self.run_no,
                            self.current_step_id,
                            round(t_sec, 4),
                            round(step_elapsed, 4),
                            sp_val,
                            act_val,
                            round(err_val, 3),
                            pwm_val,
                            self.kp_base,
                            self.ki_base,
                            self.kd_base,
                            bcw_log,
                            bccw_log,
                            edb_log,
                            efull_log,
                        )
                    )
            except Exception:
                continue

    def analyze_last_step(self, record_summary=True):
        """Menganalisis seluruh sampel pada step_id terakhir secara lossless."""
        with self.lock:
            step_id = self.current_step_id
            y0 = self.last_step_y0
            target_sp = self.last_step_target
            seg_rows = [r for r in self.all_records if r[2] == step_id]

        if len(seg_rows) < 15:
            print("\n[INFO] Data step belum cukup (minimal ~0,3 detik setelah perintah SP dikirim).")
            return None

        t_seg = np.array([r[4] for r in seg_rows], dtype=float)
        y_seg = np.array([r[6] for r in seg_rows], dtype=float)
        pwm_seg = np.array([r[8] for r in seg_rows], dtype=int)

        metrics = compute_transient_metrics(t_seg, y_seg, pwm_seg, target_sp, y0)
        if metrics is None:
            print("\n[INFO] Amplitudo perubahan step terlalu kecil (< 1°) untuk dianalisis.")
            return None

        metrics["controller"] = self.mode_name
        metrics["run_no"] = self.run_no
        metrics["step_id"] = step_id
        metrics["transition"] = f"{y0:.0f}->{target_sp:.0f}"
        metrics["Kp"] = self.kp_base
        metrics["Ki"] = self.ki_base
        metrics["Kd"] = self.kd_base
        metrics["b_cw"] = self.b_cw if self.mode_name == "PID_FIDZ" else 0.0
        metrics["b_ccw"] = self.b_ccw if self.mode_name == "PID_FIDZ" else 0.0
        metrics["e_db"] = self.e_db if self.mode_name == "PID_FIDZ" else 0.0
        metrics["e_full"] = self.e_full if self.mode_name == "PID_FIDZ" else 0.0

        if record_summary:
            self.step_summaries = [s for s in self.step_summaries if s["step_id"] != step_id]
            self.step_summaries.append(metrics)

        rd_str = f"{metrics['rev_delay_s']:.3f} s" if metrics["rev_delay_s"] is not None else "N/A"
        tr_str = f"{metrics['rise_time_s']:.3f} s" if metrics["rise_time_s"] is not None else "N/A"
        ts_str = (
            f"{metrics['settling_time_2pct_s']:.3f} s"
            if metrics["settled"]
            else f">{metrics['settling_time_2pct_s']:.2f} s"
        )

        print("\n" + "=" * 76)
        print(f"ANALISIS TRANSIEN [{self.mode_name} | Run #{self.run_no}] - STEP #{step_id} ({y0:.1f}° -> {target_sp:.1f}°)")
        print("=" * 76)
        print(f"  Gain PID                 : Kp={self.kp_base:g}, Ki={self.ki_base:g}, Kd={self.kd_base:g}")
        if self.mode_name == "PID_FIDZ":
            print(f"  Parameter FIDZ           : b_cw={self.b_cw:g}, b_ccw={self.b_ccw:g}, e_db={self.e_db:g}°, e_full={self.e_full:g}°")
        print(f"  Reversal / Start Delay   : {rd_str}")
        print(f"  Rise Time (tr 10%-90%)   : {tr_str}")
        print(f"  Peak Angle & Time (tp)   : {metrics['y_peak_deg']:.2f}° pada t = {metrics['t_peak_s']:.3f} s")
        print(f"  Maximum Overshoot (Mp)   : {metrics['overshoot_deg']:.2f}° ({metrics['overshoot_pct']:.2f} %)")
        print(f"  Settling Time (±1.0°)    : {metrics['settling_time_1deg_s']:.3f} s | (±2%): {ts_str}")
        print(f"  Steady-State Error (ess) : {metrics['ess_deg']:.3f}° (Tunak = {metrics['y_ss_deg']:.2f}°)")
        print(f"  MAE & Total Var. PWM     : MAE={metrics['mae_deg']:.3f}° | TV(PWM)={metrics['tv_pwm']}")
        print("=" * 76 + "\n")
        return metrics

    def start_auto_sequence(self, targets=ZERO_CROSSING_SEQUENCE, hold_sec=HOLD_SEC):
        """
        Menjalankan uji zero-crossing step reversal otomatis:
        0 -> (+30) -> (-30) -> (+60) -> (-60) -> (+90) -> (-90) -> (+150) -> (-150) -> 0
        """
        if self.seq_running:
            print("\n[INFO] Urutan uji otomatis sedang berjalan.")
            return

        def _worker():
            self.seq_running = True
            total_dur = PRE_SEQ_SETTLE_SEC + len(targets) * hold_sec
            print(
                f"\n[SEQ] Memulai Zero-Crossing Step Reversal [{self.mode_name} | Run #{self.run_no}] "
                f"| Target={targets} | Estimasi durasi={total_dur:.1f}s..."
            )
            self.zero_encoder()
            self.enable_tune_mode()
            self.seq_running = True
            time.sleep(PRE_SEQ_SETTLE_SEC)

            for target in targets:
                if not self.seq_running or not self.running:
                    break
                self.set_sp(float(target))

                t_wait_start = time.time()
                while (time.time() - t_wait_start) < hold_sec:
                    if not self.seq_running or not self.running:
                        break
                    time.sleep(0.05)

                if self.seq_running and self.running:
                    self.analyze_last_step(record_summary=True)

            if self.seq_running and self.running:
                self._print_sequence_recap()
                print("[SEQ] Seluruh siklus Zero-Crossing selesai! Klik 'Save CSV & PNG' untuk mengekspor hasil.\n")
            self.seq_running = False

        threading.Thread(target=_worker, daemon=True).start()

    def _print_sequence_recap(self):
        with self.lock:
            err_all = np.array([r[7] for r in self.all_records], dtype=float)
            summaries = list(self.step_summaries)
        if len(err_all) == 0:
            return
        rmse_all = float(np.sqrt(np.mean(err_all ** 2)))
        mae_all = float(np.mean(np.abs(err_all)))
        print("\n" + "#" * 86)
        print(f"REKAPITULASI ZERO-CROSSING [{self.mode_name} | Run #{self.run_no}] | RMSE={rmse_all:.3f}° | MAE={mae_all:.3f}°")
        print("#" * 86)
        for s in summaries:
            rd = f"{s['rev_delay_s']:.3f}s" if s["rev_delay_s"] is not None else "N/A"
            tr = f"{s['rise_time_s']:.3f}s" if s["rise_time_s"] is not None else "N/A"
            print(
                f"  Step #{s['step_id']:2d} ({s['transition']:>9s}) | Delay={rd} | tr={tr} | "
                f"ts(±1°)={s['settling_time_1deg_s']:.3f}s | Mp={s['overshoot_deg']:.2f}° ({s['overshoot_pct']:.1f}%) | "
                f"ess={s['ess_deg']:.3f}° | TV(PWM)={s['tv_pwm']}"
            )
        print("#" * 86 + "\n")

    def save_results(self, fig):
        folder_name = f"logs_{self.mode_name}"
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        base_dir = os.path.dirname(os.path.abspath(__file__))
        target_folder = os.path.join(base_dir, folder_name)
        os.makedirs(target_folder, exist_ok=True)
        prefix = f"{self.mode_name.lower()}_run{self.run_no}_{ts}"

        img_path = os.path.join(target_folder, f"{prefix}_plot.png")
        raw_csv_path = os.path.join(target_folder, f"{prefix}_raw.csv")
        sum_csv_path = os.path.join(target_folder, f"{prefix}_summary.csv")

        fig.savefig(img_path, dpi=300, bbox_inches="tight")
        with self.lock:
            records_copy = list(self.all_records)
            summaries_copy = list(self.step_summaries)

        with open(raw_csv_path, mode="w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "controller", "run_no", "step_id", "time_sec", "step_elapsed_sec",
                "setpoint_deg", "actual_deg", "error_deg", "pwm_out",
                "Kp", "Ki", "Kd", "b_cw", "b_ccw", "e_db", "e_full"
            ])
            writer.writerows(records_copy)

        if summaries_copy:
            fieldnames = [
                "controller", "run_no", "step_id", "transition",
                "y0_deg", "target_sp_deg", "step_amp_deg",
                "rev_delay_s", "rise_time_s", "t_peak_s", "y_peak_deg",
                "overshoot_deg", "overshoot_pct",
                "settling_time_1deg_s", "settling_time_2pct_s", "settled",
                "y_ss_deg", "ess_deg", "mae_deg", "tv_pwm",
                "Kp", "Ki", "Kd", "b_cw", "b_ccw", "e_db", "e_full"
            ]
            with open(sum_csv_path, mode="w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=fieldnames)
                writer.writeheader()
                writer.writerows(summaries_copy)

        print(f"\n[SAVED] Grafik 300 DPI     : {img_path}")
        print(f"[SAVED] Log Transien 50 Hz : {raw_csv_path}")
        if summaries_copy:
            print(f"[SAVED] Ringkasan Metrik   : {sum_csv_path}\n")

    def console_input_worker(self, fig):
        print("\n" + "=" * 76)
        print("AKUISISI DATA RESPON TRANSIEN UNIVERSAL: PID_PURE vs. PID_FIDZ (50 Hz)")
        print("=" * 76)
        print("Perintah terminal:")
        print("  mode pure / mode fidz -> Pilih mode PID_PURE atau PID_FIDZ")
        print("  tune / stop / zero    -> Aktifkan TUNE=1 / STOP / ZERO encoder")
        print("  kp <v> | ki <v> | kd <v> | pid <kp> <ki> <kd>")
        print("  bcw <v> | bccw <v> | edb <v> | efull <v>")
        print("  sp <derajat>          -> Kirim single step setpoint (contoh: sp -60)")
        print("  seq                   -> Uji Zero-Crossing (0 -> ±30 -> ±60 -> ±90 -> ±150 -> 0)")
        print("  seq <a1> <a2> ...     -> Urutan uji kustom (contoh: seq 30 -30 60 -60 0)")
        print("  eval                  -> Hitung metrik transien pada step terakhir")
        print("  save                  -> Simpan grafik PNG 300 DPI, log raw CSV, & summary CSV")
        print("  exit                  -> Keluar & matikan motor dengan aman")
        print("=" * 76 + "\n")

        while self.running:
            try:
                user_in = input("transien> ").strip()
            except EOFError:
                break
            if not user_in:
                continue

            tokens = user_in.split()
            cmd = tokens[0].lower()

            try:
                if cmd == "mode" and len(tokens) == 2:
                    if tokens[1].lower() in ("pure", "pid", "pid_pure"):
                        self.set_mode("PID_PURE")
                    elif tokens[1].lower() in ("fidz", "pid_fidz"):
                        self.set_mode("PID_FIDZ")
                elif cmd in ("tune", "tune=1", "start"):
                    self.enable_tune_mode()
                elif cmd in ("stop", "tune=0"):
                    self.stop_motor()
                elif cmd == "zero":
                    self.zero_encoder()
                elif cmd == "kp" and len(tokens) == 2:
                    self.set_kp(tokens[1])
                elif cmd == "ki" and len(tokens) == 2:
                    self.set_ki(tokens[1])
                elif cmd == "kd" and len(tokens) == 2:
                    self.set_kd(tokens[1])
                elif cmd == "pid" and len(tokens) == 4:
                    self.set_pid(tokens[1], tokens[2], tokens[3])
                elif cmd == "bcw" and len(tokens) == 2:
                    self.set_bcw(tokens[1])
                elif cmd == "bccw" and len(tokens) == 2:
                    self.set_bccw(tokens[1])
                elif cmd == "edb" and len(tokens) == 2:
                    self.set_edb(tokens[1])
                elif cmd == "efull" and len(tokens) == 2:
                    self.set_efull(tokens[1])
                elif cmd == "sp" and len(tokens) == 2:
                    self.set_sp(tokens[1])
                elif cmd == "seq":
                    if len(tokens) > 1:
                        amps = [float(x) for x in tokens[1:]]
                        self.start_auto_sequence(targets=amps)
                    else:
                        self.start_auto_sequence()
                elif cmd in ("eval", "step"):
                    self.analyze_last_step(record_summary=True)
                elif cmd == "save":
                    self.save_results(fig)
                elif cmd in ("exit", "quit"):
                    self.running = False
                    break
                else:
                    print("[ERR] Perintah tidak dikenali.")
            except ValueError:
                print("[ERR] Format angka tidak valid.")


def main():
    logger = Esp32UniversalTransientLogger(SERIAL_PORT, SERIAL_BAUD)
    logger.zero_encoder()
    logger.enable_tune_mode()

    plt.ion()
    fig, (ax1, ax2, ax3) = plt.subplots(
        3, 1, figsize=(12.2, 10.0), sharex=True,
        gridspec_kw={"height_ratios": [2.2, 1.1, 1.0]}
    )
    fig.subplots_adjust(bottom=0.28, hspace=0.25)

    # Panel 1: Setpoint vs Sudut Aktual Encoder
    (line_sp,) = ax1.plot([], [], "r--", linewidth=1.7, label="Setpoint Kemudi (°)")
    (line_act,) = ax1.plot([], [], "b-", linewidth=1.9, label="Sudut Aktual Encoder (°)")
    ax1.axhline(0.0, color="gray", linestyle=":", linewidth=0.9)
    ax1.set_ylabel("Sudut (°)")
    ax1.grid(True, linestyle=":", alpha=0.7)
    ax1.legend(loc="upper right")

    # Panel 2: Error Sudut Kemudi + Pita Toleransi ±1.0°
    (line_err,) = ax2.plot([], [], color="#d95f02", linewidth=1.5, label="Error (SP - Aktual) (°)")
    ax2.axhline(0.0, color="black", linewidth=0.9)
    ax2.axhspan(-1.0, 1.0, color="green", alpha=0.14, label="Pita Settling ±1.0°")
    ax2.set_ylabel("Error (°)")
    ax2.grid(True, linestyle=":", alpha=0.7)
    ax2.legend(loc="upper right")

    # Panel 3: Sinyal PWM Aktuator IBT-2
    (line_pwm,) = ax3.plot([], [], color="#2b6cb0", linewidth=1.5, label="PWM Aktuator (-255 s.d. +255)")
    ax3.axhline(255, color="red", linestyle=":", linewidth=0.9)
    ax3.axhline(-255, color="red", linestyle=":", linewidth=0.9)
    ax3.axhline(0, color="black", linewidth=0.8)
    ax3.set_ylim(-275, 275)
    ax3.set_xlabel("Waktu (detik)")
    ax3.set_ylabel("PWM")
    ax3.grid(True, linestyle=":", alpha=0.7)
    ax3.legend(loc="upper right")

    # --- BARIS 1 WIDGET: PEMILIH MODE UNIVERSAL, RUN # & AUTO-SEQUENCE ZERO-CROSSING ---
    logger.btn_mode_pure = Button(fig.add_axes([0.08, 0.195, 0.14, 0.036]), "Mode: PID_PURE", color="#bbdefb")
    logger.btn_mode_fidz = Button(fig.add_axes([0.23, 0.195, 0.14, 0.036]), "Mode: PID_FIDZ", color="#f1f5f9")
    logger.tb_run = TextBox(fig.add_axes([0.43, 0.195, 0.06, 0.036]), "Run # ", initial=logger.run_no)
    btn_auto_seq = Button(
        fig.add_axes([0.51, 0.195, 0.42, 0.036]),
        "Auto Zero-Crossing (0 → ±30 → ±60 → ±90 → ±150 → 0)",
        color="#fff3cd",
        hovercolor="#ffe69c",
    )

    # --- BARIS 2 WIDGET: PARAMETER PID (KP, KI, KD) & FIDZ (BCW, BCCW, EDB, EFULL) ---
    logger.tb_kp = TextBox(fig.add_axes([0.11, 0.142, 0.07, 0.034]), "Kp ", initial=str(logger.kp_base))
    logger.tb_ki = TextBox(fig.add_axes([0.22, 0.142, 0.07, 0.034]), "Ki ", initial=str(logger.ki_base))
    logger.tb_kd = TextBox(fig.add_axes([0.33, 0.142, 0.07, 0.034]), "Kd ", initial=str(logger.kd_base))
    logger.tb_bcw = TextBox(fig.add_axes([0.47, 0.142, 0.07, 0.034]), "b_cw ", initial=str(logger.b_cw))
    logger.tb_bccw = TextBox(fig.add_axes([0.61, 0.142, 0.07, 0.034]), "b_ccw ", initial=str(logger.b_ccw))
    logger.tb_edb = TextBox(fig.add_axes([0.74, 0.142, 0.07, 0.034]), "e_db ", initial=str(logger.e_db))
    logger.tb_efull = TextBox(fig.add_axes([0.87, 0.142, 0.06, 0.034]), "e_full ", initial=str(logger.e_full))

    # --- BARIS 3 WIDGET: TOMBOL STEP MANUAL & ZERO-CROSSING ---
    logger.tb_sp = TextBox(fig.add_axes([0.11, 0.088, 0.07, 0.034]), "SP ", initial=str(logger.sp))
    btn_apply_sp = Button(fig.add_axes([0.19, 0.088, 0.09, 0.034]), "Kirim SP", color="#e6f2ff")
    btn_m90 = Button(fig.add_axes([0.29, 0.088, 0.08, 0.034]), "-90°")
    btn_m60 = Button(fig.add_axes([0.38, 0.088, 0.08, 0.034]), "-60°")
    btn_m30 = Button(fig.add_axes([0.47, 0.088, 0.08, 0.034]), "-30°")
    btn_0   = Button(fig.add_axes([0.56, 0.088, 0.08, 0.034]), "0°")
    btn_p30 = Button(fig.add_axes([0.65, 0.088, 0.08, 0.034]), "+30°")
    btn_p60 = Button(fig.add_axes([0.74, 0.088, 0.08, 0.034]), "+60°")
    btn_p90 = Button(fig.add_axes([0.83, 0.088, 0.10, 0.034]), "+90°")

    # --- BARIS 4 WIDGET: EVALUASI METRIK, KESELAMATAN & EKSPOR ---
    btn_eval = Button(fig.add_axes([0.08, 0.030, 0.19, 0.038]), "Analisis Step Terakhir", color="#e2e8f0", hovercolor="#cbd5e0")
    btn_stop = Button(fig.add_axes([0.29, 0.030, 0.19, 0.038]), "STOP (TUNE=0)", color="#f8d7da", hovercolor="#f5c2c7")
    btn_zero = Button(fig.add_axes([0.50, 0.030, 0.19, 0.038]), "ZERO & Reset Log")
    btn_save = Button(fig.add_axes([0.71, 0.030, 0.22, 0.038]), "Save CSV & PNG", color="#d1e7dd", hovercolor="#badbcc")

    def parse_float(text, fallback):
        try:
            return float(text)
        except ValueError:
            return fallback

    logger.btn_mode_pure.on_clicked(lambda _: logger.set_mode("PID_PURE"))
    logger.btn_mode_fidz.on_clicked(lambda _: logger.set_mode("PID_FIDZ"))
    logger.tb_run.on_submit(lambda txt: setattr(logger, "run_no", txt.strip() or "1"))

    logger.tb_kp.on_submit(lambda txt: logger.set_kp(parse_float(txt, logger.kp_base)) if not logger._updating_ui else None)
    logger.tb_ki.on_submit(lambda txt: logger.set_ki(parse_float(txt, logger.ki_base)) if not logger._updating_ui else None)
    logger.tb_kd.on_submit(lambda txt: logger.set_kd(parse_float(txt, logger.kd_base)) if not logger._updating_ui else None)
    logger.tb_bcw.on_submit(lambda txt: logger.set_bcw(parse_float(txt, logger.b_cw)) if not logger._updating_ui else None)
    logger.tb_bccw.on_submit(lambda txt: logger.set_bccw(parse_float(txt, logger.b_ccw)) if not logger._updating_ui else None)
    logger.tb_edb.on_submit(lambda txt: logger.set_edb(parse_float(txt, logger.e_db)) if not logger._updating_ui else None)
    logger.tb_efull.on_submit(lambda txt: logger.set_efull(parse_float(txt, logger.e_full)) if not logger._updating_ui else None)
    logger.tb_sp.on_submit(lambda txt: logger.set_sp(parse_float(txt, logger.sp)) if not logger._updating_ui else None)

    btn_apply_sp.on_clicked(lambda _: logger.set_sp(parse_float(logger.tb_sp.text, logger.sp)))
    btn_m90.on_clicked(lambda _: logger.set_sp(-90.0))
    btn_m60.on_clicked(lambda _: logger.set_sp(-60.0))
    btn_m30.on_clicked(lambda _: logger.set_sp(-30.0))
    btn_0.on_clicked(lambda _: logger.set_sp(0.0))
    btn_p30.on_clicked(lambda _: logger.set_sp(30.0))
    btn_p60.on_clicked(lambda _: logger.set_sp(60.0))
    btn_p90.on_clicked(lambda _: logger.set_sp(90.0))
    btn_auto_seq.on_clicked(lambda _: logger.start_auto_sequence())

    btn_eval.on_clicked(lambda _: logger.analyze_last_step(record_summary=True))
    btn_stop.on_clicked(lambda _: logger.stop_motor())
    btn_zero.on_clicked(lambda _: logger.zero_encoder())
    btn_save.on_clicked(lambda _: logger.save_results(fig))

    fig.show()
    fig.canvas.draw()

    threading.Thread(target=logger.serial_reader_worker, daemon=True).start()
    threading.Thread(target=logger.console_input_worker, args=(fig,), daemon=True).start()

    try:
        while logger.running and plt.fignum_exists(fig.number):
            if logger._ui_dirty:
                logger._sync_textboxes()

            with logger.lock:
                t_data = list(logger.t_buf)
                sp_data = list(logger.sp_buf)
                act_data = list(logger.act_buf)
                err_data = list(logger.err_buf)
                pwm_data = list(logger.pwm_buf)

            if t_data:
                line_sp.set_data(t_data, sp_data)
                line_act.set_data(t_data, act_data)
                line_err.set_data(t_data, err_data)
                line_pwm.set_data(t_data, pwm_data)

                t_end = t_data[-1]
                ax1.set_xlim(max(0.0, t_end - 36.0), max(36.0, t_end + 0.3))

                y_min = min(min(sp_data), min(act_data)) - 15.0
                y_max = max(max(sp_data), max(act_data)) + 15.0
                ax1.set_ylim(y_min, y_max)

                e_abs = max(5.0, max(abs(min(err_data)), abs(max(err_data))) * 1.15)
                ax2.set_ylim(-e_abs, e_abs)

                status_txt = "SEQ AKTIF" if logger.seq_running else ("TUNE=1" if logger.tune_active else "STOP")
                fidz_info = (
                    f" | FIDZ(b={logger.b_cw:g}/{logger.b_ccw:g}, edb={logger.e_db:g}°, efull={logger.e_full:g}°)"
                    if logger.mode_name == "PID_FIDZ"
                    else ""
                )
                ax1.set_title(
                    f"[{logger.mode_name} Run #{logger.run_no} | {status_txt}] Step #{logger.current_step_id} | "
                    f"PID({logger.kp_base:g}, {logger.ki_base:g}, {logger.kd_base:g}){fidz_info} | "
                    f"SP:{sp_data[-1]:.1f}° Akt:{act_data[-1]:.2f}° PWM:{pwm_data[-1]}",
                    fontsize=9.5,
                )

            fig.canvas.draw_idle()
            fig.canvas.flush_events()
            time.sleep(0.04)
    except KeyboardInterrupt:
        logger.running = False
    finally:
        logger.running = False
        logger.stop_motor()
        time.sleep(0.05)
        logger.ser.close()
        plt.ioff()
        plt.close(fig)
        print("Koneksi serial ditutup & motor dimatikan dengan aman.")


if __name__ == "__main__":
    main()