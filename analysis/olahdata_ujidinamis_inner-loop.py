import glob
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# ==============================================================================
# 1. KONFIGURASI POLA NAMA FILE (SESUAIKAN JIKA PERLU)
# ==============================================================================
FILES_PURE = sorted(glob.glob("LogTelemetri_UjiJalan_PID_Pure_Run*.csv"))
FILES_FIDZ = sorted(glob.glob("LogTelemetri_UjiJalan_PID_FIDZ_Run*.csv"))

if not FILES_PURE or not FILES_FIDZ:
    raise FileNotFoundError(
        "File CSV tidak ditemukan! Pastikan 5 file PID_Pure dan 5 file PID_FIDZ "
        "berada di folder yang sama dengan skrip ini."
    )


# ==============================================================================
# 2. FUNGSI EKSTRAKSI METRIK INNER-LOOP PER RUN
# ==============================================================================
def ekstrak_inner_loop_run(filepath, metode_label):
    df = pd.read_csv(filepath, sep=None, engine="python")
    df_act = df[df["vehicle_state"] != "PATH_COMPLETED"].copy().reset_index(drop=True)

    # 1. RMSE & MAE Inner-Loop pada fase aktif
    rmse_theta = float(np.sqrt(np.mean(df_act["steer_error_deg"] ** 2)))
    mae_theta = float(np.mean(np.abs(df_act["steer_error_deg"])))

    # 2. Total Variasi & Sign-Flip Gerak Kemudi (steer_actual_deg)
    d_steer = df_act["steer_actual_deg"].diff().fillna(0.0)
    tv_steer = float(np.sum(np.abs(d_steer)))
    vel_sign = np.sign(d_steer[d_steer.abs() > 0.2])
    steer_flips = int(np.sum(vel_sign.diff().abs() > 0)) if len(vel_sign) > 1 else 0

    # 3. Reversal Delay Masuk Tikungan (TURNING) & Overshoot di -360.0°
    g_turn = df_act[df_act["vehicle_state"] == "TURNING"].copy().reset_index(drop=True)
    t_rev_in = np.nan
    mp_deg, mp_pct = 0.0, 0.0
    if len(g_turn) > 0:
        t_rel_t = g_turn["elapsed_sec"] - g_turn["elapsed_sec"].iloc[0]
        y0_t = g_turn["steer_actual_deg"].iloc[0]
        idx_in = t_rel_t[(g_turn["steer_actual_deg"] - y0_t) <= -10.0]
        t_rev_in = float(idx_in.iloc[0]) if len(idx_in) > 0 else np.nan

        min_steer = float(g_turn["steer_actual_deg"].min())
        mp_deg = max(0.0, -360.0 - min_steer)
        mp_pct = (mp_deg / 360.0) * 100.0

    # 4. Reversal Delay Keluar Tikungan (MOVING_FORWARD_FINAL)
    g_fin = df_act[df_act["vehicle_state"] == "MOVING_FORWARD_FINAL"].copy().reset_index(drop=True)
    t_rev_out = np.nan
    if len(g_fin) > 0:
        t_rel_f = g_fin["elapsed_sec"] - g_fin["elapsed_sec"].iloc[0]
        y0_f = g_fin["steer_actual_deg"].iloc[0]
        idx_out = t_rel_f[(g_fin["steer_actual_deg"] - y0_f) >= 10.0]
        t_rev_out = float(idx_out.iloc[0]) if len(idx_out) > 0 else np.nan

    # 5. Galat Tunak Pengembalian ke 0.0° (PATH_COMPLETED)
    g_comp = df[(df["vehicle_state"] == "PATH_COMPLETED") & (df["steer_setpoint_deg"] == 0.0)].copy()
    ess_0_deg = np.nan
    if len(g_comp) > 0:
        t_rel_c = g_comp["elapsed_sec"] - g_comp["elapsed_sec"].iloc[0]
        tail_c = g_comp[t_rel_c >= (t_rel_c.max() - 1.0)]
        ess_0_deg = float(tail_c["steer_actual_deg"].abs().mean())

    return {
        "metode": metode_label,
        "run": filepath,
        "rmse_theta_deg": rmse_theta,
        "mae_theta_deg": mae_theta,
        "t_rev_in_s": t_rev_in,
        "t_rev_out_s": t_rev_out,
        "mp_360_pct": mp_pct,
        "ess_0_deg": ess_0_deg,
        "tv_steer_deg": tv_steer,
        "steer_flips": steer_flips,
    }


def ratakan_sinyal_run(file_list, dt=0.1):
    """Menyelaraskan beberapa run ke grid waktu relatif (0 s s.d. durasi terpendek)."""
    dfs = []
    for f in file_list:
        d = pd.read_csv(f, sep=None, engine="python").copy()
        d["t_rel"] = d["elapsed_sec"] - d["elapsed_sec"].iloc[0]
        dfs.append(d)

    t_max = min(d["t_rel"].max() for d in dfs)
    t_grid = np.arange(0.0, t_max + 1e-9, dt)

    act_mat = np.array([np.interp(t_grid, d["t_rel"].values, d["steer_actual_deg"].values) for d in dfs])
    sp_mat = np.array([np.interp(t_grid, d["t_rel"].values, d["steer_setpoint_deg"].values) for d in dfs])

    return {
        "t_grid": t_grid,
        "act_mean": np.mean(act_mat, axis=0),
        "act_min": np.min(act_mat, axis=0),
        "act_max": np.max(act_mat, axis=0),
        "sp_mean": np.mean(sp_mat, axis=0),
    }


# ==============================================================================
# 3. PROSES SEMUA FILE & CETAK REKAPITULASI TABEL 5.2
# ==============================================================================
df_pure = pd.DataFrame([ekstrak_inner_loop_run(f, "PID Murni") for f in FILES_PURE])
df_fidz = pd.DataFrame([ekstrak_inner_loop_run(f, "PID + FIDZ") for f in FILES_FIDZ])
df_all = pd.concat([df_pure, df_fidz], ignore_index=True)

metrik_cols = [
    "rmse_theta_deg", "mae_theta_deg", "t_rev_in_s", "t_rev_out_s",
    "mp_360_pct", "ess_0_deg", "tv_steer_deg", "steer_flips"
]
rekap = df_all.groupby("metode")[metrik_cols].agg(["mean", "std"]).round(3)

print("\n" + "=" * 75)
print("REKAPITULASI METRIK INNER-LOOP UJI JALAN (MEAN ± SD DARI 5 RUN)")
print("=" * 75)
for metode in ["PID Murni", "PID + FIDZ"]:
    print(f"\n--- {metode} ---")
    for col in metrik_cols:
        m = rekap.loc[metode, (col, "mean")]
        s = rekap.loc[metode, (col, "std")]
        print(f"  {col:16s} : {m:.3f} ± {s:.3f}")

rekap.to_csv("Rekap_Tabel_5_2_InnerLoop.csv")
print("\n[OK] Tabel rekapitulasi disimpan ke: Rekap_Tabel_5_2_InnerLoop.csv")


# ==============================================================================
# 4. GRAFIK RATA-RATA SUDUT KEMUDI & PELACAKAN SETPOINT (GAMBAR 5.2)
# ==============================================================================
avg_pure = ratakan_sinyal_run(FILES_PURE, dt=0.1)
avg_fidz = ratakan_sinyal_run(FILES_FIDZ, dt=0.1)

t_common = avg_pure["t_grid"] if len(avg_pure["t_grid"]) <= len(avg_fidz["t_grid"]) else avg_fidz["t_grid"]
n_pts = len(t_common)
sp_mean_all = 0.5 * (avg_pure["sp_mean"][:n_pts] + avg_fidz["sp_mean"][:n_pts])

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13, 8.2), sharex=True)

# --- Panel Atas: Rata-rata Sudut Kemudi Aktual + Area Sebaran Min-Maks ---
ax1.fill_between(
    t_common, avg_pure["act_min"][:n_pts], avg_pure["act_max"][:n_pts],
    color="#ef4444", alpha=0.14, label="Rentang Min–Maks PID Murni"
)
ax1.fill_between(
    t_common, avg_fidz["act_min"][:n_pts], avg_fidz["act_max"][:n_pts],
    color="#3b82f6", alpha=0.14, label="Rentang Min–Maks PID + FIDZ"
)
ax1.plot(t_common, avg_pure["act_mean"][:n_pts], color="#dc2626", lw=2.2, label="Rata-rata Aktual PID Murni (5 Run)")
ax1.plot(t_common, avg_fidz["act_mean"][:n_pts], color="#2563eb", lw=2.2, label="Rata-rata Aktual PID + FIDZ (5 Run)")
ax1.axhline(-360.0, color="black", ls="--", lw=1.1, label="Batas Aman (-360,0°)")
ax1.axhline(0.0, color="gray", ls=":", lw=0.9)

ax1.set_title("Rata-rata Respons Sudut Kemudi Inner-Loop di Lintasan (5 Run Berpasangan)", fontsize=12, fontweight="bold")
ax1.set_ylabel("Sudut Kemudi Aktual (°)")
ax1.grid(True, ls=":", alpha=0.6)
ax1.legend(loc="lower left", ncol=2, fontsize=8.8)

# --- Panel Bawah: Rata-rata Perbandingan Pelacakan Setpoint (Tanpa Bayangan) ---
ax2.plot(t_common, sp_mean_all, color="#111827", ls="--", lw=1.6, label="Rata-rata Setpoint Inner-Loop (CAN 0x120)")
ax2.plot(t_common, avg_pure["act_mean"][:n_pts], color="#dc2626", lw=2.0, label="Rata-rata Aktual PID Murni")
ax2.plot(t_common, avg_fidz["act_mean"][:n_pts], color="#2563eb", lw=2.0, label="Rata-rata Aktual PID + FIDZ")
ax2.axhline(0.0, color="gray", ls=":", lw=0.9)

ax2.set_title("Rata-rata Perbandingan Pelacakan Setpoint Inner-Loop (5 Run Berpasangan)", fontsize=11.5, fontweight="bold")
ax2.set_ylabel("Sudut Kemudi (°)")
ax2.set_xlabel("Waktu Uji Relatif (detik)")
ax2.grid(True, ls=":", alpha=0.6)
ax2.legend(loc="lower left", fontsize=9)

plt.tight_layout()
plt.savefig("Gambar_5_2_Overlay_InnerLoop.png", dpi=300, bbox_inches="tight")
print("[OK] Grafik disimpan ke: Gambar_5_2_Overlay_InnerLoop.png")
plt.show()