import glob
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# ==============================================================================
# 1. KONFIGURASI POLA NAMA FILE (SESUAIKAN JIKA PERLU)
# ==============================================================================
FILES_PURE = sorted(glob.glob("Raw_UjiTransien_PID_Pure_Run*.csv"))
FILES_FIDZ = sorted(glob.glob("Raw_UjiTransien_PID_FIDZ_Run*.csv"))

if not FILES_PURE or not FILES_FIDZ:
    raise FileNotFoundError(
        "File CSV tidak ditemukan! Pastikan 5 file PID_Pure dan 5 file PID_FIDZ "
        "berada di folder yang sama dengan skrip ini."
    )


# ==============================================================================
# 2. FUNGSI EKSTRAKSI METRIK PER RUN & PERATA-RATAAN KURVA
# ==============================================================================
def ekstrak_metrik_run(filepath, metode_label):
    df = pd.read_csv(filepath)
    hasil_step = []

    for sid in range(1, 10):  # step_id 1 s.d. 9
        g = df[df["step_id"] == sid].copy()
        if len(g) < 10:
            continue

        # Ambil setpoint target sebenarnya (baris akhir step) untuk menghindari lag 1 sampel
        sp_target = g["setpoint_deg"].iloc[-1]
        g_act = g[np.isclose(g["setpoint_deg"], sp_target, atol=0.1)].copy().reset_index(drop=True)
        if len(g_act) < 10:
            continue

        t_rel = g_act["time_sec"].values - g_act["time_sec"].values[0]
        y = g_act["actual_deg"].values
        err = g_act["error_deg"].values
        pwm = g_act["pwm_out"].values

        y0 = y[0]
        amp = sp_target - y0
        if abs(amp) < 5.0:
            continue
        direction = np.sign(amp)

        # 1. Reversal Delay (t_rev): waktu hingga sudut bergerak >= 0.25 deg ke arah target
        idx_mov = np.where(direction * (y - y0) >= 0.25)[0]
        t_rev = float(t_rel[idx_mov[0]]) if len(idx_mov) > 0 else np.nan

        # 2. Maximum Overshoot (Mp dalam derajat & persen)
        if direction > 0:
            mp_deg = max(0.0, float(np.max(y) - sp_target))
        else:
            mp_deg = max(0.0, float(sp_target - np.min(y)))
        mp_pct = (mp_deg / abs(amp)) * 100.0

        # 3. Galat Tunak |e_ss| (rata-rata 25 sampel / 0.5 detik terakhir)
        ess_deg = float(np.mean(np.abs(err[-25:])))

        # 4. Total Variasi PWM: TV(u)
        tv_u = float(np.sum(np.abs(np.diff(pwm))))

        # 5. Jumlah Sign-Flip PWM (mengabaikan nilai 0)
        signs = np.sign(pwm)
        nz_signs = signs[signs != 0]
        sign_flips = int(np.sum(np.abs(np.diff(nz_signs)) > 0)) if len(nz_signs) > 1 else 0

        # 6. Amplitudo Osilasi Kondisi Tunak (A_osc) pada 0.5 detik terakhir
        a_osc = float((np.max(y[-25:]) - np.min(y[-25:])) / 2.0)

        hasil_step.append({
            "metode": metode_label,
            "run": filepath,
            "step_id": sid,
            "t_rev_s": t_rev,
            "ess_deg": ess_deg,
            "Mp_deg": mp_deg,
            "Mp_pct": mp_pct,
            "TV_u": tv_u,
            "sign_flips": sign_flips,
            "A_osc_deg": a_osc,
        })

    return pd.DataFrame(hasil_step)


def muat_dan_ratakan_kurva(file_list, dt=0.02):
    """Membaca Run 01-05 dan menyelaraskan ke grid waktu seragam untuk kurva rata-rata."""
    dfs = [pd.read_csv(f) for f in file_list]
    t_max = min(d["time_sec"].max() for d in dfs)
    t_grid = np.arange(0.0, t_max + 1e-9, dt)

    act_mat = np.array([np.interp(t_grid, d["time_sec"].values, d["actual_deg"].values) for d in dfs])
    pwm_mat = np.array([np.interp(t_grid, d["time_sec"].values, d["pwm_out"].values) for d in dfs])
    sp_grid = np.interp(t_grid, dfs[0]["time_sec"].values, dfs[0]["setpoint_deg"].values)

    return {
        "dfs": dfs,
        "t_grid": t_grid,
        "sp_grid": sp_grid,
        "act_mean": np.mean(act_mat, axis=0),
        "pwm_mean": np.mean(pwm_mat, axis=0),
    }


# ==============================================================================
# 3. PROSES SEMUA FILE & CETAK REKAPITULASI TABEL 5.1
# ==============================================================================
df_pure_all = pd.concat([ekstrak_metrik_run(f, "PID Murni") for f in FILES_PURE], ignore_index=True)
df_fidz_all = pd.concat([ekstrak_metrik_run(f, "PID + FIDZ") for f in FILES_FIDZ], ignore_index=True)
df_all = pd.concat([df_pure_all, df_fidz_all], ignore_index=True)

metrik_cols = ["t_rev_s", "ess_deg", "Mp_deg", "Mp_pct", "TV_u", "sign_flips", "A_osc_deg"]
rekap = df_all.groupby("metode")[metrik_cols].agg(["mean", "std"]).round(3)

print("\n" + "=" * 75)
print("REKAPITULASI METRIK UJI TRANSIEN STATIS (MEAN ± SD DARI 5 RUN)")
print("=" * 75)
for metode in ["PID Murni", "PID + FIDZ"]:
    print(f"\n--- {metode} ---")
    for col in metrik_cols:
        m = rekap.loc[metode, (col, "mean")]
        s = rekap.loc[metode, (col, "std")]
        print(f"  {col:12s} : {m:.3f} ± {s:.3f}")

rekap.to_csv("Rekap_Tabel_5_1.csv")
print("\n[OK] Tabel rekapitulasi disimpan ke: Rekap_Tabel_5_1.csv")


# ==============================================================================
# 4. BUAT GRAFIK OVERLAY RUN 01-05 + RATA-RATA + TABEL REKAP (GAMBAR 5.1)
# ==============================================================================
data_pure = muat_dan_ratakan_kurva(FILES_PURE)
data_fidz = muat_dan_ratakan_kurva(FILES_FIDZ)

fig, (ax1, ax2, ax3) = plt.subplots(
    3, 1, figsize=(13, 9.5),
    gridspec_kw={"height_ratios": [2.4, 1.3, 1.15]}
)

# --- Panel 1: Sudut Kemudi (Run 01-05 + Rata-rata) ---
ax1.plot(data_fidz["t_grid"], data_fidz["sp_grid"], "k--", lw=1.4, label="Setpoint (°)", zorder=5)

for i, d in enumerate(data_pure["dfs"]):
    lbl = "PID Murni (Run 01–05)" if i == 0 else None
    ax1.plot(d["time_sec"], d["actual_deg"], color="#6baed6", lw=0.85, alpha=0.45, label=lbl)

for i, d in enumerate(data_fidz["dfs"]):
    lbl = "PID + FIDZ (Run 01–05)" if i == 0 else None
    ax1.plot(d["time_sec"], d["actual_deg"], color="#fc9272", lw=0.85, alpha=0.45, label=lbl)

ax1.plot(data_pure["t_grid"], data_pure["act_mean"], color="#08519c", lw=2.2, label="Rata-rata PID Murni (5 Run)", zorder=4)
ax1.plot(data_fidz["t_grid"], data_fidz["act_mean"], color="#cb181d", lw=2.2, label="Rata-rata PID + FIDZ (5 Run)", zorder=4)

ax1.set_ylabel("Sudut Kemudi (°)", fontsize=10.5)
ax1.set_title(
    "Perbandingan Respons Transien Statis (Run 01–05 & Rata-rata): PID Murni vs. PID + FIDZ",
    fontsize=12.5, fontweight="bold", pad=10
)
ax1.grid(True, linestyle=":", alpha=0.6)
ax1.legend(loc="upper right", fontsize=8.8, ncol=2)

# --- Panel 2: Sinyal Kendali PWM (Run 01-05 + Rata-rata) ---
for i, d in enumerate(data_pure["dfs"]):
    lbl = "PWM PID Murni (Run 01–05)" if i == 0 else None
    ax2.plot(d["time_sec"], d["pwm_out"], color="#6baed6", lw=0.75, alpha=0.40, label=lbl)

for i, d in enumerate(data_fidz["dfs"]):
    lbl = "PWM PID + FIDZ (Run 01–05)" if i == 0 else None
    ax2.plot(d["time_sec"], d["pwm_out"], color="#fc9272", lw=0.75, alpha=0.40, label=lbl)

ax2.plot(data_pure["t_grid"], data_pure["pwm_mean"], color="#08519c", lw=1.8, label="Rata-rata PWM PID Murni", zorder=4)
ax2.plot(data_fidz["t_grid"], data_fidz["pwm_mean"], color="#cb181d", lw=1.8, label="Rata-rata PWM PID + FIDZ", zorder=4)

ax2.axhline(0, color="black", lw=0.8)
ax2.set_ylabel("Sinyal PWM", fontsize=10.5)
ax2.set_xlabel("Waktu (detik)", fontsize=10.5)
ax2.set_ylim(-275, 275)
ax2.set_xlim(ax1.get_xlim())
ax2.grid(True, linestyle=":", alpha=0.6)
ax2.legend(loc="upper right", fontsize=8.5, ncol=2)

# --- Panel 3: Tabel Rekapitulasi Rata-rata (Mean ± SD) di Dalam Grafik ---
ax3.axis("off")

label_metrik = {
    "t_rev_s": "Reversal Delay, t_rev (s)",
    "ess_deg": "Galat Tunak, |e_ss| (°)",
    "Mp_deg": "Overshoot Absolut, Mp (°)",
    "Mp_pct": "Overshoot Persen, Mp (%)",
    "TV_u": "Total Variasi PWM, TV(u)",
    "sign_flips": "Jumlah Sign-Flip PWM",
    "A_osc_deg": "Amplitudo Osilasi, A_osc (°)",
}

table_rows = []
for col in metrik_cols:
    m_p, s_p = rekap.loc["PID Murni", (col, "mean")], rekap.loc["PID Murni", (col, "std")]
    m_f, s_f = rekap.loc["PID + FIDZ", (col, "mean")], rekap.loc["PID + FIDZ", (col, "std")]
    selisih = m_f - m_p
    tanda = "+" if selisih > 0 else ""
    table_rows.append([
        label_metrik[col],
        f"{m_p:.3f} ± {s_p:.3f}",
        f"{m_f:.3f} ± {s_f:.3f}",
        f"{tanda}{selisih:.3f}"
    ])

tbl = ax3.table(
    cellText=table_rows,
    colLabels=["Metrik Evaluasi", "PID Murni (Mean ± SD)", "PID + FIDZ (Mean ± SD)", "Selisih (FIDZ - Murni)"],
    loc="center",
    cellLoc="center",
)
tbl.auto_set_font_size(False)
tbl.set_fontsize(9.2)
tbl.scale(1.0, 1.35)

# Styling header & warna baris selang-seling
for (row, col_idx), cell in tbl.get_celld().items():
    if row == 0:
        cell.set_facecolor("#2b3e50")
        cell.set_text_props(color="white", fontweight="bold")
    elif row % 2 == 1:
        cell.set_facecolor("#f4f6f8")
    else:
        cell.set_facecolor("#ffffff")
    cell.set_edgecolor("#d0d7de")

plt.tight_layout()
plt.savefig("Gambar_5_1_Overlay_Transien.png", dpi=300, bbox_inches="tight")
print("[OK] Grafik lengkap disimpan ke: Gambar_5_1_Overlay_Transien.png")
plt.show()