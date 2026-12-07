import glob
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# ==============================================================================
# 1. KONFIGURASI POLA NAMA FILE & BATAS TOLERANSI CTE
# ==============================================================================
FILES_PURE = sorted(glob.glob("LogTelemetri_UjiJalan_PID_Pure_Run*.csv"))
FILES_FIDZ = sorted(glob.glob("LogTelemetri_UjiJalan_PID_FIDZ_Run*.csv"))
TOL_CTE_M = 0.50

PHASES = [
    ("TOTAL", "Keseluruhan (Aktif)"),
    ("MOVING_FORWARD_INITIAL", "Masuk Lurus"),
    ("TURNING", "Tikungan"),
    ("MOVING_FORWARD_FINAL", "Pelurusan Akhir"),
]

if not FILES_PURE or not FILES_FIDZ:
    raise FileNotFoundError(
        "File CSV tidak ditemukan! Pastikan 5 file PID_Pure dan 5 file PID_FIDZ "
        "berada di folder yang sama dengan skrip ini."
    )


# ==============================================================================
# 2. FUNGSI EKSTRAKSI METRIK OUTER-LOOP PER RUN & PER FASE
# ==============================================================================
def hitung_metrik_cte(sub_df, tol=0.50):
    if len(sub_df) == 0:
        return {"rmse_cte": np.nan, "mae_cte": np.nan, "acc_pct": np.nan}
    cte = sub_df["cte_m"].astype(float).values
    abs_cte = (
        sub_df["abs_cte_m"].astype(float).values
        if "abs_cte_m" in sub_df.columns
        else np.abs(cte)
    )
    return {
        "rmse_cte": float(np.sqrt(np.mean(cte ** 2))),
        "mae_cte": float(np.mean(abs_cte)),
        "acc_pct": float(np.mean(abs_cte <= tol) * 100.0),
    }


def ekstrak_outer_loop_run(filepath, metode_label):
    df = pd.read_csv(filepath, sep=None, engine="python")
    df_act = df[df["vehicle_state"] != "PATH_COMPLETED"].copy()

    rows = []
    for phase_key, phase_label in PHASES:
        sub = df_act if phase_key == "TOTAL" else df_act[df_act["vehicle_state"] == phase_key]
        m = hitung_metrik_cte(sub, tol=TOL_CTE_M)
        rows.append({
            "metode": metode_label,
            "run": filepath,
            "phase_key": phase_key,
            "phase_label": phase_label,
            "n_samples": len(sub),
            "rmse_cte_m": m["rmse_cte"],
            "mae_cte_m": m["mae_cte"],
            "acc_tol_pct": m["acc_pct"],
        })
    return pd.DataFrame(rows)


def ratakan_trajektori_cte(file_list, n_pts=200):
    """Menyelaraskan trajektori (X, Y) dan |CTE| lintas 5 run berdasarkan progres (0..100%)."""
    prog_grid = np.linspace(0.0, 100.0, n_pts)
    x_mat, y_mat, tx_mat, ty_mat, act_cte_mat = [], [], [], [], []

    for f in file_list:
        d = pd.read_csv(f, sep=None, engine="python")
        d = d[d["vehicle_state"] != "PATH_COMPLETED"].copy().reset_index(drop=True)
        prog = (
            d["overall_progress_pct"].astype(float).values
            if "overall_progress_pct" in d.columns
            else np.linspace(0.0, 100.0, len(d))
        )
        abs_cte = (
            d["abs_cte_m"].astype(float).values
            if "abs_cte_m" in d.columns
            else np.abs(d["cte_m"].astype(float).values)
        )

        x_mat.append(np.interp(prog_grid, prog, d["current_x_m"].astype(float).values))
        y_mat.append(np.interp(prog_grid, prog, d["current_y_m"].astype(float).values))
        tx_mat.append(np.interp(prog_grid, prog, d["target_x_m"].astype(float).values))
        ty_mat.append(np.interp(prog_grid, prog, d["target_y_m"].astype(float).values))
        act_cte_mat.append(np.interp(prog_grid, prog, abs_cte))

    act_cte_arr = np.array(act_cte_mat)
    return {
        "prog": prog_grid,
        "x_mean": np.mean(x_mat, axis=0),
        "y_mean": np.mean(y_mat, axis=0),
        "tx_mean": np.mean(tx_mat, axis=0),
        "ty_mean": np.mean(ty_mat, axis=0),
        "cte_mean": np.mean(act_cte_arr, axis=0),
        "cte_min": np.min(act_cte_arr, axis=0),
        "cte_max": np.max(act_cte_arr, axis=0),
    }


# ==============================================================================
# 3. PROSES SEMUA FILE & CETAK REKAPITULASI TABEL 5.3
# ==============================================================================
df_pure = pd.concat([ekstrak_outer_loop_run(f, "PID Murni") for f in FILES_PURE], ignore_index=True)
df_fidz = pd.concat([ekstrak_outer_loop_run(f, "PID + FIDZ") for f in FILES_FIDZ], ignore_index=True)
df_all = pd.concat([df_pure, df_fidz], ignore_index=True)

rekap = df_all.groupby(["phase_key", "phase_label", "metode"])[["rmse_cte_m", "mae_cte_m", "acc_tol_pct"]].agg(
    ["mean", "std"]
).round(4)

print("\n" + "=" * 82)
print(f"REKAPITULASI OUTER-LOOP PER FASE MANUVER (MEAN ± SD, TOLERANSI |CTE| <= {TOL_CTE_M:.2f} m)")
print("=" * 82)
for phase_key, phase_label in PHASES:
    print(f"\n=== Fase: {phase_label} ({phase_key}) ===")
    for metode in ["PID Murni", "PID + FIDZ"]:
        r_m = rekap.loc[(phase_key, phase_label, metode), ("rmse_cte_m", "mean")]
        r_s = rekap.loc[(phase_key, phase_label, metode), ("rmse_cte_m", "std")]
        a_m = rekap.loc[(phase_key, phase_label, metode), ("acc_tol_pct", "mean")]
        a_s = rekap.loc[(phase_key, phase_label, metode), ("acc_tol_pct", "std")]
        e_m = rekap.loc[(phase_key, phase_label, metode), ("mae_cte_m", "mean")]
        print(
            f"  {metode:12s} | RMSE_CTE: {r_m:.4f} ± {r_s:.4f} m | "
            f"Akurasi: {a_m:.2f} ± {a_s:.2f}% | MAE: {e_m:.4f} m"
        )

rekap.to_csv("Rekap_Tabel_5_3_OuterLoop_Fase.csv")
print("\n[OK] Tabel rekapitulasi disimpan ke: Rekap_Tabel_5_3_OuterLoop_Fase.csv")


# ==============================================================================
# 4. GRAFIK TRAJEKTORI 2D & PROFIL |CTE| PER FASE (GAMBAR 5.3)
# ==============================================================================
avg_p = ratakan_trajektori_cte(FILES_PURE)
avg_f = ratakan_trajektori_cte(FILES_FIDZ)

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6.2))

# Panel Kiri: Trajektori 2D (X, Y)
ax1.plot(avg_f["tx_mean"], avg_f["ty_mean"], "k--", lw=1.6, label="Lintasan Target (Rata-rata)")
ax1.plot(avg_p["x_mean"], avg_p["y_mean"], color="#dc2626", lw=2.2, label="Rata-rata Aktual PID Murni")
ax1.plot(avg_f["x_mean"], avg_f["y_mean"], color="#2563eb", lw=2.2, label="Rata-rata Aktual PID + FIDZ")
ax1.set_title("Trajektori 2D Rata-rata Lintasan (5 Run)", fontsize=11.5, fontweight="bold")
ax1.set_xlabel("Koordinat Lokal X (m)")
ax1.set_ylabel("Koordinat Lokal Y (m)")
ax1.axis("equal")
ax1.grid(True, ls=":", alpha=0.6)
ax1.legend(loc="best", fontsize=9)

# Panel Kanan: Profil |CTE| terhadap Progres Lintasan
ax2.fill_between(avg_p["prog"], avg_p["cte_min"], avg_p["cte_max"], color="#ef4444", alpha=0.13)
ax2.fill_between(avg_f["prog"], avg_f["cte_min"], avg_f["cte_max"], color="#3b82f6", alpha=0.13)
ax2.plot(avg_p["prog"], avg_p["cte_mean"], color="#dc2626", lw=2.1, label="Rata-rata |CTE| PID Murni")
ax2.plot(avg_f["prog"], avg_f["cte_mean"], color="#2563eb", lw=2.1, label="Rata-rata |CTE| PID + FIDZ")
ax2.axhline(TOL_CTE_M, color="#15803d", ls="--", lw=1.4, label=f"Batas Toleransi ({TOL_CTE_M:.2f} m)")

ax2.set_title("Profil |CTE| Rata-rata Sepanjang Progres Lintasan", fontsize=11.5, fontweight="bold")
ax2.set_xlabel("Progres Lintasan (%)")
ax2.set_ylabel("|CTE| (meter)")
ax2.set_ylim(bottom=0.0)
ax2.grid(True, ls=":", alpha=0.6)
ax2.legend(loc="upper left", fontsize=9)

plt.tight_layout()
plt.savefig("Gambar_5_3_Trajektori_dan_CTE_OuterLoop.png", dpi=300, bbox_inches="tight")
print("[OK] Grafik disimpan ke: Gambar_5_3_Trajektori_dan_CTE_OuterLoop.png")
plt.show()