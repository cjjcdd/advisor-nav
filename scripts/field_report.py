"""Score the four field runs against their reference paths and draw the figures used in the README.

    python scripts/field_report.py     # -> results/field_metrics.csv, docs/figures/{field_runs,field_timeseries,timing,offset}.png

The azimuth-offset analysis needs the classified identified model (ADVISOR_MODEL, see advisor_nav/model.py). Without
it, the offset results are read from results/offset_estimates.csv, which was produced with the model.
"""
import csv
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from advisor_nav import model as model_loader  # noqa: E402
from advisor_nav.offset import estimate_offset  # noqa: E402
from advisor_nav.runs import ROOT, load_runs, score  # noqa: E402

FIG = ROOT / "docs" / "figures"
RES = ROOT / "results"
BLUE, GREY, RED = "#2f6fd0", "#555555", "#c0392b"


def pool_axes(ax, pool):
    for a in pool["anchors"].values():
        ax.plot(a[0], a[1], "o", mfc="none", mec=GREY, ms=4, mew=0.8)
    ax.set_xlim(2, 31); ax.set_ylim(-2, 30.5)
    ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])


def main():
    FIG.mkdir(parents=True, exist_ok=True); RES.mkdir(exist_ok=True)
    pool = json.loads((ROOT / "configs" / "ytu_pool.json").read_text())
    runs = load_runs()
    have_model = model_loader.available()
    cached = {}
    if have_model:
        print("identified model loaded from ADVISOR_MODEL: offsets are recomputed")
    else:
        print("identified model not available (classified): offsets read from results/offset_estimates.csv")
        for row in csv.DictReader(open(RES / "offset_estimates.csv")):
            cached.setdefault(row["run"], {"grid": [], "curve": []})
            cached[row["run"]]["grid"].append(float(row["offset_deg"]))
            cached[row["run"]]["curve"].append(float(row["yaw_rate_rms_dps"]))
    rows, series = [], []
    for r in runs:
        L = r.log
        m, s = score(L["t_s"], L["x_m"], L["y_m"], L["psi_rad"], r.path, L["duty_pct"], r.info["accept_radius_m"])
        if have_model:
            g, e_g, e_0, curve = estimate_offset(L["t_s"], L["psi_rad"], L["duty_pct"], L["azimuth_cmd_deg"], L["speed_mps"])
        else:
            grid, cv = np.array(cached[r.name]["grid"]), np.array(cached[r.name]["curve"])
            i = int(np.argmin(cv)); g, e_g, e_0, curve = grid[i], cv[i], cv[int(np.argmin(np.abs(grid)))], (grid, cv)
        dt_ms = np.diff(L["t_s"]) * 1000.0
        moving = L["duty_pct"] > 0.5
        m.update(run=r.name, start=r.info["start_local"],
                 azimuth_saturated=float(np.mean(np.abs(L["azimuth_cmd_deg"][moving]) >= r.info["mpc"]["delta_max"] - 0.5)),
                 mean_speed_mps=float(np.mean(L["speed_mps"][moving])),
                 solve_ms_median=float(np.median(L["solve_ms"])), solve_ms_p95=float(np.percentile(L["solve_ms"], 95)),
                 loop_hz=float(len(L["t_s"]) / (L["t_s"][-1] - L["t_s"][0])),
                 period_ms_median=float(np.median(dt_ms)), period_ms_p95=float(np.percentile(dt_ms, 95)),
                 period_ms_max=float(dt_ms.max()), late_ticks=float(np.mean(dt_ms > 150.0)),
                 solve_over_100ms=float(np.mean(L["solve_ms"] > 100.0)),
                 offset_est_deg=g, yaw_rate_rms_at_offset=e_g, yaw_rate_rms_at_zero=e_0)
        rows.append(m); series.append((r, s, curve))

    keys = ["run", "start", "duration_s", "path_m", "progress", "completed", "xte_rms", "xte_p95", "xte_max", "within_1m",
            "heading_rms_deg", "heading_med_deg", "mean_speed_mps", "azimuth_saturated", "solve_ms_median",
            "solve_ms_p95", "solve_over_100ms", "loop_hz", "period_ms_median", "period_ms_p95", "period_ms_max",
            "late_ticks", "offset_est_deg", "yaw_rate_rms_at_offset", "yaw_rate_rms_at_zero"]
    with open(RES / "field_metrics.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(keys)
        for m in rows:
            w.writerow([m[k] if isinstance(m[k], str) else f"{float(m[k]):.4g}" for k in keys])

    if have_model:
        with open(RES / "offset_estimates.csv", "w", newline="") as f:
            w = csv.writer(f); w.writerow(["run", "offset_deg", "yaw_rate_rms_dps"])
            for r, _, (grid, cv) in series:
                for a, b in zip(grid, cv):
                    w.writerow([r.name, f"{a:g}", f"{b:.4f}"])

    # 1) gallery: reference vs. track ---------------------------------------------------------------------------------
    fig, axs = plt.subplots(1, len(runs), figsize=(4.2 * len(runs), 4.6))
    for ax, r, m in zip(axs, runs, rows):
        pool_axes(ax, pool)
        ax.plot(r.path.P[:, 0], r.path.P[:, 1], "--", c="#222222", lw=1.1, label="reference path")
        ax.plot(r.log["x_m"], r.log["y_m"], c=BLUE, lw=1.4, label="boat (UWB + IMU estimate)")
        ax.plot(r.log["x_m"][0], r.log["y_m"][0], "s", c=BLUE, ms=5)
        ax.set_title(f"{r.info['start_local'][:5]}  MPC\nXTE RMS {m['xte_rms']:.2f} m · heading RMS "
                     f"{m['heading_rms_deg']:.0f}° · {100 * m['progress']:.0f} %", fontsize=10, loc="left")
    axs[0].legend(loc="lower left", fontsize=8, frameon=False)
    fig.suptitle("Advisor, YTU MARINE basin, 2026-11-04: four MPC path-following runs (circles = UWB anchors, square = start)",
                 fontsize=11, x=0.01, ha="left")
    fig.tight_layout(); fig.savefig(FIG / "field_runs.png", dpi=150); plt.close(fig)

    # 2) time series ---------------------------------------------------------------------------------------------------
    fig, axs = plt.subplots(3, len(runs), figsize=(4.2 * len(runs), 6.6), sharey="row")
    for j, (r, s, _) in enumerate(series):
        t, L = r.log["t_s"], r.log
        axs[0, j].plot(t, s["xte"], c=BLUE, lw=0.9); axs[0, j].axhline(0, c=GREY, lw=0.5)
        axs[0, j].set_title(r.info["start_local"][:5], fontsize=10, loc="left")
        axs[1, j].plot(t, L["azimuth_cmd_deg"], c=RED, lw=0.6)
        for lim in (-54, 54):
            axs[1, j].axhline(lim, c=GREY, lw=0.5, ls=":")
        axs[2, j].plot(t, L["duty_pct"], c=GREY, lw=0.7)
        axs[2, j].set_xlabel("time [s]")
    axs[0, 0].set_ylabel("cross-track error [m]"); axs[1, 0].set_ylabel("azimuth command [deg]")
    axs[2, 0].set_ylabel("thrust duty [%]")
    fig.tight_layout(); fig.savefig(FIG / "field_timeseries.png", dpi=130); plt.close(fig)

    # 3) real-time behaviour of the 10 Hz loop -----------------------------------------------------------------------
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.4))
    bins = np.arange(0, 260, 5)
    for r, _, _ in series:
        a1.hist(np.diff(r.log["t_s"]) * 1000.0, bins=bins, histtype="step", lw=1.2, label=r.info["start_local"][:5])
        a2.hist(r.log["solve_ms"], bins=np.arange(0, 130, 2.5), histtype="step", lw=1.2, label=r.info["start_local"][:5])
    a1.axvline(100, c=GREY, ls="--", lw=0.8); a1.axvline(150, c=RED, ls=":", lw=0.8)
    a1.set_xlabel("time between two control ticks [ms]"); a1.set_ylabel("ticks"); a1.set_yscale("log")
    a1.set_title("loop period (target 100 ms; boat stops if > 600 ms)", fontsize=10, loc="left"); a1.legend(fontsize=8, frameon=False)
    a2.axvline(90, c=GREY, ls="--", lw=0.8)
    a2.set_xlabel("MPC solve time per tick [ms]"); a2.set_title("solver time (90 ms budget)", fontsize=10, loc="left")
    fig.tight_layout(); fig.savefig(FIG / "timing.png", dpi=140); plt.close(fig)

    # 4) azimuth offset ------------------------------------------------------------------------------------------------
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.6))
    for (r, _, (grid, curve)), m in zip(series, rows):
        a1.plot(grid, curve, lw=1.2, label=f"{r.info['start_local'][:5]}  (min at {m['offset_est_deg']:+.0f}°)")
    a1.axvline(0, c=GREY, lw=0.5)
    a1.set_xlabel("assumed azimuth zero offset g [deg]"); a1.set_ylabel("yaw-rate error RMS [deg/s]")
    a1.legend(fontsize=8, frameon=False); a1.set_title("model vs. measured yaw rate", fontsize=10, loc="left")
    a2.plot([m["start"][:5] for m in rows], [m["offset_est_deg"] for m in rows], "o-", c=RED, label="estimated offset [deg]")
    a2.set_ylabel("offset [deg]", color=RED)
    a3 = a2.twinx()
    a3.plot([m["start"][:5] for m in rows], [m["xte_rms"] for m in rows], "s--", c=BLUE)
    a3.set_ylabel("XTE RMS [m]", color=BLUE)
    a2.set_title("estimated offset and XTE per run", fontsize=10, loc="left")
    fig.tight_layout(); fig.savefig(FIG / "offset.png", dpi=140); plt.close(fig)

    for m in rows:
        print(f"{m['run']}: XTE RMS {m['xte_rms']:.2f} m, p95 {m['xte_p95']:.2f} m, heading RMS {m['heading_rms_deg']:.1f} deg, "
              f"progress {100 * m['progress']:.1f} %, azimuth at limit {100 * m['azimuth_saturated']:.0f} %, "
              f"loop {m['loop_hz']:.2f} Hz (p95 period {m['period_ms_p95']:.0f} ms, max {m['period_ms_max']:.0f} ms), "
              f"offset {m['offset_est_deg']:+.0f} deg")


if __name__ == "__main__":
    main()
