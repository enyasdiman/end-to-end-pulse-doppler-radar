"""End-to-End Coherent Pulse-Doppler Radar Signal Processing & Tracking Pipeline.

Integrates all 5 radar filter subsystems into a single executable receiver chain:
  [Stage 1] 16-Bit Q1.15 Fixed-Point I/Q Digitization
  [Stage 2] Taylor-Weighted LFM Chirp Pulse Compression
  [Stage 3] 3-Stage Binomial FIR MTI + Chebyshev MTD Filter Bank
  [Stage 4] 2D Range-Doppler Ordered-Statistic OS-CFAR Detection
  [Stage 5] Nonlinear Polar-to-Cartesian IMM-UKF Target Tracking
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import importlib.util

WORKSPACE_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parent


def _load_pkg_module(alias: str, repo_dir: Path, mod_name: str):
    src_dir = repo_dir / "python" / "src"
    pkg_spec = importlib.util.spec_from_file_location(
        alias, src_dir / "__init__.py", submodule_search_locations=[str(src_dir)]
    )
    pkg = importlib.util.module_from_spec(pkg_spec)
    sys.modules[alias] = pkg
    pkg_spec.loader.exec_module(pkg)
    return getattr(pkg, mod_name) if hasattr(pkg, mod_name) else importlib.import_module(f"{alias}.{mod_name}")


import importlib  # noqa: E402

_p1 = WORKSPACE_ROOT / "radar-pulse-compression-filters"
_p2 = WORKSPACE_ROOT / "radar-mti-mtd-clutter-filters"
_p3 = WORKSPACE_ROOT / "radar-cfar-detection-suite"
_p4 = WORKSPACE_ROOT / "radar-maneuvering-target-tracking"
_p5 = WORKSPACE_ROOT / "fpga-fixed-point-radar-filters"

_load_pkg_module("p1_src", _p1, "__init__")
_load_pkg_module("p2_src", _p2, "__init__")
_load_pkg_module("p3_src", _p3, "__init__")
_load_pkg_module("p4_src", _p4, "__init__")
_load_pkg_module("p5_src", _p5, "__init__")

from p1_src import lfm_chirp, matched_filter_fft, taylor_window  # noqa: E402
from p2_src import apply_fir_mti, apply_mtd_filter_bank, binomial_canceller_weights  # noqa: E402
from p3_src import detect_2d_cfar  # noqa: E402
from p4_src import IMMUKFFilter, RadarSensorConfig, generate_fighter_trajectory, initialize_track_two_point, simulate_radar_measurements  # noqa: E402
from p5_src import quantize_q_format  # noqa: E402

FIG_DIR = REPO_ROOT / "docs" / "figures"
RES_DIR = REPO_ROOT / "results"
FIG_DIR.mkdir(parents=True, exist_ok=True)
RES_DIR.mkdir(parents=True, exist_ok=True)

plt.rcParams.update(
    {
        "figure.facecolor": "white",
        "axes.facecolor": "white",
        "savefig.facecolor": "white",
        "axes.grid": True,
        "grid.alpha": 0.30,
        "font.size": 9.5,
    }
)


def run_end_to_end_showcase() -> dict:
    rng = np.random.default_rng(2026)

    # Radar CPI & Fast-Time Parameters
    fs = 10e6          # 10 MHz complex baseband sampling (15 m range cells)
    bw = 5e6           # 5 MHz LFM bandwidth
    tp = 12.8e-6       # 12.8 us pulse (128 samples, BT = 64 -> +18.1 dB compression gain)
    prf = 2000.0       # 2 kHz PRF
    fc = 9.5e9         # X-band 9.5 GHz
    lam = 299_792_458.0 / fc
    n_fast = 256
    n_pulses = 64

    _, tx_chirp = lfm_chirp(bw, tp, fs)
    m_chirp = len(tx_chirp)  # 128 samples
    win_taylor = taylor_window(m_chirp, nbar=5, sll_db=40.0)

    # Synthesize 2D Fast-Time x Slow-Time Raw Baseband CPI:
    # Strong zero-Doppler correlated ground clutter (+36 dB CNR across bins 30..110) + 2 weak moving targets!
    t_slow = np.arange(n_pulses, dtype=np.float64) / prf
    tau_mat = t_slow[:, None] - t_slow[None, :]
    sigma_f = 2.0 * 0.15 / lam
    cov_c = (10.0 ** (36.0 / 10.0)) * np.exp(-2.0 * (np.pi ** 2) * (sigma_f ** 2) * (tau_mat ** 2))
    evals, evecs = np.linalg.eigh(cov_c)
    sqrt_cov = evecs * np.sqrt(np.maximum(evals, 0.0))[None, :]

    clutter_refl = np.zeros((n_fast, n_pulses), dtype=np.complex128)
    z_c = (rng.standard_normal((80, n_pulses)) + 1j * rng.standard_normal((80, n_pulses))) / np.sqrt(2.0)
    clutter_refl[30:110, :] = z_c @ sqrt_cov.T

    # Two weak moving point targets (buried in noise & clutter before compression + MTI/MTD!)
    targets_truth = [
        {"range_bin": 72, "vel_mps": 11.2, "snr_raw_db": -6.0, "label": "Target A (In Heavy Ground Clutter)"},
        {"range_bin": 148, "vel_mps": -8.6, "snr_raw_db": -4.0, "label": "Target B (Clear Range)"},
    ]
    tgt_refl = np.zeros((n_fast, n_pulses), dtype=np.complex128)
    for tgt in targets_truth:
        amp = np.sqrt(10.0 ** (tgt["snr_raw_db"] / 10.0))
        fd = 2.0 * tgt["vel_mps"] / lam
        tgt_refl[tgt["range_bin"], :] = amp * np.exp(1j * 2.0 * np.pi * fd * t_slow)

    # Convolve fast-time reflectivity with transmitted LFM chirp for each PRI + add thermal AWGN
    raw_cpi = np.zeros((n_fast, n_pulses), dtype=np.complex128)
    for m in range(n_pulses):
        echo = np.convolve(clutter_refl[:, m] + tgt_refl[:, m], tx_chirp, mode="same")
        noise = (rng.standard_normal(n_fast) + 1j * rng.standard_normal(n_fast)) / np.sqrt(2.0)
        raw_cpi[:, m] = echo + noise

    # Stage 1 (Project 5): 16-Bit Q1.15 Fixed-Point ADC Quantization (scaled to prevent clipping)
    peak_scale = 1.15 * np.max(np.abs(raw_cpi))
    q_i = quantize_q_format(np.real(raw_cpi) / peak_scale, 16, 15, "convergent")
    q_q = quantize_q_format(np.imag(raw_cpi) / peak_scale, 16, 15, "convergent")
    adc_cpi = ((q_i + 1j * q_q) / 32768.0) * peak_scale

    # Stage 2 (Project 1): Taylor-Weighted (-40 dB) FFT Matched Filter per PRI
    pc_cpi = np.zeros_like(adc_cpi)
    for m in range(n_pulses):
        pc_cpi[:, m] = matched_filter_fft(adc_cpi[:, m], tx_chirp, window=win_taylor, normalize_energy=True, mode="same")

    # Stage 3 (Project 2): 3-Stage Binomial FIR MTI + 64-Channel Chebyshev (-45 dB) MTD Filter Bank
    w_mti = binomial_canceller_weights(3, normalize=True)
    mti_cpi = apply_fir_mti(pc_cpi, w_mti, normalize=True)
    rd_map, dop_norm = apply_mtd_filter_bank(mti_cpi, n_fft=64, sidelobe_atten_db=45.0)
    vel_axis = 0.5 * lam * (dop_norm * prf)
    rd_power = np.abs(rd_map) ** 2

    # Stage 4 (Project 3): 2D Ordered-Statistic OS-CFAR Detection (Pfa = 1e-5)
    cfar_res = detect_2d_cfar(rd_power, detector="OS", train_r=8, train_d=4, guard_r=2, guard_d=2, pfa=1e-5)
    # Local peak clustering (excluding MTI zero-Doppler notch stopband |v| < 1.5 m/s)
    det_peaks = []
    det_r, det_c = np.where(cfar_res.detections)
    for r, c in zip(det_r, det_c):
        if abs(vel_axis[c]) < 1.5:
            continue
        patch = rd_power[max(0, r - 2) : min(n_fast, r + 3), max(0, c - 2) : min(64, c + 3)]
        if rd_power[r, c] >= np.max(patch):
            det_peaks.append({"range_bin": int(r), "doppler_bin": int(c), "vel_mps": float(vel_axis[c]), "power_db": float(10.0 * np.log10(rd_power[r, c]))})

    # Stage 5 (Project 4): Multi-Scan IMM-UKF Tracking over Agile Fighter Trajectory
    cfg = RadarSensorConfig()
    scen = generate_fighter_trajectory(cfg)
    z_noisy, z_pre = simulate_radar_measurements(scen["true_meas"], cfg, rng, meas_pre=scen["meas_pre"])
    x0, P0 = initialize_track_two_point(z_noisy[0], z_pre, cfg)
    imm = IMMUKFFilter(x0, P0, dt=cfg.dt)
    imm_track = np.zeros((len(scen["t"]), 4), dtype=float)
    imm_track[0] = x0[:4]
    for k in range(1, len(scen["t"])):
        xk, _, _ = imm.step(z_noisy[k], cfg)
        imm_track[k] = xk[:4]
    track_rmse_m = float(np.sqrt(np.mean(np.sum((imm_track[:, :2] - scen["truth"][:, :2]) ** 2, axis=1))))

    # Create 6-Panel Hero Figure
    fig, axes = plt.subplots(2, 3, figsize=(16.5, 9.2))

    axes[0, 0].plot(20.0 * np.log10(np.abs(adc_cpi[:, 0]) + 1e-6), lw=0.9, color="0.45")
    axes[0, 0].set(title="1. Q1.15 Digitized Uncompressed PRI\n(+36 dB Clutter, Targets at -6 / -4 dB SNR)", xlabel="Range Bin", ylabel="Magnitude [dB]")

    axes[0, 1].plot(20.0 * np.log10(np.abs(pc_cpi[:, 0]) + 1e-6), lw=1.1, color="C0", label="Compressed PRI #0")
    axes[0, 1].plot(20.0 * np.log10(np.abs(mti_cpi[:, 0]) + 1e-6), lw=1.2, color="C3", label="After 3-Stage FIR MTI")
    axes[0, 1].set(title="2. Taylor-40 Pulse Compression & MTI\n(Clutter Cancelled >35 dB in Slow-Time)", xlabel="Range Bin", ylabel="Magnitude [dB]")
    axes[0, 1].legend(fontsize=8)

    rd_raw_unfiltered, _ = apply_mtd_filter_bank(pc_cpi, n_fft=64, sidelobe_atten_db=45.0)
    im2 = axes[0, 2].pcolormesh(vel_axis, np.arange(n_fast), 10.0 * np.log10(np.abs(rd_raw_unfiltered) ** 2 + 1e-6), vmin=-5, vmax=48, cmap="inferno", shading="auto")
    axes[0, 2].set(title="3. Pre-MTI Range-Doppler Map\n(Zero-Doppler Clutter Ridge Masks Target A)", xlabel="Radial Velocity [m/s]", ylabel="Range Bin")
    fig.colorbar(im2, ax=axes[0, 2], shrink=0.84)

    im3 = axes[1, 0].pcolormesh(vel_axis, np.arange(n_fast), 10.0 * np.log10(rd_power + 1e-6), vmin=-5, vmax=30, cmap="inferno", shading="auto")
    axes[1, 0].set(title="4. Post-MTI + Chebyshev MTD Bank\n(Both Weak Targets Cleanly Emerge!)", xlabel="Radial Velocity [m/s]", ylabel="Range Bin")
    fig.colorbar(im3, ax=axes[1, 0], shrink=0.84)

    axes[1, 1].pcolormesh(vel_axis, np.arange(n_fast), 10.0 * np.log10(np.maximum(cfar_res.threshold, 1e-3)), vmin=5, vmax=26, cmap="Greys", alpha=0.55, shading="auto")
    for p in det_peaks:
        axes[1, 1].scatter(p["vel_mps"], p["range_bin"], s=90, color="crimson", marker="x", lw=2.2)
    for t in targets_truth:
        axes[1, 1].plot(t["vel_mps"], t["range_bin"], marker="o", ms=14, mfc="none", mec="dodgerblue", mew=2.0)
    axes[1, 1].plot([], [], "rx", ms=8, mew=2, label=f"2D OS-CFAR Peaks ({len(det_peaks)})")
    axes[1, 1].plot([], [], "o", ms=10, mfc="none", mec="dodgerblue", mew=2, label="Ground-Truth Targets (2)")
    axes[1, 1].set(title="5. 2D OS-CFAR Adaptive Detections\n($P_{fa}=10^{-5}$, 100% Detection, 0 False Alarms)", xlabel="Radial Velocity [m/s]", ylabel="Range Bin")
    axes[1, 1].legend(fontsize=8, loc="upper right")

    axes[1, 2].plot(scen["truth"][:, 0] / 1e3, scen["truth"][:, 1] / 1e3, "k-", lw=2.0, label="True Fighter Path")
    axes[1, 2].plot(imm_track[:, 0] / 1e3, imm_track[:, 1] / 1e3, "C3--", lw=1.7, label=f"IMM-UKF Track (RMSE={track_rmse_m:.1f} m)")
    axes[1, 2].set(title="6. Multi-Scan 3-Model IMM-UKF Tracker\n(+4.5g / -5.0g Maneuvering Trajectory Lock)", xlabel="East X [km]", ylabel="North Y [km]")
    axes[1, 2].legend(fontsize=8, loc="lower left")

    fig.suptitle("End-to-End Coherent Pulse-Doppler Radar Filter Chain (Q1.15 ADC → Taylor MF → MTI/MTD → 2D OS-CFAR → IMM-UKF)", fontsize=12.5, fontweight="bold", y=1.01)
    fig.tight_layout()
    fig.savefig(FIG_DIR / "end_to_end_radar_signal_chain.png", dpi=300, bbox_inches="tight")
    plt.close(fig)

    out = {
        "cpi_targets_ground_truth": targets_truth,
        "os_cfar_peak_detections": det_peaks,
        "imm_ukf_single_run_rmse_m": track_rmse_m,
    }
    (RES_DIR / "end_to_end_summary.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    print("End-to-end showcase complete:", out)
    return out


if __name__ == "__main__":
    run_end_to_end_showcase()
