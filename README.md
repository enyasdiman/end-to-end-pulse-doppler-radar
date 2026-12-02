# End-to-End Coherent Pulse-Doppler Radar Signal Processing & Tracking Suite

Multi-stage coherent **Pulse-Doppler Radar Receiver & Target Tracking Pipeline** integrating fixed-point digital receiver decimation, matched-filter pulse compression, MTI/MTD clutter suppression, 2D ordered-statistic CFAR detection, and nonlinear maneuvering target tracking across **Python**, **C++17/20**, **MATLAB R2025b**, and **Synthesizable Verilog-2001 RTL**.

> 🇹🇷 Detailed Turkish Technical Report: [`docs/TECHNICAL_REPORT_TR.md`](docs/TECHNICAL_REPORT_TR.md)

![End-to-End Radar Signal Chain](docs/figures/end_to_end_radar_signal_chain.png)

*End-to-end coherent radar chain (`end_to_end_radar_pipeline.py`): two weak moving targets (`-6 dB` and `-4 dB` raw SNR) buried inside `+36 dB` correlated ground clutter are quantized in `Q1.15`, compressed via `-40 dB` Taylor FFT Matched Filtering, cleared of clutter via 3-stage FIR MTI + 64-channel Chebyshev MTD, detected with `0` false alarms by 2D OS-CFAR ($P_{fa}=10^{-5}$), and tracked through +4.5g / -5.0g maneuvers via 3-Model IMM-UKF.*

---

## Architecture & Subsystem Modules

```mermaid
flowchart LR
    P5["fpga-fixed-point-radar-filters\n(Verilog RTL + C++17 + Py)"] --> P1["radar-pulse-compression-filters\n(Python + C++17 + MATLAB)"]
    P1 --> P2["radar-mti-mtd-clutter-filters\n(Python + MATLAB)"]
    P2 --> P3["radar-cfar-detection-suite\n(C++20 + Python)"]
    P3 --> P4["radar-maneuvering-target-tracking\n(Python + MATLAB)"]
```

| Stage | Repository | Radar Subsystem | Tech Stack | Highlight Verified Result |
| :-: | :--- | :--- | :--- | :--- |
| **01** | [`radar-pulse-compression-filters`](https://github.com/enyasdiman/radar-pulse-compression-filters) | LFM/NLFM/Barker/P4 Matched & Sidelobe Filters | Python, C++17, MATLAB R2025b | `-42.8 dB` Taylor PSLR (`1.33 dB` loss); NLFM `-32.5 dB` PSLR at **`0.00 dB` loss**; `13.0×` C++ FFT speedup |
| **02** | [`radar-mti-mtd-clutter-filters`](https://github.com/enyasdiman/radar-mti-mtd-clutter-filters) | FIR/IIR MTI, Staggered PRI & Chebyshev MTD Bank | Python, MATLAB R2025b | **`+60.7 dB` SCNR gain** in ground+moving rain clutter; **`28.25×` blind-speed extension** (`891.5 m/s`) |
| **03** | [`radar-cfar-detection-suite`](https://github.com/enyasdiman/radar-cfar-detection-suite) | 1D/2D CA, GO, SO, OS & TM-CFAR Detectors | C++20, Python | **`2,528 FPS`** ($512\times 128$) & **`49.6×` speedup** via $O(1)$ Integral Image; **`39.2×`** Sliding-Hist 2D OS-CFAR |
| **04** | [`radar-maneuvering-target-tracking`](https://github.com/enyasdiman/radar-maneuvering-target-tracking) | Polar+Doppler $\alpha$-$\beta$-$\gamma$, CMKF, EKF, UKF & IMM-UKF | Python, MATLAB R2025b | **`56.9 m` RMSE** vs. `219.5 m` EKF-CV (`3.86×` better); statistically consistent **`ANEES = 3.94`** (ideal `4.00`) |
| **05** | [`fpga-fixed-point-radar-filters`](https://github.com/enyasdiman/fpga-fixed-point-radar-filters) | Hogenauer CIC, `firls` Droop Comp & Transpose FIR | Verilog-2001, C++17, Python | **`0 LSB` RTL/C++/Py discrepancy**; **`±0.013 dB`** passband flatness; **`97.4%` MAC reduction**; `80.1 dB` SQNR |

---

## Running the Integrated End-to-End Pipeline

Clone the subsystem repositories into a common workspace directory and execute the pipeline:

```bash
mkdir pulse-doppler-radar-workspace && cd pulse-doppler-radar-workspace
for repo in end-to-end-pulse-doppler-radar radar-pulse-compression-filters radar-mti-mtd-clutter-filters radar-cfar-detection-suite radar-maneuvering-target-tracking fpga-fixed-point-radar-filters; do
  git clone "https://github.com/enyasdiman/${repo}.git"
done
cd end-to-end-pulse-doppler-radar
pip install -r requirements.txt
python end_to_end_radar_pipeline.py
```

## License
MIT
