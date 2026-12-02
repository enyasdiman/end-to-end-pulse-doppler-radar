# Uçtan Uca Darbe-Doppler Radar Sinyal İşleme ve Hedef Takip Zinciri — Teknik Rapor

## 1. Sistem Özeti
Bu çalışma, modern bir evuyumlu darbe-Doppler (Coherent Pulse-Doppler) radar alıcısının uçtan uca sinyal işleme ve hedef izleme zincirindeki **beş temel filtre tasarım katmanını** modüler bir mimaride birleştirir. Tüm alt sistemler kuramsal türevleriyle modellenmiş ve **Python 3.12**, **C++17 / C++20 (`g++ -O3`)**, **MATLAB R2025b** ve **Verilog-2001 RTL** ortamlarında gerçek simülasyon verileriyle doğrulanmıştır.

---

## 2. Alt Sistemler Arası Karşılaştırmalı Sonuç Tablosu

| Alt Sistem | Tasarlanan Filtreler | Doğrulanan Diller | Temel Mühendislik Çıktıları |
| :--- | :--- | :--- | :--- |
| **1. Darbe Sıkıştırma** (`radar-pulse-compression-filters`) | LFM/NLFM/Barker/Frank/P4 Matched Filter, Taylor/Chebyshev/Hamming/Blackman | Python, C++17, MATLAB R2025b | `BT=200` için `23.0 dB` sıkıştırma kazancı; Taylor `-45` ile `-42.78 dB` PSLR (`1.33 dB` SNR kaybı); NLFM ile **`0.00 dB` kayıpta `-32.47 dB` PSLR**; C++ FFT Overlap-Save ile **`13.0×` hızlanma** (6/6 test OK). |
| **2. Clutter Bastırma** (`radar-mti-mtd-clutter-filters`) | 1/2/3-Darbe FIR MTI, Eigen/Wiener MTI, Butterworth/Chebyshev IIR, 4-PRI Stagger, Chebyshev MTD | Python, MATLAB R2025b | $\sigma_f T=0.01$'de `27.05 / 51.10 / 73.39 dB` FIR IF (`77.35 dB` Eigen MTI); `25:30:27:31` Staggered PRI ile ilk kör hızı `31.56 m/s`'den **`891.49 m/s`'ye (`28.25×`)** taşıma; kara + hareketli yağmur fırtınasında **`+60.66 dB` SCNR kazancı** (5/5 test OK). |
| **3. Adaptif CFAR** (`radar-cfar-detection-suite`) | 1B & 2B CA-CFAR, GO-CFAR, SO-CFAR, OS-CFAR, TM-CFAR | C++20, Python | $N=32, P_{fa}=10^{-4}$ için tam $\alpha$ çözücüleri ve `0.64–1.05 dB` CFAR kaybı; yakın çoklu hedefte OS/SO/TM ayrımı; C++20 $O(1)$ İntegral Görüntü ile **`2,528 FPS`** ($512\times 128$) ve **`49.6×` hızlanma**; Kayan Histogram OS-CFAR ile **`39.2×` hızlanma** (5/5 test OK). |
| **4. Hedef Takibi** (`radar-maneuvering-target-tracking`) | $\alpha$-$\beta$-$\gamma$, Yansız CMKF, Kutupsal+Doppler EKF, UKF, 3-Modelli IMM-UKF (CV+CA+CT) | Python, MATLAB R2025b | `+4.5g / -5.0g` manevralı savaş uçağında 100 koşumlu Monte Carlo: EKF-CV `219.45 m` (`ANEES=66.2`, ıraksak) iken **IMM-UKF `56.91 m` RMSE** ve **`ANEES = 3.94`** ile tam istatistiksel tutarlılık (4/4 test OK). |
| **5. FPGA Fixed-Point** (`fpga-fixed-point-radar-filters`) | 28-Bit Hogenauer CIC ($R=8$), `firls` Q2.14 Droop Comp, Q1.15 Transpose Pipelined FIR | Verilog-2001, C++17, Python | Python Golden ve C++17 RTL emülatörü arasında **`0 LSB` hata**; CIC çökmesini `-2.76 dB`'den **`±0.013 dB`** düzlüğe indirme; Convergent Rounding ile sıfır-Doppler DC spur'da **`69.6 dB` bastırma**; **`%97.4` çarpıcı tasarrufu** (4/4 test OK). |

---

## 3. Uçtan Uca Entegre Radar Zinciri Sonuçları (`end_to_end_radar_pipeline.py`)
Entegre simülasyonda beş alt sistemin filtre modülleri doğrudan ardışık olarak çalıştırılmıştır:
1. `+36 dB` ilintili kara kargaşası içine gömülü **`-6.0 dB`** (`Menzil=72, v=+11.2 m/s`) ve **`-4.0 dB`** (`Menzil=148, v=-8.6 m/s`) ham SNR'lı iki zayıf hedef `16-bit Q1.15` sabit noktalı ADC ile örneklenmiştir.
2. `-40 dB` Taylor pencereli LFM darbe sıkıştırma, 3-kademeli FIR MTI ve 64-kanallı `-45 dB` Chebyshev MTD filtre bankası sonrasında hedefler **`+32.36 dB`** ve **`+29.13 dB`** güçle ortaya çıkarılmıştır.
3. 2B OS-CFAR ($P_{fa}=10^{-5}$) her iki hedefi de **`0` yanlış alarmla** (`Menzil=73, +11.34 m/s` ve `Menzil=149, -8.38 m/s`) tespit etmiş, çok-taramalı IMM-UKF izleyici ise çevik hedef yörüngesini kesintisiz takip etmiştir.
