# NoRadar

**Receive-only Passive Cellular Bistatic Range-Doppler Radar, `40 MS/s` (`18.0 MHz`) 4-Port MIMO Multipath Tomograph, Universal FDD+TDD 4G LTE Cell/MIB Decoder, and Multi-Tower GPS-Disciplined Atomic Clock Reference (`NoChronos`) on a bare ESP32-S3.**

Zero external SDR hardware. Zero dynamic heap in DSP loops. Strictly receive-only (`no_tx.cmake` verified post-link).

## Capabilities (`v1.2.1`)

1. **Universal FDD + TDD 4G LTE Cell Search & 1/2/4-Port PBCH/MIB (`main/noradar/noradar_lte.c`)**
   - `16 MS/s` -> CIC2 `/16` (`1.000 MS/s`) FFT PSS search (Zadoff-Chu roots `{25, 29, 34}`), arbitrary `mix_hz` offset tuning, 4-block phase-discriminator CFO refinement (`~15 Hz`).
   - Coherent 4-layout SSS detector (`FDD_NORM`, `FDD_EXT`, `TDD_NORM`, `TDD_EXT`; all `168` $N_{\text{ID}}^{(1)}$ groups, both frame halves).
   - 3GPP TS 36.211 §6.3.4.3 exact **2-port SFBC and 4-port SFBC-FSTD** PBCH demodulation, 3-copy wrap-around tail-biting Viterbi (`K=7`, `0133/0171/0165`), CRC16 XOR port mask (`1`, `2`, `4` ports).
2. **`40 MS/s` (`18.0 MHz`) Coherent Passive Bistatic Range-Doppler Radar & 4-Port MIMO Tomography (`main/noradar/noradar_pbr.c`)**
   - `M = 128` coherent pulses (`640 ms` CPI @ `PRF = 200 Hz`, `T_PRI = 5.0 ms`; graceful fallback to `64`/`32`).
   - `256`-pt Tukey-tapered IFFT across `200` CRS pilots (`90 kHz` spacing) -> **`13.01 m/tap`** bistatic excess range (`0 .. 611.6 m` PDP, `0 .. 403 m` RD map).
   - Direct-path self-referencing + cross-pilot fractional delay slope cancellation removes arbitrary `±180°` per-pulse LO phase jumps, achieving **`21.1 dB` coherent integration gain** across 128 pulses (theoretical ideal: `21.07 dB`).
   - Two-phase parity-deinterleaved MTI clutter canceller (independent DC + linear trend removal on even `sf0`/`ns=0` and odd `sf5`/`ns=10` pulses to suppress both `0 Hz` clutter and the `±PRF/2` subframe alternation line) + `M`-pt Hann Doppler FFT (`1.5625 Hz/bin`) + 2D CA-CFAR moving-target detector (`±100 Hz` full span, `±50.6 km/h` at `2.13 GHz`).
   - 4-port MIMO CRS spatial power decomposition (`Ports 0..3`).
3. **`80 MS/s` Single-LO Dual-Carrier Interferometer & 1D Complex CLEAN Super-Resolution (`NoAperture`)**
   - Captures two co-located carriers separated by `30.0 MHz` (e.g., `-15 MHz` and `+15 MHz` inside one `80 MS/s` `48 MHz` LPF window) simultaneously (`0.000 s` skew, 1:1 RX LO phase-noise cancellation in `phi2 - phi1`).
   - Exact `4096`-pt `15 kHz`-grid (`61.44 MHz`, `4.8794 m/tap`) Complex Hogbom CLEAN (`80` iters, `gain = 0.20`) resolves multipath inside a single `5 MHz` mainlobe (`fwhm: 92.6 m -> 6.3 m`, `14.8x`, `peak1: 24.4 m`).
   - Measures inter-carrier sync delay `sync_dt_ns` (`18.2 ns` vs `18.0 ns` true, `0.2 ns` error) and cross-carrier phase coherence `xcoh_db` (`18.1 dB`).

## Host Verification (`-Wall -Wextra -Werror -Wconversion`)

```sh
cc -std=c11 -O2 -Wall -Wextra -Werror -Wconversion -Wno-sign-conversion \
   -o /tmp/noradar_test tests/noradar_test.c \
   main/noradar/noradar_lte.c main/noradar/noradar_pbr.c -lm && /tmp/noradar_test
```

Verified output:
- `FDD 4-port: ok=1 pci=317 nprb=100 ports=4 sfn=742 (exp 742) cfo=18404Hz`
- `TDD 2-port: ok=1 pci=122 nprb=50 ports=2 sfn=309 (exp 309) cfo=-12083Hz`
- `PDP (dR=13.01m): 0m=0.0dB | 65m(t5)=-10.7dB | 234m(t18)=-15.9dB | tau_rms=134.9ns | MIMO=[0.0,-2.4,-5.6,-7.4]dB`
- `RD radar (random +-180deg LO): coh=21.1dB clutter_supp=26.5dB snr=70.8dB | peak0: R=104.1m fD=+18.75Hz SNR=31.7dB`
- `2-phase MTI (sf0/sf5 -10dB @ 39m): coh=21.1dB supp=26.7dB | peak0: R=104.1m fD=+18.75Hz SNR=31.4dB`
- `NoAperture sync: xcoh=18.1dB dt=18.2ns (exp 18.0)`
- `NoAperture 80M: dual=1 coh=[18.1,18.1]dB xcoh=18.1dB fwhm=92.6m -> 6.3m (14.8x) peaks=4 (peak0=0.0m 0.0dB, peak1=24.4m -11.8dB)`
- `6/6 Delta #27 fault injections`

## Build (ESP-IDF v6.1.1)

```sh
source /path/to/esp-idf-v6.1.1/export.sh
idf.py set-target esp32s3 && idf.py build
```

Integrated live with full 6th-floor SenseCAP Watcher datasets in [`P1R4N351/Piranesi-SDR-Suite`](https://github.com/P1R4N351/Piranesi-SDR-Suite).

## `v1.2.2` — Central 6-PRB CRS Gold-Sequence Fix

- Fixed `pbch_crs_6prb()` in `main/noradar/noradar_lte.c` to skip `2 * (110 - 6) = 208` Gold bits instead of `416` per 3GPP TS 36.211 §6.10.1.2 (each QPSK pilot consumes two Gold bits).
- Added `test_pbch_crs_6prb_reference()` with three independent TS 36.211 §6.10.1.2 / §7.2 slot-1 vectors (`0x72863f`, `0xfa11f0`, `0xf6b1ac`); all failed on `416` and pass on `208`.
- **Paired live MIB check (identical `16 MS/s` captures vs independent reference):** patched `208` matched BW, ports, and SFN on `1937.5 MHz` (`75-PRB`, `2-port`) and `2605.0 MHz` (`100-PRB`, `4-port`), while unpatched `416` passed `0/3`. Both builds missed `2120.0 MHz` despite reference lock (likely `cp_ok` fallback gap when `|u0_cp - pbch_u0_raw| > 16`; logged candidly as `2/3`).

## License

AGPL-3.0-or-later

---

## Receive-Only (Default) vs Opt-In SoftSIM-Gated `RX/TX` Variant (`v1.3.0`)

- **Default build (`-DSDR_ENABLE_TX=OFF`):** 100% receive-only, enforced post-link by `no_tx.cmake` (`0` `esp_sdr_tx_*` / `esp_sdr_dac_*` symbols).
- **Opt-in `RX/TX` build (`-DSDR_ENABLE_TX=ON`):** Links `noradar_ta_anchor.{h,c}` and `softsim_gate.{h,c}` (`0 B` static `.data/.bss`, zero compiled-in credentials). All TX operations **fail closed with `-EACCES`** until a valid 130-hex Onomondo/NoModem SoftSIM TLV is loaded into volatile RAM at runtime (e.g., via [`sim2softsim`](https://github.com/P1R4N351/sim2softsim) `uart_load.py`).
- **Capability:** Anchors passive bistatic Range-Doppler (`13.01 m/tap`) and `80 MS/s` `NoAperture` (`4.88 m/tap`) taps to measured PRACH→RAR baseline `L`.
- **Measured indoor bench benchmarks (SenseCAP Watcher, ESP32-S3, 8 MB Octal PSRAM, Band 2 / n25 `PCI 156`, `PLMN 302-720`):**
  - 4G LTE B2 (`1937.5 / 1857.5 MHz`): `rar_ta=23–24` (`1,795.6–1,873.7 m`), `0 -> -3646 -> -2460 ppb` (`49–53 °C`), `cal=-4..+9` (`lr=0`), `rar_us=14.30–14.98 ms`, `enc_us=3.07–3.22 ms`, `4/5` `ph=1, ul=1` (`snr=8.7–13.9 dB`). Honest null: `got_ip=false` (`rar_us` alone exceeds `k=1` `13.0 ms` and `k=0` `5.0 ms` budgets).
  - 5G NR n25 (`1975.450 / 1890.320 MHz`): `3/3` SIB1 (`101 B`, CRC `62c6008e`), `3/3` Octal-PSRAM PRACH TX (`gain=12, 15, 17`, `err=0`). Honest null: `rc=-116` (no NR RAR in `ra_win=10`).

```sh
# Host tests (ASan/UBSan + zero .data/.bss)

# Default receive-only firmware (no_tx.cmake enforced)
idf.py -B build-rx -DIDF_TARGET=esp32s3 build

# Opt-in SoftSIM-gated RX/TX firmware
idf.py -B build-tx -DIDF_TARGET=esp32s3 -DSDR_ENABLE_TX=ON build
```
