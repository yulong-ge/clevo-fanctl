# Clevo NH5xAx Adaptive Dual-Schedule Fan Control

`clevo-fanctl` is a lightweight EC fan controller for Clevo NH5xAx laptops (`long-NH55`: AMD Ryzen 7 3700X + NVIDIA GTX 1660 Ti Mobile) running Ubuntu Linux (`Asia/Shanghai` CST).

## Architecture

- **Dual-schedule time-of-day policy** (`/etc/clevo-fanctl.conf`):
  - **Sleep Quiet Window (`01:00 – 07:30` CST)**: Constant-pitch acoustic floor (`20–22%` CPU / `32–35%` GPU, acoustically matched at ~1950–2200 RPM) with zero `0%` stop-start clatter, slow asymmetric EWMA filtering (`alpha_up=0.08`, `alpha_down=0.12`), `4.0°C` cooldown hysteresis, `2%` output deadband, and gentle slew-rate limiting (`+0.5%/2s` up, `-0.34%/2s` down). A Tier-1 Soft Thermal Guard (`89°C` CPU / `80°C` GPU) smoothly ramps up to `85%` during sustained overnight backups without jarring jumps.
  - **Daytime Cooling Window (`07:30 – 01:00` CST)**: Aggressive cooling curve (`35–100%` CPU / `42–100%` GPU), fast upward response (`alpha_up=0.25`, `+6%/2s` slew), and `3.0°C` cooldown hysteresis.
  - **Smooth boundary transitions**: Mode switches at `01:00` and `07:30` (or via `clevo-fanctl mode`) preserve continuous filter and duty state so fan speeds glide smoothly under the active slew-rate limiter.
- **Multi-sensor telemetry**:
  - CPU: maximum of `EC_REG_CPU_TEMP (0x07)`, `k10temp` `Tctl` (`temp1_input`), and `Tccd1` (`temp3_input`) in millidegrees Celsius.
  - GPU: dynamic `libnvidia-ml.so.1` (NVML) core temperature, falling back to `EC_REG_GPU_TEMP (0xCD)` if `> 0`; if unavailable, degrades gracefully via shared-heatpipe coupling instead of falsely tripping `FAN_AUTO`.
- **Hardware reliability**:
  - `flock` serialization (`/run/clevo-fanctl.lock`) prevents EC I/O port (`0x66/0x62`) races between daemon and `status` commands, with bounded transaction retries (3 attempts, 15ms backoff) for transient kernel `acpi_ec` contention.
  - `CLOCK_MONOTONIC` periodic sampling (`2s`) with `30s` EC duty readback (`0xCE`/`0xCF`) to self-heal after suspend/resume drift.
  - Line-buffered logs and atomic state snapshots (`/run/clevo-fanctl.state`).
  - Tier-2 Thermal Emergency (`CPU >= 96°C` or `GPU >= 87°C` for 2 ticks, or `CPU >= 98°C` instant) drives active **`100%/100%`** cooling rather than handing off to native EC `auto` (which empirically caps CPU fan at 45% even at 95°C); `FAN_AUTO` is reserved for invalid CPU sensor fallback or daemon shutdown.

## Empirical NH5xAx Calibration & Verification

### Duty → RPM Mapping

| Duty % | CPU Fan RPM | GPU Fan RPM | Notes |
|---:|---:|---:|---|
| 15% | 1380 | 944 | Lowest stable spin |
| 18% | 1722 | 1128 | |
| 20% | 1992 | 1283 | Sleep floor (CPU) |
| 22% | 2204 | 1409 | |
| 25% | 2489 | 1586 | |
| 30% | 2986 | 1906 | ~GPU 32% (2002–2030 RPM) matches CPU 20% |
| 35% | 3417 | 2211 | Matches CPU 22% (~2204 RPM) |
| 40% | 3885 | 2513 | Matches CPU 25% (~2489 RPM) |
| 45% | 4180 | 2762 | |
| 50% | 4677 | 3058 | |
| 60% | 5284 | 3572 | |
| 65% | 5659 | 3823 | |
| 80% | 6614 | 4520 | |
| 100% | ~6614–6738 | 5417–5431 | Max cooling |

### Steady-State Thermal Equilibrium (~27–31W Baseline)

| CPU / GPU Duty | CPU / GPU RPM | Pkg Power | Steady CPU (k10) | Steady GPU (NVML) | Notes |
|---|---|---:|---:|---:|---|
| `20% / 32%` | `1958 / 2002` | 29.7W | `73.5°C` | `59.8°C` | Sleep floor |
| `22% / 35%` | `2179 / 2188` | 30.7W | `72.4°C` | `59.0°C` | |
| `25% / 25%` | `2456 / 1564` | 28.3W | `69.1°C` | `55.8°C` | Symmetric baseline |
| `25% / 40%` | `2455 / 2486` | 27.8W | `66.1°C` | `54.0°C` | Cross-cooling saves ~3.0°C CPU |
| `45% / 45%` | `4180 / 2762` | 27.3W | `64.3°C` | `53.0°C` | Daytime idle sweet spot |
| `60% / 60%` | `5284 / 3572` | 26.8W | `63.3°C` | `53.0°C` | |

## Commands

```bash
sudo clevo-fanctl status                 # Real-time temps, RPM, duty, active mode
sudo clevo-fanctl mode sleep [minutes]   # Force sleep quiet profile (optional TTL)
sudo clevo-fanctl mode day [minutes]     # Force daytime cooling profile (optional TTL)
sudo clevo-fanctl mode auto              # Clear override, return to 01:00-07:30 schedule
sudo clevo-fanctl reload                 # Send SIGHUP to reload /etc/clevo-fanctl.conf
sudo clevo-fanctl set <0-100>            # Manual fixed duty (stops daemon)
sudo clevo-fanctl auto                   # Restore raw EC firmware auto
sudo night-mode [on|off|auto]            # Combined CPU power + fan schedule helper
```

## Build & Test

```bash
make test
make
sudo make install
```
