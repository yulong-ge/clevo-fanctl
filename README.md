# Clevo NH5xAx Unified Thermal & CPU Power Control

`clevo-fanctl` is a unified EC fan + CPU frequency/boost controller for Clevo NH5xAx laptops (`long-NH55`: AMD Ryzen 7 3700X + NVIDIA GTX 1660 Ti Mobile) running Ubuntu Linux (`Asia/Shanghai` CST).

## Architecture

- **Single unified control plane** (`clevo-quiet.service` / alias `clevo-thermal.service`, configured by `/etc/clevo-fanctl.conf`; standalone `cpu-powerlimit.service` retired):
  - **Sleep Quiet Window (`01:00 – 07:30` CST)**:
    - **Fans**: Acoustically matched RPM floor (`20–22%` CPU ~1950–2180 RPM / `32–35%` GPU ~2000–2190 RPM), zero `0%` stop-start clatter, slow asymmetric EWMA (`alpha_up=0.08`, `alpha_down=0.12`), `4.0°C` cooldown hysteresis, `2%` deadband, gentle slew limiter (`+0.5%/2s` up, `-0.34%/2s` down), and Tier-1 Soft Guard (`89°C CPU / 80°C GPU` -> up to `85%`).
    - **CPU (`P2_lock`)**: `boost=0`, `governor=powersave`, `max=2.20 GHz @ 0.900V` (caps 8-core heat to ~36W / ~70.5°C).
  - **Daytime Performance & Cooling Window (`07:30 – 01:00` CST)**:
    - **Fans**: Strong cooling curve (`35–100%` CPU / `42–100%` GPU), `alpha_up=0.25`, `+6%/2s` slew up, `3.0°C` hysteresis.
    - **CPU (`P0_dyn`)**: `boost=0`, `governor=schedutil`, `max=3.60 GHz` (dynamic `2.20–3.60 GHz @ 0.900–1.100V`, plus closed-loop thermal boost-shedding hook if `boost=1` is ever configured).
  - **Smooth boundary transitions**: Mode switches at `01:00` / `07:30` or via `clevo-fanctl mode` apply CPU sysfs changes immediately while ramping fan duties smoothly without jumps.
- **Multi-sensor telemetry & EC reliability**:
  - Zero-EC-traffic sensors are polled first every tick: CPU via `k10temp` (`Tctl` / `Tccd1`) and GPU via dynamic read-only `libnvidia-ml.so.1` (NVML, with exponential retry backoff on failure).
  - On-demand EC polling: RPM registers (`0xD0..0xD3`) are only read by `clevo-fanctl status` (never in steady-state daemon ticks); `0xCD` (GPU temp) is only read when NVML fails; `0x07` (CPU temp) is read on `k10temp` fallback, periodic cross-check (`ec_refresh_seconds`), hot-zone cross-check (`ec_crosscheck_temp_c`), or Tier-2 emergency. This reduces steady-state raw EC reads from 8 per 2s tick (`4.0 reads/s`) to 3 per `30s` verify cycle (`0.1 reads/s`, ~97.5% reduction).
  - On-demand EC writes: `0x99` is written only when the target duty changes or EC duty readback (`0xCE`/`0xCF`) drifts by `>= ec_drift_tolerance_pct` (default `3%`), including during Tier-2 emergency (where drift recovery overrides normal resync backoff). `ec_verify_on_write = 1` confirms duty readback on the following tick.
  - Safe EC contention handling: `/run/clevo-fanctl.lock` (`flock`) serializes cooperating `clevo-fanctl` processes, transactions fail closed if locking fails, `OBF == 1` before issuing a command triggers backoff (`EC_ERR_CONTENTION`) instead of draining kernel `acpi_ec` bytes, and retries use exponential backoff (`ec_retry_attempts`, `ec_retry_base_ms`). Set `ec_legacy_full_poll = 1` to fall back to legacy per-tick 8-register polling if needed.
  - Monotonic timers (`CLOCK_MONOTONIC`) drive EC verify, CPU sysfs drift check, NVML/CPU retry backoffs, state writes, and optional read-only NVML GPU power-limit/throttle anomaly probing (`gpu_power_probe_seconds`, `gpu_power_warn_watts`, `gpu_power_warn_temp_c`).
  - Tier-2 Thermal Emergency (`CPU >= 96°C` or `GPU >= 87°C` for 2 ticks, or `CPU >= 98°C` instant) forces `100%/100%` active cooling (since native EC `auto` caps CPU fan at 45% even at 95°C); `FAN_AUTO` is reserved for invalid CPU sensor fallback, repeated EC failure exit, or shutdown.

## Kernel EC Interface Assessment (NH5xAx BIOS `1.07.07`, Kernel `6.8.0-149-generic`)

Read-only audit findings on `long-NH55` (`Lockdown: [none]`, `SecureBoot disabled`):

- **`tuxedo-drivers` / `tuxedo-keyboard` / `clevo_acpi` / `clevo-xsm-wmi` / `system76-acpi-dkms`**: Not loaded, not shipped in kernel modules, and not in configured apt repositories. WMI device GUIDs `ABBC0F6A..ABBC0F6D-8EA1-11D1-00A0-C90629100000` are present under `PNP0C14:01`/`PNP0C14:02`, suggesting a future kernel WMI driver (e.g., `tuxedo-drivers`) may be viable, though ACPI method compatibility could not be verified without root DSDT disassembly or driver installation.
- **`hwmon`**: Exposes `k10temp`, `acpitz`, `nvme`, `iwlwifi_1`, `BAT0`, and `AC`. No `fan*` or `pwm*` nodes exist, so hwmon cannot control fans or read RPM.
- **`ec_sys`**: Module exists (`CONFIG_ACPI_EC_DEBUGFS=m`) but is not loaded, and `/sys/kernel/debug/ec` is root-only. Even when loaded, `ec_sys` only accesses EC RAM bytes (not command port `0x99`) and its `write_support` modinfo warns it is dangerous.
- **Direct `0x66/0x62` I/O ports (`ioperm`)**: Kept as the active fan-control backend because no in-box kernel driver controls NH5xAx fans. **Limitation**: userspace `flock` does not acquire the kernel `acpi_ec` mutex, and `ioperm` requires root with SecureBoot/lockdown disabled.

## Empirical Calibration Data

### CPU Profile Benchmark (3700X on NH5xAx, DAY Fan Curve)

| Profile | Idle Temp / CorW / PkgW | 1-Core SHA256 | 8-Core SHA256 | 8-Core PkgW / Peak Temp |
|---|---|---|---|---|
| `P2_lock` (`2.20G powersave`) | `64.1°C` / `5.38W` / `26.58W` | `264.3k/s` (`66.2°C`) | `542.3k/s` | `36.22W` / `70.5°C` |
| `P1_dyn` (`2.80G schedutil`) | `63.4°C` / `4.94W` / `26.06W` | `343.2k/s` (`66.8°C`) | `695.5k/s` | `38.77W` / `71.8°C` |
| **`P0_dyn` (`3.60G schedutil`)** | **`66.5°C` / `6.42W` / `27.39W`** | **`437.6k/s` (`71.0°C`)** | **`912.5k/s`** | **`47.77W` / `79.1°C`** |
| `Stock_boost` (`boost=1`, `4.43G`) | `78.5°C` / `11.96W` / `33.01W` | `490.5k/s` (`85.0°C`) | `685.9k/s` (throttled) | `58.37W` / `94.5°C` (aborted) |

### Steady-State Fan Thermal Equilibrium (~27–31W Baseline)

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
clevo-fanctl check-config /etc/clevo-fanctl.conf  # Validate config (no root/EC access)
sudo clevo-fanctl status                 # Temps, RPM, GPU power limit, duty & daemon state
sudo clevo-fanctl mode sleep [minutes]   # Force sleep quiet + 2.20GHz (optional TTL)
sudo clevo-fanctl mode day [minutes]     # Force daytime cooling + 3.60GHz schedutil
sudo clevo-fanctl mode auto              # Clear override, return to 01:00-07:30 schedule
sudo clevo-fanctl reload                 # Send SIGHUP to reload /etc/clevo-fanctl.conf
sudo clevo-fanctl set <0-100>            # Manual fixed duty (stops daemon)
sudo clevo-fanctl auto                   # Restore raw EC firmware auto
sudo night-mode [on|off|auto]            # Wrapper around clevo-fanctl mode sleep|day|auto
```

## Build & Test

```bash
make test
make
sudo make install
```
