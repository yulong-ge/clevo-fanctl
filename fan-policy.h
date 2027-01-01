#ifndef FAN_POLICY_H
#define FAN_POLICY_H

#include <math.h>
#include <stddef.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    FAN_AUTO = -1,
    FAN_MAX_CURVE_POINTS = 8,
    FAN_DEFAULT_SAMPLE_SECONDS = 2,
    FAN_DEFAULT_EC_REFRESH_SECONDS = 30,
    FAN_DEFAULT_EC_VERIFY_ON_WRITE = 1,
    FAN_DEFAULT_EC_DRIFT_TOLERANCE_PCT = 3,
    FAN_DEFAULT_EC_EMERGENCY_VERIFY_SECONDS = 6,
    FAN_DEFAULT_EC_RETRY_ATTEMPTS = 3,
    FAN_DEFAULT_EC_RETRY_BASE_MS = 15,
    FAN_DEFAULT_EC_FAIL_EXIT_STREAK = 5,
    FAN_DEFAULT_EC_LEGACY_FULL_POLL = 0,
    FAN_DEFAULT_GPU_POWER_PROBE_SECONDS = 60,
};

enum fan_mode {
    FAN_MODE_DAY = 0,
    FAN_MODE_SLEEP = 1,
};

struct fan_point {
    double temp_c;
    double duty;
};

struct fan_profile {
    char name[16];
    struct fan_point cpu_curve[FAN_MAX_CURVE_POINTS];
    int cpu_curve_len;
    struct fan_point gpu_curve[FAN_MAX_CURVE_POINTS];
    int gpu_curve_len;

    double alpha_up;
    double alpha_down;
    double alpha_fast;

    double hyst_down_c;
    double duty_deadband;

    double slew_up_per_step;
    double slew_down_per_step;

    double min_cpu_duty;
    double max_cpu_duty;
    double min_gpu_duty;
    double max_gpu_duty;

    /* CPU power / frequency policy (managed alongside fan profile) */
    int cpu_manage;
    int cpu_boost;
    char cpu_governor[24];
    int cpu_max_khz;
    double boost_shed_cpu_c;
    double boost_resume_cpu_c;

    /* Shared-heatpipe cross-cooling:
     * gpu_floor_from_cpu = cpu_duty * cpu_to_gpu_cross_ratio + cpu_to_gpu_cross_offset
     * cpu_floor_from_gpu = gpu_duty * gpu_to_cpu_cross_ratio
     */
    double cpu_to_gpu_cross_ratio;
    double cpu_to_gpu_cross_offset;
    double gpu_to_cpu_cross_ratio;

    /* Tier-1 Soft Thermal Guard (disabled when soft_guard_cpu_c <= 0) */
    double soft_guard_cpu_c;
    double soft_guard_gpu_c;
    double soft_guard_exit_cpu_c;
    double soft_guard_exit_gpu_c;
    double soft_guard_max_duty;
    double soft_guard_slew_up;
};

struct fan_schedule {
    int sleep_start_min; /* minutes from 00:00, [0, 1439] */
    int sleep_end_min;   /* minutes from 00:00, [0, 1439] */
};

struct fan_config {
    int sample_seconds;
    int ec_refresh_seconds;
    int ec_verify_on_write;
    int ec_drift_tolerance_pct;
    double ec_crosscheck_temp_c;
    int ec_emergency_verify_seconds;
    int ec_retry_attempts;
    int ec_retry_base_ms;
    int ec_fail_exit_streak;
    int ec_legacy_full_poll;

    int gpu_power_probe_seconds;
    double gpu_power_warn_watts;
    double gpu_power_warn_temp_c;

    double crit_cpu_c;
    double crit_gpu_c;
    double crit_exit_cpu_c;
    double crit_exit_gpu_c;
    int crit_confirm_samples;
    int crit_recover_samples;

    struct fan_schedule schedule;
    struct fan_profile sleep_profile;
    struct fan_profile day_profile;
};

struct fan_controller {
    int initialized;
    enum fan_mode last_mode;

    double t_cpu_slow;
    double t_cpu_fast;
    double t_gpu_slow;
    double t_gpu_fast;

    double hyst_cpu_ref;
    double hyst_gpu_ref;

    double cur_cpu_duty;
    double cur_gpu_duty;
    int applied_cpu_duty;
    int applied_gpu_duty;

    int soft_guard_active;
    int emergency_active;
    int boost_shed_active;
    int crit_high_streak;
    int crit_cool_streak;
};

struct fan_decision {
    int cpu_duty; /* FAN_AUTO (-1) or [0..100] */
    int gpu_duty; /* FAN_AUTO (-1) or [0..100] */
    enum fan_mode mode;
    int emergency_active;
    int soft_guard_active;
    int gpu_degraded;
    int cpu_manage;
    int cpu_boost;
    int cpu_max_khz;
    char cpu_governor[24];
    int boost_shed_active;
    double t_cpu_slow;
    double t_cpu_fast;
    double t_gpu_slow;
    double t_gpu_fast;
    double raw_cpu_duty;
    double raw_gpu_duty;
};

static inline double fan_clamp(double val, double lo, double hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

static inline int fan_round_clamp_duty(double val, double lo, double hi) {
    double c = fan_clamp(val, lo, hi);
    int iv = (int)llround(c);
    if (iv < 0) iv = 0;
    if (iv > 100) iv = 100;
    return iv;
}

static inline int fan_temperature_valid(double temperature) {
    return isfinite(temperature) && temperature >= 10.0 && temperature <= 125.0;
}

static inline int fan_schedule_is_sleep(const struct fan_schedule *sched, int minute_of_day) {
    if (!sched) return 0;
    int m = ((minute_of_day % 1440) + 1440) % 1440;
    int s = ((sched->sleep_start_min % 1440) + 1440) % 1440;
    int e = ((sched->sleep_end_min % 1440) + 1440) % 1440;
    if (s == e) return 0;
    if (s < e) {
        return (m >= s && m < e) ? 1 : 0;
    }
    /* Wraps midnight, e.g. 23:30 (1410) to 07:30 (450) */
    return (m >= s || m < e) ? 1 : 0;
}

static inline double fan_eval_curve(const struct fan_point *pts, int len, double temp_c) {
    if (!pts || len <= 0) return 50.0;
    if (temp_c <= pts[0].temp_c) return pts[0].duty;
    if (temp_c >= pts[len - 1].temp_c) return pts[len - 1].duty;
    for (int i = 1; i < len; ++i) {
        if (temp_c <= pts[i].temp_c) {
            double dt = pts[i].temp_c - pts[i - 1].temp_c;
            if (dt <= 0.0) return pts[i].duty;
            double frac = (temp_c - pts[i - 1].temp_c) / dt;
            return pts[i - 1].duty + frac * (pts[i].duty - pts[i - 1].duty);
        }
    }
    return pts[len - 1].duty;
}

static inline double fan_ewma_asym(double prev, double sample, double alpha_up, double alpha_down) {
    double a = (sample >= prev) ? alpha_up : alpha_down;
    return prev + a * (sample - prev);
}

static inline double fan_hyst_track(double ref_t, double filtered_t, double hyst_down_c) {
    if (filtered_t >= ref_t) {
        return filtered_t;
    }
    if (filtered_t < ref_t - hyst_down_c) {
        return filtered_t + hyst_down_c;
    }
    return ref_t;
}

static inline double fan_slew_step(double current, double target, double max_up, double max_down) {
    double delta = target - current;
    if (delta > max_up) return current + max_up;
    if (delta < -max_down) return current - max_down;
    return target;
}

static inline int fan_quantize_deadband(double continuous_duty, int prev_applied,
                                        double deadband, double min_duty, double max_duty) {
    int rounded = fan_round_clamp_duty(continuous_duty, min_duty, max_duty);
    int min_i = fan_round_clamp_duty(min_duty, 0.0, 100.0);
    int max_i = fan_round_clamp_duty(max_duty, 0.0, 100.0);
    if (prev_applied < 0) return rounded;
    if (rounded == min_i && prev_applied != min_i && continuous_duty <= min_duty + 0.25)
        return min_i;
    if (rounded == max_i && prev_applied != max_i && continuous_duty >= max_duty - 0.25)
        return max_i;
    if (fabs(continuous_duty - (double)prev_applied) >= deadband)
        return rounded;
    return prev_applied;
}

static inline void fan_config_init_defaults(struct fan_config *cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->sample_seconds = FAN_DEFAULT_SAMPLE_SECONDS;
    cfg->ec_refresh_seconds = FAN_DEFAULT_EC_REFRESH_SECONDS;
    cfg->ec_verify_on_write = FAN_DEFAULT_EC_VERIFY_ON_WRITE;
    cfg->ec_drift_tolerance_pct = FAN_DEFAULT_EC_DRIFT_TOLERANCE_PCT;
    cfg->ec_crosscheck_temp_c = 82.0;
    cfg->ec_emergency_verify_seconds = FAN_DEFAULT_EC_EMERGENCY_VERIFY_SECONDS;
    cfg->ec_retry_attempts = FAN_DEFAULT_EC_RETRY_ATTEMPTS;
    cfg->ec_retry_base_ms = FAN_DEFAULT_EC_RETRY_BASE_MS;
    cfg->ec_fail_exit_streak = FAN_DEFAULT_EC_FAIL_EXIT_STREAK;
    cfg->ec_legacy_full_poll = FAN_DEFAULT_EC_LEGACY_FULL_POLL;
    cfg->gpu_power_probe_seconds = FAN_DEFAULT_GPU_POWER_PROBE_SECONDS;
    cfg->gpu_power_warn_watts = 50.0;
    cfg->gpu_power_warn_temp_c = 75.0;

    cfg->crit_cpu_c = 96.0;
    cfg->crit_gpu_c = 87.0;
    cfg->crit_exit_cpu_c = 86.0;
    cfg->crit_exit_gpu_c = 76.0;
    cfg->crit_confirm_samples = 2;
    cfg->crit_recover_samples = 5;

    cfg->schedule.sleep_start_min = 1 * 60;      /* 01:00 */
    cfg->schedule.sleep_end_min = 7 * 60 + 30;   /* 07:30 */

    /* Sleep Profile (01:00 - 07:30): Ultra-quiet, constant-pitch, zero start-stop.
     * Calibrated on NH5xAx:
     *   CPU 22% = ~2204 RPM, GPU 35% = ~2211 RPM (acoustically matched dual-fan floor)
     *   Plateau across 60..84C prevents Zen 2 idle warmth from hunting.
     */
    struct fan_profile *sp = &cfg->sleep_profile;
    snprintf(sp->name, sizeof(sp->name), "sleep");
    sp->cpu_curve[0] = (struct fan_point){55.0, 20.0};
    sp->cpu_curve[1] = (struct fan_point){75.0, 20.0};
    sp->cpu_curve[2] = (struct fan_point){82.0, 22.0};
    sp->cpu_curve[3] = (struct fan_point){87.0, 30.0};
    sp->cpu_curve[4] = (struct fan_point){92.0, 48.0};
    sp->cpu_curve_len = 5;

    sp->gpu_curve[0] = (struct fan_point){50.0, 32.0};
    sp->gpu_curve[1] = (struct fan_point){66.0, 32.0};
    sp->gpu_curve[2] = (struct fan_point){73.0, 38.0};
    sp->gpu_curve[3] = (struct fan_point){80.0, 52.0};
    sp->gpu_curve[4] = (struct fan_point){85.0, 68.0};
    sp->gpu_curve_len = 5;

    sp->alpha_up = 0.08;
    sp->alpha_down = 0.12;
    sp->alpha_fast = 0.40;
    sp->hyst_down_c = 4.0;
    sp->duty_deadband = 2.0;
    sp->slew_up_per_step = 0.50;
    sp->slew_down_per_step = 0.34;
    sp->min_cpu_duty = 20.0;
    sp->max_cpu_duty = 48.0;
    sp->min_gpu_duty = 32.0;
    sp->max_gpu_duty = 68.0;
    sp->cpu_to_gpu_cross_ratio = 1.45;
    sp->cpu_to_gpu_cross_offset = 3.0;
    sp->gpu_to_cpu_cross_ratio = 0.45;
    sp->soft_guard_cpu_c = 89.0;
    sp->soft_guard_gpu_c = 80.0;
    sp->soft_guard_exit_cpu_c = 84.0;
    sp->soft_guard_exit_gpu_c = 74.0;
    sp->soft_guard_max_duty = 85.0;
    sp->soft_guard_slew_up = 1.50;

    sp->cpu_manage = 1;
    sp->cpu_boost = 0;
    snprintf(sp->cpu_governor, sizeof(sp->cpu_governor), "powersave");
    sp->cpu_max_khz = 2200000;
    sp->boost_shed_cpu_c = 0.0;
    sp->boost_resume_cpu_c = 0.0;

    /* Day Profile (07:30 - 01:00): Strong cooling + optimal P0_dyn (2.20-3.60GHz @ 0.90-1.10V) */
    struct fan_profile *dp = &cfg->day_profile;
    snprintf(dp->name, sizeof(dp->name), "day");
    dp->cpu_curve[0] = (struct fan_point){50.0, 35.0};
    dp->cpu_curve[1] = (struct fan_point){65.0, 45.0};
    dp->cpu_curve[2] = (struct fan_point){73.0, 68.0};
    dp->cpu_curve[3] = (struct fan_point){79.0, 90.0};
    dp->cpu_curve[4] = (struct fan_point){84.0, 100.0};
    dp->cpu_curve_len = 5;

    dp->gpu_curve[0] = (struct fan_point){50.0, 42.0};
    dp->gpu_curve[1] = (struct fan_point){62.0, 52.0};
    dp->gpu_curve[2] = (struct fan_point){70.0, 72.0};
    dp->gpu_curve[3] = (struct fan_point){76.0, 90.0};
    dp->gpu_curve[4] = (struct fan_point){82.0, 100.0};
    dp->gpu_curve_len = 5;

    dp->alpha_up = 0.25;
    dp->alpha_down = 0.15;
    dp->alpha_fast = 0.45;
    dp->hyst_down_c = 3.0;
    dp->duty_deadband = 2.0;
    dp->slew_up_per_step = 6.0;
    dp->slew_down_per_step = 2.0;
    dp->min_cpu_duty = 35.0;
    dp->max_cpu_duty = 100.0;
    dp->min_gpu_duty = 40.0;
    dp->max_gpu_duty = 100.0;
    dp->cpu_to_gpu_cross_ratio = 1.05;
    dp->cpu_to_gpu_cross_offset = 5.0;
    dp->gpu_to_cpu_cross_ratio = 0.70;
    dp->soft_guard_cpu_c = 0.0;
    dp->soft_guard_gpu_c = 0.0;
    dp->soft_guard_exit_cpu_c = 0.0;
    dp->soft_guard_exit_gpu_c = 0.0;
    dp->soft_guard_max_duty = 100.0;
    dp->soft_guard_slew_up = 6.0;

    dp->cpu_manage = 1;
    dp->cpu_boost = 0;
    snprintf(dp->cpu_governor, sizeof(dp->cpu_governor), "schedutil");
    dp->cpu_max_khz = 3600000;
    dp->boost_shed_cpu_c = 86.0;
    dp->boost_resume_cpu_c = 78.0;
}

static inline void fan_resolve_cpu_policy(struct fan_controller *ctrl,
                                          const struct fan_profile *prof,
                                          int emergency,
                                          int soft_guard,
                                          struct fan_decision *out) {
    out->cpu_manage = prof->cpu_manage;
    if (!prof->cpu_manage) {
        out->cpu_boost = 0;
        out->cpu_max_khz = 0;
        out->cpu_governor[0] = '\0';
        out->boost_shed_active = 0;
        return;
    }

    int eff_boost = prof->cpu_boost;
    int eff_max_khz = prof->cpu_max_khz;
    snprintf(out->cpu_governor, sizeof(out->cpu_governor), "%s", prof->cpu_governor);

    if (prof->boost_shed_cpu_c > 0.0) {
        if (!ctrl->boost_shed_active && ctrl->t_cpu_fast >= prof->boost_shed_cpu_c) {
            ctrl->boost_shed_active = 1;
        } else if (ctrl->boost_shed_active && ctrl->t_cpu_fast <= prof->boost_resume_cpu_c) {
            ctrl->boost_shed_active = 0;
        }
    } else {
        ctrl->boost_shed_active = 0;
    }

    if (emergency || soft_guard || ctrl->boost_shed_active) {
        eff_boost = 0;
        if (soft_guard) {
            snprintf(out->cpu_governor, sizeof(out->cpu_governor), "powersave");
            if (eff_max_khz == 0 || eff_max_khz > 2200000) eff_max_khz = 2200000;
        }
    }

    out->cpu_boost = eff_boost;
    out->cpu_max_khz = eff_max_khz;
    out->boost_shed_active = ctrl->boost_shed_active;
}

static inline struct fan_decision fan_controller_step(struct fan_controller *ctrl,
                                                      const struct fan_config *cfg,
                                                      double cpu_c, int cpu_valid,
                                                      double gpu_c, int gpu_valid,
                                                      enum fan_mode mode) {
    const struct fan_profile *prof = (mode == FAN_MODE_SLEEP) ? &cfg->sleep_profile : &cfg->day_profile;
    struct fan_decision out;
    memset(&out, 0, sizeof(out));
    out.mode = mode;
    out.gpu_degraded = gpu_valid ? 0 : 1;

    if (!cpu_valid || !fan_temperature_valid(cpu_c)) {
        ctrl->emergency_active = 1;
        ctrl->crit_high_streak = cfg->crit_confirm_samples;
        ctrl->crit_cool_streak = 0;
        ctrl->soft_guard_active = 0;
        ctrl->applied_cpu_duty = FAN_AUTO;
        ctrl->applied_gpu_duty = FAN_AUTO;
        out.cpu_duty = FAN_AUTO;
        out.gpu_duty = FAN_AUTO;
        out.emergency_active = 1;
        fan_resolve_cpu_policy(ctrl, prof, 1, 0, &out);
        return out;
    }

    int gpu_ok = gpu_valid && fan_temperature_valid(gpu_c);
    out.gpu_degraded = gpu_ok ? 0 : 1;

    if (!ctrl->initialized) {
        ctrl->initialized = 1;
        ctrl->last_mode = mode;
        ctrl->t_cpu_slow = cpu_c;
        ctrl->t_cpu_fast = cpu_c;
        ctrl->hyst_cpu_ref = cpu_c;
        ctrl->t_gpu_slow = gpu_ok ? gpu_c : 60.0;
        ctrl->t_gpu_fast = gpu_ok ? gpu_c : 60.0;
        ctrl->hyst_gpu_ref = ctrl->t_gpu_slow;

        double init_cpu = fan_eval_curve(prof->cpu_curve, prof->cpu_curve_len, cpu_c);
        double init_gpu = gpu_ok ? fan_eval_curve(prof->gpu_curve, prof->gpu_curve_len, gpu_c) : prof->min_gpu_duty;
        double gpu_cross = init_cpu * prof->cpu_to_gpu_cross_ratio + prof->cpu_to_gpu_cross_offset;
        if (gpu_cross > init_gpu) init_gpu = gpu_cross;
        double cpu_cross = init_gpu * prof->gpu_to_cpu_cross_ratio;
        if (cpu_cross > init_cpu) init_cpu = cpu_cross;

        ctrl->cur_cpu_duty = fan_clamp(init_cpu, prof->min_cpu_duty, prof->max_cpu_duty);
        ctrl->cur_gpu_duty = fan_clamp(init_gpu, prof->min_gpu_duty, prof->max_gpu_duty);
        ctrl->applied_cpu_duty = FAN_AUTO;
        ctrl->applied_gpu_duty = FAN_AUTO;
    } else {
        ctrl->t_cpu_slow = fan_ewma_asym(ctrl->t_cpu_slow, cpu_c, prof->alpha_up, prof->alpha_down);
        ctrl->t_cpu_fast = fan_ewma_asym(ctrl->t_cpu_fast, cpu_c, prof->alpha_fast, prof->alpha_fast);
        if (gpu_ok) {
            ctrl->t_gpu_slow = fan_ewma_asym(ctrl->t_gpu_slow, gpu_c, prof->alpha_up, prof->alpha_down);
            ctrl->t_gpu_fast = fan_ewma_asym(ctrl->t_gpu_fast, gpu_c, prof->alpha_fast, prof->alpha_fast);
        }
        ctrl->hyst_cpu_ref = fan_hyst_track(ctrl->hyst_cpu_ref, ctrl->t_cpu_slow, prof->hyst_down_c);
        if (gpu_ok) {
            ctrl->hyst_gpu_ref = fan_hyst_track(ctrl->hyst_gpu_ref, ctrl->t_gpu_slow, prof->hyst_down_c);
        }
    }

    out.t_cpu_slow = ctrl->t_cpu_slow;
    out.t_cpu_fast = ctrl->t_cpu_fast;
    out.t_gpu_slow = ctrl->t_gpu_slow;
    out.t_gpu_fast = ctrl->t_gpu_fast;

    /* Tier-2 Critical Emergency check (raw sensor for instant hardware safety) */
    int crit_instant = (cpu_c >= cfg->crit_cpu_c + 2.0) || (gpu_ok && gpu_c >= cfg->crit_gpu_c + 2.0);
    int crit_hit = (cpu_c >= cfg->crit_cpu_c) || (gpu_ok && gpu_c >= cfg->crit_gpu_c);
    int crit_cool = (cpu_c <= cfg->crit_exit_cpu_c) && (!gpu_ok || gpu_c <= cfg->crit_exit_gpu_c);

    if (ctrl->emergency_active) {
        if (crit_cool) {
            ctrl->crit_cool_streak++;
        } else {
            ctrl->crit_cool_streak = 0;
        }
        if (ctrl->crit_cool_streak >= cfg->crit_recover_samples) {
            ctrl->emergency_active = 0;
            ctrl->crit_high_streak = 0;
            ctrl->crit_cool_streak = 0;
            /* Re-enter smoothly from high safe duty rather than snapping to floor */
            double safe_resume_cpu = (mode == FAN_MODE_SLEEP) ? 45.0 : 65.0;
            double safe_resume_gpu = (mode == FAN_MODE_SLEEP) ? 55.0 : 70.0;
            if (ctrl->cur_cpu_duty < safe_resume_cpu) ctrl->cur_cpu_duty = safe_resume_cpu;
            if (ctrl->cur_gpu_duty < safe_resume_gpu) ctrl->cur_gpu_duty = safe_resume_gpu;
        } else {
            ctrl->cur_cpu_duty = 100.0;
            ctrl->cur_gpu_duty = 100.0;
            ctrl->applied_cpu_duty = 100;
            ctrl->applied_gpu_duty = 100;
            out.cpu_duty = 100;
            out.gpu_duty = 100;
            out.raw_cpu_duty = 100.0;
            out.raw_gpu_duty = 100.0;
            out.emergency_active = 1;
            fan_resolve_cpu_policy(ctrl, prof, 1, 0, &out);
            return out;
        }
    } else {
        if (crit_instant) {
            ctrl->crit_high_streak = cfg->crit_confirm_samples;
        } else if (crit_hit) {
            ctrl->crit_high_streak++;
        } else {
            ctrl->crit_high_streak = 0;
        }
        if (ctrl->crit_high_streak >= cfg->crit_confirm_samples) {
            ctrl->emergency_active = 1;
            ctrl->crit_cool_streak = 0;
            ctrl->soft_guard_active = 0;
            ctrl->cur_cpu_duty = 100.0;
            ctrl->cur_gpu_duty = 100.0;
            ctrl->applied_cpu_duty = 100;
            ctrl->applied_gpu_duty = 100;
            out.cpu_duty = 100;
            out.gpu_duty = 100;
            out.raw_cpu_duty = 100.0;
            out.raw_gpu_duty = 100.0;
            out.emergency_active = 1;
            fan_resolve_cpu_policy(ctrl, prof, 1, 0, &out);
            return out;
        }
    }

    /* Tier-1 Soft Thermal Guard */
    if (prof->soft_guard_cpu_c > 0.0 || prof->soft_guard_gpu_c > 0.0) {
        int guard_trigger = (prof->soft_guard_cpu_c > 0.0 && ctrl->t_cpu_fast >= prof->soft_guard_cpu_c) ||
                            (gpu_ok && prof->soft_guard_gpu_c > 0.0 && ctrl->t_gpu_fast >= prof->soft_guard_gpu_c);
        int guard_clear = (prof->soft_guard_cpu_c <= 0.0 || ctrl->t_cpu_fast <= prof->soft_guard_exit_cpu_c) &&
                          (!gpu_ok || prof->soft_guard_gpu_c <= 0.0 || ctrl->t_gpu_fast <= prof->soft_guard_exit_gpu_c);
        if (!ctrl->soft_guard_active && guard_trigger) {
            ctrl->soft_guard_active = 1;
        } else if (ctrl->soft_guard_active && guard_clear) {
            ctrl->soft_guard_active = 0;
        }
    } else {
        ctrl->soft_guard_active = 0;
    }

    double eff_max_cpu = prof->max_cpu_duty;
    double eff_max_gpu = prof->max_gpu_duty;
    double slew_up = prof->slew_up_per_step;

    double raw_cpu = fan_eval_curve(prof->cpu_curve, prof->cpu_curve_len, ctrl->hyst_cpu_ref);
    double raw_gpu = gpu_ok
        ? fan_eval_curve(prof->gpu_curve, prof->gpu_curve_len, ctrl->hyst_gpu_ref)
        : prof->min_gpu_duty;

    if (ctrl->soft_guard_active) {
        if (prof->soft_guard_max_duty > eff_max_cpu) eff_max_cpu = prof->soft_guard_max_duty;
        if (prof->soft_guard_max_duty > eff_max_gpu) eff_max_gpu = prof->soft_guard_max_duty;
        if (prof->soft_guard_slew_up > slew_up) slew_up = prof->soft_guard_slew_up;

        if (prof->soft_guard_cpu_c > 0.0) {
            double span_cpu = cfg->crit_cpu_c - prof->soft_guard_exit_cpu_c;
            double frac_cpu = (span_cpu > 0.5)
                ? fan_clamp((ctrl->t_cpu_fast - prof->soft_guard_exit_cpu_c) / span_cpu, 0.0, 1.0)
                : 1.0;
            double guard_cpu = prof->max_cpu_duty + frac_cpu * (eff_max_cpu - prof->max_cpu_duty);
            if (guard_cpu > raw_cpu) raw_cpu = guard_cpu;
        }

        if (gpu_ok && prof->soft_guard_gpu_c > 0.0) {
            double span_gpu = cfg->crit_gpu_c - prof->soft_guard_exit_gpu_c;
            double frac_gpu = (span_gpu > 0.5)
                ? fan_clamp((ctrl->t_gpu_fast - prof->soft_guard_exit_gpu_c) / span_gpu, 0.0, 1.0)
                : 1.0;
            double guard_gpu = prof->max_gpu_duty + frac_gpu * (eff_max_gpu - prof->max_gpu_duty);
            if (guard_gpu > raw_gpu) raw_gpu = guard_gpu;
        }
    }

    /* Shared-heatpipe cross-cooling & RPM-balanced floor */
    double coupled_gpu = raw_cpu * prof->cpu_to_gpu_cross_ratio + prof->cpu_to_gpu_cross_offset;
    if (coupled_gpu > raw_gpu) raw_gpu = coupled_gpu;
    double coupled_cpu = raw_gpu * prof->gpu_to_cpu_cross_ratio;
    if (coupled_cpu > raw_cpu) raw_cpu = coupled_cpu;

    raw_cpu = fan_clamp(raw_cpu, prof->min_cpu_duty, eff_max_cpu);
    raw_gpu = fan_clamp(raw_gpu, prof->min_gpu_duty, eff_max_gpu);

    ctrl->cur_cpu_duty = fan_slew_step(ctrl->cur_cpu_duty, raw_cpu, slew_up, prof->slew_down_per_step);
    ctrl->cur_gpu_duty = fan_slew_step(ctrl->cur_gpu_duty, raw_gpu, slew_up, prof->slew_down_per_step);
    ctrl->cur_cpu_duty = fan_clamp(ctrl->cur_cpu_duty, 0.0, 100.0);
    ctrl->cur_gpu_duty = fan_clamp(ctrl->cur_gpu_duty, 0.0, 100.0);

    int next_cpu = fan_quantize_deadband(ctrl->cur_cpu_duty, ctrl->applied_cpu_duty,
                                         prof->duty_deadband, 0.0, 100.0);
    int next_gpu = fan_quantize_deadband(ctrl->cur_gpu_duty, ctrl->applied_gpu_duty,
                                         prof->duty_deadband, 0.0, 100.0);

    ctrl->applied_cpu_duty = next_cpu;
    ctrl->applied_gpu_duty = next_gpu;
    ctrl->last_mode = mode;

    out.cpu_duty = next_cpu;
    out.gpu_duty = next_gpu;
    out.soft_guard_active = ctrl->soft_guard_active;
    out.raw_cpu_duty = raw_cpu;
    out.raw_gpu_duty = raw_gpu;
    fan_resolve_cpu_policy(ctrl, prof, 0, ctrl->soft_guard_active, &out);
    return out;
}

#ifdef __cplusplus
}
#endif

#endif
