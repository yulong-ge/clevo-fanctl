#ifndef FAN_EC_POLICY_H
#define FAN_EC_POLICY_H

#include <stdint.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Explicit status codes for low-level EC transactions */
enum ec_io_status {
    EC_OK = 0,
    EC_ERR_LOCK = -1,
    EC_ERR_CONTENTION = -2,
    EC_ERR_TIMEOUT = -3,
    EC_ERR_IO = -4,
};

static inline const char *ec_io_status_str(enum ec_io_status st) {
    switch (st) {
    case EC_OK:             return "ok";
    case EC_ERR_LOCK:       return "lock_failed";
    case EC_ERR_CONTENTION: return "ec_contention_obf_busy";
    case EC_ERR_TIMEOUT:    return "ec_timeout";
    case EC_ERR_IO:         return "io_error";
    default:                return "unknown";
    }
}

/* Exponential retry delay in milliseconds (attempt is 0-based). */
static inline int ec_retry_delay_ms(int attempt, int base_ms, int max_ms) {
    if (base_ms < 1) base_ms = 1;
    if (max_ms < base_ms) max_ms = base_ms;
    if (attempt <= 0) return base_ms;
    int delay = base_ms;
    for (int i = 0; i < attempt; ++i) {
        if (delay >= max_ms || delay > max_ms / 2) {
            return max_ms;
        }
        delay *= 2;
    }
    return delay;
}

/* Monotonic-clock exponential backoff tracker (seconds). */
struct retry_backoff {
    int base_sec;
    int max_sec;
    int current_sec;
    int fail_count;
    int64_t next_allowed_sec;
};

static inline void retry_backoff_init(struct retry_backoff *b, int base_sec, int max_sec) {
    if (base_sec < 1) base_sec = 1;
    if (max_sec < base_sec) max_sec = base_sec;
    b->base_sec = base_sec;
    b->max_sec = max_sec;
    b->current_sec = 0;
    b->fail_count = 0;
    b->next_allowed_sec = 0;
}

static inline int retry_backoff_can_attempt(const struct retry_backoff *b, int64_t now_mono_sec) {
    return now_mono_sec >= b->next_allowed_sec;
}

static inline int retry_backoff_record_failure(struct retry_backoff *b, int64_t now_mono_sec) {
    int delay = (b->current_sec <= 0) ? b->base_sec : b->current_sec * 2;
    if (delay > b->max_sec || delay < b->base_sec) delay = b->max_sec;
    b->current_sec = delay;
    b->fail_count++;
    b->next_allowed_sec = now_mono_sec + delay;
    return delay;
}

static inline void retry_backoff_record_success(struct retry_backoff *b) {
    b->current_sec = 0;
    b->fail_count = 0;
    b->next_allowed_sec = 0;
}

enum ec_verify_reason {
    EC_VERIFY_NONE = 0,
    EC_VERIFY_LEGACY_FULL,
    EC_VERIFY_FALLBACK,
    EC_VERIFY_CROSSCHECK,
    EC_VERIFY_READBACK,
    EC_VERIFY_PERIODIC,
    EC_VERIFY_EMERGENCY,
};

struct ec_sync_policy {
    int refresh_seconds;
    int drift_tolerance_pct;
    int verify_on_write;
    double crosscheck_temp_c;
    int emergency_verify_seconds;
    int legacy_full_poll;
};

struct ec_sync_state {
    int has_verified;
    int64_t last_verify_sec;
    int pending_readback;
    int last_applied_cpu; /* FAN_AUTO (-1) or [0..100] */
    int last_applied_gpu; /* FAN_AUTO (-1) or [0..100] */

    int resync_streak;
    int64_t next_resync_allowed_sec;
    int64_t last_resync_log_sec;

    uint64_t read_ops;
    uint64_t write_ops;
    uint64_t resync_ops;
    uint64_t contention_ops;
    uint64_t timeout_ops;
    uint64_t lock_err_ops;
};

static inline void ec_sync_state_init(struct ec_sync_state *st, int fan_auto_val) {
    st->has_verified = 0;
    st->last_verify_sec = 0;
    st->pending_readback = 0;
    st->last_applied_cpu = fan_auto_val;
    st->last_applied_gpu = fan_auto_val;
    st->resync_streak = 0;
    st->next_resync_allowed_sec = 0;
    st->last_resync_log_sec = 0;
    st->read_ops = 0;
    st->write_ops = 0;
    st->resync_ops = 0;
    st->contention_ops = 0;
    st->timeout_ops = 0;
    st->lock_err_ops = 0;
}

static inline void ec_sync_force_verify(struct ec_sync_state *st) {
    st->has_verified = 0;
    st->next_resync_allowed_sec = 0;
}

static inline void ec_sync_record_error(struct ec_sync_state *st, enum ec_io_status err) {
    switch (err) {
    case EC_ERR_CONTENTION: st->contention_ops++; break;
    case EC_ERR_TIMEOUT:    st->timeout_ops++; break;
    case EC_ERR_LOCK:       st->lock_err_ops++; break;
    default:                break;
    }
}

struct ec_poll_plan {
    int read_cpu_temp; /* EC 0x07 */
    int read_gpu_temp; /* EC 0xCD */
    int read_duties;   /* EC 0xCE, 0xCF */
    int read_rpm;      /* EC 0xD0..0xD3 */
    enum ec_verify_reason reason;
};

static inline int ec_poll_plan_count(const struct ec_poll_plan *p) {
    return (p->read_cpu_temp ? 1 : 0) +
           (p->read_gpu_temp ? 1 : 0) +
           (p->read_duties ? 2 : 0) +
           (p->read_rpm ? 4 : 0);
}

static inline struct ec_poll_plan ec_sync_plan_reads(const struct ec_sync_state *st,
                                                     const struct ec_sync_policy *pol,
                                                     int64_t now_mono_sec,
                                                     int k10_ok, double k10_cpu_c,
                                                     int nvml_ok,
                                                     int emergency_active) {
    struct ec_poll_plan plan = {0, 0, 0, 0, EC_VERIFY_NONE};

    if (pol->legacy_full_poll) {
        plan.read_cpu_temp = 1;
        plan.read_gpu_temp = 1;
        plan.read_duties = 1;
        plan.read_rpm = 1;
        plan.reason = EC_VERIFY_LEGACY_FULL;
        return plan;
    }

    int periodic_due = (!st->has_verified) ||
                       ((now_mono_sec - st->last_verify_sec) >= pol->refresh_seconds);
    int emergency_due = emergency_active &&
                        ((!st->has_verified) ||
                         ((now_mono_sec - st->last_verify_sec) >= pol->emergency_verify_seconds));
    int hot_crosscheck = k10_ok && pol->crosscheck_temp_c > 0.0 &&
                         k10_cpu_c >= pol->crosscheck_temp_c;

    if (!k10_ok) {
        plan.read_cpu_temp = 1;
        plan.reason = EC_VERIFY_FALLBACK;
    }
    if (!nvml_ok) {
        plan.read_gpu_temp = 1;
        plan.reason = EC_VERIFY_FALLBACK;
    }
    if (hot_crosscheck) {
        plan.read_cpu_temp = 1;
        if (plan.reason == EC_VERIFY_NONE) plan.reason = EC_VERIFY_CROSSCHECK;
    }
    if (st->pending_readback) {
        plan.read_duties = 1;
        plan.reason = EC_VERIFY_READBACK;
    }
    if (periodic_due) {
        plan.read_cpu_temp = 1;
        plan.read_duties = 1;
        plan.reason = EC_VERIFY_PERIODIC;
    }
    if (emergency_due) {
        plan.read_cpu_temp = 1;
        plan.read_duties = 1;
        plan.reason = EC_VERIFY_EMERGENCY;
    }

    return plan;
}

struct ec_write_plan {
    int need_write;
    int restore_auto;
    int is_resync;
    int resync_deferred;
    int cpu_drift;
    int gpu_drift;
};

static inline struct ec_write_plan ec_sync_plan_write(const struct ec_sync_state *st,
                                                      const struct ec_sync_policy *pol,
                                                      int64_t now_mono_sec,
                                                      int target_cpu, int target_gpu,
                                                      int fan_auto_val,
                                                      int emergency_active,
                                                      int duties_read,
                                                      int ec_cpu_duty, int ec_gpu_duty) {
    struct ec_write_plan wp = {0, 0, 0, 0, 0, 0};

    if (target_cpu == fan_auto_val) {
        if (st->last_applied_cpu != fan_auto_val || st->last_applied_gpu != fan_auto_val) {
            wp.need_write = 1;
            wp.restore_auto = 1;
        }
        return wp;
    }

    if (target_cpu != st->last_applied_cpu || target_gpu != st->last_applied_gpu) {
        wp.need_write = 1;
        wp.is_resync = 0;
        return wp;
    }

    if (!duties_read) {
        return wp;
    }

    int tol = pol->drift_tolerance_pct < 1 ? 1 : pol->drift_tolerance_pct;
    wp.cpu_drift = abs(ec_cpu_duty - target_cpu);
    wp.gpu_drift = abs(ec_gpu_duty - target_gpu);

    int drifted = (wp.cpu_drift >= tol) || (wp.gpu_drift >= tol);
    if (!drifted) {
        return wp;
    }

    /* Emergency 100%/100% must ALWAYS re-assert immediately regardless of resync backoff. */
    if (emergency_active || now_mono_sec >= st->next_resync_allowed_sec) {
        wp.need_write = 1;
        wp.is_resync = 1;
    } else {
        wp.resync_deferred = 1;
    }
    return wp;
}

static inline void ec_sync_record_write_ok(struct ec_sync_state *st,
                                           const struct ec_sync_policy *pol,
                                           int64_t now_mono_sec,
                                           int target_cpu, int target_gpu,
                                           int fan_auto_val,
                                           int is_resync) {
    st->last_applied_cpu = target_cpu;
    st->last_applied_gpu = target_gpu;

    if (target_cpu == fan_auto_val) {
        st->pending_readback = 0;
        st->has_verified = 1;
        st->last_verify_sec = now_mono_sec;
        st->resync_streak = 0;
        st->next_resync_allowed_sec = 0;
        st->write_ops += 2;
        return;
    }

    st->write_ops += 2;
    st->last_verify_sec = now_mono_sec;
    st->has_verified = 1;
    st->pending_readback = pol->verify_on_write ? 1 : 0;

    if (is_resync) {
        st->resync_ops++;
        st->resync_streak++;
        if (st->resync_streak >= 2) {
            int base = pol->refresh_seconds < 5 ? 5 : pol->refresh_seconds;
            int shift = st->resync_streak - 2;
            if (shift > 4) shift = 4;
            int backoff = base << shift;
            if (backoff > 300) backoff = 300;
            st->next_resync_allowed_sec = now_mono_sec + backoff;
        }
    } else {
        st->resync_streak = 0;
        st->next_resync_allowed_sec = 0;
    }
}

static inline void ec_sync_record_duties_verified_ok(struct ec_sync_state *st,
                                                     int64_t now_mono_sec) {
    st->pending_readback = 0;
    st->has_verified = 1;
    st->last_verify_sec = now_mono_sec;
    st->resync_streak = 0;
    st->next_resync_allowed_sec = 0;
}

/* --- Optional read-only NVML GPU power-limit & throttle state detector --- */

enum {
    GPU_THROTTLE_SW_POWER_CAP = 0x04ULL,
    GPU_THROTTLE_HW_SLOWDOWN = 0x08ULL,
    GPU_THROTTLE_SW_THERMAL = 0x20ULL,
    GPU_THROTTLE_HW_THERMAL = 0x40ULL,
    GPU_THROTTLE_HW_POWER_BRAKE = 0x80ULL,
};

enum gpu_power_status {
    GPU_PWR_UNAVAILABLE = 0,
    GPU_PWR_OK = 1,
    GPU_PWR_LIMIT_LOW = 2,
    GPU_PWR_COLD_THROTTLE = 3,
    GPU_PWR_LOW_AND_THROTTLE = 4,
};

static inline const char *gpu_power_status_str(enum gpu_power_status st) {
    switch (st) {
    case GPU_PWR_OK:               return "ok";
    case GPU_PWR_LIMIT_LOW:        return "power_limit_low";
    case GPU_PWR_COLD_THROTTLE:    return "cold_sw_throttle";
    case GPU_PWR_LOW_AND_THROTTLE: return "power_limit_low_and_cold_throttle";
    case GPU_PWR_UNAVAILABLE:
    default:                       return "unavailable";
    }
}

struct gpu_power_eval {
    enum gpu_power_status status;
    int changed;
    int low_limit;
    int cold_throttle;
};

static inline struct gpu_power_eval gpu_power_evaluate(enum gpu_power_status prev_status,
                                                       int have_enforced, double enforced_w,
                                                       int have_reasons, uint64_t reasons_mask,
                                                       int have_temp, double temp_c,
                                                       double warn_watts, double warn_temp_c) {
    struct gpu_power_eval ev = {GPU_PWR_UNAVAILABLE, 0, 0, 0};

    if (!have_enforced && !have_reasons) {
        ev.status = GPU_PWR_UNAVAILABLE;
        ev.changed = (ev.status != prev_status);
        return ev;
    }

    if (have_enforced && warn_watts > 0.0 && enforced_w > 0.0 && enforced_w < warn_watts) {
        ev.low_limit = 1;
    }

    int sw_cap = have_reasons && ((reasons_mask & GPU_THROTTLE_SW_POWER_CAP) != 0);
    int sw_therm = have_reasons && ((reasons_mask & GPU_THROTTLE_SW_THERMAL) != 0);
    if ((sw_cap || sw_therm) && have_temp && warn_temp_c > 0.0 && temp_c < warn_temp_c) {
        ev.cold_throttle = 1;
    }

    if (ev.low_limit && ev.cold_throttle) ev.status = GPU_PWR_LOW_AND_THROTTLE;
    else if (ev.low_limit)                ev.status = GPU_PWR_LIMIT_LOW;
    else if (ev.cold_throttle)            ev.status = GPU_PWR_COLD_THROTTLE;
    else                                  ev.status = GPU_PWR_OK;

    ev.changed = (ev.status != prev_status);
    return ev;
}

#ifdef __cplusplus
}
#endif

#endif
