#ifndef FAN_CONFIG_H
#define FAN_CONFIG_H

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fan-policy.h"

static inline char *fan_cfg_trim(char *s) {
    while (*s && isspace((unsigned char)*s)) s++;
    size_t n = strlen(s);
    while (n > 0 && isspace((unsigned char)s[n - 1])) {
        s[--n] = '\0';
    }
    return s;
}

static inline int fan_cfg_parse_hhmm(const char *s, int *out_min) {
    if (!s || strlen(s) != 5 || s[2] != ':') return -1;
    if (!isdigit((unsigned char)s[0]) || !isdigit((unsigned char)s[1]) ||
        !isdigit((unsigned char)s[3]) || !isdigit((unsigned char)s[4])) {
        return -1;
    }
    int hh = (s[0] - '0') * 10 + (s[1] - '0');
    int mm = (s[3] - '0') * 10 + (s[4] - '0');
    if (hh < 0 || hh > 23 || mm < 0 || mm > 59) return -1;
    *out_min = hh * 60 + mm;
    return 0;
}

static inline int fan_cfg_parse_double(const char *s, double lo, double hi, double *out) {
    if (!s || !*s) return -1;
    char *end = NULL;
    errno = 0;
    double v = strtod(s, &end);
    if (errno || end == s || *end != '\0' || !isfinite(v) || v < lo || v > hi) return -1;
    *out = v;
    return 0;
}

static inline int fan_cfg_parse_int(const char *s, int lo, int hi, int *out) {
    if (!s || !*s) return -1;
    char *end = NULL;
    errno = 0;
    long v = strtol(s, &end, 10);
    if (errno || end == s || *end != '\0' || v < lo || v > hi) return -1;
    *out = (int)v;
    return 0;
}

static inline int fan_cfg_parse_curve(const char *val, struct fan_point *pts, int *out_len) {
    char buf[512];
    if (!val || strlen(val) >= sizeof(buf)) return -1;
    snprintf(buf, sizeof(buf), "%s", val);

    int count = 0;
    char *saveptr = NULL;
    for (char *tok = strtok_r(buf, ",", &saveptr); tok != NULL; tok = strtok_r(NULL, ",", &saveptr)) {
        char *item = fan_cfg_trim(tok);
        if (!*item) return -1;
        if (count >= FAN_MAX_CURVE_POINTS) return -1;
        char *colon = strchr(item, ':');
        if (!colon) return -1;
        *colon = '\0';
        char *t_str = fan_cfg_trim(item);
        char *d_str = fan_cfg_trim(colon + 1);
        double t = 0.0, d = 0.0;
        if (fan_cfg_parse_double(t_str, 10.0, 120.0, &t) != 0) return -1;
        if (fan_cfg_parse_double(d_str, 0.0, 100.0, &d) != 0) return -1;
        if (count > 0) {
            if (t <= pts[count - 1].temp_c) return -1;
            if (d < pts[count - 1].duty) return -1;
        }
        pts[count].temp_c = t;
        pts[count].duty = d;
        count++;
    }
    if (count < 2) return -1;
    *out_len = count;
    return 0;
}

static inline int fan_cfg_apply_profile_kv(struct fan_profile *p, const char *key, const char *val) {
    if (strcmp(key, "cpu_curve") == 0) {
        return fan_cfg_parse_curve(val, p->cpu_curve, &p->cpu_curve_len);
    } else if (strcmp(key, "gpu_curve") == 0) {
        return fan_cfg_parse_curve(val, p->gpu_curve, &p->gpu_curve_len);
    } else if (strcmp(key, "alpha_up") == 0) {
        return fan_cfg_parse_double(val, 0.001, 1.0, &p->alpha_up);
    } else if (strcmp(key, "alpha_down") == 0) {
        return fan_cfg_parse_double(val, 0.001, 1.0, &p->alpha_down);
    } else if (strcmp(key, "alpha_fast") == 0) {
        return fan_cfg_parse_double(val, 0.01, 1.0, &p->alpha_fast);
    } else if (strcmp(key, "hyst_down_c") == 0) {
        return fan_cfg_parse_double(val, 0.0, 20.0, &p->hyst_down_c);
    } else if (strcmp(key, "duty_deadband") == 0) {
        return fan_cfg_parse_double(val, 0.0, 15.0, &p->duty_deadband);
    } else if (strcmp(key, "slew_up_per_step") == 0) {
        return fan_cfg_parse_double(val, 0.05, 100.0, &p->slew_up_per_step);
    } else if (strcmp(key, "slew_down_per_step") == 0) {
        return fan_cfg_parse_double(val, 0.05, 100.0, &p->slew_down_per_step);
    } else if (strcmp(key, "min_cpu_duty") == 0) {
        return fan_cfg_parse_double(val, 0.0, 100.0, &p->min_cpu_duty);
    } else if (strcmp(key, "max_cpu_duty") == 0) {
        return fan_cfg_parse_double(val, 0.0, 100.0, &p->max_cpu_duty);
    } else if (strcmp(key, "min_gpu_duty") == 0) {
        return fan_cfg_parse_double(val, 0.0, 100.0, &p->min_gpu_duty);
    } else if (strcmp(key, "max_gpu_duty") == 0) {
        return fan_cfg_parse_double(val, 0.0, 100.0, &p->max_gpu_duty);
    } else if (strcmp(key, "cpu_to_gpu_cross_ratio") == 0) {
        return fan_cfg_parse_double(val, 0.0, 3.0, &p->cpu_to_gpu_cross_ratio);
    } else if (strcmp(key, "cpu_to_gpu_cross_offset") == 0) {
        return fan_cfg_parse_double(val, -50.0, 50.0, &p->cpu_to_gpu_cross_offset);
    } else if (strcmp(key, "gpu_to_cpu_cross_ratio") == 0) {
        return fan_cfg_parse_double(val, 0.0, 2.0, &p->gpu_to_cpu_cross_ratio);
    } else if (strcmp(key, "soft_guard_cpu_c") == 0) {
        return fan_cfg_parse_double(val, 0.0, 110.0, &p->soft_guard_cpu_c);
    } else if (strcmp(key, "soft_guard_gpu_c") == 0) {
        return fan_cfg_parse_double(val, 0.0, 110.0, &p->soft_guard_gpu_c);
    } else if (strcmp(key, "soft_guard_exit_cpu_c") == 0) {
        return fan_cfg_parse_double(val, 0.0, 110.0, &p->soft_guard_exit_cpu_c);
    } else if (strcmp(key, "soft_guard_exit_gpu_c") == 0) {
        return fan_cfg_parse_double(val, 0.0, 110.0, &p->soft_guard_exit_gpu_c);
    } else if (strcmp(key, "soft_guard_max_duty") == 0) {
        return fan_cfg_parse_double(val, 0.0, 100.0, &p->soft_guard_max_duty);
    } else if (strcmp(key, "soft_guard_slew_up") == 0) {
        return fan_cfg_parse_double(val, 0.05, 100.0, &p->soft_guard_slew_up);
    } else if (strcmp(key, "cpu_manage") == 0) {
        return fan_cfg_parse_int(val, 0, 1, &p->cpu_manage);
    } else if (strcmp(key, "cpu_boost") == 0) {
        return fan_cfg_parse_int(val, 0, 1, &p->cpu_boost);
    } else if (strcmp(key, "cpu_governor") == 0) {
        if (strcmp(val, "powersave") != 0 && strcmp(val, "schedutil") != 0 &&
            strcmp(val, "ondemand") != 0 && strcmp(val, "conservative") != 0 &&
            strcmp(val, "performance") != 0) {
            return -1;
        }
        snprintf(p->cpu_governor, sizeof(p->cpu_governor), "%s", val);
        return 0;
    } else if (strcmp(key, "cpu_max_khz") == 0) {
        if (strcmp(val, "0") == 0) {
            p->cpu_max_khz = 0;
            return 0;
        }
        return fan_cfg_parse_int(val, 1000000, 6000000, &p->cpu_max_khz);
    } else if (strcmp(key, "boost_shed_cpu_c") == 0) {
        return fan_cfg_parse_double(val, 0.0, 110.0, &p->boost_shed_cpu_c);
    } else if (strcmp(key, "boost_resume_cpu_c") == 0) {
        return fan_cfg_parse_double(val, 0.0, 110.0, &p->boost_resume_cpu_c);
    }
    return -1;
}

static inline int fan_config_validate(const struct fan_config *cfg, char *errbuf, size_t errlen) {
    if (cfg->sample_seconds < 1 || cfg->sample_seconds > 30) {
        snprintf(errbuf, errlen, "sample_seconds out of [1,30]");
        return -1;
    }
    if (cfg->ec_refresh_seconds < 5 || cfg->ec_refresh_seconds > 600) {
        snprintf(errbuf, errlen, "ec_refresh_seconds out of [5,600]");
        return -1;
    }
    if (cfg->ec_verify_on_write != 0 && cfg->ec_verify_on_write != 1) {
        snprintf(errbuf, errlen, "ec_verify_on_write must be 0 or 1");
        return -1;
    }
    if (cfg->ec_drift_tolerance_pct < 1 || cfg->ec_drift_tolerance_pct > 15) {
        snprintf(errbuf, errlen, "ec_drift_tolerance_pct out of [1,15]");
        return -1;
    }
    if (cfg->ec_crosscheck_temp_c < 0.0 || cfg->ec_crosscheck_temp_c > 105.0) {
        snprintf(errbuf, errlen, "ec_crosscheck_temp_c out of [0,105]");
        return -1;
    }
    if (cfg->ec_emergency_verify_seconds < 2 || cfg->ec_emergency_verify_seconds > 60) {
        snprintf(errbuf, errlen, "ec_emergency_verify_seconds out of [2,60]");
        return -1;
    }
    if (cfg->ec_retry_attempts < 1 || cfg->ec_retry_attempts > 5) {
        snprintf(errbuf, errlen, "ec_retry_attempts out of [1,5]");
        return -1;
    }
    if (cfg->ec_retry_base_ms < 5 || cfg->ec_retry_base_ms > 100) {
        snprintf(errbuf, errlen, "ec_retry_base_ms out of [5,100]");
        return -1;
    }
    if (cfg->ec_fail_exit_streak < 1 || cfg->ec_fail_exit_streak > 20) {
        snprintf(errbuf, errlen, "ec_fail_exit_streak out of [1,20]");
        return -1;
    }
    if (cfg->ec_legacy_full_poll != 0 && cfg->ec_legacy_full_poll != 1) {
        snprintf(errbuf, errlen, "ec_legacy_full_poll must be 0 or 1");
        return -1;
    }
    if (cfg->gpu_power_probe_seconds < 0 || cfg->gpu_power_probe_seconds > 3600) {
        snprintf(errbuf, errlen, "gpu_power_probe_seconds out of [0,3600]");
        return -1;
    }
    if (cfg->gpu_power_warn_watts < 0.0 || cfg->gpu_power_warn_watts > 500.0) {
        snprintf(errbuf, errlen, "gpu_power_warn_watts out of [0,500]");
        return -1;
    }
    if (cfg->gpu_power_warn_temp_c < 0.0 || cfg->gpu_power_warn_temp_c > 105.0) {
        snprintf(errbuf, errlen, "gpu_power_warn_temp_c out of [0,105]");
        return -1;
    }
    if (cfg->crit_exit_cpu_c >= cfg->crit_cpu_c || cfg->crit_exit_gpu_c >= cfg->crit_gpu_c) {
        snprintf(errbuf, errlen, "crit_exit must be strictly below crit threshold");
        return -1;
    }
    if (cfg->schedule.sleep_start_min == cfg->schedule.sleep_end_min) {
        snprintf(errbuf, errlen, "sleep_start and sleep_end cannot be equal");
        return -1;
    }
    const struct fan_profile *profiles[2] = {&cfg->sleep_profile, &cfg->day_profile};
    for (int i = 0; i < 2; ++i) {
        const struct fan_profile *p = profiles[i];
        if (p->min_cpu_duty > p->max_cpu_duty || p->min_gpu_duty > p->max_gpu_duty) {
            snprintf(errbuf, errlen, "profile %s: min_duty > max_duty", p->name);
            return -1;
        }
        if (p->cpu_curve_len < 2 || p->gpu_curve_len < 2) {
            snprintf(errbuf, errlen, "profile %s: curve requires >= 2 points", p->name);
            return -1;
        }
        if (p->soft_guard_cpu_c > 0.0 && p->soft_guard_exit_cpu_c >= p->soft_guard_cpu_c) {
            snprintf(errbuf, errlen, "profile %s: soft_guard_exit_cpu_c >= soft_guard_cpu_c", p->name);
            return -1;
        }
        if (p->soft_guard_gpu_c > 0.0 && p->soft_guard_exit_gpu_c >= p->soft_guard_gpu_c) {
            snprintf(errbuf, errlen, "profile %s: soft_guard_exit_gpu_c >= soft_guard_gpu_c", p->name);
            return -1;
        }
        if (p->boost_shed_cpu_c > 0.0 && p->boost_resume_cpu_c >= p->boost_shed_cpu_c) {
            snprintf(errbuf, errlen, "profile %s: boost_resume_cpu_c >= boost_shed_cpu_c", p->name);
            return -1;
        }
    }
    return 0;
}

static inline int fan_config_load_stream(FILE *fp, struct fan_config *cfg,
                                         char *errbuf, size_t errlen) {
    fan_config_init_defaults(cfg);
    char line[1024];
    int lineno = 0;
    enum { SEC_NONE = 0, SEC_GENERAL, SEC_SCHEDULE, SEC_SLEEP, SEC_DAY } sec = SEC_NONE;

    while (fgets(line, sizeof(line), fp) != NULL) {
        lineno++;
        size_t raw_len = strlen(line);
        if (raw_len == sizeof(line) - 1 && line[raw_len - 1] != '\n' && !feof(fp)) {
            snprintf(errbuf, errlen, "line %d: line exceeds maximum length (%zu)", lineno, sizeof(line) - 1);
            return -1;
        }
        char *hash = strchr(line, '#');
        if (hash) *hash = '\0';
        char *semi = strchr(line, ';');
        if (semi) *semi = '\0';

        char *s = fan_cfg_trim(line);
        if (!*s) continue;

        if (s[0] == '[') {
            size_t len = strlen(s);
            if (len < 3 || s[len - 1] != ']') {
                snprintf(errbuf, errlen, "line %d: malformed section header", lineno);
                return -1;
            }
            s[len - 1] = '\0';
            char *name = fan_cfg_trim(s + 1);
            if (strcmp(name, "general") == 0) sec = SEC_GENERAL;
            else if (strcmp(name, "schedule") == 0) sec = SEC_SCHEDULE;
            else if (strcmp(name, "sleep") == 0) sec = SEC_SLEEP;
            else if (strcmp(name, "day") == 0) sec = SEC_DAY;
            else {
                snprintf(errbuf, errlen, "line %d: unknown section [%s]", lineno, name);
                return -1;
            }
            continue;
        }

        if (sec == SEC_NONE) {
            snprintf(errbuf, errlen, "line %d: key-value outside section", lineno);
            return -1;
        }
        char *eq = strchr(s, '=');
        if (!eq) {
            snprintf(errbuf, errlen, "line %d: expected key = value", lineno);
            return -1;
        }
        *eq = '\0';
        char *key = fan_cfg_trim(s);
        char *val = fan_cfg_trim(eq + 1);

        int rc = -1;
        if (sec == SEC_GENERAL) {
            if (strcmp(key, "sample_seconds") == 0)
                rc = fan_cfg_parse_int(val, 1, 30, &cfg->sample_seconds);
            else if (strcmp(key, "ec_refresh_seconds") == 0)
                rc = fan_cfg_parse_int(val, 5, 600, &cfg->ec_refresh_seconds);
            else if (strcmp(key, "ec_verify_on_write") == 0)
                rc = fan_cfg_parse_int(val, 0, 1, &cfg->ec_verify_on_write);
            else if (strcmp(key, "ec_drift_tolerance_pct") == 0)
                rc = fan_cfg_parse_int(val, 1, 15, &cfg->ec_drift_tolerance_pct);
            else if (strcmp(key, "ec_crosscheck_temp_c") == 0)
                rc = fan_cfg_parse_double(val, 0.0, 105.0, &cfg->ec_crosscheck_temp_c);
            else if (strcmp(key, "ec_emergency_verify_seconds") == 0)
                rc = fan_cfg_parse_int(val, 2, 60, &cfg->ec_emergency_verify_seconds);
            else if (strcmp(key, "ec_retry_attempts") == 0)
                rc = fan_cfg_parse_int(val, 1, 5, &cfg->ec_retry_attempts);
            else if (strcmp(key, "ec_retry_base_ms") == 0)
                rc = fan_cfg_parse_int(val, 5, 100, &cfg->ec_retry_base_ms);
            else if (strcmp(key, "ec_fail_exit_streak") == 0)
                rc = fan_cfg_parse_int(val, 1, 20, &cfg->ec_fail_exit_streak);
            else if (strcmp(key, "ec_legacy_full_poll") == 0)
                rc = fan_cfg_parse_int(val, 0, 1, &cfg->ec_legacy_full_poll);
            else if (strcmp(key, "gpu_power_probe_seconds") == 0)
                rc = fan_cfg_parse_int(val, 0, 3600, &cfg->gpu_power_probe_seconds);
            else if (strcmp(key, "gpu_power_warn_watts") == 0)
                rc = fan_cfg_parse_double(val, 0.0, 500.0, &cfg->gpu_power_warn_watts);
            else if (strcmp(key, "gpu_power_warn_temp_c") == 0)
                rc = fan_cfg_parse_double(val, 0.0, 105.0, &cfg->gpu_power_warn_temp_c);
            else if (strcmp(key, "crit_cpu_c") == 0)
                rc = fan_cfg_parse_double(val, 70.0, 105.0, &cfg->crit_cpu_c);
            else if (strcmp(key, "crit_gpu_c") == 0)
                rc = fan_cfg_parse_double(val, 65.0, 100.0, &cfg->crit_gpu_c);
            else if (strcmp(key, "crit_exit_cpu_c") == 0)
                rc = fan_cfg_parse_double(val, 50.0, 95.0, &cfg->crit_exit_cpu_c);
            else if (strcmp(key, "crit_exit_gpu_c") == 0)
                rc = fan_cfg_parse_double(val, 45.0, 90.0, &cfg->crit_exit_gpu_c);
            else if (strcmp(key, "crit_confirm_samples") == 0)
                rc = fan_cfg_parse_int(val, 1, 20, &cfg->crit_confirm_samples);
            else if (strcmp(key, "crit_recover_samples") == 0)
                rc = fan_cfg_parse_int(val, 1, 60, &cfg->crit_recover_samples);
        } else if (sec == SEC_SCHEDULE) {
            if (strcmp(key, "sleep_start") == 0)
                rc = fan_cfg_parse_hhmm(val, &cfg->schedule.sleep_start_min);
            else if (strcmp(key, "sleep_end") == 0)
                rc = fan_cfg_parse_hhmm(val, &cfg->schedule.sleep_end_min);
        } else if (sec == SEC_SLEEP) {
            rc = fan_cfg_apply_profile_kv(&cfg->sleep_profile, key, val);
        } else if (sec == SEC_DAY) {
            rc = fan_cfg_apply_profile_kv(&cfg->day_profile, key, val);
        }

        if (rc != 0) {
            snprintf(errbuf, errlen, "line %d: invalid key or value for '%s'", lineno, key);
            return -1;
        }
    }

    return fan_config_validate(cfg, errbuf, errlen);
}

static inline int fan_config_load_file(const char *path, struct fan_config *cfg,
                                       char *errbuf, size_t errlen) {
    FILE *fp = fopen(path, "r");
    if (!fp) {
        snprintf(errbuf, errlen, "cannot open %s: %s", path, strerror(errno));
        return -1;
    }
    int rc = fan_config_load_stream(fp, cfg, errbuf, errlen);
    fclose(fp);
    return rc;
}

#endif
