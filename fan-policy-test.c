#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "fan-config.h"
#include "fan-policy.h"

static void test_curves(void) {
    struct fan_config cfg;
    fan_config_init_defaults(&cfg);
    const struct fan_profile *profs[2] = {&cfg.sleep_profile, &cfg.day_profile};
    for (int p = 0; p < 2; ++p) {
        double prev_cpu = 0.0, prev_gpu = 0.0;
        for (int t = 30; t <= 105; ++t) {
            double c = fan_eval_curve(profs[p]->cpu_curve, profs[p]->cpu_curve_len, (double)t);
            double g = fan_eval_curve(profs[p]->gpu_curve, profs[p]->gpu_curve_len, (double)t);
            assert(c >= prev_cpu && c <= 100.0);
            assert(g >= prev_gpu && g <= 100.0);
            prev_cpu = c;
            prev_gpu = g;
        }
    }
}

static void test_schedule(void) {
    struct fan_schedule s1 = {.sleep_start_min = 60, .sleep_end_min = 450}; /* 01:00 - 07:30 */
    assert(fan_schedule_is_sleep(&s1, 0 * 60 + 59) == 0);
    assert(fan_schedule_is_sleep(&s1, 1 * 60 + 0) == 1);
    assert(fan_schedule_is_sleep(&s1, 4 * 60 + 0) == 1);
    assert(fan_schedule_is_sleep(&s1, 7 * 60 + 29) == 1);
    assert(fan_schedule_is_sleep(&s1, 7 * 60 + 30) == 0);
    assert(fan_schedule_is_sleep(&s1, 23 * 60 + 59) == 0);

    struct fan_schedule s2 = {.sleep_start_min = 23 * 60 + 30, .sleep_end_min = 7 * 60 + 30}; /* wrap */
    assert(fan_schedule_is_sleep(&s2, 23 * 60 + 29) == 0);
    assert(fan_schedule_is_sleep(&s2, 23 * 60 + 30) == 1);
    assert(fan_schedule_is_sleep(&s2, 0 * 60 + 15) == 1);
    assert(fan_schedule_is_sleep(&s2, 7 * 60 + 29) == 1);
    assert(fan_schedule_is_sleep(&s2, 7 * 60 + 30) == 0);
}

static void test_sleep_micro_spike_rejection(void) {
    struct fan_config cfg;
    fan_config_init_defaults(&cfg);
    struct fan_controller ctrl = {0};

    /* Settle at 78C CPU / 65C GPU */
    struct fan_decision dec = {0};
    for (int i = 0; i < 10; ++i) {
        dec = fan_controller_step(&ctrl, &cfg, 78.0, 1, 65.0, 1, FAN_MODE_SLEEP);
    }
    int base_cpu = dec.cpu_duty;
    int base_gpu = dec.gpu_duty;
    assert(base_cpu >= 20 && base_cpu <= 25);
    assert(base_gpu >= 32 && base_gpu <= 38);

    /* 300 ticks (10 minutes) with 4-second (2-tick) +10C micro-spikes every 30 ticks */
    for (int t = 0; t < 300; ++t) {
        double cpu_in = (t % 30 == 10 || t % 30 == 11) ? 88.0 : 75.0;
        dec = fan_controller_step(&ctrl, &cfg, cpu_in, 1, 65.0, 1, FAN_MODE_SLEEP);
        assert(dec.emergency_active == 0);
        assert(dec.soft_guard_active == 0);
        assert(dec.cpu_duty == base_cpu);
        assert(dec.gpu_duty == base_gpu);
    }
}

static void test_sleep_sustained_burst_and_soft_guard(void) {
    struct fan_config cfg;
    fan_config_init_defaults(&cfg);
    struct fan_controller ctrl = {0};

    for (int i = 0; i < 5; ++i) {
        fan_controller_step(&ctrl, &cfg, 78.0, 1, 65.0, 1, FAN_MODE_SLEEP);
    }
    int prev_cpu = ctrl.applied_cpu_duty;

    /* Sustained 90C load -> triggers soft guard smoothly without FAN_AUTO */
    int saw_soft_guard = 0;
    for (int t = 0; t < 40; ++t) {
        struct fan_decision dec = fan_controller_step(&ctrl, &cfg, 90.5, 1, 67.0, 1, FAN_MODE_SLEEP);
        assert(dec.emergency_active == 0);
        assert(dec.cpu_duty != FAN_AUTO);
        assert(dec.cpu_duty - prev_cpu <= 3); /* Slew-limited */
        if (dec.soft_guard_active) saw_soft_guard = 1;
        prev_cpu = dec.cpu_duty;
    }
    assert(saw_soft_guard == 1);
    assert(prev_cpu > (int)cfg.sleep_profile.max_cpu_duty);

    /* Cool back down to 78C -> soft guard clears & duty declines smoothly */
    for (int t = 0; t < 160; ++t) {
        struct fan_decision dec = fan_controller_step(&ctrl, &cfg, 78.0, 1, 64.0, 1, FAN_MODE_SLEEP);
        assert(prev_cpu - dec.cpu_duty <= 3);
        prev_cpu = dec.cpu_duty;
    }
    assert(ctrl.soft_guard_active == 0);
    assert(prev_cpu <= 25);
}

static void test_day_cooling_and_hysteresis(void) {
    struct fan_config cfg;
    fan_config_init_defaults(&cfg);
    struct fan_controller ctrl = {0};

    struct fan_decision d0 = fan_controller_step(&ctrl, &cfg, 60.0, 1, 55.0, 1, FAN_MODE_DAY);
    assert(d0.cpu_duty >= 40 && d0.cpu_duty <= 55);

    /* Jump to 80C -> rapid cooling response within ~6 ticks */
    struct fan_decision d_hot = {0};
    for (int i = 0; i < 8; ++i) {
        d_hot = fan_controller_step(&ctrl, &cfg, 80.0, 1, 62.0, 1, FAN_MODE_DAY);
    }
    assert(d_hot.cpu_duty >= 85);

    /* Small 2C drop (within 3C hysteresis) must not drop duty */
    for (int i = 0; i < 10; ++i) {
        struct fan_decision d_hold = fan_controller_step(&ctrl, &cfg, 78.0, 1, 62.0, 1, FAN_MODE_DAY);
        assert(d_hold.cpu_duty >= d_hot.cpu_duty - 2);
    }

    /* Cool down to 58C -> smooth cooldown */
    struct fan_decision d_cool = {0};
    for (int i = 0; i < 60; ++i) {
        d_cool = fan_controller_step(&ctrl, &cfg, 58.0, 1, 52.0, 1, FAN_MODE_DAY);
    }
    assert(d_cool.cpu_duty <= 50);
}

static void test_gpu_coupling_and_degraded_sensor(void) {
    struct fan_config cfg;
    fan_config_init_defaults(&cfg);
    struct fan_controller ctrl = {0};

    /* GPU hot (78C), CPU cool (55C) in DAY mode -> GPU fan ramps and cross-cools CPU */
    struct fan_decision d = {0};
    for (int i = 0; i < 20; ++i) {
        d = fan_controller_step(&ctrl, &cfg, 55.0, 1, 78.0, 1, FAN_MODE_DAY);
    }
    assert(d.gpu_duty >= 90);
    assert(d.cpu_duty >= 60);

    /* GPU sensor unavailable (gpu_valid = 0) -> must NOT drop to FAN_AUTO */
    struct fan_controller ctrl2 = {0};
    struct fan_decision d2 = fan_controller_step(&ctrl2, &cfg, 76.0, 1, 0.0, 0, FAN_MODE_SLEEP);
    assert(d2.emergency_active == 0);
    assert(d2.gpu_degraded == 1);
    assert(d2.cpu_duty >= 20 && d2.cpu_duty <= 30);
    assert(d2.gpu_duty >= 32);
}

static void test_tier2_critical_emergency_and_recovery(void) {
    struct fan_config cfg;
    fan_config_init_defaults(&cfg);
    struct fan_controller ctrl = {0};

    fan_controller_step(&ctrl, &cfg, 75.0, 1, 60.0, 1, FAN_MODE_SLEEP);
    /* 1 sample at crit_cpu_c requires confirm=2 */
    struct fan_decision d1 = fan_controller_step(&ctrl, &cfg, cfg.crit_cpu_c, 1, 60.0, 1, FAN_MODE_SLEEP);
    assert(d1.emergency_active == 0);
    /* 2nd sample at crit_cpu_c triggers FULL 100%/100% emergency cooling */
    struct fan_decision d2 = fan_controller_step(&ctrl, &cfg, cfg.crit_cpu_c, 1, 60.0, 1, FAN_MODE_SLEEP);
    assert(d2.emergency_active == 1);
    assert(d2.cpu_duty == 100 && d2.gpu_duty == 100);

    /* Stay at 100% until crit_recover_samples below exit */
    for (int i = 0; i < cfg.crit_recover_samples - 1; ++i) {
        struct fan_decision dr = fan_controller_step(&ctrl, &cfg, cfg.crit_exit_cpu_c - 2.0, 1, 60.0, 1, FAN_MODE_SLEEP);
        assert(dr.emergency_active == 1);
        assert(dr.cpu_duty == 100 && dr.gpu_duty == 100);
    }
    struct fan_decision d_rec = fan_controller_step(&ctrl, &cfg, cfg.crit_exit_cpu_c - 2.0, 1, 60.0, 1, FAN_MODE_SLEEP);
    assert(d_rec.emergency_active == 0);
    assert(d_rec.cpu_duty >= 90); /* Smooth slew-limited cooldown from 100%, never snapping to 20% */

    /* Invalid CPU sensor -> instant FAN_AUTO */
    struct fan_decision d_inv = fan_controller_step(&ctrl, &cfg, 0.0, 0, 60.0, 1, FAN_MODE_DAY);
    assert(d_inv.emergency_active == 1);
    assert(d_inv.cpu_duty == FAN_AUTO);
}

static void test_mode_transition_smoothness(void) {
    struct fan_config cfg;
    fan_config_init_defaults(&cfg);
    struct fan_controller ctrl = {0};

    /* Warm up in DAY mode */
    struct fan_decision d = {0};
    for (int i = 0; i < 15; ++i) {
        d = fan_controller_step(&ctrl, &cfg, 80.0, 1, 66.0, 1, FAN_MODE_DAY);
    }
    int prev_cpu = d.cpu_duty;
    assert(prev_cpu >= 85);

    /* Transition into SLEEP mode at 01:00 -> NO sudden jump */
    for (int i = 0; i < 10; ++i) {
        d = fan_controller_step(&ctrl, &cfg, 78.0, 1, 66.0, 1, FAN_MODE_SLEEP);
        assert(prev_cpu - d.cpu_duty <= 2);
        prev_cpu = d.cpu_duty;
    }
    assert(prev_cpu > 70);
}

static void test_config_parser(void) {
    const char *good =
        "[general]\n"
        "sample_seconds = 2\n"
        "crit_cpu_c = 92.5\n"
        "[schedule]\n"
        "sleep_start = 23:30\n"
        "sleep_end = 07:30\n"
        "[sleep]\n"
        "cpu_curve = 55:20, 82:24, 90:45\n"
        "min_cpu_duty = 20\n"
        "max_cpu_duty = 50\n";

    FILE *fp = fmemopen((void *)good, strlen(good), "r");
    assert(fp != NULL);
    struct fan_config cfg;
    char err[256] = {0};
    assert(fan_config_load_stream(fp, &cfg, err, sizeof(err)) == 0);
    fclose(fp);
    assert(cfg.schedule.sleep_start_min == 23 * 60 + 30);
    assert(cfg.schedule.sleep_end_min == 7 * 60 + 30);
    assert(cfg.sleep_profile.cpu_curve_len == 3);
    assert(fabs(cfg.crit_cpu_c - 92.5) < 1e-6);

    const char *bad_time = "[schedule]\nsleep_start = 25:00\n";
    fp = fmemopen((void *)bad_time, strlen(bad_time), "r");
    assert(fan_config_load_stream(fp, &cfg, err, sizeof(err)) != 0);
    fclose(fp);

    const char *bad_curve = "[sleep]\ncpu_curve = 80:30, 70:40\n";
    fp = fmemopen((void *)bad_curve, strlen(bad_curve), "r");
    assert(fan_config_load_stream(fp, &cfg, err, sizeof(err)) != 0);
    fclose(fp);

    const char *bad_key = "[sleep]\nunknown_knob = 123\n";
    fp = fmemopen((void *)bad_key, strlen(bad_key), "r");
    assert(fan_config_load_stream(fp, &cfg, err, sizeof(err)) != 0);
    fclose(fp);
}

int main(void) {
    test_curves();
    test_schedule();
    test_sleep_micro_spike_rejection();
    test_sleep_sustained_burst_and_soft_guard();
    test_day_cooling_and_hysteresis();
    test_gpu_coupling_and_degraded_sensor();
    test_tier2_critical_emergency_and_recovery();
    test_mode_transition_smoothness();
    test_config_parser();
    puts("All 9 adaptive fan policy & config test suites passed.");
    return 0;
}
