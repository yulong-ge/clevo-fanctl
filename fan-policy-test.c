#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "fan-config.h"
#include "fan-ec-policy.h"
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

    const char *good_cpu =
        "[day]\n"
        "cpu_manage = 1\n"
        "cpu_boost = 1\n"
        "cpu_governor = schedutil\n"
        "cpu_max_khz = 3600000\n"
        "boost_shed_cpu_c = 86.0\n"
        "boost_resume_cpu_c = 78.0\n";
    fp = fmemopen((void *)good_cpu, strlen(good_cpu), "r");
    assert(fan_config_load_stream(fp, &cfg, err, sizeof(err)) == 0);
    fclose(fp);
    assert(cfg.day_profile.cpu_boost == 1);
    assert(strcmp(cfg.day_profile.cpu_governor, "schedutil") == 0);
    assert(cfg.day_profile.cpu_max_khz == 3600000);

    const char *bad_gov = "[day]\ncpu_governor = bogus\n";
    fp = fmemopen((void *)bad_gov, strlen(bad_gov), "r");
    assert(fan_config_load_stream(fp, &cfg, err, sizeof(err)) != 0);
    fclose(fp);

    const char *bad_shed = "[day]\nboost_shed_cpu_c = 80.0\nboost_resume_cpu_c = 82.0\n";
    fp = fmemopen((void *)bad_shed, strlen(bad_shed), "r");
    assert(fan_config_load_stream(fp, &cfg, err, sizeof(err)) != 0);
    fclose(fp);
}

static void test_cpu_policy_and_boost_shedding(void) {
    struct fan_config cfg;
    fan_config_init_defaults(&cfg);
    struct fan_controller ctrl = {0};

    /* Default DAY: P0_dyn (boost=0, schedutil, 3.60GHz) */
    struct fan_decision d_day = fan_controller_step(&ctrl, &cfg, 65.0, 1, 55.0, 1, FAN_MODE_DAY);
    assert(d_day.cpu_manage == 1);
    assert(d_day.cpu_boost == 0);
    assert(strcmp(d_day.cpu_governor, "schedutil") == 0);
    assert(d_day.cpu_max_khz == 3600000);

    /* Default SLEEP: P2_lock (boost=0, powersave, 2.20GHz) */
    struct fan_decision d_sleep = fan_controller_step(&ctrl, &cfg, 70.0, 1, 58.0, 1, FAN_MODE_SLEEP);
    assert(d_sleep.cpu_manage == 1);
    assert(d_sleep.cpu_boost == 0);
    assert(strcmp(d_sleep.cpu_governor, "powersave") == 0);
    assert(d_sleep.cpu_max_khz == 2200000);

    /* Closed-loop thermal boost-shedding when boost is enabled in DAY */
    cfg.day_profile.cpu_boost = 1;
    struct fan_controller ctrl2 = {0};
    struct fan_decision b1 = fan_controller_step(&ctrl2, &cfg, 70.0, 1, 55.0, 1, FAN_MODE_DAY);
    assert(b1.cpu_boost == 1 && b1.boost_shed_active == 0);
    for (int i = 0; i < 6; ++i) {
        b1 = fan_controller_step(&ctrl2, &cfg, 88.0, 1, 55.0, 1, FAN_MODE_DAY);
    }
    assert(b1.boost_shed_active == 1 && b1.cpu_boost == 0);
    /* Remains shed inside hysteresis band (80C > 78C resume) */
    for (int i = 0; i < 6; ++i) {
        b1 = fan_controller_step(&ctrl2, &cfg, 80.0, 1, 55.0, 1, FAN_MODE_DAY);
    }
    assert(b1.boost_shed_active == 1 && b1.cpu_boost == 0);
    /* Resumes boost once cooled below boost_resume_cpu_c (78C) */
    for (int i = 0; i < 10; ++i) {
        b1 = fan_controller_step(&ctrl2, &cfg, 74.0, 1, 55.0, 1, FAN_MODE_DAY);
    }
    assert(b1.boost_shed_active == 0 && b1.cpu_boost == 1);
}

static void test_ec_backoff_helpers(void) {
    assert(ec_retry_delay_ms(0, 15, 200) == 15);
    assert(ec_retry_delay_ms(1, 15, 200) == 30);
    assert(ec_retry_delay_ms(2, 15, 200) == 60);
    assert(ec_retry_delay_ms(3, 15, 200) == 120);
    assert(ec_retry_delay_ms(4, 15, 200) == 200);
    assert(ec_retry_delay_ms(30, 15, 200) == 200); /* overflow safe */
    assert(ec_retry_delay_ms(-1, 10, 50) == 10);

    struct retry_backoff b;
    retry_backoff_init(&b, 2, 10);
    assert(retry_backoff_can_attempt(&b, 100) == 1);
    assert(retry_backoff_record_failure(&b, 100) == 2);
    assert(retry_backoff_can_attempt(&b, 101) == 0);
    assert(retry_backoff_can_attempt(&b, 102) == 1);
    assert(retry_backoff_record_failure(&b, 102) == 4);
    assert(retry_backoff_record_failure(&b, 106) == 8);
    assert(retry_backoff_record_failure(&b, 114) == 10); /* capped */
    assert(b.fail_count == 4);
    retry_backoff_record_success(&b);
    assert(b.fail_count == 0);
    assert(retry_backoff_can_attempt(&b, 0) == 1);
}

static void test_ec_on_demand_read_plan(void) {
    struct ec_sync_policy pol = {
        .refresh_seconds = 30,
        .drift_tolerance_pct = 3,
        .verify_on_write = 1,
        .crosscheck_temp_c = 82.0,
        .emergency_verify_seconds = 6,
        .legacy_full_poll = 0,
    };
    struct ec_sync_state st;
    ec_sync_state_init(&st, FAN_AUTO);

    /* Initial tick triggers periodic verify (0x07 + 0xCE + 0xCF = 3 regs, no RPM, no 0xCD) */
    struct ec_poll_plan p0 = ec_sync_plan_reads(&st, &pol, 100, 1, 60.0, 1, 0);
    assert(p0.read_cpu_temp == 1 && p0.read_gpu_temp == 0 && p0.read_duties == 1 && p0.read_rpm == 0);
    assert(ec_poll_plan_count(&p0) == 3);
    assert(p0.reason == EC_VERIFY_PERIODIC);

    ec_sync_record_duties_verified_ok(&st, 100);

    /* Steady-state tick with healthy k10temp + NVML -> ZERO EC reads */
    struct ec_poll_plan p1 = ec_sync_plan_reads(&st, &pol, 102, 1, 62.0, 1, 0);
    assert(ec_poll_plan_count(&p1) == 0);
    assert(p1.reason == EC_VERIFY_NONE);

    /* Missing k10temp -> reads only 0x07 fallback */
    struct ec_poll_plan p2 = ec_sync_plan_reads(&st, &pol, 104, 0, 0.0, 1, 0);
    assert(p2.read_cpu_temp == 1 && p2.read_gpu_temp == 0 && p2.read_duties == 0 && p2.read_rpm == 0);
    assert(p2.reason == EC_VERIFY_FALLBACK);

    /* Missing NVML -> reads only 0xCD fallback */
    struct ec_poll_plan p3 = ec_sync_plan_reads(&st, &pol, 104, 1, 62.0, 0, 0);
    assert(p3.read_cpu_temp == 0 && p3.read_gpu_temp == 1 && p3.read_duties == 0 && p3.read_rpm == 0);

    /* Hot-zone crosscheck -> reads 0x07 only */
    struct ec_poll_plan p4 = ec_sync_plan_reads(&st, &pol, 106, 1, 84.0, 1, 0);
    assert(p4.read_cpu_temp == 1 && p4.read_duties == 0 && p4.read_rpm == 0);
    assert(p4.reason == EC_VERIFY_CROSSCHECK);

    /* Write schedules post-write readback of duties only (0xCE/0xCF = 2 regs) */
    ec_sync_record_write_ok(&st, &pol, 108, 42, 50, FAN_AUTO, 0);
    assert(st.pending_readback == 1);
    struct ec_poll_plan p5 = ec_sync_plan_reads(&st, &pol, 110, 1, 62.0, 1, 0);
    assert(p5.read_cpu_temp == 0 && p5.read_duties == 1 && p5.read_rpm == 0);
    assert(p5.reason == EC_VERIFY_READBACK);
    ec_sync_record_duties_verified_ok(&st, 110);
    assert(st.pending_readback == 0);

    /* Periodic verify fires after refresh_seconds (110 + 30 = 140) */
    struct ec_poll_plan p6 = ec_sync_plan_reads(&st, &pol, 139, 1, 62.0, 1, 0);
    assert(ec_poll_plan_count(&p6) == 0);
    struct ec_poll_plan p7 = ec_sync_plan_reads(&st, &pol, 140, 1, 62.0, 1, 0);
    assert(p7.read_cpu_temp == 1 && p7.read_duties == 1 && p7.read_rpm == 0);
    assert(p7.reason == EC_VERIFY_PERIODIC);

    /* Emergency verifies faster (emergency_verify_seconds = 6) */
    struct ec_poll_plan p8 = ec_sync_plan_reads(&st, &pol, 116, 1, 96.0, 1, 1);
    assert(p8.read_cpu_temp == 1 && p8.read_duties == 1 && p8.read_rpm == 0);
    assert(p8.reason == EC_VERIFY_EMERGENCY);

    /* Legacy full-poll fallback reads all 8 registers */
    pol.legacy_full_poll = 1;
    struct ec_poll_plan p9 = ec_sync_plan_reads(&st, &pol, 111, 1, 62.0, 1, 0);
    assert(ec_poll_plan_count(&p9) == 8);
    assert(p9.reason == EC_VERIFY_LEGACY_FULL);
}

static void test_ec_on_demand_write_and_emergency_resync(void) {
    struct ec_sync_policy pol = {
        .refresh_seconds = 30,
        .drift_tolerance_pct = 3,
        .verify_on_write = 1,
        .crosscheck_temp_c = 82.0,
        .emergency_verify_seconds = 6,
        .legacy_full_poll = 0,
    };
    struct ec_sync_state st;
    ec_sync_state_init(&st, FAN_AUTO);

    /* First non-auto target writes immediately */
    struct ec_write_plan w0 = ec_sync_plan_write(&st, &pol, 100, 42, 50, FAN_AUTO, 0, 0, 0, 0);
    assert(w0.need_write == 1 && w0.is_resync == 0 && w0.restore_auto == 0);
    ec_sync_record_write_ok(&st, &pol, 100, 42, 50, FAN_AUTO, 0);

    /* Readback within tolerance (< 3%) -> NO blind write */
    struct ec_write_plan w1 = ec_sync_plan_write(&st, &pol, 130, 42, 50, FAN_AUTO, 0, 1, 44, 49);
    assert(w1.need_write == 0 && w1.resync_deferred == 0);

    /* Drift >= 3% -> first resync writes immediately */
    struct ec_write_plan w2 = ec_sync_plan_write(&st, &pol, 132, 42, 50, FAN_AUTO, 0, 1, 38, 50);
    assert(w2.need_write == 1 && w2.is_resync == 1 && w2.cpu_drift == 4);
    ec_sync_record_write_ok(&st, &pol, 132, 42, 50, FAN_AUTO, 1);
    assert(st.resync_streak == 1);

    /* Second consecutive mismatch engages backoff so a stubborn EC is not spammed */
    struct ec_write_plan w3 = ec_sync_plan_write(&st, &pol, 134, 42, 50, FAN_AUTO, 0, 1, 35, 50);
    assert(w3.need_write == 1 && w3.is_resync == 1);
    ec_sync_record_write_ok(&st, &pol, 134, 42, 50, FAN_AUTO, 1);
    assert(st.resync_streak == 2);
    struct ec_write_plan w4 = ec_sync_plan_write(&st, &pol, 136, 42, 50, FAN_AUTO, 0, 1, 35, 50);
    assert(w4.need_write == 0 && w4.resync_deferred == 1);

    /* Emergency MUST override resync backoff and immediately re-assert 100%/100%! */
    struct ec_write_plan w5 = ec_sync_plan_write(&st, &pol, 136, 100, 100, FAN_AUTO, 1, 1, 45, 45);
    assert(w5.need_write == 1 && w5.is_resync == 0); /* duty changed from 42/50 to 100/100 */
    ec_sync_record_write_ok(&st, &pol, 136, 100, 100, FAN_AUTO, 0);
    ec_sync_record_write_ok(&st, &pol, 138, 100, 100, FAN_AUTO, 1);
    ec_sync_record_write_ok(&st, &pol, 140, 100, 100, FAN_AUTO, 1);
    assert(st.resync_streak == 2 && st.next_resync_allowed_sec > 140);
    struct ec_write_plan w6 = ec_sync_plan_write(&st, &pol, 142, 100, 100, FAN_AUTO, 1, 1, 45, 100);
    assert(w6.need_write == 1 && w6.is_resync == 1 && w6.resync_deferred == 0);

    /* FAN_AUTO transition restores auto once */
    struct ec_write_plan w7 = ec_sync_plan_write(&st, &pol, 150, FAN_AUTO, FAN_AUTO, FAN_AUTO, 1, 0, 0, 0);
    assert(w7.need_write == 1 && w7.restore_auto == 1);
    ec_sync_record_write_ok(&st, &pol, 150, FAN_AUTO, FAN_AUTO, FAN_AUTO, 0);
    struct ec_write_plan w8 = ec_sync_plan_write(&st, &pol, 152, FAN_AUTO, FAN_AUTO, FAN_AUTO, 1, 0, 0, 0);
    assert(w8.need_write == 0);
}

static void test_gpu_power_anomaly_detector(void) {
    /* Healthy 80W, idle */
    struct gpu_power_eval e0 = gpu_power_evaluate(GPU_PWR_UNAVAILABLE, 1, 80.0, 1, 0x1ULL, 1, 48.0, 50.0, 75.0);
    assert(e0.status == GPU_PWR_OK && e0.changed == 1 && e0.low_limit == 0 && e0.cold_throttle == 0);

    /* Same state -> edge-triggered changed == 0 */
    struct gpu_power_eval e1 = gpu_power_evaluate(e0.status, 1, 80.0, 1, 0x1ULL, 1, 50.0, 50.0, 75.0);
    assert(e1.status == GPU_PWR_OK && e1.changed == 0);

    /* Reproduced LON-56 / item 128 signature: 10W + SW Power Cap + SW Thermal Slowdown at 46C */
    struct gpu_power_eval e2 = gpu_power_evaluate(e1.status, 1, 10.0, 1,
                                                  GPU_THROTTLE_SW_POWER_CAP | GPU_THROTTLE_SW_THERMAL,
                                                  1, 46.0, 50.0, 75.0);
    assert(e2.status == GPU_PWR_LOW_AND_THROTTLE && e2.changed == 1);
    assert(e2.low_limit == 1 && e2.cold_throttle == 1);

    /* High-temp thermal throttle at 88C with 80W limit must NOT trigger cold-throttle alert */
    struct gpu_power_eval e3 = gpu_power_evaluate(GPU_PWR_OK, 1, 80.0, 1,
                                                  GPU_THROTTLE_SW_THERMAL,
                                                  1, 88.0, 50.0, 75.0);
    assert(e3.status == GPU_PWR_OK && e3.changed == 0);

    /* Low limit alone without throttle flags */
    struct gpu_power_eval e4 = gpu_power_evaluate(GPU_PWR_OK, 1, 25.0, 0, 0, 1, 50.0, 50.0, 75.0);
    assert(e4.status == GPU_PWR_LIMIT_LOW && e4.changed == 1);

    /* Unavailable symbols degrade cleanly */
    struct gpu_power_eval e5 = gpu_power_evaluate(GPU_PWR_OK, 0, -1.0, 0, 0, 1, 50.0, 50.0, 75.0);
    assert(e5.status == GPU_PWR_UNAVAILABLE && e5.changed == 1);
}

static void test_extended_config_parser(void) {
    const char *good =
        "[general]\n"
        "ec_verify_on_write = 0\n"
        "ec_drift_tolerance_pct = 5\n"
        "ec_crosscheck_temp_c = 80.0\n"
        "ec_emergency_verify_seconds = 4\n"
        "ec_retry_attempts = 4\n"
        "ec_retry_base_ms = 20\n"
        "ec_fail_exit_streak = 7\n"
        "ec_legacy_full_poll = 1\n"
        "gpu_power_probe_seconds = 120\n"
        "gpu_power_warn_watts = 45.0\n"
        "gpu_power_warn_temp_c = 70.0\n";
    struct fan_config cfg;
    char err[256] = {0};
    FILE *fp = fmemopen((void *)good, strlen(good), "r");
    assert(fp != NULL);
    assert(fan_config_load_stream(fp, &cfg, err, sizeof(err)) == 0);
    fclose(fp);
    assert(cfg.ec_verify_on_write == 0);
    assert(cfg.ec_drift_tolerance_pct == 5);
    assert(fabs(cfg.ec_crosscheck_temp_c - 80.0) < 1e-6);
    assert(cfg.ec_emergency_verify_seconds == 4);
    assert(cfg.ec_retry_attempts == 4);
    assert(cfg.ec_retry_base_ms == 20);
    assert(cfg.ec_fail_exit_streak == 7);
    assert(cfg.ec_legacy_full_poll == 1);
    assert(cfg.gpu_power_probe_seconds == 120);
    assert(fabs(cfg.gpu_power_warn_watts - 45.0) < 1e-6);
    assert(fabs(cfg.gpu_power_warn_temp_c - 70.0) < 1e-6);

    const char *bad_tol = "[general]\nec_drift_tolerance_pct = 0\n";
    fp = fmemopen((void *)bad_tol, strlen(bad_tol), "r");
    assert(fan_config_load_stream(fp, &cfg, err, sizeof(err)) != 0);
    fclose(fp);

    const char *bad_legacy = "[general]\nec_legacy_full_poll = 2\n";
    fp = fmemopen((void *)bad_legacy, strlen(bad_legacy), "r");
    assert(fan_config_load_stream(fp, &cfg, err, sizeof(err)) != 0);
    fclose(fp);

    const char *bad_retry = "[general]\nec_retry_attempts = 9\n";
    fp = fmemopen((void *)bad_retry, strlen(bad_retry), "r");
    assert(fan_config_load_stream(fp, &cfg, err, sizeof(err)) != 0);
    fclose(fp);

    /* GPU-only soft guard edge case works safely */
    struct fan_config sg_cfg;
    fan_config_init_defaults(&sg_cfg);
    sg_cfg.sleep_profile.soft_guard_cpu_c = 0.0;
    sg_cfg.sleep_profile.soft_guard_exit_cpu_c = 0.0;
    sg_cfg.sleep_profile.soft_guard_gpu_c = 80.0;
    sg_cfg.sleep_profile.soft_guard_exit_gpu_c = 74.0;
    struct fan_controller sg_ctrl = {0};
    struct fan_decision sgd = {0};
    for (int i = 0; i < 15; ++i) {
        sgd = fan_controller_step(&sg_ctrl, &sg_cfg, 65.0, 1, 82.0, 1, FAN_MODE_SLEEP);
    }
    assert(sgd.soft_guard_active == 1);
    assert(sgd.gpu_duty > (int)sg_cfg.sleep_profile.max_gpu_duty);

    /* Overlong line rejection */
    char long_line[1200];
    memset(long_line, 'a', sizeof(long_line) - 2);
    long_line[sizeof(long_line) - 2] = '\n';
    long_line[sizeof(long_line) - 1] = '\0';
    fp = fmemopen(long_line, strlen(long_line), "r");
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
    test_cpu_policy_and_boost_shedding();
    test_ec_backoff_helpers();
    test_ec_on_demand_read_plan();
    test_ec_on_demand_write_and_emergency_resync();
    test_gpu_power_anomaly_detector();
    test_extended_config_parser();
    puts("All 15 adaptive fan, EC scheduling & CPU power policy test suites passed.");
    return 0;
}
