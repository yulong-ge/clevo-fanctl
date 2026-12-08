/*
 * clevo-fanctl.c - Adaptive dual-schedule EC fan control for Clevo NH5xAx
 *
 * Uses direct EC I/O port access (0x66/0x62) with flock serialization,
 * Linux hwmon (k10temp Tctl/Tccd1, nvme), and dynamic NVML GPU telemetry.
 */

#define _GNU_SOURCE

#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/io.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "fan-config.h"
#include "fan-policy.h"

/* EC I/O Ports */
#define EC_SC   0x66
#define EC_DATA 0x62

/* EC flags */
#define IBF 1
#define OBF 0

/* EC commands */
#define EC_SC_READ_CMD  0x80
#define EC_CMD_FAN_DUTY 0x99

/* EC registers */
#define EC_REG_CPU_TEMP        0x07
#define EC_REG_GPU_TEMP        0xCD
#define EC_REG_CPU_FAN_DUTY    0xCE
#define EC_REG_GPU_FAN_DUTY    0xCF
#define EC_REG_CPU_FAN_RPMS_HI 0xD0
#define EC_REG_CPU_FAN_RPMS_LO 0xD1
#define EC_REG_GPU_FAN_RPMS_HI 0xD2
#define EC_REG_GPU_FAN_RPMS_LO 0xD3

#define DEFAULT_CONFIG_PATH  "/etc/clevo-fanctl.conf"
#define EC_LOCK_PATH         "/run/clevo-fanctl.lock"
#define DAEMON_PID_PATH      "/run/clevo-fanctl.pid"
#define DAEMON_STATE_PATH    "/run/clevo-fanctl.state"
#define DAEMON_OVERRIDE_PATH "/run/clevo-fanctl.override"

static volatile sig_atomic_t g_exit = 0;
static volatile sig_atomic_t g_reload = 0;

static void on_exit_signal(int signum) {
    (void)signum;
    g_exit = 1;
}

static void on_reload_signal(int signum) {
    (void)signum;
    g_reload = 1;
}

/* --- NVML dynamic loader --- */

typedef struct {
    unsigned int gpu;
    unsigned int memory;
} nvml_util_t;

typedef int (*nvml_init_fn)(void);
typedef int (*nvml_shutdown_fn)(void);
typedef int (*nvml_handle_fn)(unsigned int index, void **device);
typedef int (*nvml_temp_fn)(void *device, int sensor_type, unsigned int *temp);
typedef int (*nvml_power_fn)(void *device, unsigned int *milliwatts);
typedef int (*nvml_util_fn)(void *device, nvml_util_t *util);

struct nvml_ctx {
    void *dl;
    void *device;
    int ready;
    nvml_init_fn init_fn;
    nvml_shutdown_fn shutdown_fn;
    nvml_handle_fn handle_fn;
    nvml_temp_fn temp_fn;
    nvml_power_fn power_fn;
    nvml_util_fn util_fn;
};

static void nvml_close(struct nvml_ctx *ctx) {
    if (ctx->ready && ctx->shutdown_fn) {
        ctx->shutdown_fn();
    }
    if (ctx->dl) {
        dlclose(ctx->dl);
    }
    memset(ctx, 0, sizeof(*ctx));
}

static int nvml_ensure_init(struct nvml_ctx *ctx) {
    if (ctx->ready) return 0;
    if (!ctx->dl) {
        ctx->dl = dlopen("libnvidia-ml.so.1", RTLD_LAZY);
        if (!ctx->dl) return -1;
        ctx->init_fn = (nvml_init_fn)dlsym(ctx->dl, "nvmlInit_v2");
        if (!ctx->init_fn) ctx->init_fn = (nvml_init_fn)dlsym(ctx->dl, "nvmlInit");
        ctx->shutdown_fn = (nvml_shutdown_fn)dlsym(ctx->dl, "nvmlShutdown");
        ctx->handle_fn = (nvml_handle_fn)dlsym(ctx->dl, "nvmlDeviceGetHandleByIndex_v2");
        if (!ctx->handle_fn) ctx->handle_fn = (nvml_handle_fn)dlsym(ctx->dl, "nvmlDeviceGetHandleByIndex");
        ctx->temp_fn = (nvml_temp_fn)dlsym(ctx->dl, "nvmlDeviceGetTemperature");
        ctx->power_fn = (nvml_power_fn)dlsym(ctx->dl, "nvmlDeviceGetPowerUsage");
        ctx->util_fn = (nvml_util_fn)dlsym(ctx->dl, "nvmlDeviceGetUtilizationRates");
        if (!ctx->init_fn || !ctx->shutdown_fn || !ctx->handle_fn || !ctx->temp_fn) {
            nvml_close(ctx);
            return -1;
        }
    }
    if (ctx->init_fn() != 0) {
        nvml_close(ctx);
        return -1;
    }
    if (ctx->handle_fn(0, &ctx->device) != 0) {
        ctx->shutdown_fn();
        nvml_close(ctx);
        return -1;
    }
    ctx->ready = 1;
    return 0;
}

static int nvml_read(struct nvml_ctx *ctx, double *temp_c, double *power_w, int *util_pct) {
    if (nvml_ensure_init(ctx) != 0) return -1;
    unsigned int t = 0;
    if (ctx->temp_fn(ctx->device, 0, &t) != 0) {
        nvml_close(ctx);
        return -1;
    }
    if (temp_c) *temp_c = (double)t;
    if (power_w) {
        unsigned int mw = 0;
        if (ctx->power_fn && ctx->power_fn(ctx->device, &mw) == 0) {
            *power_w = (double)mw / 1000.0;
        } else {
            *power_w = -1.0;
        }
    }
    if (util_pct) {
        nvml_util_t u = {0, 0};
        if (ctx->util_fn && ctx->util_fn(ctx->device, &u) == 0) {
            *util_pct = (int)u.gpu;
        } else {
            *util_pct = -1;
        }
    }
    return 0;
}

/* --- EC Locking & Low-level I/O --- */

static int ec_lock(void) {
    int fd = open(EC_LOCK_PATH, O_CREAT | O_RDWR, 0644);
    if (fd < 0) return -1;
    while (flock(fd, LOCK_EX) != 0) {
        if (errno == EINTR) continue;
        close(fd);
        return -1;
    }
    return fd;
}

static void ec_unlock(int fd) {
    if (fd >= 0) {
        flock(fd, LOCK_UN);
        close(fd);
    }
}

static int ec_init(void) {
    if (ioperm(EC_DATA, 1, 1) != 0) {
        fprintf(stderr, "ioperm(0x%x) failed: %s\n", EC_DATA, strerror(errno));
        return -1;
    }
    if (ioperm(EC_SC, 1, 1) != 0) {
        fprintf(stderr, "ioperm(0x%x) failed: %s\n", EC_SC, strerror(errno));
        return -1;
    }
    return 0;
}

static int ec_io_wait(uint32_t port, uint32_t flag, char value, int log_timeout) {
    uint8_t data = 0;
    for (int attempt = 0; attempt <= 100; ++attempt) {
        data = inb(port);
        if (((data >> flag) & 0x1) == (uint8_t)value) return 0;
        if (attempt < 100) usleep(1000);
    }
    if (log_timeout) {
        fprintf(stderr, "ec_io_wait timeout port=0x%x flag=%u value=%d data=0x%x\n",
                port, flag, value, data);
    }
    return -1;
}

static int ec_io_read_unlocked(uint32_t reg, int log_timeout) {
    if (ec_io_wait(EC_SC, IBF, 0, log_timeout) != 0) return -1;
    outb(EC_SC_READ_CMD, EC_SC);
    if (ec_io_wait(EC_SC, IBF, 0, log_timeout) != 0) return -1;
    outb((uint8_t)reg, EC_DATA);
    if (ec_io_wait(EC_SC, OBF, 1, log_timeout) != 0) return -1;
    return inb(EC_DATA);
}

static int ec_io_do_unlocked(uint32_t cmd, uint32_t port, uint8_t value, int log_timeout) {
    if (ec_io_wait(EC_SC, IBF, 0, log_timeout) != 0) return -1;
    outb((uint8_t)cmd, EC_SC);
    if (ec_io_wait(EC_SC, IBF, 0, log_timeout) != 0) return -1;
    outb((uint8_t)port, EC_DATA);
    if (ec_io_wait(EC_SC, IBF, 0, log_timeout) != 0) return -1;
    outb(value, EC_DATA);
    return ec_io_wait(EC_SC, IBF, 0, log_timeout);
}

struct ec_snapshot {
    int cpu_temp;
    int gpu_temp;
    int cpu_duty;
    int gpu_duty;
    int cpu_rpm;
    int gpu_rpm;
};

static int ec_read_snapshot(struct ec_snapshot *snap) {
    for (int retry = 0; retry < 3; ++retry) {
        int log_err = (retry == 2);
        int lfd = ec_lock();
        int r07 = ec_io_read_unlocked(EC_REG_CPU_TEMP, log_err);
        int rcd = (r07 >= 0) ? ec_io_read_unlocked(EC_REG_GPU_TEMP, log_err) : -1;
        int rce = (rcd >= 0) ? ec_io_read_unlocked(EC_REG_CPU_FAN_DUTY, log_err) : -1;
        int rcf = (rce >= 0) ? ec_io_read_unlocked(EC_REG_GPU_FAN_DUTY, log_err) : -1;
        int d0  = (rcf >= 0) ? ec_io_read_unlocked(EC_REG_CPU_FAN_RPMS_HI, log_err) : -1;
        int d1  = (d0 >= 0)  ? ec_io_read_unlocked(EC_REG_CPU_FAN_RPMS_LO, log_err) : -1;
        int d2  = (d1 >= 0)  ? ec_io_read_unlocked(EC_REG_GPU_FAN_RPMS_HI, log_err) : -1;
        int d3  = (d2 >= 0)  ? ec_io_read_unlocked(EC_REG_GPU_FAN_RPMS_LO, log_err) : -1;
        ec_unlock(lfd);

        if (r07 >= 0 && rcd >= 0 && rce >= 0 && rcf >= 0 &&
            d0 >= 0 && d1 >= 0 && d2 >= 0 && d3 >= 0) {
            snap->cpu_temp = r07;
            snap->gpu_temp = rcd;
            snap->cpu_duty = (int)llround((double)rce / 255.0 * 100.0);
            snap->gpu_duty = (int)llround((double)rcf / 255.0 * 100.0);
            int cpu_raw = (d0 << 8) + d1;
            int gpu_raw = (d2 << 8) + d3;
            snap->cpu_rpm = cpu_raw > 0 ? (2156220 / cpu_raw) : 0;
            snap->gpu_rpm = gpu_raw > 0 ? (2156220 / gpu_raw) : 0;
            return 0;
        }
        if (retry < 2) usleep(15000);
    }
    return -1;
}

static int ec_set_fan_duty(int fan_index, int duty_percent) {
    if (duty_percent < 0) duty_percent = 0;
    if (duty_percent > 100) duty_percent = 100;
    int raw = (int)llround((double)duty_percent / 100.0 * 255.0);
    if (raw < 0) raw = 0;
    if (raw > 255) raw = 255;
    for (int retry = 0; retry < 3; ++retry) {
        int lfd = ec_lock();
        int rc = ec_io_do_unlocked(EC_CMD_FAN_DUTY, (uint8_t)fan_index, (uint8_t)raw, retry == 2);
        ec_unlock(lfd);
        if (rc == 0) return 0;
        if (retry < 2) usleep(15000);
    }
    return -1;
}

static int ec_set_both_duties(int cpu_duty, int gpu_duty) {
    if (cpu_duty < 0) cpu_duty = 0;
    if (cpu_duty > 100) cpu_duty = 100;
    if (gpu_duty < 0) gpu_duty = 0;
    if (gpu_duty > 100) gpu_duty = 100;
    int r1 = (int)llround((double)cpu_duty / 100.0 * 255.0);
    int r2 = (int)llround((double)gpu_duty / 100.0 * 255.0);
    for (int retry = 0; retry < 3; ++retry) {
        int log_err = (retry == 2);
        int lfd = ec_lock();
        int rc1 = ec_io_do_unlocked(EC_CMD_FAN_DUTY, 1, (uint8_t)r1, log_err);
        int rc2 = (rc1 == 0) ? ec_io_do_unlocked(EC_CMD_FAN_DUTY, 2, (uint8_t)r2, log_err) : -1;
        ec_unlock(lfd);
        if (rc1 == 0 && rc2 == 0) return 0;
        if (retry < 2) usleep(15000);
    }
    return -1;
}

static int restore_auto(void) {
    for (int retry = 0; retry < 3; ++retry) {
        int log_err = (retry == 2);
        int lfd = ec_lock();
        int cpu_result = ec_io_do_unlocked(EC_CMD_FAN_DUTY, 0xFF, 1, log_err);
        int gpu_result = (cpu_result == 0) ? ec_io_do_unlocked(EC_CMD_FAN_DUTY, 0xFF, 2, log_err) : -1;
        ec_unlock(lfd);
        if (cpu_result == 0 && gpu_result == 0) return 0;
        if (retry < 2) usleep(15000);
    }
    fprintf(stderr, "Failed to restore EC auto control after retries\n");
    return -1;
}

/* --- Linux hwmon readers --- */

static int read_hwmon_temp(const char *chip_name, const char *input_file, double *out_c) {
    glob_t paths;
    int result = glob("/sys/class/hwmon/hwmon*/name", 0, NULL, &paths);
    if (result != 0) {
        globfree(&paths);
        return -1;
    }

    int found = -1;
    size_t name_len = strlen(chip_name);
    for (size_t i = 0; i < paths.gl_pathc; ++i) {
        const char *name_path = paths.gl_pathv[i];
        FILE *fp = fopen(name_path, "r");
        if (!fp) continue;
        char buf[64];
        int match = 0;
        if (fgets(buf, sizeof(buf), fp)) {
            if (strncmp(buf, chip_name, name_len) == 0 &&
                (buf[name_len] == '\n' || buf[name_len] == '\0')) {
                match = 1;
            }
        }
        fclose(fp);
        if (!match) continue;

        char input_path[256];
        int dir_len = (int)(strlen(name_path) - strlen("name"));
        int n = snprintf(input_path, sizeof(input_path), "%.*s%s", dir_len, name_path, input_file);
        if (n < 0 || (size_t)n >= sizeof(input_path)) break;
        FILE *tfp = fopen(input_path, "r");
        if (!tfp) break;
        long mdeg = 0;
        if (fscanf(tfp, "%ld", &mdeg) == 1 && mdeg >= 1000 && mdeg <= 125999) {
            *out_c = (double)mdeg / 1000.0;
            found = 0;
        }
        fclose(tfp);
        break;
    }
    globfree(&paths);
    return found;
}

/* --- CPU sysfs power & frequency helpers --- */

static int read_sysfs_int(const char *path, int *out_val) {
    FILE *fp = fopen(path, "r");
    if (!fp) return -1;
    int v = 0;
    int ok = (fscanf(fp, "%d", &v) == 1);
    fclose(fp);
    if (!ok) return -1;
    *out_val = v;
    return 0;
}

static int read_sysfs_str(const char *path, char *buf, size_t len) {
    FILE *fp = fopen(path, "r");
    if (!fp) return -1;
    if (!fgets(buf, (int)len, fp)) {
        fclose(fp);
        return -1;
    }
    fclose(fp);
    size_t n = strlen(buf);
    while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r' || buf[n - 1] == ' ')) {
        buf[--n] = '\0';
    }
    return 0;
}

static int write_sysfs_str(const char *path, const char *val) {
    FILE *fp = fopen(path, "w");
    if (!fp) {
        fprintf(stderr, "Failed to open %s for write: %s\n", path, strerror(errno));
        return -1;
    }
    int rc = (fprintf(fp, "%s\n", val) > 0) ? 0 : -1;
    if (fclose(fp) != 0 || rc != 0) {
        fprintf(stderr, "Failed to write '%s' to %s: %s\n", val, path, strerror(errno));
        return -1;
    }
    return 0;
}

static int resolve_clamped_khz(int requested_khz) {
    int hw_min = 0, hw_max = 0;
    if (read_sysfs_int("/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_min_freq", &hw_min) != 0 ||
        read_sysfs_int("/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq", &hw_max) != 0) {
        return requested_khz;
    }
    if (requested_khz <= 0) return hw_max;
    if (requested_khz < hw_min) return hw_min;
    if (requested_khz > hw_max) return hw_max;
    return requested_khz;
}

static int apply_cpu_policy(int boost, const char *governor, int max_khz) {
    int rc = 0;
    if (access("/sys/devices/system/cpu/cpufreq/boost", W_OK) == 0) {
        if (write_sysfs_str("/sys/devices/system/cpu/cpufreq/boost", boost ? "1" : "0") != 0) {
            rc = -1;
        }
    }

    int target_khz = resolve_clamped_khz(max_khz);
    char khz_str[32];
    snprintf(khz_str, sizeof(khz_str), "%d", target_khz);

    glob_t g_gov;
    if (glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_governor", 0, NULL, &g_gov) == 0) {
        for (size_t i = 0; i < g_gov.gl_pathc; ++i) {
            if (write_sysfs_str(g_gov.gl_pathv[i], governor) != 0) rc = -1;
        }
        globfree(&g_gov);
    }

    glob_t g_max;
    if (glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_max_freq", 0, NULL, &g_max) == 0) {
        for (size_t i = 0; i < g_max.gl_pathc; ++i) {
            if (write_sysfs_str(g_max.gl_pathv[i], khz_str) != 0) rc = -1;
        }
        globfree(&g_max);
    }
    return rc;
}

static void read_cpu_policy_snapshot(int *boost, char *gov, size_t gov_len,
                                     int *cur_khz, int *max_khz) {
    if (boost) {
        *boost = -1;
        read_sysfs_int("/sys/devices/system/cpu/cpufreq/boost", boost);
    }
    if (gov && gov_len > 0) {
        gov[0] = '\0';
        read_sysfs_str("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor", gov, gov_len);
    }
    if (cur_khz) {
        *cur_khz = 0;
        read_sysfs_int("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq", cur_khz);
    }
    if (max_khz) {
        *max_khz = 0;
        read_sysfs_int("/sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq", max_khz);
    }
}

/* --- Service / PID / Override / State helpers --- */

static int run_external(const char *file, const char *argv[]) {
    pid_t pid = fork();
    if (pid < 0) return -1;
    if (pid == 0) {
        execve(file, (char *const *)argv, NULL);
        _exit(127);
    }
    int status = 0;
    waitpid(pid, &status, 0);
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

static int check_service_active(const char *service) {
    const char *argv[] = {"systemctl", "is-active", "--quiet", service, NULL};
    return run_external("/bin/systemctl", argv) == 0;
}

static void stop_quiet_service_if_running(void) {
    if (check_service_active("clevo-quiet.service")) {
        fprintf(stderr,
                "Note: clevo-quiet.service is running and will override manual fan duty.\n"
                "Stopping clevo-quiet.service to apply persistent manual set...\n");
        const char *argv[] = {"systemctl", "stop", "clevo-quiet.service", NULL};
        if (run_external("/bin/systemctl", argv) != 0) {
            fprintf(stderr,
                    "Warning: failed to stop clevo-quiet.service. Manual duty may be overridden.\n");
        }
    }
}

struct mode_override {
    int active;
    enum fan_mode mode;
    time_t expire_epoch; /* 0 = permanent until cleared */
};

static struct mode_override read_override_file(time_t now) {
    struct mode_override ov = {0, FAN_MODE_DAY, 0};
    FILE *fp = fopen(DAEMON_OVERRIDE_PATH, "r");
    if (!fp) return ov;
    char mode_str[32] = {0};
    long long exp = 0;
    int n = fscanf(fp, "%31s %lld", mode_str, &exp);
    fclose(fp);
    if (n < 1) return ov;
    if (exp > 0 && now >= (time_t)exp) {
        unlink(DAEMON_OVERRIDE_PATH);
        return ov;
    }
    if (strcmp(mode_str, "sleep") == 0) {
        ov.active = 1;
        ov.mode = FAN_MODE_SLEEP;
        ov.expire_epoch = (time_t)exp;
    } else if (strcmp(mode_str, "day") == 0) {
        ov.active = 1;
        ov.mode = FAN_MODE_DAY;
        ov.expire_epoch = (time_t)exp;
    }
    return ov;
}

static int read_daemon_pid(pid_t *out_pid) {
    FILE *fp = fopen(DAEMON_PID_PATH, "r");
    if (!fp) return -1;
    long p = 0;
    int ok = (fscanf(fp, "%ld", &p) == 1 && p > 1);
    fclose(fp);
    if (!ok) return -1;
    if (kill((pid_t)p, 0) != 0 && errno == ESRCH) return -1;
    *out_pid = (pid_t)p;
    return 0;
}

static void write_pid_file(void) {
    char tmp[128];
    snprintf(tmp, sizeof(tmp), "%s.tmp.%ld", DAEMON_PID_PATH, (long)getpid());
    FILE *fp = fopen(tmp, "w");
    if (!fp) return;
    fprintf(fp, "%ld\n", (long)getpid());
    fclose(fp);
    rename(tmp, DAEMON_PID_PATH);
}

static void write_state_file(const char *config_path,
                             const struct fan_config *cfg,
                             const struct mode_override *ov,
                             const struct fan_decision *dec,
                             time_t now) {
    char tmp[128];
    snprintf(tmp, sizeof(tmp), "%s.tmp.%ld", DAEMON_STATE_PATH, (long)getpid());
    FILE *fp = fopen(tmp, "w");
    if (!fp) return;
    fprintf(fp,
            "pid=%ld\n"
            "updated=%lld\n"
            "config=%s\n"
            "mode=%s\n"
            "override=%s\n"
            "override_until=%lld\n"
            "sleep_window=%02d:%02d-%02d:%02d\n"
            "t_cpu_slow=%.2f\n"
            "t_cpu_fast=%.2f\n"
            "t_gpu_slow=%.2f\n"
            "t_gpu_fast=%.2f\n"
            "cpu_duty=%d\n"
            "gpu_duty=%d\n"
            "soft_guard=%d\n"
            "emergency=%d\n"
            "gpu_degraded=%d\n"
            "cpu_manage=%d\n"
            "cpu_boost=%d\n"
            "cpu_governor=%s\n"
            "cpu_max_khz=%d\n"
            "boost_shed=%d\n",
            (long)getpid(),
            (long long)now,
            config_path ? config_path : "builtin",
            dec->mode == FAN_MODE_SLEEP ? "SLEEP" : "DAY",
            ov->active ? (ov->mode == FAN_MODE_SLEEP ? "sleep" : "day") : "none",
            (long long)ov->expire_epoch,
            cfg->schedule.sleep_start_min / 60, cfg->schedule.sleep_start_min % 60,
            cfg->schedule.sleep_end_min / 60, cfg->schedule.sleep_end_min % 60,
            dec->t_cpu_slow, dec->t_cpu_fast, dec->t_gpu_slow, dec->t_gpu_fast,
            dec->cpu_duty, dec->gpu_duty,
            dec->soft_guard_active, dec->emergency_active, dec->gpu_degraded,
            dec->cpu_manage, dec->cpu_boost,
            dec->cpu_manage ? dec->cpu_governor : "unmanaged",
            dec->cpu_max_khz, dec->boost_shed_active);
    fclose(fp);
    rename(tmp, DAEMON_STATE_PATH);
}

static void format_hhmmss(time_t t, char *buf, size_t len) {
    struct tm tm_now;
    localtime_r(&t, &tm_now);
    strftime(buf, len, "%H:%M:%S", &tm_now);
}

/* --- Status command --- */

static void print_status(void) {
    struct ec_snapshot ec;
    if (ec_read_snapshot(&ec) != 0) {
        fprintf(stderr, "Failed to read EC snapshot\n");
        return;
    }

    double k10_tctl = 0.0, k10_tccd = 0.0, nvme_t = 0.0;
    int has_tctl = (read_hwmon_temp("k10temp", "temp1_input", &k10_tctl) == 0);
    int has_tccd = (read_hwmon_temp("k10temp", "temp3_input", &k10_tccd) == 0);
    int has_nvme = (read_hwmon_temp("nvme", "temp1_input", &nvme_t) == 0);

    struct nvml_ctx nvml = {0};
    double gpu_nvml_t = 0.0, gpu_pwr = -1.0;
    int gpu_util = -1;
    int has_nvml = (nvml_read(&nvml, &gpu_nvml_t, &gpu_pwr, &gpu_util) == 0);
    nvml_close(&nvml);

    time_t now = time(NULL);
    char ts[32];
    format_hhmmss(now, ts, sizeof(ts));

    printf("=== Clevo EC Fan Status (%s CST) ===\n", ts);
    printf("  CPU Temp (EC):    %d C\n", ec.cpu_temp);
    if (has_tctl)
        printf("  CPU Temp (k10):   %.1f C\n", k10_tctl);
    if (has_tccd)
        printf("  CPU Temp (Tccd1): %.1f C\n", k10_tccd);
    if (has_nvml)
        printf("  GPU Temp (NVML):  %.0f C (%.2f W, util=%d%%)\n", gpu_nvml_t, gpu_pwr, gpu_util);
    printf("  GPU Temp (EC):    %d C\n", ec.gpu_temp);
    if (has_nvme)
        printf("  NVMe Temp:        %.1f C\n", nvme_t);
    printf("  Fan Duty:         %d%% (CPU %d%%, GPU %d%%)\n",
           ec.cpu_duty, ec.cpu_duty, ec.gpu_duty);
    printf("  CPU Fan RPM:      %d\n", ec.cpu_rpm);
    printf("  GPU Fan RPM:      %d\n", ec.gpu_rpm);

    int cpu_boost = -1, cpu_cur_khz = 0, cpu_max_khz = 0;
    char cpu_gov[32] = {0};
    read_cpu_policy_snapshot(&cpu_boost, cpu_gov, sizeof(cpu_gov), &cpu_cur_khz, &cpu_max_khz);
    if (cpu_gov[0]) {
        printf("  CPU Freq/Power:   cur=%.2f GHz, max=%.2f GHz, gov=%s, boost=%d\n",
               cpu_cur_khz / 1e6, cpu_max_khz / 1e6, cpu_gov, cpu_boost);
    }

    pid_t dpid = 0;
    if (read_daemon_pid(&dpid) == 0) {
        FILE *sfp = fopen(DAEMON_STATE_PATH, "r");
        if (sfp) {
            char line[256];
            printf("  Daemon State (PID %ld):\n", (long)dpid);
            while (fgets(line, sizeof(line), sfp)) {
                printf("    %s", line);
            }
            fclose(sfp);
        } else {
            printf("  Daemon State:     running (PID %ld)\n", (long)dpid);
        }
    } else {
        printf("  Daemon State:     stopped\n");
    }
}

/* --- Daemon loop --- */

static int load_daemon_config(const char *config_path, int require_file, struct fan_config *cfg) {
    char err[256] = {0};
    if (config_path) {
        if (access(config_path, F_OK) == 0) {
            if (fan_config_load_file(config_path, cfg, err, sizeof(err)) != 0) {
                fprintf(stderr, "Config error (%s): %s\n", config_path, err);
                return -1;
            }
            return 0;
        }
        if (require_file) {
            fprintf(stderr, "Config file not found: %s\n", config_path);
            return -1;
        }
    }
    fan_config_init_defaults(cfg);
    return 0;
}

static int run_daemon(const char *config_path, int require_file,
                      int legacy_max_duty, int legacy_temp_target) {
    struct fan_config cfg;
    if (load_daemon_config(config_path, require_file, &cfg) != 0) {
        return 1;
    }

    if (legacy_max_duty > 0 && legacy_temp_target > 0) {
        cfg.day_profile.max_cpu_duty = (double)legacy_max_duty;
        cfg.day_profile.max_gpu_duty = (double)legacy_max_duty;
        cfg.sleep_profile.max_cpu_duty = (double)legacy_max_duty;
        cfg.sleep_profile.max_gpu_duty = (double)legacy_max_duty;
        double shift = (double)legacy_temp_target - 75.0;
        for (int i = 0; i < cfg.sleep_profile.cpu_curve_len; ++i)
            cfg.sleep_profile.cpu_curve[i].temp_c += shift;
    }

    struct sigaction act_exit;
    memset(&act_exit, 0, sizeof(act_exit));
    act_exit.sa_handler = on_exit_signal;
    sigemptyset(&act_exit.sa_mask);

    struct sigaction act_reload;
    memset(&act_reload, 0, sizeof(act_reload));
    act_reload.sa_handler = on_reload_signal;
    sigemptyset(&act_reload.sa_mask);

    if (sigaction(SIGINT, &act_exit, NULL) != 0 ||
        sigaction(SIGTERM, &act_exit, NULL) != 0 ||
        sigaction(SIGHUP, &act_reload, NULL) != 0) {
        perror("sigaction");
        return 1;
    }

    write_pid_file();

    struct nvml_ctx nvml = {0};
    struct fan_controller ctrl;
    memset(&ctrl, 0, sizeof(ctrl));

    if (restore_auto() != 0) {
        unlink(DAEMON_PID_PATH);
        return 1;
    }

    printf("Clevo adaptive fan daemon starting (config=%s, sample=%ds, sleep=%02d:%02d-%02d:%02d)\n",
           (config_path && access(config_path, F_OK) == 0) ? config_path : "builtin",
           cfg.sample_seconds,
           cfg.schedule.sleep_start_min / 60, cfg.schedule.sleep_start_min % 60,
           cfg.schedule.sleep_end_min / 60, cfg.schedule.sleep_end_min % 60);

    int applied_cpu = FAN_AUTO;
    int applied_gpu = FAN_AUTO;
    int applied_cpu_manage = -1;
    int applied_cpu_boost = -1;
    int applied_cpu_max_khz = -1;
    char applied_cpu_gov[24] = {0};
    enum fan_mode prev_mode = FAN_MODE_DAY;
    int prev_soft_guard = 0;
    int prev_emergency = 0;
    int prev_boost_shed = 0;
    int first_loop = 1;

    int ec_fail_streak = 0;
    struct timespec next_tick;
    clock_gettime(CLOCK_MONOTONIC, &next_tick);
    time_t last_ec_refresh = 0;
    time_t last_state_write = 0;

    while (!g_exit) {
        if (g_reload) {
            g_reload = 0;
            struct fan_config new_cfg;
            if (load_daemon_config(config_path, require_file, &new_cfg) == 0) {
                cfg = new_cfg;
                printf("Reloaded config (sleep=%02d:%02d-%02d:%02d, sample=%ds)\n",
                       cfg.schedule.sleep_start_min / 60, cfg.schedule.sleep_start_min % 60,
                       cfg.schedule.sleep_end_min / 60, cfg.schedule.sleep_end_min % 60,
                       cfg.sample_seconds);
            } else {
                fprintf(stderr, "Config reload failed; keeping previous active configuration\n");
            }
        }

        time_t now_wall = time(NULL);
        struct tm tm_now;
        localtime_r(&now_wall, &tm_now);
        int minute_of_day = tm_now.tm_hour * 60 + tm_now.tm_min;

        struct mode_override ov = read_override_file(now_wall);
        enum fan_mode mode = ov.active
            ? ov.mode
            : (fan_schedule_is_sleep(&cfg.schedule, minute_of_day) ? FAN_MODE_SLEEP : FAN_MODE_DAY);

        struct ec_snapshot ec;
        if (ec_read_snapshot(&ec) != 0) {
            ec_fail_streak++;
            fprintf(stderr, "EC read failed (%d/5)\n", ec_fail_streak);
            if (ec_fail_streak >= 5) {
                fprintf(stderr, "EC read failed 5 consecutive ticks; restoring EC auto and exiting\n");
                restore_auto();
                nvml_close(&nvml);
                unlink(DAEMON_PID_PATH);
                unlink(DAEMON_STATE_PATH);
                return 1;
            }
            sleep(1);
            continue;
        }
        ec_fail_streak = 0;

        double k10_tctl = 0.0, k10_tccd = 0.0;
        int has_tctl = (read_hwmon_temp("k10temp", "temp1_input", &k10_tctl) == 0);
        int has_tccd = (read_hwmon_temp("k10temp", "temp3_input", &k10_tccd) == 0);

        double cpu_c = 0.0;
        int cpu_valid = 0;
        if (fan_temperature_valid((double)ec.cpu_temp)) {
            cpu_c = (double)ec.cpu_temp;
            cpu_valid = 1;
        }
        if (has_tctl && (!cpu_valid || k10_tctl > cpu_c)) {
            cpu_c = k10_tctl;
            cpu_valid = 1;
        }
        if (has_tccd && (!cpu_valid || k10_tccd > cpu_c)) {
            cpu_c = k10_tccd;
            cpu_valid = 1;
        }

        double gpu_c = 0.0, gpu_w = -1.0;
        int gpu_util = -1;
        int gpu_valid = 0;
        if (nvml_read(&nvml, &gpu_c, &gpu_w, &gpu_util) == 0 && fan_temperature_valid(gpu_c)) {
            gpu_valid = 1;
        } else if (ec.gpu_temp > 0 && fan_temperature_valid((double)ec.gpu_temp)) {
            gpu_c = (double)ec.gpu_temp;
            gpu_valid = 1;
        }

        struct fan_decision dec = fan_controller_step(&ctrl, &cfg, cpu_c, cpu_valid, gpu_c, gpu_valid, mode);
        if (g_exit) break;

        char ts[32];
        format_hhmmss(now_wall, ts, sizeof(ts));

        if (first_loop || mode != prev_mode) {
            char gpu_label[24];
            if (gpu_valid) {
                snprintf(gpu_label, sizeof(gpu_label), "%.0fC", gpu_c);
            } else {
                snprintf(gpu_label, sizeof(gpu_label), "N/A");
            }
            printf("[%s] Mode=%s%s (CPU=%.1fC, GPU=%s)\n",
                   ts,
                   mode == FAN_MODE_SLEEP ? "SLEEP" : "DAY",
                   ov.active ? " [override]" : "",
                   cpu_c,
                   gpu_label);
            first_loop = 0;
            prev_mode = mode;
        }

        if (dec.soft_guard_active != prev_soft_guard) {
            printf("[%s] SoftGuard=%s (T_cpu_fast=%.1fC, T_gpu_fast=%.1fC)\n",
                   ts, dec.soft_guard_active ? "ENGAGED" : "CLEARED",
                   dec.t_cpu_fast, dec.t_gpu_fast);
            prev_soft_guard = dec.soft_guard_active;
        }

        if (dec.emergency_active != prev_emergency) {
            const char *action = (dec.cpu_duty == FAN_AUTO) ? "SENSOR_INVALID -> EC_AUTO" : "ENGAGED -> FULL_100%";
            fprintf(stderr, "[%s] CriticalEmergency=%s (CPU=%.1fC, GPU=%.1fC)\n",
                    ts, dec.emergency_active ? action : "RECOVERED",
                    cpu_c, gpu_c);
            prev_emergency = dec.emergency_active;
        }

        if (dec.boost_shed_active != prev_boost_shed) {
            printf("[%s] BoostShed=%s (T_cpu_fast=%.1fC)\n",
                   ts, dec.boost_shed_active ? "ENGAGED" : "CLEARED", dec.t_cpu_fast);
            prev_boost_shed = dec.boost_shed_active;
        }

        int cpu_policy_changed = dec.cpu_manage &&
            (applied_cpu_manage != dec.cpu_manage ||
             applied_cpu_boost != dec.cpu_boost ||
             applied_cpu_max_khz != dec.cpu_max_khz ||
             strcmp(applied_cpu_gov, dec.cpu_governor) != 0);

        int cpu_drifted = 0;
        if (dec.cpu_manage && !cpu_policy_changed &&
            last_ec_refresh > 0 && (now_wall - last_ec_refresh) >= cfg.ec_refresh_seconds) {
            int cur_boost = -1, cur_max = 0;
            char cur_gov[24] = {0};
            read_cpu_policy_snapshot(&cur_boost, cur_gov, sizeof(cur_gov), NULL, &cur_max);
            int target_khz = resolve_clamped_khz(dec.cpu_max_khz);
            if ((cur_boost >= 0 && cur_boost != dec.cpu_boost) ||
                (cur_gov[0] && strcmp(cur_gov, dec.cpu_governor) != 0) ||
                (cur_max > 0 && abs(cur_max - target_khz) > 50000)) {
                cpu_drifted = 1;
            }
        }

        if (cpu_policy_changed || cpu_drifted) {
            if (apply_cpu_policy(dec.cpu_boost, dec.cpu_governor, dec.cpu_max_khz) == 0) {
                int clamped = resolve_clamped_khz(dec.cpu_max_khz);
                printf("[%s] %sCPU Power -> boost=%d gov=%s max=%.2fGHz\n",
                       ts, cpu_drifted && !cpu_policy_changed ? "[CPU_RESYNC] " : "",
                       dec.cpu_boost, dec.cpu_governor, clamped / 1e6);
                applied_cpu_manage = dec.cpu_manage;
                applied_cpu_boost = dec.cpu_boost;
                applied_cpu_max_khz = dec.cpu_max_khz;
                snprintf(applied_cpu_gov, sizeof(applied_cpu_gov), "%s", dec.cpu_governor);
                write_state_file(config_path, &cfg, &ov, &dec, now_wall);
                last_state_write = now_wall;
            }
        } else if (!dec.cpu_manage && applied_cpu_manage != 0) {
            applied_cpu_manage = 0;
        }

        int duty_changed = (dec.cpu_duty != applied_cpu || dec.gpu_duty != applied_gpu);
        int ec_drifted = (!dec.emergency_active &&
                          last_ec_refresh > 0 &&
                          (now_wall - last_ec_refresh) >= cfg.ec_refresh_seconds &&
                          (abs(ec.cpu_duty - dec.cpu_duty) >= 3 || abs(ec.gpu_duty - dec.gpu_duty) >= 3));

        if (duty_changed || ec_drifted) {
            if (dec.cpu_duty == FAN_AUTO) {
                if (restore_auto() != 0) {
                    nvml_close(&nvml);
                    unlink(DAEMON_PID_PATH);
                    unlink(DAEMON_STATE_PATH);
                    return 1;
                }
            } else {
                if (ec_set_both_duties(dec.cpu_duty, dec.gpu_duty) != 0) {
                    fprintf(stderr, "[%s] Failed to write fan duty CPU=%d%% GPU=%d%%; restoring auto\n",
                            ts, dec.cpu_duty, dec.gpu_duty);
                    restore_auto();
                    nvml_close(&nvml);
                    unlink(DAEMON_PID_PATH);
                    unlink(DAEMON_STATE_PATH);
                    return 1;
                }
                printf("[%s] %s%s CPU=%.1fC(slow=%.1f) GPU=%.0fC(slow=%.1f) -> Duty CPU=%d%% GPU=%d%%\n",
                       ts,
                       ec_drifted && !duty_changed ? "[EC_RESYNC] " : "",
                       mode == FAN_MODE_SLEEP ? "SLEEP" : "DAY",
                       cpu_c, dec.t_cpu_slow,
                       gpu_valid ? gpu_c : 0.0, dec.t_gpu_slow,
                       dec.cpu_duty, dec.gpu_duty);
            }
            applied_cpu = dec.cpu_duty;
            applied_gpu = dec.gpu_duty;
            last_ec_refresh = now_wall;
            write_state_file(config_path, &cfg, &ov, &dec, now_wall);
            last_state_write = now_wall;
        } else {
            if (last_ec_refresh == 0 || (now_wall - last_ec_refresh) >= cfg.ec_refresh_seconds) {
                last_ec_refresh = now_wall;
            }
            if (last_state_write == 0 || (now_wall - last_state_write) >= 10) {
                write_state_file(config_path, &cfg, &ov, &dec, now_wall);
                last_state_write = now_wall;
            }
        }

        next_tick.tv_sec += cfg.sample_seconds;
        struct timespec now_mono;
        clock_gettime(CLOCK_MONOTONIC, &now_mono);
        if (next_tick.tv_sec < now_mono.tv_sec ||
            (next_tick.tv_sec == now_mono.tv_sec && next_tick.tv_nsec < now_mono.tv_nsec)) {
            next_tick = now_mono;
            next_tick.tv_sec += cfg.sample_seconds;
        }
        while (!g_exit && !g_reload) {
            int sr = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_tick, NULL);
            if (sr == 0) break;
            if (sr != EINTR) break;
        }
    }

    printf("Stopping daemon, restoring EC automatic fan control...\n");
    int rc = restore_auto();
    nvml_close(&nvml);
    unlink(DAEMON_PID_PATH);
    unlink(DAEMON_STATE_PATH);
    return rc == 0 ? 0 : 1;
}

static void print_usage(const char *prog) {
    printf("Clevo EC Adaptive Fan Control Tool\n\n");
    printf("Usage:\n");
    printf("  %s status                           Show temps, RPM, duty & daemon state\n", prog);
    printf("  %s set <0-100>                      Set both fans manually (stops daemon)\n", prog);
    printf("  %s set-cpu <0-100>                  Set CPU fan manually (stops daemon)\n", prog);
    printf("  %s set-gpu <0-100>                  Set GPU fan manually (stops daemon)\n", prog);
    printf("  %s auto                             Restore EC automatic fan control\n", prog);
    printf("  %s daemon [--config <path>]         Run adaptive dual-schedule daemon\n", prog);
    printf("  %s mode <auto|sleep|day> [minutes]  Override schedule mode (optional TTL)\n", prog);
    printf("  %s reload                           Send SIGHUP to reload daemon config\n", prog);
    printf("  %s quiet                            Start clevo-quiet.service\n", prog);
    printf("  %s stop                             Stop clevo-quiet.service & restore auto\n", prog);
}

static int parse_bounded_int(const char *input, int minimum, int maximum, int *value) {
    char *end = NULL;
    errno = 0;
    long parsed = strtol(input, &end, 10);
    if (errno || end == input || *end || parsed < minimum || parsed > maximum)
        return -1;
    *value = (int)parsed;
    return 0;
}

int main(int argc, char *argv[]) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    setvbuf(stderr, NULL, _IOLBF, 0);

    if (argc < 2) {
        print_usage(argv[0]);
        return 1;
    }

    /* Mode override and reload do not require direct EC port I/O */
    if (strcmp(argv[1], "mode") == 0) {
        if (geteuid() != 0) {
            fprintf(stderr, "Error: Must run as root (use sudo)\n");
            return 1;
        }
        if (argc < 3 || argc > 4) {
            fprintf(stderr, "Usage: %s mode <auto|sleep|day> [minutes]\n", argv[0]);
            return 1;
        }
        const char *m = argv[2];
        if (strcmp(m, "auto") == 0) {
            unlink(DAEMON_OVERRIDE_PATH);
            printf("Schedule override cleared (auto schedule active).\n");
        } else if (strcmp(m, "sleep") == 0 || strcmp(m, "day") == 0) {
            int mins = 0;
            if (argc == 4 && parse_bounded_int(argv[3], 1, 1440, &mins) != 0) {
                fprintf(stderr, "Error: minutes must be 1..1440\n");
                return 1;
            }
            long long exp = (mins > 0) ? (long long)(time(NULL) + (time_t)mins * 60) : 0LL;
            FILE *fp = fopen(DAEMON_OVERRIDE_PATH, "w");
            if (!fp) {
                perror("fopen override");
                return 1;
            }
            fprintf(fp, "%s %lld\n", m, exp);
            fclose(fp);
            if (mins > 0)
                printf("Schedule override set to '%s' for %d minutes.\n", m, mins);
            else
                printf("Schedule override set to '%s' until cleared.\n", m);
        } else {
            fprintf(stderr, "Usage: %s mode <auto|sleep|day> [minutes]\n", argv[0]);
            return 1;
        }
        pid_t dpid = 0;
        if (read_daemon_pid(&dpid) == 0) {
            kill(dpid, SIGHUP);
        }
        return 0;
    }

    if (strcmp(argv[1], "reload") == 0) {
        if (geteuid() != 0) {
            fprintf(stderr, "Error: Must run as root (use sudo)\n");
            return 1;
        }
        pid_t dpid = 0;
        if (read_daemon_pid(&dpid) != 0) {
            fprintf(stderr, "clevo-fanctl daemon is not running.\n");
            return 1;
        }
        if (kill(dpid, SIGHUP) != 0) {
            perror("kill(SIGHUP)");
            return 1;
        }
        printf("Sent SIGHUP to daemon PID %ld.\n", (long)dpid);
        return 0;
    }

    if (geteuid() != 0) {
        fprintf(stderr, "Error: Must run as root (use sudo)\n");
        return 1;
    }

    if (ec_init() != 0) {
        fprintf(stderr, "Failed to initialize EC I/O ports\n");
        return 1;
    }

    if (strcmp(argv[1], "status") == 0) {
        print_status();
        return 0;
    }

    if (strcmp(argv[1], "set") == 0 || strcmp(argv[1], "set-cpu") == 0 || strcmp(argv[1], "set-gpu") == 0) {
        if (argc < 3) {
            fprintf(stderr, "Usage: %s %s <0-100>\n", argv[0], argv[1]);
            return 1;
        }
        int duty = 0;
        if (parse_bounded_int(argv[2], 0, 100, &duty) != 0) {
            fprintf(stderr, "Error: duty must be 0-100\n");
            return 1;
        }
        stop_quiet_service_if_running();
        if (strcmp(argv[1], "set") == 0) {
            printf("Setting both fans to %d%%...\n", duty);
            if (ec_set_both_duties(duty, duty) != 0) return 1;
            sleep(2);
            print_status();
        } else if (strcmp(argv[1], "set-cpu") == 0) {
            printf("Setting CPU fan to %d%%...\n", duty);
            if (ec_set_fan_duty(1, duty) != 0) return 1;
        } else {
            printf("Setting GPU fan to %d%%...\n", duty);
            if (ec_set_fan_duty(2, duty) != 0) return 1;
        }
        return 0;
    }

    if (strcmp(argv[1], "auto") == 0) {
        printf("Restoring automatic fan control...\n");
        if (restore_auto() != 0) return 1;
        printf("Done. EC auto mode restored.\n");
        return 0;
    }

    if (strcmp(argv[1], "daemon") == 0) {
        const char *cfg_path = DEFAULT_CONFIG_PATH;
        int require_file = 0;
        int legacy_max = -1;
        int legacy_target = -1;
        if (argc == 2) {
            /* use default config if present, else builtin */
        } else if (argc == 4 && strcmp(argv[2], "--config") == 0) {
            cfg_path = argv[3];
            require_file = 1;
        } else if (argc <= 4 && parse_bounded_int(argv[2], 20, 100, &legacy_max) == 0) {
            legacy_target = 75;
            if (argc == 4 && parse_bounded_int(argv[3], 50, 88, &legacy_target) != 0) {
                fprintf(stderr, "Invalid legacy temp_target (50-88)\n");
                return 1;
            }
        } else {
            fprintf(stderr, "Usage: %s daemon [--config <path>]\n", argv[0]);
            return 1;
        }
        return run_daemon(cfg_path, require_file, legacy_max, legacy_target);
    }

    if (strcmp(argv[1], "quiet") == 0) {
        const char *argv_start[] = {"systemctl", "start", "clevo-quiet.service", NULL};
        int rc = run_external("/bin/systemctl", argv_start);
        if (rc != 0) {
            fprintf(stderr, "Failed to start clevo-quiet.service, running daemon inline...\n");
            return run_daemon(DEFAULT_CONFIG_PATH, 0, -1, -1);
        }
        printf("Adaptive fan daemon enabled (clevo-quiet.service started).\n");
        return 0;
    }

    if (strcmp(argv[1], "stop") == 0 || strcmp(argv[1], "quit") == 0) {
        const char *argv_stop[] = {"systemctl", "stop", "clevo-quiet.service", NULL};
        run_external("/bin/systemctl", argv_stop);
        if (restore_auto() != 0) return 1;
        printf("Daemon stopped, fan control returned to EC auto mode.\n");
        return 0;
    }

    print_usage(argv[0]);
    return 1;
}
