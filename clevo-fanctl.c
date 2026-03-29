/*
 * clevo-fanctl.c - Minimal CLI fan control for Clevo laptops
 *
 * Based on clevo-indicator by AqD and tuxedo-fan-control by TUXEDO Computers.
 * Uses direct EC I/O port access (0x66/0x62) to control Clevo embedded controller.
 *
 * Usage:
 *   clevo-fanctl status          - Show temps, fan duty, RPM
 *   clevo-fanctl set <percent>   - Set fan duty (0-100, 0=silent/off)
 *   clevo-fanctl auto            - Restore EC automatic fan control
 *   clevo-fanctl daemon [max_duty] [temp_target]
 *                                - Run as quiet daemon with custom curve
 *
 * Must run as root (uses ioperm for port access).
 *
 * Compile: gcc -O2 -o clevo-fanctl clevo-fanctl.c
 */

#include <errno.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/io.h>
#include <sys/wait.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>

/* EC I/O Ports */
#define EC_SC           0x66    /* EC Status/Command port */
#define EC_DATA         0x62    /* EC Data port */

/* EC flags */
#define IBF             1       /* Input Buffer Full */
#define OBF             0       /* Output Buffer Full */

/* EC commands */
#define EC_SC_READ_CMD  0x80    /* Read EC register */
#define EC_CMD_FAN_DUTY 0x99    /* Set fan duty command */
#define EC_CMD_TEMP     0x9E    /* Read temperature command */

/* EC registers (readable via ec_sys or EC_SC_READ_CMD) */
#define EC_REG_CPU_TEMP         0x07
#define EC_REG_GPU_TEMP         0xCD
#define EC_REG_FAN_DUTY         0xCE
#define EC_REG_CPU_FAN_RPMS_HI  0xD0
#define EC_REG_CPU_FAN_RPMS_LO  0xD1
#define EC_REG_GPU_FAN_RPMS_HI  0xD2
#define EC_REG_GPU_FAN_RPMS_LO  0xD3

static volatile sig_atomic_t g_exit = 0;

static void on_signal(int signum) {
    g_exit = 1;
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

static int ec_io_wait(uint32_t port, uint32_t flag, char value) {
    uint8_t data = inb(port);
    int i = 0;
    while ((((data >> flag) & 0x1) != (uint8_t)value) && (i++ < 100)) {
        usleep(1000);
        data = inb(port);
    }
    if (i >= 100) {
        fprintf(stderr, "ec_io_wait timeout port=0x%x flag=%d value=%d data=0x%x\n",
                port, flag, value, data);
        return -1;
    }
    return 0;
}

static uint8_t ec_io_read(uint32_t reg) {
    ec_io_wait(EC_SC, IBF, 0);
    outb(EC_SC_READ_CMD, EC_SC);
    ec_io_wait(EC_SC, IBF, 0);
    outb(reg, EC_DATA);
    ec_io_wait(EC_SC, OBF, 1);
    return inb(EC_DATA);
}

static void ec_flush(void) {
    while ((inb(EC_SC) & 0x1) == 0x1) {
        inb(EC_DATA);
    }
}

/* Send command + port + value via EC command protocol */
static int ec_io_do(uint32_t cmd, uint32_t port, uint8_t value) {
    ec_io_wait(EC_SC, IBF, 0);
    outb(cmd, EC_SC);
    ec_io_wait(EC_SC, IBF, 0);
    outb(port, EC_DATA);
    ec_io_wait(EC_SC, IBF, 0);
    outb(value, EC_DATA);
    return ec_io_wait(EC_SC, IBF, 0);
}

static int ec_query_cpu_temp(void) {
    return ec_io_read(EC_REG_CPU_TEMP);
}

static int ec_query_gpu_temp(void) {
    return ec_io_read(EC_REG_GPU_TEMP);
}

static int ec_query_fan_duty(void) {
    int raw = ec_io_read(EC_REG_FAN_DUTY);
    return (int)((double)raw / 255.0 * 100.0);
}

static int ec_query_fan_rpms(void) {
    int hi = ec_io_read(EC_REG_CPU_FAN_RPMS_HI);
    int lo = ec_io_read(EC_REG_CPU_FAN_RPMS_LO);
    int raw = (hi << 8) + lo;
    return raw > 0 ? (2156220 / raw) : 0;
}

static int ec_query_gpu_fan_rpms(void) {
    int hi = ec_io_read(EC_REG_GPU_FAN_RPMS_HI);
    int lo = ec_io_read(EC_REG_GPU_FAN_RPMS_LO);
    int raw = (hi << 8) + lo;
    return raw > 0 ? (2156220 / raw) : 0;
}

/* Set fan duty: 0-100 percent. Fan index 1=CPU, 2=GPU */
static int ec_set_fan_duty(int fan_index, int duty_percent) {
    if (duty_percent < 0) duty_percent = 0;
    if (duty_percent > 100) duty_percent = 100;
    int raw = (int)((double)duty_percent / 100.0 * 255.0);
    if (raw < 0) raw = 0;
    if (raw > 255) raw = 255;
    return ec_io_do(EC_CMD_FAN_DUTY, (uint8_t)fan_index, (uint8_t)raw);
}

/* Restore automatic fan control */
static int ec_set_auto(int fan_index) {
    ec_io_wait(EC_SC, IBF, 0);
    outb(EC_CMD_FAN_DUTY, EC_SC);
    ec_io_wait(EC_SC, IBF, 0);
    outb(0xFF, EC_DATA);  /* 0xFF = auto mode */
    ec_io_wait(EC_SC, IBF, 0);
    outb((uint8_t)fan_index, EC_DATA);
    return ec_io_wait(EC_SC, IBF, 0);
}

/* Read CPU temp from /sys (more reliable than EC for k10temp) */
static int read_k10temp(void) {
    /* Try Tctl first */
    FILE *f = fopen("/sys/class/hwmon/hwmon4/temp1_input", "r");
    if (!f) {
        /* Fallback: scan hwmon for k10temp */
        char path[256];
        for (int i = 0; i < 10; i++) {
            snprintf(path, sizeof(path), "/sys/class/hwmon/hwmon%d/name", i);
            f = fopen(path, "r");
            if (f) {
                char name[64];
                if (fgets(name, sizeof(name), f)) {
                    fclose(f);
                    if (strncmp(name, "k10temp", 7) == 0) {
                        snprintf(path, sizeof(path), "/sys/class/hwmon/hwmon%d/temp1_input", i);
                        f = fopen(path, "r");
                        if (f) {
                            int val;
                            if (fscanf(f, "%d", &val) == 1) {
                                fclose(f);
                                return val / 1000;
                            }
                            fclose(f);
                        }
                        break;
                    }
                } else {
                    fclose(f);
                }
            }
        }
        return -1;
    }
    int val;
    if (fscanf(f, "%d", &val) == 1) {
        fclose(f);
        return val / 1000;
    }
    fclose(f);
    return -1;
}

static void print_status(void) {
    int cpu_temp_ec = ec_query_cpu_temp();
    int gpu_temp_ec = ec_query_gpu_temp();
    int fan_duty = ec_query_fan_duty();
    int cpu_rpms = ec_query_fan_rpms();
    int gpu_rpms = ec_query_gpu_fan_rpms();
    int k10_temp = read_k10temp();

    printf("=== Clevo EC Fan Status ===\n");
    printf("  CPU Temp (EC):    %d C\n", cpu_temp_ec);
    if (k10_temp > 0)
        printf("  CPU Temp (k10):   %d C\n", k10_temp);
    printf("  GPU Temp (EC):    %d C\n", gpu_temp_ec);
    printf("  Fan Duty:         %d%%\n", fan_duty);
    printf("  CPU Fan RPM:      %d\n", cpu_rpms);
    printf("  GPU Fan RPM:      %d\n", gpu_rpms);
}

static int run_command(const char *file, const char *argv[]) {
    pid_t pid = fork();
    if (pid < 0) return -1;
    if (pid == 0) {
        execve(file, (char *const *)argv, NULL);
        _exit(127);
    }
    int status;
    waitpid(pid, &status, 0);
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

static int check_service_active(const char *service) {
    const char *argv[] = {"systemctl", "is-active", "--quiet", service, NULL};
    return run_command("/bin/systemctl", argv) == 0;
}

static int stop_service(const char *service) {
    const char *argv[] = {"systemctl", "stop", service, NULL};
    return run_command("/bin/systemctl", argv);
}

static void stop_quiet_service_if_running(void) {
    if (check_service_active("clevo-quiet.service")) {
        fprintf(stderr,
                "Note: clevo-quiet.service is running and will override manual fan duty.\n");
        fprintf(stderr, "Stopping clevo-quiet.service to apply persistent manual set...\n");
        if (stop_service("clevo-quiet.service") != 0) {
            fprintf(stderr,
                    "Warning: failed to stop clevo-quiet.service. Manual duty may be overridden.\n");
        }
    }
}

/*
 * Quiet daemon mode with configurable curve.
 * Default: keep fan at minimum unless temp exceeds threshold.
 * Designed for 24/7 home server with noise as primary concern.
 */
static int run_daemon(int max_duty, int temp_target) {
    printf("Clevo fan daemon starting (max_duty=%d%%, temp_target=%d C)\n", max_duty, temp_target);
    printf("Press Ctrl+C to stop (will restore auto fan control)\n\n");

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGHUP, on_signal);

    int current_duty = 0;

    while (!g_exit) {
        int k10_temp = read_k10temp();
        int ec_cpu = ec_query_cpu_temp();
        int temp = k10_temp > 0 ? k10_temp : ec_cpu;

        int target_duty;

        /* Quiet fan curve optimized for silence:
         *   Below temp_target - 10: fan off (0%)
         *   temp_target - 10 to temp_target: 25-40%
         *   temp_target to temp_target + 10: 40-60%
         *   temp_target + 10 to temp_target + 20: 60-80%
         *   Above temp_target + 20: max_duty
         *   Above 90C: SAFETY - full auto mode
         */
        if (temp >= 90) {
            /* SAFETY: restore auto control at dangerous temps */
            fprintf(stderr, "[SAFETY] Temp %d C >= 90 C! Restoring auto fan control!\n", temp);
            ec_set_auto(1);
            ec_set_auto(2);
            current_duty = -1;
            sleep(5);
            continue;
        } else if (temp <= temp_target - 10) {
            target_duty = 0;  /* Silent - fan may stop or spin very slowly */
        } else if (temp <= temp_target) {
            /* Linear ramp from 25% to 40% */
            target_duty = 25 + (temp - (temp_target - 10)) * 15 / 10;
        } else if (temp <= temp_target + 10) {
            /* Linear ramp from 40% to 60% */
            target_duty = 40 + (temp - temp_target) * 20 / 10;
        } else if (temp <= temp_target + 20) {
            /* Linear ramp from 60% to max */
            target_duty = 60 + (temp - (temp_target + 10)) * (max_duty - 60) / 10;
        } else {
            target_duty = max_duty;
        }

        if (target_duty > max_duty) target_duty = max_duty;

        if (target_duty != current_duty) {
            time_t now = time(NULL);
            struct tm *t = localtime(&now);
            char ts[64];
            strftime(ts, sizeof(ts), "%H:%M:%S", t);

            printf("[%s] Temp=%d C -> Fan duty %d%% -> %d%%\n",
                   ts, temp, current_duty, target_duty);

            ec_set_fan_duty(1, target_duty);  /* CPU fan */
            ec_set_fan_duty(2, target_duty);  /* GPU fan */
            current_duty = target_duty;
        }

        sleep(3);  /* Check every 3 seconds */
    }

    /* Restore auto mode on exit */
    printf("\nRestoring automatic fan control...\n");
    ec_set_auto(1);
    ec_set_auto(2);
    printf("Done. Fans returned to EC auto control.\n");

    return 0;
}

static void print_usage(const char *prog) {
    printf("Clevo EC Fan Control Tool\n\n");
    printf("Usage:\n");
    printf("  %s status                    Show fan/temp status\n", prog);
    printf("  %s set <0-100>               Set fan duty %% (both CPU+GPU)\n", prog);
    printf("  %s set-cpu <0-100>           Set CPU fan duty only\n", prog);
    printf("  %s set-gpu <0-100>           Set GPU fan duty only\n", prog);
    printf("  %s auto                      Restore EC automatic control\n", prog);
    printf("  %s quiet [max] [target]      Start quiet daemon (default: 60%%, 75C)\n", prog);
    printf("  %s stop                      Stop quiet daemon, restore auto\n", prog);
    printf("\nMust run as root.\n");
    printf("\nExamples:\n");
    printf("  sudo %s status               # Check current state\n", prog);
    printf("  sudo %s set 40               # Set both fans to 40%%\n", prog);
    printf("  sudo %s quiet                # Start quiet daemon (60%%, 75C)\n", prog);
    printf("  sudo %s quiet 50 70          # Quiet mode: max 50%%, target 70C\n", prog);
    printf("  sudo %s stop                 # Stop daemon, restore auto\n", prog);
}

int main(int argc, char *argv[]) {
    if (argc < 2) {
        print_usage(argv[0]);
        return 1;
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
    }
    else if (strcmp(argv[1], "set") == 0) {
        if (argc < 3) {
            fprintf(stderr, "Usage: %s set <0-100>\n", argv[0]);
            return 1;
        }
        char *endptr;
        long duty = strtol(argv[2], &endptr, 10);
        if (*endptr != '\0' || duty < 0 || duty > 100) {
            fprintf(stderr, "Error: duty must be 0-100\n");
            return 1;
        }
        stop_quiet_service_if_running();
        printf("Setting both fans to %d%%...\n", duty);
        ec_set_fan_duty(1, duty);
        ec_set_fan_duty(2, duty);
        printf("Done. (Takes 1-2 seconds to take effect)\n");
        sleep(2);
        print_status();
    }
    else if (strcmp(argv[1], "set-cpu") == 0) {
        if (argc < 3) {
            fprintf(stderr, "Usage: %s set-cpu <0-100>\n", argv[0]);
            return 1;
        }
        char *endptr;
        long duty = strtol(argv[2], &endptr, 10);
        if (*endptr != '\0' || duty < 0 || duty > 100) {
            fprintf(stderr, "Error: duty must be 0-100\n");
            return 1;
        }
        stop_quiet_service_if_running();
        printf("Setting CPU fan to %d%%...\n", duty);
        ec_set_fan_duty(1, duty);
        printf("Done.\n");
    }
    else if (strcmp(argv[1], "set-gpu") == 0) {
        if (argc < 3) {
            fprintf(stderr, "Usage: %s set-gpu <0-100>\n", argv[0]);
            return 1;
        }
        char *endptr;
        long duty = strtol(argv[2], &endptr, 10);
        if (*endptr != '\0' || duty < 0 || duty > 100) {
            fprintf(stderr, "Error: duty must be 0-100\n");
            return 1;
        }
        stop_quiet_service_if_running();
        printf("Setting GPU fan to %d%%...\n", duty);
        ec_set_fan_duty(2, duty);
        printf("Done.\n");
    }
    else if (strcmp(argv[1], "auto") == 0) {
        printf("Restoring automatic fan control...\n");
        ec_set_auto(1);
        ec_set_auto(2);
        printf("Done. EC auto mode restored.\n");
    }
    else if (strcmp(argv[1], "daemon") == 0) {
        int max_duty = 80;
        int temp_target = 75;
        if (argc >= 3) {
            char *endptr;
            long val = strtol(argv[2], &endptr, 10);
            if (*endptr == '\0' && val >= 30 && val <= 100) max_duty = val;
        }
        if (argc >= 4) {
            char *endptr;
            long val = strtol(argv[3], &endptr, 10);
            if (*endptr == '\0' && val >= 50 && val <= 95) temp_target = val;
        }
        return run_daemon(max_duty, temp_target);
    }
    else if (strcmp(argv[1], "quiet") == 0) {
        int max_duty = 60;
        int temp_target = 75;
        if (argc >= 3) {
            char *endptr;
            long val = strtol(argv[2], &endptr, 10);
            if (*endptr == '\0' && val >= 30 && val <= 100) max_duty = val;
        }
        if (argc >= 4) {
            char *endptr;
            long val = strtol(argv[3], &endptr, 10);
            if (*endptr == '\0' && val >= 50 && val <= 95) temp_target = val;
        }
        const char *argv_start[] = {"systemctl", "start", "clevo-quiet.service", NULL};
        int rc = run_command("/bin/systemctl", argv_start);
        if (rc != 0) {
            fprintf(stderr, "Failed to start clevo-quiet.service, running daemon inline...\n");
            return run_daemon(max_duty, temp_target);
        }
        printf("Quiet mode enabled (clevo-quiet.service started).\n");
    }
    else if (strcmp(argv[1], "stop") == 0 || strcmp(argv[1], "quit") == 0) {
        const char *argv_stop[] = {"systemctl", "stop", "clevo-quiet.service", NULL};
        run_command("/bin/systemctl", argv_stop);
        ec_set_auto(1);
        ec_set_auto(2);
        printf("Quiet daemon stopped, fan control returned to EC auto mode.\n");
    }
    else {
        print_usage(argv[0]);
        return 1;
    }

    return 0;
}
