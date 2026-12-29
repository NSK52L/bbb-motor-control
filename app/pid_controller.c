/*
 * pid_controller.c - real-time DC motor speed control on the BeagleBone Black
 * Authors: Nour KHEMIRI, Nerimen SAHLI (ENIT)
 *
 * 4-thread architecture kept, 100 ms control tick:
 *   timer callback : timestamps the tick and wakes thread0
 *   Thread0        : heartbeat GPIO + triggers ADC and speed acquisition
 *   Thread1 (ADC)  : read pot, low-pass filter, convert to PWM reference
 *   Thread11 (spd) : read encoder period from /proc/SpeedM_dev, clamp,
 *                    convert to "equivalent PWM" with inter_lin()
 *   Thread2        : wait for both, run PID, write PWM, log
 *
 * Run modes (-m):
 *   test : ADC -> PWM only (no PID).  With P9_14 wired to P9_11, checks that
 *          the driver measures DT = 10 ms.
 *   sim  : full PID, but the "measured" value comes from a software
 *          first-order motor model fed by the PWM command.  No maquette needed.
 *   pid  : full PID with the real encoder period.  For the maquette.
 *
 * Usage: sudo ./pid_controller [-m test|sim|pid] [-l log.csv] [-D seconds]
 *                              [-p KP] [-i KI] [-d KD] [-a avg_n] [-n] [-B]
 *   -n  dry run: PWM never written (everything else runs, log is produced)
 *   -B  do not touch P9_16 (PWM1B)
 *   Stop with 's' + Enter, Ctrl-C, or -D.
 *
 * Key facts this file relies on:
 *   - inter_lin(x): x is the ENCODER PERIOD IN MICROSECONDS (47854 slow ..
 *     11613 fast), result is the equivalent PWM duty in ns (2.16e6 .. 1e7).
 *   - pid_update(desired, actual, dt): dt must be in MICROSECONDS.
 *     In nanoseconds the integral term blows up.
 *   - pid_update returns a SIGNED CORRECTION, so command = desired + correction.
 */

#define _GNU_SOURCE
#include <pthread.h>
#include <unistd.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <signal.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <limits.h>
#include <dirent.h>
#include <poll.h>
#include <sys/mman.h>
#include <time.h>
#include <sched.h>
#include <gpiod.h>

#include "control_c_lib.h"

/* ---------------------------- paths (overridable) ---------------------------- */
#ifndef IIO_DIR
#define IIO_DIR        "/sys/bus/iio/devices"
#endif
#ifndef ADC_CHANNEL
#define ADC_CHANNEL    3                       /* AIN3 = P9_38 */
#endif
#ifndef SPEED_PATH
#define SPEED_PATH     "/proc/SpeedM_dev"      /* "DT [HT]" in ns, HT optional */
#endif
#ifndef PWM_CLASS_DIR
#define PWM_CLASS_DIR  "/sys/class/pwm"
#endif
#define PWM_CHIP_TAG   "48302200"              /* EHRPWM1: P9_14 (A) / P9_16 (B) */

/* ------------------------------- configuration ------------------------------- */
#define CONTROL_PERIOD_NS  100000000LL         /* 100 ms */
#define PWM_PERIOD_NS      10000000LL          /* 10 ms: y_tab goes up to 1e7 ns */
#define PWM_REFERENCE_MIN  2160000LL           /* first y_tab value */
#define PWM_REFERENCE_MAX  10000000LL          /* last  y_tab value */

#define PERIOD_MIN_US      11613               /* fastest (last x_tab value)  */
#define PERIOD_MAX_US      47854               /* slowest (first x_tab value) */

#define ADC_FULL_SCALE     4095
#define ADC_DEAD_ZONE      100                 /* adc below this -> motor off */
#define ADC_FILTER_N       4                   /* low-pass, in control ticks  */

#define SPEED_AVG_MAX      32
#define SETPOINT_IN_PERIOD 1                   /* 1: course formula (linear in period)
                                                  0: linear in PWM duty        */
#define SIM_TAU_NS         400000000LL         /* sim motor time constant: 400 ms */

#define THREAD_STACK_BYTES (128 * 1024)

/* Default gains.  KP is Q16 fixed point: 6100/65536 = 0.09.  It was lowered
 * from 61000, which made the command oscillate.  Override with -p -i -d. */
#define PID_KP 6100
#define PID_KI 19000
#define PID_KD 2190

/* Heartbeat: P8_07, gpiochip1 line offset 2 */
#define GPIO_CHIP_PATH   "/dev/gpiochip1"
#define GPIO_LINE_OFFSET 2

enum run_mode { MODE_TEST = 0, MODE_SIM = 1, MODE_PID = 2 };

/* ---------------------------------- state ---------------------------------- */
static pthread_mutex_t lock       = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  cv_tick    = PTHREAD_COND_INITIALIZER;
static pthread_cond_t  cv_adc     = PTHREAD_COND_INITIALIZER;
static pthread_cond_t  cv_speed   = PTHREAD_COND_INITIALIZER;
static pthread_cond_t  cv_control = PTHREAD_COND_INITIALIZER;
static pthread_attr_t  attr;

static bool     stopping = false;
static unsigned tick_pending = 0;
static bool     adc_trigger_pending = false;
static bool     speed_trigger_pending = false;
static bool     adc_ready = false;
static bool     speed_ready = false;

static int64_t tick_ns_shared    = 0;
static int64_t adc_raw_shared    = -1;
static int64_t adc_filt_shared   = -1;
static int64_t desired_shared    = -1;
static int64_t dt_raw_shared     = -1;   /* DT from driver, ns            */
static int64_t ht_raw_shared     = -1;   /* HT from driver, ns            */
static int64_t avg_ns_shared     = -1;   /* averaged period, ns           */
static int64_t period_us_shared  = -1;   /* clamped period, us            */
static int64_t actual_shared     = -1;   /* equivalent PWM (ns)           */

static int  fd_adc = -1, fd_pwm_duty = -1, fd_log = -1;
static char pwm_dir_a[PATH_MAX], pwm_dir_b[PATH_MAX];

static enum run_mode run_mode = MODE_TEST;
static bool pwm_dry_run = false;
static bool keep_b_untouched = false;
static int  speed_avg_n = 1;
static int64_t start_ns = 0;

static volatile sig_atomic_t stop_req = 0;
static volatile sig_atomic_t safety_tripped = 0;
static volatile long max_jitter_us = 0, max_pipeline_us = 0, pwm_write_errors = 0;

static pthread_t threads[4];
static int       threads_started = 0;
static bool      rt_attr_ok = true;

static timer_t timerid;
static bool    timer_created = false;
static struct sigevent sev;
static struct itimerspec timer_spec;

static struct gpiod_chip *gpio_chip = NULL;
static struct gpiod_line_request *gpio_request = NULL;
static enum gpiod_line_value gpio_value[1] = { GPIOD_LINE_VALUE_INACTIVE };

/* ---------------------------------- helpers ---------------------------------- */
static int64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec;
}

static int64_t clamp64(int64_t v, int64_t lo, int64_t hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

static int write_sysfs_value(const char *path, const char *value)
{
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0)
        return -1;
    size_t len = strlen(value);
    ssize_t n = write(fd, value, len);
    int saved = errno;
    close(fd);
    errno = saved;
    return (n == (ssize_t)len) ? 0 : -1;
}

static int write_sysfs_in_dir(const char *dir, const char *file, const char *value)
{
    char path[PATH_MAX + 32];
    snprintf(path, sizeof(path), "%s/%s", dir, file);
    return write_sysfs_value(path, value);
}

/* Read an integer from an already-open sysfs file (pread: no lseek needed).
 * Zero is a VALID value (ADC at the bottom of the pot). */
static int read_int_fd(int fd, int64_t *value)
{
    char buf[64];
    ssize_t n = pread(fd, buf, sizeof(buf) - 1, 0);
    if (n <= 0)
        return -1;
    buf[n] = '\0';

    char *end = NULL;
    errno = 0;
    long long r = strtoll(buf, &end, 10);
    if (errno != 0 || end == buf)
        return -1;
    *value = (int64_t)r;
    return 0;
}

/* Encoder driver: one line "DT" in ns (HT optional).  Opened fresh on every read. */
static int read_speed(int64_t *dt_ns, int64_t *ht_ns)
{
    char buf[96];
    int fd = open(SPEED_PATH, O_RDONLY | O_CLOEXEC);
    if (fd < 0)
        return -1;
    ssize_t n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (n <= 0)
        return -1;
    buf[n] = '\0';

    unsigned long long dt = 0, ht = 0;
    int got = sscanf(buf, "%llu %llu", &dt, &ht);
    if (got < 1)
        return -1;
    *dt_ns = (int64_t)dt;
    *ht_ns = (got >= 2) ? (int64_t)ht : -1;
    return 0;
}

/* --------------------------------- PWM setup --------------------------------- */
static int find_pwm_chip(char *out, size_t outsz)
{
    char path[PATH_MAX], real[PATH_MAX];
    struct dirent *de;
    DIR *d = opendir(PWM_CLASS_DIR);
    int found = -1;

    while (d && (de = readdir(d)) != NULL) {
        if (strncmp(de->d_name, "pwmchip", 7) != 0)
            continue;
        snprintf(path, sizeof(path), "%s/%s", PWM_CLASS_DIR, de->d_name);
        if (realpath(path, real) && strstr(real, PWM_CHIP_TAG)) {
            snprintf(out, outsz, "%s", path);
            found = 0;
            break;
        }
    }
    if (d)
        closedir(d);
    return found;
}

static int pwm_channel_init(const char *chip, int ch, char *dir, size_t dirsz)
{
    char val[32], path[PATH_MAX + 32];

    snprintf(dir, dirsz, "%s/pwm%d", chip, ch);
    if (access(dir, F_OK) != 0) {
        snprintf(val, sizeof(val), "%d", ch);
        if (write_sysfs_in_dir(chip, "export", val) < 0 && errno != EBUSY)
            return -1;
    }
    /* udev may take a moment to make the new files writable */
    snprintf(path, sizeof(path), "%s/duty_cycle", dir);
    for (int i = 0; i < 50 && access(path, W_OK) != 0; i++)
        usleep(20000);

    /* order matters: period can only shrink below the old duty if duty is 0 */
    (void)write_sysfs_in_dir(dir, "enable", "0");
    if (write_sysfs_in_dir(dir, "duty_cycle", "0") < 0)
        return -1;
    snprintf(val, sizeof(val), "%lld", (long long)PWM_PERIOD_NS);
    if (write_sysfs_in_dir(dir, "period", val) < 0)
        return -1;
    if (write_sysfs_in_dir(dir, "duty_cycle", "0") < 0)
        return -1;
    return write_sysfs_in_dir(dir, "enable", "1");
}

static int initialize_pwm(void)
{
    char chip[PATH_MAX];
    char path[PATH_MAX + 32];

    if (find_pwm_chip(chip, sizeof(chip)) < 0) {
        snprintf(chip, sizeof(chip), "%s/pwmchip0", PWM_CLASS_DIR);
        fprintf(stderr, "PWM : EHRPWM1 (%s) not found, falling back to %s\n",
                PWM_CHIP_TAG, chip);
    }

    if (pwm_channel_init(chip, 0, pwm_dir_a, sizeof(pwm_dir_a)) < 0) {
        perror("PWM : channel 0 (P9_14)");
        return -1;
    }
    /* P9_16 (PWM1B) held at 0 %: second bridge input stays low (fixed direction) */
    if (!keep_b_untouched &&
        pwm_channel_init(chip, 1, pwm_dir_b, sizeof(pwm_dir_b)) < 0)
        perror("PWM : channel 1 (P9_16), continuing");

    snprintf(path, sizeof(path), "%s/duty_cycle", pwm_dir_a);
    fd_pwm_duty = open(path, O_WRONLY | O_CLOEXEC);
    if (fd_pwm_duty < 0) {
        perror("PWM : open duty_cycle");
        return -1;
    }
    printf("PWM : %s, period=%lld ns\n", pwm_dir_a, (long long)PWM_PERIOD_NS);
    return 0;
}

static void pwm_write_duty(int64_t duty)
{
    if (fd_pwm_duty < 0 || pwm_dry_run)
        return;
    char b[24];
    int n = snprintf(b, sizeof(b), "%lld", (long long)duty);
    if (n <= 0 || pwrite(fd_pwm_duty, b, (size_t)n, 0) != n)
        pwm_write_errors++;          /* no printing from the RT thread */
}

/* ------------------------------- ADC and speed ------------------------------- */
static int initialize_adc(void)
{
    char path[PATH_MAX];
    for (int d = 0; d < 4; d++) {
        snprintf(path, sizeof(path), "%s/iio:device%d/in_voltage%d_raw",
                 IIO_DIR, d, ADC_CHANNEL);
        fd_adc = open(path, O_RDONLY | O_CLOEXEC);
        if (fd_adc >= 0) {
            printf("ADC : %s\n", path);
            return 0;
        }
    }
    fprintf(stderr, "ADC : in_voltage%d_raw not found (BB-ADC overlay loaded?)\n",
            ADC_CHANNEL);
    return -1;
}

/* Pot (filtered ADC) -> PWM reference in ns.  0 means "motor off" (dead zone). */
static int64_t adc_to_pwm_reference(int64_t adc)
{
    adc = clamp64(adc, 0, ADC_FULL_SCALE);
    if (adc < ADC_DEAD_ZONE)
        return 0;
#if SETPOINT_IN_PERIOD
    /* course formula: adc 0 -> slowest period, adc 4095 -> fastest period,
     * then inter_lin() gives the PWM that produces that speed. */
    int64_t tc = ((int64_t)(PERIOD_MIN_US - PERIOD_MAX_US) * adc) / 4096 + PERIOD_MAX_US;
    tc = clamp64(tc, PERIOD_MIN_US, PERIOD_MAX_US);
    return inter_lin((int)tc);
#else
    return PWM_REFERENCE_MIN +
           ((PWM_REFERENCE_MAX - PWM_REFERENCE_MIN) * adc) / ADC_FULL_SCALE;
#endif
}

/* Moving average of the raw encoder period (ns). Length = speed_avg_n.
 * NOTE: one sample per control tick, so N = 32 means a 3.2 s lag.
 * Keep N small unless the averaging is done over encoder edges. */
static int64_t speed_window[SPEED_AVG_MAX];
static int     speed_window_count = 0;
static int     speed_window_index = 0;
static int64_t speed_window_sum = 0;

static int64_t update_speed_average(int64_t period_ns)
{
    if (speed_window_count < speed_avg_n) {
        speed_window[speed_window_count++] = period_ns;
        speed_window_sum += period_ns;
    } else {
        speed_window_sum -= speed_window[speed_window_index];
        speed_window[speed_window_index] = period_ns;
        speed_window_sum += period_ns;
        speed_window_index = (speed_window_index + 1) % speed_avg_n;
    }
    return speed_window_sum / speed_window_count;
}

/* ---------------------------------- logging ---------------------------------- */
static void log_header(void)
{
    static const char header[] =
        "t_ms,adc_raw,adc_filt,pwm_reference,dt_ns,ht_ns,avg_ns,period_us,"
        "measured_pwm,error,pid_correction,pwm_command,jitter_us,pipeline_us\n";
    (void)!write(fd_log, header, sizeof(header) - 1);
}

static void log_record(int64_t tick_ns, int64_t adc_raw, int64_t adc_filt,
                       int64_t reference, int64_t dt, int64_t ht, int64_t avg,
                       int64_t period_us, int64_t measured, int64_t error,
                       int64_t corr, int64_t cmd, long jitter, long pipeline)
{
    char line[400];
    int len = snprintf(line, sizeof(line),
        "%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%ld,%ld\n",
        (long long)((tick_ns - start_ns) / 1000000), (long long)adc_raw,
        (long long)adc_filt, (long long)reference, (long long)dt, (long long)ht,
        (long long)avg, (long long)period_us, (long long)measured,
        (long long)error, (long long)corr, (long long)cmd, jitter, pipeline);
    if (len > 0 && (size_t)len < sizeof(line))
        (void)!write(fd_log, line, (size_t)len);
}

/* ---------------------------------- threads ---------------------------------- */
/* Timer callback: timestamp + wake. No printf here. */
static void timer_callback(union sigval sv)
{
    (void)sv;
    pthread_mutex_lock(&lock);
    if (!stopping) {
        tick_ns_shared = now_ns();
        tick_pending++;
        pthread_cond_signal(&cv_tick);
    }
    pthread_mutex_unlock(&lock);
}

static void *thread0(void *arg)
{
    (void)arg;
    for (;;) {
        pthread_mutex_lock(&lock);
        while (tick_pending == 0 && !stopping)
            pthread_cond_wait(&cv_tick, &lock);
        if (stopping) {
            pthread_mutex_unlock(&lock);
            break;
        }
        tick_pending--;
        adc_trigger_pending = true;
        speed_trigger_pending = true;
        pthread_cond_signal(&cv_adc);
        pthread_cond_signal(&cv_speed);
        pthread_mutex_unlock(&lock);

        gpio_value[0] = (gpio_value[0] == GPIOD_LINE_VALUE_ACTIVE)
                        ? GPIOD_LINE_VALUE_INACTIVE : GPIOD_LINE_VALUE_ACTIVE;
        if (gpio_request)
            (void)gpiod_line_request_set_values(gpio_request, gpio_value);
    }
    return NULL;
}

static void *thread1_adc(void *arg)
{
    (void)arg;
    int64_t adc_f = -1;                       /* filtered value, x16 fixed point */

    for (;;) {
        pthread_mutex_lock(&lock);
        while (!adc_trigger_pending && !stopping)
            pthread_cond_wait(&cv_adc, &lock);
        if (stopping) {
            pthread_mutex_unlock(&lock);
            break;
        }
        adc_trigger_pending = false;
        pthread_mutex_unlock(&lock);

        int64_t raw = -1, filt = -1, desired = -1;
        if (read_int_fd(fd_adc, &raw) == 0 && raw >= 0 && raw <= ADC_FULL_SCALE) {
            if (adc_f < 0)
                adc_f = raw * 16;                       /* first sample: no transient */
            else
                adc_f += (raw * 16 - adc_f) / ADC_FILTER_N;
            filt = adc_f / 16;
            desired = adc_to_pwm_reference(filt);
        } else {
            raw = -1;
        }

        pthread_mutex_lock(&lock);
        adc_raw_shared = raw;
        adc_filt_shared = filt;
        desired_shared = desired;
        adc_ready = true;
        pthread_cond_signal(&cv_control);
        pthread_mutex_unlock(&lock);
    }
    return NULL;
}

static void *thread11_speed(void *arg)
{
    (void)arg;

    for (;;) {
        pthread_mutex_lock(&lock);
        while (!speed_trigger_pending && !stopping)
            pthread_cond_wait(&cv_speed, &lock);
        if (stopping) {
            pthread_mutex_unlock(&lock);
            break;
        }
        speed_trigger_pending = false;
        pthread_mutex_unlock(&lock);

        int64_t dt = -1, ht = -1, avg = -1, per_us = -1, actual = -1;

        if (read_speed(&dt, &ht) == 0) {
            /* DT == 0: no edge seen yet -> motor stopped -> slowest period */
            int64_t eff = dt > 0 ? dt : (int64_t)PERIOD_MAX_US * 1000LL;
            avg = update_speed_average(eff);

            /* x_tab is the period in us.  Clamp first: inter_lin() returns -1
             * outside the table, and a stopped motor must read as "slowest". */
            per_us = clamp64(avg / 1000, PERIOD_MIN_US, PERIOD_MAX_US);
            actual = inter_lin((int)per_us);
        }

        pthread_mutex_lock(&lock);
        dt_raw_shared = dt;
        ht_raw_shared = ht;
        avg_ns_shared = avg;
        period_us_shared = per_us;
        actual_shared = actual;
        speed_ready = true;
        pthread_cond_signal(&cv_control);
        pthread_mutex_unlock(&lock);
    }
    return NULL;
}

static void *thread2_control(void *arg)
{
    (void)arg;
    const int64_t dt_us = CONTROL_PERIOD_NS / 1000;      /* pid_update wants us */
    int64_t last_cmd = PWM_REFERENCE_MIN;
    double  sim_p = (double)PWM_REFERENCE_MIN;
    int64_t prev_tick_ns = 0, safety_since_ns = 0;

    for (;;) {
        pthread_mutex_lock(&lock);
        while ((!adc_ready || !speed_ready) && !stopping)
            pthread_cond_wait(&cv_control, &lock);
        if (stopping) {
            pthread_mutex_unlock(&lock);
            break;
        }
        int64_t tick_ns = tick_ns_shared;
        int64_t adc_raw = adc_raw_shared, adc_filt = adc_filt_shared;
        int64_t desired = desired_shared;
        int64_t dt_raw = dt_raw_shared, ht_raw = ht_raw_shared;
        int64_t avg_ns = avg_ns_shared, per_us = period_us_shared;
        int64_t actual = actual_shared;
        adc_ready = false;
        speed_ready = false;
        pthread_mutex_unlock(&lock);

        /* Software motor for -m sim: first-order lag of the last command. */
        if (run_mode == MODE_SIM) {
            sim_p += ((double)last_cmd - sim_p) *
                     ((double)CONTROL_PERIOD_NS / (double)SIM_TAU_NS);
            actual = clamp64((int64_t)sim_p, PWM_REFERENCE_MIN, PWM_REFERENCE_MAX);
        }

        int64_t error = 0, corr = 0, cmd = 0;
        bool have_cmd = false;

        if (desired >= 0) {
            if (desired == 0) {                          /* dead zone: motor off */
                cmd = 0;
                have_cmd = true;
                if (run_mode != MODE_TEST)
                    (void)pid_update(0, 0, dt_us);       /* zero error, no kick on exit */
            } else if (run_mode == MODE_TEST) {
                cmd = desired;
                have_cmd = true;
            } else if (actual >= 0) {
                error = desired - actual;
                corr = pid_update(desired, actual, dt_us);
                cmd = desired + corr;
                have_cmd = true;
            }
            if (have_cmd) {
                cmd = clamp64(cmd, 0, PWM_PERIOD_NS);
                pwm_write_duty(cmd);
                last_cmd = cmd;
            }
        }

        /* Safety (real motor only): no rotation seen while duty > 90 % for 2 s. */
        int64_t t_now = now_ns();
        if (run_mode == MODE_PID && have_cmd) {
            bool no_rotation = avg_ns > 3LL * PERIOD_MAX_US * 1000LL;
            if (no_rotation && cmd > PWM_PERIOD_NS * 9 / 10) {
                if (!safety_since_ns)
                    safety_since_ns = t_now;
                else if (t_now - safety_since_ns > 2000000000LL) {
                    pwm_write_duty(0);
                    safety_tripped = 1;
                    break;
                }
            } else {
                safety_since_ns = 0;
            }
        }

        long jitter = prev_tick_ns ? (long)((tick_ns - prev_tick_ns - CONTROL_PERIOD_NS) / 1000) : 0;
        long pipeline = (long)((t_now - tick_ns) / 1000);
        prev_tick_ns = tick_ns;
        if (labs(jitter) > max_jitter_us)
            max_jitter_us = labs(jitter);
        if (pipeline > max_pipeline_us)
            max_pipeline_us = pipeline;

        log_record(tick_ns, adc_raw, adc_filt, desired, dt_raw, ht_raw, avg_ns,
                   per_us, actual, error, corr, have_cmd ? cmd : -1, jitter, pipeline);
    }
    return NULL;
}

/* ----------------------------------- setup ----------------------------------- */
static int initialize_gpio(void)
{
    unsigned int offset = GPIO_LINE_OFFSET;
    struct gpiod_line_settings *settings = NULL;
    struct gpiod_line_config *line_cfg = NULL;
    struct gpiod_request_config *req_cfg = NULL;
    int ret = -1;

    gpio_chip = gpiod_chip_open(GPIO_CHIP_PATH);
    if (!gpio_chip)
        return -1;

    settings = gpiod_line_settings_new();
    line_cfg = gpiod_line_config_new();
    req_cfg = gpiod_request_config_new();
    if (!settings || !line_cfg || !req_cfg)
        goto out;
    if (gpiod_line_settings_set_direction(settings, GPIOD_LINE_DIRECTION_OUTPUT) < 0)
        goto out;
    if (gpiod_line_config_add_line_settings(line_cfg, &offset, 1, settings) < 0)
        goto out;

    gpiod_request_config_set_consumer(req_cfg, "pid_control_app");
    gpio_request = gpiod_chip_request_lines(gpio_chip, req_cfg, line_cfg);
    ret = gpio_request ? 0 : -1;
out:
    if (settings) gpiod_line_settings_free(settings);
    if (line_cfg) gpiod_line_config_free(line_cfg);
    if (req_cfg)  gpiod_request_config_free(req_cfg);
    return ret;
}

static int initialize_timer(void)
{
    memset(&sev, 0, sizeof(sev));
    memset(&timer_spec, 0, sizeof(timer_spec));
    sev.sigev_notify = SIGEV_THREAD;
    sev.sigev_notify_function = timer_callback;

    if (timer_create(CLOCK_MONOTONIC, &sev, &timerid) < 0)
        return -1;
    timer_created = true;

    timer_spec.it_value.tv_nsec = CONTROL_PERIOD_NS;
    timer_spec.it_interval.tv_nsec = CONTROL_PERIOD_NS;
    return timer_settime(timerid, 0, &timer_spec, NULL);
}

static int initialize_realtime(void)
{
    struct sched_param param;
    memset(&param, 0, sizeof(param));

    if (mlockall(MCL_CURRENT | MCL_FUTURE) < 0)
        perror("mlockall (continuing)");

    int ret = pthread_attr_init(&attr);
    if (ret) return ret;
    ret = pthread_attr_setstacksize(&attr, THREAD_STACK_BYTES);
    if (ret) return ret;
    ret = pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
    if (ret) return ret;
    param.sched_priority = 80;
    ret = pthread_attr_setschedparam(&attr, &param);
    if (ret) return ret;
    return pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
}

static int start_thread(void *(*fn)(void *))
{
    int err = EPERM;
    if (rt_attr_ok) {
        err = pthread_create(&threads[threads_started], &attr, fn, NULL);
        if (err == EPERM) {
            fprintf(stderr, "WARNING: SCHED_FIFO refused (run with sudo). "
                            "Threads are NOT real-time.\n");
            rt_attr_ok = false;
        }
    }
    if (!rt_attr_ok)
        err = pthread_create(&threads[threads_started], NULL, fn, NULL);
    if (err == 0)
        threads_started++;
    return err;
}

/* Order matters: stop the tick source, wake and join every thread, and only
 * then release the hardware they were using. */
static void shutdown_all(void)
{
    if (timer_created) {
        timer_delete(timerid);
        timer_created = false;
    }

    pthread_mutex_lock(&lock);
    stopping = true;
    pthread_cond_broadcast(&cv_tick);
    pthread_cond_broadcast(&cv_adc);
    pthread_cond_broadcast(&cv_speed);
    pthread_cond_broadcast(&cv_control);
    pthread_mutex_unlock(&lock);

    for (int i = 0; i < threads_started; i++)
        pthread_join(threads[i], NULL);
    threads_started = 0;

    if (fd_pwm_duty >= 0) {
        pwm_write_duty(0);
        close(fd_pwm_duty);
        fd_pwm_duty = -1;
        if (!pwm_dry_run)
            (void)write_sysfs_in_dir(pwm_dir_a, "enable", "0");
    }
    if (fd_adc >= 0) { close(fd_adc); fd_adc = -1; }
    if (fd_log >= 0) { close(fd_log); fd_log = -1; }
    if (gpio_request) { gpiod_line_request_release(gpio_request); gpio_request = NULL; }
    if (gpio_chip)    { gpiod_chip_close(gpio_chip); gpio_chip = NULL; }
}

static void on_signal(int sig)
{
    (void)sig;
    stop_req = 1;
}

static void usage(const char *prog)
{
    fprintf(stderr,
        "usage: sudo %s [-m test|sim|pid] [-l log.csv] [-D seconds]\n"
        "       [-p KP] [-i KI] [-d KD] [-a avg_n(1..%d)] [-n] [-B]\n",
        prog, SPEED_AVG_MAX);
}

int main(int argc, char **argv)
{
    const char *log_path = "pid_log.csv";
    int64_t kp = PID_KP, ki = PID_KI, kd = PID_KD;
    int duration_s = 0, opt;

    while ((opt = getopt(argc, argv, "m:l:p:i:d:a:D:nBh")) != -1) {
        switch (opt) {
        case 'm':
            if (!strcmp(optarg, "test"))      run_mode = MODE_TEST;
            else if (!strcmp(optarg, "sim"))  run_mode = MODE_SIM;
            else if (!strcmp(optarg, "pid"))  run_mode = MODE_PID;
            else { usage(argv[0]); return EXIT_FAILURE; }
            break;
        case 'l': log_path = optarg; break;
        case 'p': kp = atoll(optarg); break;
        case 'i': ki = atoll(optarg); break;
        case 'd': kd = atoll(optarg); break;
        case 'a': speed_avg_n = atoi(optarg); break;
        case 'D': duration_s = atoi(optarg); break;
        case 'n': pwm_dry_run = true; break;
        case 'B': keep_b_untouched = true; break;
        default:  usage(argv[0]); return EXIT_FAILURE;
        }
    }
    if (speed_avg_n < 1 || speed_avg_n > SPEED_AVG_MAX) {
        fprintf(stderr, "-a must be between 1 and %d\n", SPEED_AVG_MAX);
        return EXIT_FAILURE;
    }

    KP = kp;
    KI = ki;
    KD = kd;

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (initialize_realtime() != 0) {
        fprintf(stderr, "Real-time pthread attribute setup failed\n");
        return EXIT_FAILURE;
    }

    if (initialize_gpio() < 0)
        fprintf(stderr, "WARNING: heartbeat GPIO unavailable, continuing\n");

    if (initialize_adc() < 0) {
        shutdown_all();
        return EXIT_FAILURE;
    }

    fd_log = open(log_path, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
    if (fd_log < 0) {
        perror(log_path);
        shutdown_all();
        return EXIT_FAILURE;
    }
    if (lseek(fd_log, 0, SEEK_END) == 0)
        log_header();

    if (!pwm_dry_run && initialize_pwm() < 0) {
        shutdown_all();
        return EXIT_FAILURE;
    }

    if (run_mode == MODE_PID && access(SPEED_PATH, R_OK) != 0)
        fprintf(stderr, "WARNING: %s not readable (insmod speed_measure.ko?)\n", SPEED_PATH);
    if (run_mode != MODE_TEST && KP == 0 && KI == 0 && KD == 0)
        fprintf(stderr, "WARNING: all gains are 0, the PID output will be 0\n");

    printf("MODE: %s%s | KP=%lld KI=%lld KD=%lld | tick %lld ms | speed avg %d | log %s\n",
           run_mode == MODE_TEST ? "test (ADC->PWM, no PID)" :
           run_mode == MODE_SIM  ? "sim (PID on software motor)" :
                                   "pid (real encoder feedback)",
           pwm_dry_run ? " [DRY RUN: no PWM output]" : "",
           (long long)KP, (long long)KI, (long long)KD,
           (long long)(CONTROL_PERIOD_NS / 1000000), speed_avg_n, log_path);

    start_ns = now_ns();

    if (start_thread(thread0) || start_thread(thread1_adc) ||
        start_thread(thread11_speed) || start_thread(thread2_control)) {
        fprintf(stderr, "pthread_create failed\n");
        shutdown_all();
        return EXIT_FAILURE;
    }
    if (initialize_timer() < 0) {
        perror("Timer initialization");
        shutdown_all();
        return EXIT_FAILURE;
    }

    printf("Running. Press 's' then Enter (or Ctrl-C) to stop.\n");

    bool stdin_ok = true;
    while (!stop_req && !safety_tripped) {
        if (duration_s && now_ns() - start_ns >= (int64_t)duration_s * 1000000000LL)
            break;
        if (stdin_ok) {
            struct pollfd p = { .fd = STDIN_FILENO, .events = POLLIN, .revents = 0 };
            if (poll(&p, 1, 200) > 0) {
                int ch = getchar();
                if (ch == 's')
                    break;
                if (ch == EOF)
                    stdin_ok = false;       /* e.g. started with nohup: wait for signal/-D */
            }
        } else {
            usleep(200000);
        }
    }

    shutdown_all();

    if (safety_tripped)
        printf("SAFETY STOP: no rotation measured with duty > 90%% for 2 s.\n");
    printf("Stopped. Max tick jitter %ld us, max pipeline latency %ld us, PWM write errors %ld.\n",
           max_jitter_us, max_pipeline_us, pwm_write_errors);

    pthread_attr_destroy(&attr);
    return EXIT_SUCCESS;
}
