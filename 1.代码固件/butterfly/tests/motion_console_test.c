#include "motion_console.h"
#include "servo_bench.h"
#include "servo_pwm.h"
#include "vofa_telemetry.h"

#include <errno.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "fcntl.h"
#include "sdkconfig.h"
#include "unistd.h"

#define CHECK(condition) do { if (!(condition)) return __LINE__; } while (0)

// 每个场景由运行器启动独立进程，真实模块的静态状态不会跨场景复用。
static unsigned char input[4096];
static size_t input_length;
static size_t input_offset;
static size_t read_chunk_limit = 32U;
static int next_read_error = EAGAIN;
static int next_read_result = -1;
static int open_failure;
static int fcntl_failure;
static int button_level = 1;
static unsigned pwm_updates;
static unsigned pwm_stops;
static unsigned frame_count;
static unsigned read_count;
static unsigned log_count;

const char *esp_err_to_name(esp_err_t error)
{
    return error == ESP_OK ? "ESP_OK" : "TEST_ERROR";
}

void test_log(const char *tag, const char *format, ...)
{
    (void)tag;
    (void)format;
    log_count++;
}

int test_telemetry_printf(const char *format, ...)
{
    if (strncmp(format, "motion:", 7U) == 0) {
        frame_count++;
    }
    return 0;
}

int test_open(const char *path, int flags, ...)
{
    if (strcmp(path, "/dev/secondary") != 0 || (flags & O_NONBLOCK) == 0 || open_failure) {
        errno = EIO;
        return -1;
    }
    return 4;
}

int test_fcntl(int fd, int command, ...)
{
    (void)fd;
    (void)command;
    if (fcntl_failure) {
        errno = EIO;
        return -1;
    }
    return 0;
}

ssize_t test_read(int fd, void *destination, size_t count)
{
    (void)fd;
    read_count++;
    if (input_offset >= input_length) {
        errno = next_read_error;
        const int result = next_read_result;
        next_read_error = EAGAIN;
        next_read_result = -1;
        return result;
    }
    size_t available = input_length - input_offset;
    if (available > count) {
        available = count;
    }
    if (available > read_chunk_limit) {
        available = read_chunk_limit;
    }
    memcpy(destination, input + input_offset, available);
    input_offset += available;
    return (ssize_t)available;
}

esp_err_t gpio_config(const gpio_config_t *config)
{
    (void)config;
    return ESP_OK;
}

int gpio_get_level(int pin)
{
    (void)pin;
    return button_level;
}

esp_err_t servo_pwm_init(servo_pwm_output_t output)
{
    return output == SERVO_PWM_OUTPUT_BOTH ? ESP_OK : ESP_ERR_INVALID_ARG;
}

esp_err_t servo_pwm_set_pulses_us(uint16_t left, uint16_t right)
{
    if (left < SERVO_PWM_MIN_US || left > SERVO_PWM_MAX_US
        || right < SERVO_PWM_MIN_US || right > SERVO_PWM_MAX_US) {
        return ESP_ERR_INVALID_ARG;
    }
    pwm_updates++;
    return ESP_OK;
}

esp_err_t servo_pwm_stop(void)
{
    pwm_stops++;
    return ESP_OK;
}

static void feed_bytes(const void *bytes, size_t count)
{
    // 测试输入仅追加，留给真实模块的内部 32 字节缓冲区处理分片和排队。
    if (input_length + count > sizeof(input)) {
        abort();
    }
    memcpy(input + input_length, bytes, count);
    input_length += count;
}

static void feed(const char *command)
{
    feed_bytes(command, strlen(command));
}

static void drain(void)
{
    // 覆盖最多 4096 字节输入及真实模块中已经读取但尚未执行的尾部。
    for (unsigned i = 0; i < 260U; i++) {
        motion_console_poll();
    }
}

static servo_bench_status_t status(void)
{
    servo_bench_status_t result;
    servo_bench_get_status(&result);
    return result;
}

static bool same_target(servo_motion_config_t left, servo_motion_config_t right)
{
    return left.amplitude_us == right.amplitude_us && left.period_ms == right.period_ms
           && left.turn_us == right.turn_us && left.pitch_us == right.pitch_us;
}

static bool initialize(void)
{
    return servo_bench_init() == ESP_OK && motion_console_init() == ESP_OK;
}

static void start_with_boot(void)
{
    button_level = 1;
    servo_bench_update(100U, true);
    button_level = 0;
    servo_bench_update(150U, true);
    button_level = 1;
    servo_bench_update(190U, true);
}

int test_full_and_scalar_commands(void)
{
    CHECK(initialize());
    feed("motion 12 2500 -3 +4\r\n");
    drain();
    CHECK(same_target(status().target, (servo_motion_config_t){12U, 2500U, -3, 4}));
    feed("amp 10\nperiod 3000\nturn 2\npitch -2\n");
    drain();
    CHECK(same_target(status().target, (servo_motion_config_t){10U, 3000U, 2, -2}));
    CHECK(!status().active && !status().locked);
    CHECK(pwm_updates == 0U && pwm_stops == 0U);
    feed("center\n");
    drain();
    CHECK(same_target(status().target, (servo_motion_config_t){0U, 3000U, 0, 0}));
    return 0;
}

int test_invalid_integers_and_argument_counts(void)
{
    CHECK(initialize());
    const servo_motion_config_t original = status().target;
    const char *invalid[] = {
        "amp 1.5\n", "amp 12abc\n", "amp 0x10\n", "amp +\n",
        "amp -1\n", "amp 65536\n", "amp 9999999999999999999999999\n",
        "turn 32768\n", "pitch -32769\n", "period 999\n", "period 4001\n",
        "motion 5 2000 6 0\n", "motion 21 2000 0 0\n", "motion 5 2000 0 11\n",
        "motion 5 2000 0\n", "motion 5 2000 0 0 extra\n",
        "motion 5 2000 0 0 extra extra extra\n", "amp 5 extra\n", "stop now\n",
        "stream maybe\n", "start\n", "status extra\n", "center extra\n",
    };
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
        feed(invalid[i]);
        drain();
        CHECK(same_target(status().target, original));
        CHECK(!status().active && !status().locked);
    }
    CHECK(pwm_updates == 0U && pwm_stops == 0U);
    return 0;
}

int test_fragmented_input_crlf_and_editing(void)
{
    CHECK(initialize());
    read_chunk_limit = 1U;
    feed("mot");
    drain();
    feed("ion 12 2000 -3 4\r");
    drain();
    CHECK(same_target(status().target, (servo_motion_config_t){12U, 2000U, -3, 4}));
    feed("\namp 18\b0\nperiod 2500\x7f" "0\n");
    drain();
    CHECK(same_target(status().target, (servo_motion_config_t){10U, 2500U, -3, 4}));
    return 0;
}

int test_illegal_and_overlong_lines_are_discarded(void)
{
    CHECK(initialize());
    const servo_motion_config_t original = status().target;
    const unsigned char malformed[] = {'a', 'm', 'p', ' ', '5', 0U, 's', 't', 'o', 'p', '\n'};
    feed_bytes(malformed, sizeof(malformed));
    feed("amp\t5\namp 5\x80\n");
    char oversized[130];
    memset(oversized, ' ', sizeof(oversized));
    memcpy(oversized, "stop", 4U);
    oversized[sizeof(oversized) - 1U] = '\n';
    feed_bytes(oversized, sizeof(oversized));
    drain();
    CHECK(same_target(status().target, original));
    CHECK(!status().locked && pwm_stops == 0U);
    feed("amp 8\n");
    drain();
    CHECK(status().target.amplitude_us == 8U);
    return 0;
}

int test_poll_executes_only_one_command(void)
{
    CHECK(initialize());
    feed("amp 8\nperiod 3000\nturn 2\n");
    motion_console_poll();
    CHECK(same_target(status().target, (servo_motion_config_t){8U, 2000U, 0, 0}));
    CHECK(read_count == 1U);
    motion_console_poll();
    CHECK(same_target(status().target, (servo_motion_config_t){8U, 3000U, 0, 0}));
    CHECK(read_count == 1U);
    motion_console_poll();
    CHECK(same_target(status().target, (servo_motion_config_t){8U, 3000U, 2, 0}));
    CHECK(read_count == 1U);
    return 0;
}

int test_empty_and_interrupted_reads_preserve_partial_command(void)
{
    CHECK(initialize());
    feed("amp ");
    motion_console_poll();
    next_read_error = EAGAIN;
    motion_console_poll();
    next_read_error = EINTR;
    motion_console_poll();
    feed("8\n");
    drain();
    CHECK(status().target.amplitude_us == 8U);
    start_with_boot();
    CHECK(status().active);
    const unsigned updates_before = pwm_updates;
    next_read_error = EWOULDBLOCK;
    motion_console_poll();
    CHECK(status().active && !status().locked);
    CHECK(pwm_updates == updates_before && pwm_stops == 0U);
    return 0;
}

int test_disconnection_drops_partial_input_without_stopping_pwm(void)
{
    CHECK(initialize());
    start_with_boot();
    CHECK(status().active);
    feed("amp ");
    motion_console_poll();
    next_read_error = 0;
    motion_console_poll();
    feed("8\n");
    drain();
    CHECK(status().target.amplitude_us == 20U);
    CHECK(status().active && !status().locked && pwm_stops == 0U);
    feed("amp 6\n");
    drain();
    CHECK(status().target.amplitude_us == 6U);
    return 0;
}

int test_permanent_read_error_disables_only_console(void)
{
    CHECK(initialize());
    start_with_boot();
    CHECK(status().active);
    next_read_error = EIO;
    motion_console_poll();
    const unsigned reads_before = read_count;
    feed("stop\n");
    drain();
    CHECK(read_count == reads_before);
    CHECK(status().active && !status().locked && pwm_stops == 0U);
    button_level = 0;
    servo_bench_update(500U, true);
    CHECK(!status().active && status().locked && pwm_stops == 1U);
    return 0;
}

int test_stop_locks_real_bench_and_cannot_restart(void)
{
    CHECK(initialize());
    feed("amp 12\n");
    drain();
    start_with_boot();
    CHECK(status().active && !status().locked);
    feed("stop\namp 8\ncenter\nstart\n");
    drain();
    CHECK(!status().active && status().locked && pwm_stops == 1U);
    CHECK(status().target.amplitude_us == 12U);
    const unsigned updates_before = pwm_updates;
    button_level = 1;
    servo_bench_update(1000U, true);
    button_level = 0;
    servo_bench_update(1100U, true);
    button_level = 1;
    servo_bench_update(1200U, true);
    CHECK(!status().active && status().locked && pwm_updates == updates_before);
    return 0;
}

int test_stream_toggle_preserves_motion_and_controls_real_frames(void)
{
    CHECK(initialize());
    start_with_boot();
    const servo_motion_config_t original = status().target;
    const unsigned updates_before = pwm_updates;
    CHECK(vofa_telemetry_is_enabled());
    vofa_telemetry_update(50U, 8000, true);
    CHECK(frame_count == 1U);
    feed("stream off\nstatus\n");
    drain();
    CHECK(!vofa_telemetry_is_enabled());
    vofa_telemetry_update(150U, 8000, true);
    CHECK(frame_count == 1U);
    feed("stream on\n");
    drain();
    CHECK(vofa_telemetry_is_enabled());
    vofa_telemetry_update(200U, 8000, true);
    vofa_telemetry_update(210U, 8000, true);
    CHECK(frame_count == 2U);
    CHECK(status().active && !status().locked && same_target(status().target, original));
    CHECK(pwm_updates == updates_before && pwm_stops == 0U);
    return 0;
}

int test_initialization_failure_preserves_boot_operation(void)
{
    CHECK(servo_bench_init() == ESP_OK);
#if CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
    open_failure = 1;
#else
    fcntl_failure = 1;
#endif
    CHECK(motion_console_init() == ESP_FAIL);
    feed("stop\n");
    drain();
    CHECK(read_count == 0U && !status().locked);
    start_with_boot();
    CHECK(status().active && !status().locked);
    return 0;
}

typedef int (*test_function_t)(void);
typedef struct { const char *name; test_function_t function; } test_case_t;

int main(int argc, char **argv)
{
    const test_case_t cases[] = {
        {"test_full_and_scalar_commands", test_full_and_scalar_commands},
        {"test_invalid_integers_and_argument_counts", test_invalid_integers_and_argument_counts},
        {"test_fragmented_input_crlf_and_editing", test_fragmented_input_crlf_and_editing},
        {"test_illegal_and_overlong_lines_are_discarded", test_illegal_and_overlong_lines_are_discarded},
        {"test_poll_executes_only_one_command", test_poll_executes_only_one_command},
        {"test_empty_and_interrupted_reads_preserve_partial_command", test_empty_and_interrupted_reads_preserve_partial_command},
        {"test_disconnection_drops_partial_input_without_stopping_pwm", test_disconnection_drops_partial_input_without_stopping_pwm},
        {"test_permanent_read_error_disables_only_console", test_permanent_read_error_disables_only_console},
        {"test_stop_locks_real_bench_and_cannot_restart", test_stop_locks_real_bench_and_cannot_restart},
        {"test_stream_toggle_preserves_motion_and_controls_real_frames", test_stream_toggle_preserves_motion_and_controls_real_frames},
        {"test_initialization_failure_preserves_boot_operation", test_initialization_failure_preserves_boot_operation},
    };
    if (argc != 2) {
        return 2;
    }
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        if (strcmp(cases[i].name, argv[1]) == 0) {
            const int failure = cases[i].function();
            if (failure != 0) {
                fprintf(stderr, "%s 断言失败：motion_console_test.c:%d\n", argv[1], failure);
                return 1;
            }
            return 0;
        }
    }
    return 2;
}
