#include "motion_console.h"

#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "esp_log.h"
#include "sdkconfig.h"
#include "servo_bench.h"
#include "servo_motion.h"
#include "vofa_telemetry.h"

#define MOTION_CONSOLE_READ_BYTES 32U
#define MOTION_CONSOLE_LINE_BYTES 96U
#define MOTION_CONSOLE_MAX_TOKENS 6U

static const char *TAG = "motion_console";
static int command_fd = -1;
static bool enabled;
static char line[MOTION_CONSOLE_LINE_BYTES];
static size_t line_length;
static bool discard_line;
static char pending[MOTION_CONSOLE_READ_BYTES];
static size_t pending_length;
static size_t pending_offset;
static servo_motion_config_t command_target = {
    .amplitude_us = SERVO_MOTION_AMPLITUDE_US,
    .period_ms = SERVO_MOTION_PERIOD_MS,
};

static void clear_input(void)
{
    line_length = 0;
    discard_line = false;
    pending_length = 0;
    pending_offset = 0;
}

static void log_target(const char *command)
{
    ESP_LOGI(TAG, "%s 已接受：目标半幅=%u us，周期=%u ms，差动=%d us，偏置=%d us；运行时平滑生效，未启动时仍须点按 BOOT",
             command, (unsigned)command_target.amplitude_us, (unsigned)command_target.period_ms,
             (int)command_target.turn_us, (int)command_target.pitch_us);
}

static bool parse_number(const char *token, long *value)
{
    errno = 0;
    char *end;
    const long parsed = strtol(token, &end, 10);
    if (errno == ERANGE || end == token || *end != '\0') {
        return false;
    }
    *value = parsed;
    return true;
}

static bool set_unsigned(long value, uint16_t *target)
{
    if (value < 0 || value > UINT16_MAX) {
        return false;
    }
    *target = (uint16_t)value;
    return true;
}

static bool set_signed(long value, int16_t *target)
{
    if (value < INT16_MIN || value > INT16_MAX) {
        return false;
    }
    *target = (int16_t)value;
    return true;
}

static void apply_target(const char *command, const servo_motion_config_t *target)
{
    // 台架模块统一校验整组目标；失败不更新本地目标，也不改变当前运动。
    const esp_err_t err = servo_bench_set_motion_config(target);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "%s 未接受：%s；半幅 0～20、周期 1000～4000、差动和偏置各 ±10，差动绝对值不能超过半幅；需运动控制模式且未锁定",
                 command, esp_err_to_name(err));
        return;
    }
    command_target = *target;
    log_target(command);
}

static void log_status(void)
{
    servo_bench_status_t status;
    servo_bench_get_status(&status);
    ESP_LOGI(TAG, "状态：PWM=%s，锁定=%s，运动控制=%s；目标半幅=%u us，周期=%u ms，差动=%d us，偏置=%d us；最近目标 H1=%u us，H2=%u us；VOFA 曲线=%s",
             status.active ? "开启" : "关闭", status.locked ? "是" : "否",
             status.control_enabled ? "启用" : "停用", (unsigned)status.target.amplitude_us,
             (unsigned)status.target.period_ms, (int)status.target.turn_us, (int)status.target.pitch_us,
             (unsigned)status.pulses.h1_pulse_us, (unsigned)status.pulses.h2_pulse_us,
             vofa_telemetry_is_enabled() ? "开启" : "关闭");
}

static void execute_line(void)
{
    char *tokens[MOTION_CONSOLE_MAX_TOKENS];
    size_t token_count = 0;
    char *saved;
    char *token = strtok_r(line, " ", &saved);
    while (token != NULL && token_count < MOTION_CONSOLE_MAX_TOKENS) {
        tokens[token_count++] = token;
        token = strtok_r(NULL, " ", &saved);
    }
    if (token_count == 0) {
        return;
    }
    if (token != NULL || token_count > 5U) {
        ESP_LOGW(TAG, "命令参数过多，本行未执行");
        return;
    }

    const char *command = tokens[0];
    if (strcmp(command, "help") == 0 && token_count == 1U) {
        ESP_LOGI(TAG, "命令：help / status / stop / center / motion A PERIOD T P / amp N / period N / turn N / pitch N / stream on / stream off。半幅 A：0～20 us；周期：1000～4000 ms；T、P：±10 us，且 |T|≤A。请点按 BOOT 启动；VOFA 使用 FireWater，ASCII 命令需加换行");
        return;
    }
    if (strcmp(command, "status") == 0 && token_count == 1U) {
        log_status();
        return;
    }
    if (strcmp(command, "stream") == 0 && token_count == 2U
        && (strcmp(tokens[1], "on") == 0 || strcmp(tokens[1], "off") == 0)) {
        const bool stream_on = strcmp(tokens[1], "on") == 0;
        vofa_telemetry_set_enabled(stream_on);
        ESP_LOGI(TAG, "VOFA FireWater 曲线已%s；此命令不改变 PWM", stream_on ? "开启" : "关闭");
        return;
    }
    if (strcmp(command, "stop") == 0 && token_count == 1U) {
        const esp_err_t err = servo_bench_force_stop();
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "stop 已执行：PWM 已关闭并锁定；再次测试请复位飞控");
        } else {
            ESP_LOGE(TAG, "stop 已锁定本次试验，PWM 停止返回错误：%s", esp_err_to_name(err));
        }
        return;
    }

    servo_motion_config_t target = command_target;
    if (strcmp(command, "center") == 0 && token_count == 1U) {
        target.amplitude_us = 0;
        target.turn_us = 0;
        target.pitch_us = 0;
        apply_target(command, &target);
        return;
    }

    long values[4];
    const bool full_motion = strcmp(command, "motion") == 0;
    const bool scalar_motion = strcmp(command, "amp") == 0 || strcmp(command, "period") == 0
                               || strcmp(command, "turn") == 0 || strcmp(command, "pitch") == 0;
    if ((!full_motion || token_count != 5U) && (!scalar_motion || token_count != 2U)) {
        ESP_LOGW(TAG, "命令或参数个数错误，本行未执行；输入 help 查看格式");
        return;
    }
    for (size_t i = 1; i < token_count; i++) {
        if (!parse_number(tokens[i], &values[i - 1U])) {
            ESP_LOGW(TAG, "数值必须为完整十进制整数且不能溢出，本行未执行");
            return;
        }
    }

    bool representable;
    if (full_motion) {
        representable = set_unsigned(values[0], &target.amplitude_us)
                        && set_unsigned(values[1], &target.period_ms)
                        && set_signed(values[2], &target.turn_us)
                        && set_signed(values[3], &target.pitch_us);
    } else if (strcmp(command, "amp") == 0) {
        representable = set_unsigned(values[0], &target.amplitude_us);
    } else if (strcmp(command, "period") == 0) {
        representable = set_unsigned(values[0], &target.period_ms);
    } else if (strcmp(command, "turn") == 0) {
        representable = set_signed(values[0], &target.turn_us);
    } else {
        representable = set_signed(values[0], &target.pitch_us);
    }
    if (!representable) {
        ESP_LOGW(TAG, "数值超出整数可表示范围，本行未执行");
        return;
    }
    apply_target(command, &target);
}

esp_err_t motion_console_init(void)
{
    enabled = false;
    clear_input();
#if CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
    // 副控制台只镜像标准输出，标准输入仍属于主 UART，因此直接读取已注册的 USB 设备。
    command_fd = open("/dev/secondary", O_RDONLY | O_NONBLOCK);
    const char *source = "USB Serial JTAG 副控制台";
#else
    command_fd = STDIN_FILENO;
    const int flags = fcntl(command_fd, F_GETFL, 0);
    if (flags < 0 || fcntl(command_fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        ESP_LOGE(TAG, "串口命令初始化失败，已停用命令接收；BOOT 台架操作保留，错误码=%d", errno);
        command_fd = -1;
        return ESP_FAIL;
    }
    const char *source = "主控制台标准输入";
#endif
    if (command_fd < 0) {
        ESP_LOGE(TAG, "串口命令设备打开失败，已停用命令接收；BOOT 台架操作保留，错误码=%d", errno);
        return ESP_FAIL;
    }
    enabled = true;
    ESP_LOGI(TAG, "串口运动命令已启用（%s），输入 help 后回车查看格式；PWM 启动仍须点按 BOOT", source);
    return ESP_OK;
}

void motion_console_poll(void)
{
    if (!enabled) {
        return;
    }
    if (pending_offset >= pending_length) {
        // USB 未连接时 SDK 的读取会返回 -1 且不设置 errno，先清零以区别无数据和真正错误。
        errno = 0;
        const ssize_t received = read(command_fd, pending, sizeof(pending));
        if (received <= 0) {
            if (received == 0 || errno == 0) {
                // 连接中断后丢弃未完成命令，避免重连后的文字拼接成旧命令。
                clear_input();
            } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                enabled = false;
                clear_input();
                ESP_LOGE(TAG, "串口命令读取失败，已停用接收；BOOT 台架操作保留，错误码=%d", errno);
            }
            return;
        }
        pending_length = (size_t)received;
        pending_offset = 0;
    }

    while (pending_offset < pending_length) {
        const unsigned char c = (unsigned char)pending[pending_offset++];
        if (c == '\r' || c == '\n') {
            if (discard_line) {
                discard_line = false;
                line_length = 0;
                ESP_LOGW(TAG, "本行含非法字符或超过 95 字节，已整行丢弃");
                return;
            }
            if (line_length == 0) {
                continue;
            }
            line[line_length] = '\0';
            execute_line();
            line_length = 0;
            // 一次只处理一条命令，余下字节留待下个主循环节拍。
            return;
        }
        if (discard_line) {
            continue;
        }
        if (c == '\b' || c == 0x7fU) {
            if (line_length > 0) {
                line_length--;
            }
        } else if (c < 0x20U || c > 0x7eU || line_length >= sizeof(line) - 1U) {
            // 非法或超长后必须等换行，不能对截断的剩余文字重新解释。
            discard_line = true;
            line_length = 0;
        } else {
            line[line_length++] = (char)c;
        }
    }
}
