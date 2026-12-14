// 用法：node run_motion_console_tests.cjs [宿主 GCC 路径]。
// 编译并执行实际串口解析、台架、运动与 VOFA 模块，硬件和 I/O 由测试替身提供。
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { spawnSync } = require('node:child_process');

const bundledGcc = 'D:/c++/Dev-Cpp/MinGW64/bin/gcc.exe';
const gcc = process.argv[2] || process.env.HOST_CC
    || (fs.existsSync(bundledGcc) ? bundledGcc : 'gcc');
const tempDir = fs.mkdtempSync(path.join(os.tmpdir(), 'motion-console-tests-'));
const mainDir = path.resolve(__dirname, '../main');
const vofaDir = path.resolve(__dirname, '../optional/vofa');
const cases = [
    'test_full_and_scalar_commands',
    'test_invalid_integers_and_argument_counts',
    'test_fragmented_input_crlf_and_editing',
    'test_illegal_and_overlong_lines_are_discarded',
    'test_poll_executes_only_one_command',
    'test_empty_and_interrupted_reads_preserve_partial_command',
    'test_disconnection_drops_partial_input_without_stopping_pwm',
    'test_permanent_read_error_disables_only_console',
    'test_stop_locks_real_bench_and_cannot_restart',
    'test_stream_toggle_preserves_motion_and_controls_real_frames',
    'test_initialization_failure_preserves_boot_operation',
];

function run(command, args) {
    const result = spawnSync(command, args, { encoding: 'utf8', timeout: 30000 });
    if (result.error) throw result.error;
    if (result.status !== 0) {
        throw new Error(`${command} 退出码 ${result.status}\n${result.stdout}${result.stderr}`);
    }
}

function header(name, text) {
    const output = path.join(tempDir, name);
    fs.mkdirSync(path.dirname(output), { recursive: true });
    fs.writeFileSync(output, text);
}

try {
    header('esp_err.h', '#pragma once\ntypedef int esp_err_t;\n'
        + '#define ESP_OK 0\n#define ESP_FAIL -1\n'
        + '#define ESP_ERR_INVALID_ARG 0x102\n#define ESP_ERR_INVALID_STATE 0x103\n'
        + 'const char *esp_err_to_name(esp_err_t);\n');
    header('esp_log.h', '#pragma once\nvoid test_log(const char *, const char *, ...);\n'
        + '#define ESP_LOGI(tag, ...) test_log(tag, __VA_ARGS__)\n'
        + '#define ESP_LOGW(tag, ...) test_log(tag, __VA_ARGS__)\n'
        + '#define ESP_LOGE(tag, ...) test_log(tag, __VA_ARGS__)\n');
    header('fcntl.h', '#pragma once\n#define O_RDONLY 0\n#define O_NONBLOCK 0x1000\n'
        + '#define F_GETFL 1\n#define F_SETFL 2\n'
        + 'int test_open(const char *, int, ...);\nint test_fcntl(int, int, ...);\n'
        + '#define open test_open\n#define fcntl test_fcntl\n');
    header('unistd.h', '#pragma once\n#include <stddef.h>\n#include <sys/types.h>\n'
        + '#define STDIN_FILENO 0\nssize_t test_read(int, void *, size_t);\n#define read test_read\n');
    header('driver/gpio.h', '#pragma once\n#include <stdint.h>\n#include "esp_err.h"\n'
        + 'typedef struct { uint64_t pin_bit_mask; int mode; int pull_up_en; } gpio_config_t;\n'
        + '#define GPIO_MODE_INPUT 1\n#define GPIO_PULLUP_ENABLE 1\n#define GPIO_NUM_9 9\n'
        + 'esp_err_t gpio_config(const gpio_config_t *);\nint gpio_get_level(int);\n');

    for (const secondaryUsb of [1, 0]) {
        header('sdkconfig.h', '#pragma once\n#define CONFIG_BUTTERFLY_SERVO_BENCH_BOTH 1\n'
            + '#define CONFIG_BUTTERFLY_SERVO_BENCH_CONTROL 1\n'
            + `#define CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG ${secondaryUsb}\n`);
        const executable = path.join(tempDir, `motion-console-${secondaryUsb}.exe`);
        run(gcc, ['-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
            '-Dprintf=test_telemetry_printf', '-I', tempDir, '-I', mainDir, '-I', vofaDir,
            path.join(vofaDir, 'motion_console.c'), path.join(mainDir, 'servo_bench.c'),
            path.join(mainDir, 'servo_motion.c'), path.join(vofaDir, 'vofa_telemetry.c'),
            path.join(__dirname, 'motion_console_test.c'), '-lm', '-o', executable]);
        for (const name of cases) {
            run(executable, [name]);
            console.log(`通过 ${secondaryUsb ? 'USB 副控制台' : '主控制台'} / ${name}`);
        }
    }
    console.log(`真实 C 模块的 ${cases.length * 2} 个串口与保护场景全部通过。`);
} finally {
    // 临时目录由本脚本创建，删除目标保持在此已知绝对路径中。
    fs.rmSync(tempDir, { recursive: true, force: true, maxRetries: 10, retryDelay: 100 });
}
