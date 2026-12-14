// 运行真实最终提交链，模拟快照与提交之间的 STOP；不连接硬件。
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { spawnSync } = require('node:child_process');
const compiler = process.argv[2] || process.env.CC || 'D:/c++/Dev-Cpp/MinGW64/bin/gcc.exe';
const mainDir = path.resolve(__dirname, '../main');
const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'flight-runtime-tests-'));
const cases = ['boot_never_starts_and_arm_is_explicit', 'stop_before_sensor_io',
    'owner_disconnect_stops_output', 'control_timeout_revokes_and_never_resumes',
    'physical_condition_failure_revokes', 'driver_update_and_stop_errors_latch',
    'driver_stop_error_latches', 'boot_only_stops_current_session',
    'imu_staleness_and_invalid_sample_revoke', 'control_cadence_gap_with_fresh_imu_revoke',
    'stop_arrives_after_snapshot_is_not_lost', 'stop_before_final_commit_prevents_old_output',
    'new_generation_rejects_old_computed_output', 'commit_time_stale_imu_revokes_authorization',
    'imu_expires_while_acquiring_output_lock', 'boot_pressed_at_final_commit_stops',
    'short_imu_errors_preserve_authorization', 'persistent_imu_errors_stop_without_auto_resume',
    'single_imu_error_after_long_gap_stops', 'short_scheduling_gap_keeps_flight',
    'joystick_pitch_reaches_final_mixer'];

function run(command, args) {
    const result = spawnSync(command, args, { encoding: 'utf8' });
    if (result.error) throw result.error;
    if (result.status !== 0) throw new Error(`${command} 退出码 ${result.status}\n${result.stdout}${result.stderr}`);
    return result.stdout;
}
try {
    fs.mkdirSync(path.join(temporary, 'driver'));
    fs.mkdirSync(path.join(temporary, 'freertos'));
    fs.writeFileSync(path.join(temporary, 'esp_err.h'), '#pragma once\ntypedef int esp_err_t;\n'
        + '#define ESP_OK 0\n#define ESP_FAIL -1\n#define ESP_ERR_INVALID_ARG 258\n'
        + '#define ESP_ERR_INVALID_STATE 259\n#define ESP_ERR_NO_MEM 257\n');
    fs.writeFileSync(path.join(temporary, 'esp_timer.h'), '#pragma once\n#include <stdint.h>\nint64_t esp_timer_get_time(void);\n');
    fs.writeFileSync(path.join(temporary, 'driver/gpio.h'), '#pragma once\n#include <stdint.h>\n'
        + '#include "esp_err.h"\ntypedef int gpio_num_t;\n'
        + Array.from({ length: 10 }, (_, i) => `#define GPIO_NUM_${i} ${i}\n`).join('')
        + '#define GPIO_MODE_INPUT 0\n#define GPIO_PULLUP_ENABLE 1\n'
        + 'typedef struct {uint64_t pin_bit_mask; int mode; int pull_up_en;} gpio_config_t;\n'
        + 'esp_err_t gpio_config(const gpio_config_t*);\nint gpio_get_level(gpio_num_t);\n');
    fs.writeFileSync(path.join(temporary, 'freertos/FreeRTOS.h'), '#pragma once\n#include <stdint.h>\n'
        + '#define portMAX_DELAY 0xffffffffU\n#define pdTRUE 1\n');
    fs.writeFileSync(path.join(temporary, 'freertos/semphr.h'), '#pragma once\n#include <stdint.h>\n'
        + 'typedef void* SemaphoreHandle_t;\nSemaphoreHandle_t xSemaphoreCreateMutex(void);\n'
        + 'int xSemaphoreTake(SemaphoreHandle_t, uint32_t);\nint xSemaphoreGive(SemaphoreHandle_t);\n');
    const objects = [];
    const flags = ['-std=c11', '-O2', '-Wall', '-Wextra', '-Werror', '-Wno-missing-braces',
        '-Wno-missing-field-initializers', '-I', temporary, '-I', mainDir];
    const files = [...['flight_runtime.c', 'flight_control.c', 'flight_mixer.c', 'wing_motion.c',
        'flight_pid.c', 'flight_stabilizer.c', 'imu_attitude.c', 'remote_state.c']
        .map(file => [path.join(mainDir, file), []]),
        [path.join(__dirname, 'flight_runtime_test.c'), []]];
    for (let index = 0; index < files.length; ++index) {
        const [source, extra] = files[index];
        const object = path.join(temporary, `source_${index}.o`);
        run(compiler, [...flags, ...extra, '-c', source, '-o', object]);
        objects.push(object);
    }
    const executable = path.join(temporary, process.platform === 'win32' ? 'runtime.exe' : 'runtime');
    run(compiler, [...objects, '-lm', '-o', executable]);
    for (const name of cases) {
        run(executable, [name]);
        console.log(`通过 ${name}`);
    }
    console.log(`真实飞控最终提交链的 ${cases.length} 个安全场景全部通过。`);
} catch (error) {
    console.error(error.message);
    process.exitCode = 1;
} finally {
    fs.rmSync(temporary, { recursive: true, force: true, maxRetries: 10, retryDelay: 100 });
}
