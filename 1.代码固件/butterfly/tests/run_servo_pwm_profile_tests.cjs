// 对真实 LEDC 驱动适配层运行两个配置和故障关断回归；替身不验证硬件波形。
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { spawnSync } = require('node:child_process');
const compiler = process.argv[2] || process.env.CC || 'D:/c++/Dev-Cpp/MinGW64/bin/gcc.exe';
const mainDir = path.resolve(__dirname, '../main');
const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'servo-pwm-profile-'));
const cases = ['test_pwm_bench_profile_and_bounds', 'test_pwm_formal_profile_and_bounds',
    'test_pwm_startup_stopped_and_exclusive_init', 'test_pwm_bench_blocks_formal_init',
    'test_pwm_only_selected_channel_is_used', 'test_pwm_second_channel_config_failure_cleans_both',
    'test_pwm_second_write_failure_stops_and_locks', 'test_pwm_second_update_failure_stops_partial_output',
    'test_pwm_stop_failure_falls_back_to_low_gpio', 'test_pwm_initial_stop_failure_locks_driver',
    'test_pwm_gpio_fallback_failure_remains_locked'];

function run(command, args) {
    const result = spawnSync(command, args, { encoding: 'utf8', timeout: 30000 });
    if (result.error) throw result.error;
    if (result.status !== 0) throw new Error(`${command} 退出码 ${result.status}\n${result.stdout}${result.stderr}`);
    return result.stdout;
}
try {
    fs.mkdirSync(path.join(temporary, 'driver'));
    fs.writeFileSync(path.join(temporary, 'esp_err.h'), '#pragma once\ntypedef int esp_err_t;\n'
        + '#define ESP_OK 0\n#define ESP_FAIL -1\n#define ESP_ERR_INVALID_ARG 258\n'
        + '#define ESP_ERR_INVALID_STATE 259\nconst char* esp_err_to_name(esp_err_t);\n');
    fs.writeFileSync(path.join(temporary, 'esp_log.h'), '#pragma once\n'
        + 'void test_log(const char*,const char*,...);\n#define ESP_LOGE(tag,...) test_log(tag,__VA_ARGS__)\n');
    fs.writeFileSync(path.join(temporary, 'driver/gpio.h'), '#pragma once\n#include <stdint.h>\n'
        + '#include <stdbool.h>\n#include "esp_err.h"\ntypedef int gpio_num_t;\n'
        + Array.from({ length: 10 }, (_, i) => `#define GPIO_NUM_${i} ${i}\n`).join('')
        + '#define GPIO_MODE_OUTPUT 1\ntypedef struct {uint64_t pin_bit_mask; int mode;} gpio_config_t;\n'
        + 'esp_err_t gpio_config(const gpio_config_t*);\nesp_err_t gpio_set_level(gpio_num_t,uint32_t);\n');
    fs.writeFileSync(path.join(temporary, 'driver/ledc.h'), '#pragma once\n#include <stdint.h>\n'
        + '#include "esp_err.h"\ntypedef int ledc_channel_t;\n#define LEDC_LOW_SPEED_MODE 0\n'
        + '#define LEDC_TIMER_14_BIT 14\n#define LEDC_TIMER_0 0\n#define LEDC_AUTO_CLK 0\n'
        + '#define LEDC_INTR_DISABLE 0\n#define LEDC_CHANNEL_0 0\n#define LEDC_CHANNEL_1 1\n'
        + 'typedef struct {int speed_mode; int duty_resolution; int timer_num; uint32_t freq_hz; int clk_cfg;} ledc_timer_config_t;\n'
        + 'typedef struct {int gpio_num; int speed_mode; int channel; int intr_type; int timer_sel; uint32_t duty; int hpoint;} ledc_channel_config_t;\n'
        + 'esp_err_t ledc_timer_config(const ledc_timer_config_t*);\n'
        + 'esp_err_t ledc_channel_config(const ledc_channel_config_t*);\n'
        + 'esp_err_t ledc_set_duty(int,ledc_channel_t,uint32_t);\n'
        + 'esp_err_t ledc_update_duty(int,ledc_channel_t);\n'
        + 'esp_err_t ledc_stop(int,ledc_channel_t,uint32_t);\n');
    fs.writeFileSync(path.join(temporary, 'harness.c'), '#include <stdio.h>\n#include <stdlib.h>\n'
        + cases.map(name => `int ${name}(void);\n`).join('')
        + 'int main(int argc,char** argv) {if(argc!=2)return 1;int result;switch(atoi(argv[1])) {\n'
        + cases.map((name, index) => `case ${index}:result=${name}();break;\n`).join('')
        + 'default:return 1;}printf("%d\\n",result);return 0;}\n');
    const executable = path.join(temporary, process.platform === 'win32' ? 'pwm.exe' : 'pwm');
    run(compiler, ['-std=c11', '-O2', '-Wall', '-Wextra', '-Werror', '-I', temporary, '-I', mainDir,
        path.join(mainDir, 'servo_pwm.c'), path.join(__dirname, 'servo_pwm_profile_test.c'),
        path.join(temporary, 'harness.c'), '-o', executable]);
    for (let index = 0; index < cases.length; ++index) {
        const line = run(executable, [String(index)]).trim();
        if (!/^\d+$/.test(line) || Number(line) !== 0) throw new Error(`${cases[index]} 失败于 servo_pwm_profile_test.c:${line}`);
        console.log(`通过 ${cases[index]}`);
    }
    console.log(`真实 servo_pwm 适配层的 ${cases.length} 个配置与故障场景全部通过。`);
} catch (error) {
    console.error(error.message);
    process.exitCode = 1;
} finally {
    fs.rmSync(temporary, { recursive: true, force: true });
}
