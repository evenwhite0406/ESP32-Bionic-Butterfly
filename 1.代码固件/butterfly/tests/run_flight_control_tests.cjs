// 原样编译 STM32 Butterfly 与 FlightApp 私有控制函数，比较完整目标链；不连接硬件。
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { spawnSync } = require('node:child_process');

const compiler = process.argv[2] || process.env.CC || 'D:/c++/Dev-Cpp/MinGW64/bin/gcc.exe';
const referenceRoot = process.argv[3] || 'D:/仿生蝴蝶/仿生蝴蝶666/仿生蝴蝶源码';
const mainDir = path.resolve(__dirname, '../main');
const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'flight-control-tests-'));
const cases = ['test_wing_and_mixer_reference_parity', 'test_flight_application_reference_parity',
    'test_flight_startup_ramp_and_period', 'test_flight_turn_continuity_and_yaw_override',
    'test_flight_stop_and_generation_revoke', 'test_flight_auto_transition'];

function run(command, args) {
    const result = spawnSync(command, args, { encoding: 'utf8' });
    if (result.error) throw result.error;
    if (result.status !== 0) throw new Error(`${command} 退出码 ${result.status}\n${result.stdout}${result.stderr}`);
    return result.stdout;
}

try {
    for (const relative of ['Application/PID.c', 'Application/PID.h',
        'Application/FlightControl.c', 'Application/FlightControl.h',
        'Hardware/Butterfly.c', 'Hardware/Butterfly.h', 'Hardware/Servo.h',
        'Hardware/Imu.h', 'Hardware/Crsf.h']) {
        fs.copyFileSync(path.join(referenceRoot, relative), path.join(temporary, path.basename(relative)));
    }
    let app = fs.readFileSync(path.join(referenceRoot, 'Application/FlightApp.c'), 'utf8');
    const entry = app.indexOf('void FlightApp_Run(void)');
    if (entry < 0) throw new Error('未找到原 FlightApp_Run；参考工程结构已变化。');
    app = app.slice(0, entry).replace(/^#include .*\r?\n/gm, '');
    const includes = '#include <stdint.h>\n#include "flight_control.h"\n#include "Butterfly.h"\n'
        + '#include "Servo.h"\n#include "Imu.h"\n#include "PID.h"\n#include "FlightControl.h"\n'
        + '#include "Crsf.h"\nuint32_t Timebase_GetUs(void);\n';
    const wrapper = `
static uint32_t reference_generation;
static uint8_t reference_authorized;
static uint16_t test_percent_to_channel(int percent, uint8_t centered)
{
    if (!centered) return (uint16_t)(CRSF_CHANNEL_MIN + percent * (CRSF_CHANNEL_MAX - CRSF_CHANNEL_MIN) / 100);
    int32_t span = percent >= 0 ? CRSF_CHANNEL_MAX - CRSF_CHANNEL_CENTER : CRSF_CHANNEL_CENTER - CRSF_CHANNEL_MIN;
    return (uint16_t)(CRSF_CHANNEL_CENTER + percent * span / 100);
}
void reference_flight_init(void)
{
    Butterfly_Init();
    Butterfly_Config_t config = {1520, 666, 450, 1, -1};
    Butterfly_SetConfig(&config);
    servo_left_center_us = 1520;
    servo_right_center_us = 1520;
    yaw_rate_pid_ready = PID_Init(&yaw_rate_pid, &YawRatePidConfig);
    imu_ready = 1;
    imu_calibrated = 1;
    imu_fault = 0;
    flight_auto_mode = 0;
    Control_StopImmediate();
    reference_generation = 0;
    reference_authorized = 0;
}
void reference_flight_update(const flight_control_input_t *input, flight_control_output_t *output, uint32_t *cycles)
{
    flight_auto_mode = input->auto_mode;
    if (!input->permit || !input->conditions_ok) {
        Control_StopImmediate();
        reference_authorized = 0;
    } else {
        if (!reference_authorized || reference_generation != input->generation) {
            Control_StopImmediate();
            reference_authorized = 1;
            reference_generation = input->generation;
        }
        ch1 = test_percent_to_channel(input->steering, 1);
        ch2 = test_percent_to_channel(input->pitch_percent, 1);
        ch3 = test_percent_to_channel(input->strength, 0);
        ch4 = test_percent_to_channel(input->center_bias_percent, 1);
        imu_roll_deg_x10 = input->roll_deg_x10;
        imu_pitch_deg_x10 = input->pitch_deg_x10;
        imu_gyro_x_dps_x10 = input->gyro_x_dps_x10;
        imu_gyro_y_dps_x10 = input->gyro_y_dps_x10;
        imu_gyro_z_dps_x10 = input->gyro_z_dps_x10;
        Control_RunArmed();
        Butterfly_Update(5);
    }
    *output = (flight_control_output_t) {
        .amplitude_us = control_amplitude_us,
        .period_ms = control_period_ms,
        .turn_us = control_turn_output_us,
        .pitch_us = control_pitch_us,
        .yaw_stabilize_us = control_yaw_stabilize_us,
        .pulses = {reference_left_pulse, reference_right_pulse},
    };
    *cycles = Butterfly_GetCycleCount();
}
`;
    fs.writeFileSync(path.join(temporary, 'reference_app.c'), includes
        + 'extern uint16_t reference_left_pulse, reference_right_pulse;\n' + app + wrapper);
    fs.writeFileSync(path.join(temporary, 'reference_io.c'), `
#include <stdint.h>
#include "Servo.h"
uint16_t reference_left_pulse, reference_right_pulse;
volatile int16_t imu_roll_deg_x10, imu_pitch_deg_x10;
volatile int16_t imu_gyro_x_dps_x10, imu_gyro_y_dps_x10, imu_gyro_z_dps_x10;
void Servo_Init(void) {}
void Servo_SetBothUs(uint16_t left, uint16_t right)
{
    reference_left_pulse = left < 500 ? 500 : left > 2500 ? 2500 : left;
    reference_right_pulse = right < 500 ? 500 : right > 2500 ? 2500 : right;
}
int16_t Imu_GetGyroZDpsX10(void) { return imu_gyro_z_dps_x10; }
uint32_t Imu_GetUpdateDtUs(void) { return 5000; }
uint32_t Timebase_GetUs(void) { return 5000; }
uint8_t Imu_Update(uint32_t dt) { (void)dt; return 0; }
`);
    fs.writeFileSync(path.join(temporary, 'harness.c'), '#include <stdio.h>\n'
        + cases.map(name => `int ${name}(void);\n`).join('')
        + 'int main(void) {\n'
        + cases.map(name => `printf("${name}:%d\\n", ${name}());\n`).join('')
        + 'return 0;\n}\n');
    const objects = [];
    const flags = ['-std=c11', '-O2', '-Wall', '-Wextra', '-Werror', '-Wno-missing-braces',
        '-Wno-missing-field-initializers', '-I', mainDir, '-I', temporary];
    const files = [
        ...['flight_control.c', 'flight_mixer.c', 'wing_motion.c', 'flight_pid.c', 'flight_stabilizer.c']
            .map(file => [path.join(mainDir, file), []]),
        ...['PID.c', 'FlightControl.c', 'Butterfly.c', 'reference_app.c', 'reference_io.c', 'harness.c']
            .map(file => [path.join(temporary, file), file === 'reference_app.c'
                ? ['-Wno-unused-function', '-Wno-unused-variable'] : []]),
        [path.join(__dirname, 'flight_control_test.c'), []],
    ];
    for (let index = 0; index < files.length; ++index) {
        const [source, extra] = files[index];
        const object = path.join(temporary, `source_${index}.o`);
        run(compiler, [...flags, ...extra, '-c', source, '-o', object]);
        objects.push(object);
    }
    const executable = path.join(temporary, process.platform === 'win32' ? 'flight_control.exe' : 'flight_control');
    run(compiler, [...objects, '-lm', '-o', executable]);
    const reports = run(executable, []).trim().split(/\r?\n/);
    if (reports.length !== cases.length) throw new Error(`测试结果数量不符：\n${reports.join('\n')}`);
    for (let index = 0; index < cases.length; ++index) {
        const [name, line] = reports[index].split(':');
        if (name !== cases[index] || !/^\d+$/.test(line)) throw new Error(`结果格式错误：${reports[index]}`);
        if (Number(line) !== 0) throw new Error(`${name} 失败于 flight_control_test.c:${line}`);
        console.log(`通过 ${name}`);
    }
    console.log(`实际 C 飞控的 ${cases.length} 个场景全部通过，含原 Butterfly 和 FlightApp 私有控制函数差分。`);
} catch (error) {
    console.error(error.message);
    process.exitCode = 1;
} finally {
    fs.rmSync(temporary, { recursive: true, force: true, maxRetries: 10, retryDelay: 100 });
}
