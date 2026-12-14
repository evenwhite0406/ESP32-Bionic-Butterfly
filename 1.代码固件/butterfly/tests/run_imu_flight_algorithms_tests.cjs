// 编译并执行生产 C，并与用户提供的 STM32 原算法逐样本比较；不连接硬件。
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { spawnSync } = require('node:child_process');

const compiler = process.argv[2] || process.env.CC || 'D:/c++/Dev-Cpp/MinGW64/bin/gcc.exe';
const referenceRoot = process.argv[3] || 'D:/仿生蝴蝶/仿生蝴蝶666/仿生蝴蝶源码';
const mainDir = path.resolve(__dirname, '../main');
const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'imu-flight-algorithms-'));
const cases = ['test_pid_reference_parity', 'test_pid_invalid_config',
    'test_attitude_six_faces', 'test_attitude_invalid_inputs',
    'test_attitude_reference_parity', 'test_stabilizer_reference_parity',
    'test_stabilizer_recovery_and_emergency', 'test_attitude_short_gap_uses_real_dt'];

function run(command, args) {
    const result = spawnSync(command, args, { encoding: 'utf8' });
    if (result.error) throw result.error;
    if (result.status !== 0) throw new Error(`${command} 退出码 ${result.status}\n${result.stdout}${result.stderr}`);
    return result.stdout;
}

try {
    for (const relative of ['Application/PID.c', 'Application/PID.h',
        'Application/FlightControl.c', 'Application/FlightControl.h',
        'Hardware/Imu.c', 'Hardware/Imu.h', 'Hardware/LSM6DSO.h']) {
        fs.copyFileSync(path.join(referenceRoot, relative), path.join(temporary, path.basename(relative)));
    }
    fs.writeFileSync(path.join(temporary, 'Delay.h'), '#pragma once\n#include <stdint.h>\nvoid Delay_ms(uint32_t);\n');
    fs.writeFileSync(path.join(temporary, 'harness.c'), '#include <stdio.h>\n'
        + cases.map(name => `int ${name}(void);\n`).join('')
        + 'int main(void) {\n'
        + cases.map(name => `printf("${name}:%d\\n", ${name}());\n`).join('')
        + 'return 0;\n}\n');
    const executable = path.join(temporary, process.platform === 'win32' ? 'algorithms.exe' : 'algorithms');
    run(compiler, ['-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
        '-I', mainDir, '-I', temporary,
        ...['flight_pid.c', 'flight_stabilizer.c', 'imu_attitude.c'].map(file => path.join(mainDir, file)),
        ...['PID.c', 'FlightControl.c', 'Imu.c', 'harness.c'].map(file => path.join(temporary, file)),
        path.join(__dirname, 'imu_flight_algorithms_test.c'), '-lm', '-o', executable]);
    const reports = run(executable, []).trim().split(/\r?\n/);
    if (reports.length !== cases.length) throw new Error('测试结果数量不符。');
    for (let index = 0; index < cases.length; ++index) {
        const [name, line] = reports[index].split(':');
        if (name !== cases[index] || !/^\d+$/.test(line)) throw new Error(`结果格式错误：${reports[index]}`);
        if (Number(line) !== 0) throw new Error(`${name} 失败于 imu_flight_algorithms_test.c:${line}`);
        console.log(`通过 ${name}`);
    }
    console.log(`实际 C 算法的 ${cases.length} 个场景全部通过，包含原 STM32 PID/姿态/补偿差分。`);
} catch (error) {
    console.error(error.message);
    process.exitCode = 1;
} finally {
    fs.rmSync(temporary, { recursive: true, force: true, maxRetries: 10, retryDelay: 100 });
}
