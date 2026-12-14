// 用法：node run_servo_motion_tests.cjs [GCC 或通用 Clang 路径] [LLD 路径]。
// 使用已有宿主 GCC 运行实际 C；通用 Clang 可另走 WASM，不安装编译器。
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { spawnSync } = require('node:child_process');

const bundledGcc = 'D:/c++/Dev-Cpp/MinGW64/bin/gcc.exe';
const compiler = process.argv[2] || process.env.CC || process.env.CLANG
    || (fs.existsSync(bundledGcc) ? bundledGcc : 'clang');
const native = /(?:^|[\\/])gcc(?:\.exe)?$/i.test(compiler);
const lld = process.argv[3] || process.env.LLD || path.join(path.dirname(compiler),
    process.platform === 'win32' ? 'lld.exe' : 'lld');
const mainDir = path.resolve(__dirname, '../main');
const tempDir = fs.mkdtempSync(path.join(os.tmpdir(), 'servo-motion-tests-'));
const cases = [
    'test_existing_stateless_curve',
    'test_invalid_config_is_atomic',
    'test_center_hold_and_parameter_ramp',
    'test_period_change_preserves_phase',
    'test_positive_turn_changes_amplitudes',
    'test_positive_pitch_shifts_opposite_centers',
    'test_negative_turn_reverses_amplitude_difference',
    'test_negative_pitch_reverses_center_offsets',
    'test_config_extremes_stay_within_driver_limits',
    'test_center_command_returns_gradually',
    'test_long_delay_does_not_catch_up',
    'test_clock_wrap_and_restart',
];

function run(command, args) {
    const result = spawnSync(command, args, { encoding: 'utf8' });
    if (result.error) throw result.error;
    if (result.status !== 0) {
        throw new Error(`${command} 退出码 ${result.status}\n${result.stdout}${result.stderr}`);
    }
    return result.stdout;
}

async function main() {
    try {
        fs.writeFileSync(path.join(tempDir, 'esp_err.h'),
            '#pragma once\ntypedef int esp_err_t;\n');
        if (native) {
            const harness = path.join(tempDir, 'harness.c');
            const executable = path.join(tempDir, process.platform === 'win32'
                ? 'servo_motion_test.exe' : 'servo_motion_test');
            fs.writeFileSync(harness, '#include <stdio.h>\n'
                + cases.map(name => `int ${name}(void);\n`).join('')
                + 'int main(void) {\n'
                + cases.map(name => `    printf("${name}:%d\\n", ${name}());\n`).join('')
                + '    return 0;\n}\n');
            run(compiler, ['-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
                '-I', tempDir, '-I', mainDir, path.join(mainDir, 'servo_motion.c'),
                path.join(__dirname, 'servo_motion_test.c'), harness, '-lm', '-o', executable]);
            const reports = run(executable, []).trim().split(/\r?\n/);
            if (reports.length !== cases.length) throw new Error('宿主测试结果数量不符。');
            for (let index = 0; index < cases.length; ++index) {
                const [name, line] = reports[index].split(':');
                if (name !== cases[index] || !/^\d+$/.test(line)) {
                    throw new Error(`宿主测试结果格式错误：${reports[index]}`);
                }
                if (Number(line) !== 0) {
                    throw new Error(`${name} 失败于 servo_motion_test.c:${line}`);
                }
                console.log(`通过 ${name}`);
            }
            console.log(`实际 C 运动模块的 ${cases.length} 个场景全部通过（宿主 GCC）。`);
            return;
        }

        const targets = run(compiler, ['--print-targets']);
        if (!/\bwasm32\b/.test(targets)) {
            throw new Error('该 Clang 不含 wasm32 后端；请提供通用 Clang 或宿主 GCC 路径。');
        }
        fs.writeFileSync(path.join(tempDir, 'math.h'),
            '#pragma once\nfloat cosf(float);\nfloat fabsf(float);\n'
            + 'float floorf(float);\nfloat fminf(float, float);\nfloat fmaxf(float, float);\n');
        const objects = [
            [path.join(mainDir, 'servo_motion.c'), path.join(tempDir, 'motion.o')],
            [path.join(__dirname, 'servo_motion_test.c'), path.join(tempDir, 'tests.o')],
        ];
        for (const [source, output] of objects) {
            run(compiler, ['--target=wasm32', '-std=c11', '-O2', '-ffreestanding',
                '-Wall', '-Wextra', '-Werror', '-I', tempDir, '-I', mainDir,
                '-c', source, '-o', output]);
        }
        const wasmPath = path.join(tempDir, 'servo_motion_test.wasm');
        run(lld, ['-flavor', 'wasm', '--no-entry', '--allow-undefined', '--export-memory',
            ...cases.map(name => `--export=${name}`),
            ...objects.map(([, output]) => output), '-o', wasmPath]);

        let memory;
        const env = {
            cosf: value => Math.fround(Math.cos(value)),
            fabsf: value => Math.fround(Math.abs(value)),
            floorf: value => Math.fround(Math.floor(value)),
            fminf: (left, right) => Math.fround(Math.min(left, right)),
            fmaxf: (left, right) => Math.fround(Math.max(left, right)),
            memset: (destination, value, count) => {
                new Uint8Array(memory.buffer).fill(value & 255, destination, destination + count);
                return destination;
            },
            memcpy: (destination, source, count) => {
                new Uint8Array(memory.buffer).copyWithin(destination, source, source + count);
                return destination;
            },
        };
        const module = await WebAssembly.compile(fs.readFileSync(wasmPath));
        for (const item of WebAssembly.Module.imports(module)) {
            if (item.module !== 'env' || typeof env[item.name] !== 'function') {
                throw new Error(`不支持的宿主导入：${item.module}.${item.name}`);
            }
        }
        const instance = await WebAssembly.instantiate(module, { env });
        memory = instance.exports.memory;
        for (const name of cases) {
            const failureLine = instance.exports[name]();
            if (failureLine !== 0) {
                throw new Error(`${name} 失败于 servo_motion_test.c:${failureLine}`);
            }
            console.log(`通过 ${name}`);
        }
        console.log(`实际 C 运动模块的 ${cases.length} 个场景全部通过。`);
    } finally {
        fs.rmSync(tempDir, { recursive: true, force: true });
    }
}

main().catch(error => {
    console.error(error.message);
    process.exitCode = 1;
});
