// 用法：node run_battery_guard_tests.cjs [Clang 路径] [WebAssembly 链接器路径]
// 编译实际 C 实现，仅需要 Clang、LLD 和 Node。
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { spawnSync } = require('node:child_process');

const clang = process.argv[2] || process.env.CLANG || 'clang';
const lld = process.argv[3] || path.join(path.dirname(clang),
    process.platform === 'win32' ? 'lld.exe' : 'lld');
const tempDir = fs.mkdtempSync(path.join(os.tmpdir(), 'battery-guard-tests-'));
const mainDir = path.resolve(__dirname, '../main');
const cases = [
    'test_startup_and_inclusive_voltage_limits',
    'test_invalid_sample_interrupts_startup',
    'test_one_or_two_anomalies_and_normal_reset',
    'test_mixed_anomalies_and_interrupted_recovery',
    'test_sample_age_boundary_and_reconfirmation',
    'test_stale_startup_samples_are_discarded',
    'test_uint32_clock_wrap',
];

function run(command, args) {
    const result = spawnSync(command, args, { encoding: 'utf8' });
    if (result.error) throw result.error;
    if (result.status !== 0) {
        throw new Error(`${command} exited with ${result.status}\n${result.stdout}${result.stderr}`);
    }
}

async function main() {
    try {
        const objects = [
            [path.join(mainDir, 'battery_guard.c'), path.join(tempDir, 'guard.o')],
            [path.join(__dirname, 'battery_guard_test.c'), path.join(tempDir, 'tests.o')],
        ];
        for (const [source, output] of objects) {
            run(clang, ['--target=wasm32', '-std=c11', '-O2', '-ffreestanding',
                '-Wall', '-Wextra', '-Werror', '-I', mainDir, '-c', source, '-o', output]);
        }
        const wasmPath = path.join(tempDir, 'battery_guard_test.wasm');
        run(lld, ['-flavor', 'wasm', '--no-entry', ...cases.map(name => `--export=${name}`),
            ...objects.map(([, output]) => output), '-o', wasmPath]);
        const { instance } = await WebAssembly.instantiate(fs.readFileSync(wasmPath), {});
        for (const name of cases) {
            const failureLine = instance.exports[name]();
            if (failureLine !== 0) {
                throw new Error(`${name} failed at battery_guard_test.c:${failureLine}`);
            }
            console.log(`PASS ${name}`);
        }
        console.log(`${cases.length} battery guard scenarios passed.`);
    } finally {
        fs.rmSync(tempDir, { recursive: true, force: true });
    }
}

main().catch(error => {
    console.error(error.message);
    process.exitCode = 1;
});
