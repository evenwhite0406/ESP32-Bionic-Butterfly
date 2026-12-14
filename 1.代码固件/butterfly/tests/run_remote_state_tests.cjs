// 编译实际遥控授权状态模块；同时执行页面脚本，验证解锁、重连和后台停止。
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');
const { spawnSync } = require('node:child_process');

const gcc = process.argv[2] || process.env.HOST_CC || 'D:/c++/Dev-Cpp/MinGW64/bin/gcc.exe';
const temp = fs.mkdtempSync(path.join(os.tmpdir(), 'remote-state-tests-'));
const main = path.resolve(__dirname, '../main');
const cases = ['boot_and_zero_required', 'owner_and_generation', 'stop_and_rearm',
    'timeout_from_arm_and_control', 'disconnect_owner_ap_and_reconnect',
    'readiness_and_state_copy', 'uint32_wrap_and_output_lock',
    'pitch_axes_validation_and_clear', 'persistent_stop_reason_and_count', 'old_task_timestamp_is_not_timeout'];

function run(command, args) {
    const result = spawnSync(command, args, { encoding: 'utf8', timeout: 30000 });
    if (result.error) throw result.error;
    if (result.status !== 0) throw new Error(result.stdout + result.stderr);
}
function header(name, text) {
    const output = path.join(temp, name);
    fs.mkdirSync(path.dirname(output), { recursive: true });
    fs.writeFileSync(output, text);
}

function pageRuntime() {
    const elements = new Map();
    const docEvents = {}, windowEvents = {}, intervals = [], timeouts = [];
    function element(id) {
        if (!elements.has(id)) elements.set(id, { id, value: '', disabled: false, textContent: '',
            innerHTML: '', dataset: {}, handlers: {}, captured: null, attributes: {}, properties: {}, classList: { toggle() {}, add() {}, remove() {} },
            style: { setProperty(name, value) { elements.get(id).properties[name] = value; } }, addEventListener(name, fn) { this.handlers[name] = fn; },
            setAttribute(name, value) { this.attributes[name] = value; },
            getBoundingClientRect() { return { left: 0, top: 0, width: 320, height: 320 }; },
            setPointerCapture(pointerId) { this.captured = pointerId; },
            hasPointerCapture(pointerId) { return this.captured === pointerId; },
            releasePointerCapture(pointerId) { if (this.captured === pointerId) this.captured = null; } });
        return elements.get(id);
    }
    const pads = ['up', 'left', 'right', 'down'].map(axis => {
        const item = element('pad-' + axis); item.dataset.axis = axis; return item;
    });
    const sockets = [];
    class WebSocket {
        static OPEN = 1;
        constructor(url) { this.url = url; this.readyState = 0; this.sent = []; this.bufferedAmount = 0; sockets.push(this); }
        send(text) { this.sent.push(JSON.parse(text)); }
        open() { this.readyState = 1; this.onopen(); }
        close() { this.readyState = 3; this.onclose(); }
        receive(data) { this.onmessage({ data: JSON.stringify(data) }); }
    }
    const document = { hidden: false, getElementById: element,
        querySelectorAll(query) { return query === '.pad-button' ? pads : []; },
        addEventListener(name, fn) { docEvents[name] = fn; } };
    const context = vm.createContext({ document, window: { addEventListener(name, fn) { windowEvents[name] = fn; } },
        location: { host: '192.168.4.1' }, WebSocket,
        setInterval(fn, ms) { intervals.push({ fn, ms }); return intervals.length; },
        setTimeout(fn, ms) { timeouts.push({ fn, ms }); return timeouts.length; } });
    const html = fs.readFileSync(path.join(main, 'web/index.html'), 'utf8');
    const script = html.match(/<script>([\s\S]*?)<\/script>/)[1];
    vm.runInContext(script, context);
    return { element, document, docEvents, windowEvents, intervals, timeouts, sockets,
        state: vm.runInContext('state', context) };
}

const status = { type: 'status', accepted: true, reason: 'ok', ssid: 'Butterfly-FC-test',
    generation: 1, actuation_enabled: true, flight_ready: true, control_armed: false,
    is_controller: false, flight_state: 'DISARMED', flight_mode: 'STOP', flight_fault: 'NONE',
    battery_mv: 8000, battery_valid: true, battery_age_ms: 0, imu_healthy: true, imu_calibrated: true };

function pageTests() {
    const armedStatus = { ...status, reason: 'armed', generation: 2, control_armed: true, is_controller: true };
    function openedPage(arm = false) {
        const page = pageRuntime(), socket = page.sockets[0];
        socket.open(); socket.receive(status);
        if (arm) { page.element('arm').handlers.click(); socket.receive(armedStatus); }
        return { page, socket, pad: page.element('joystick'), heartbeat: page.intervals.find(x => x.ms === 100).fn };
    }
    function pointer(id, x, y, extra = {}) {
        return { pointerId: id, clientX: x, clientY: y, pointerType: 'touch', isPrimary: true,
            preventDefault() {}, ...extra };
    }
    function key(name) { return { key: name, preventDefault() {} }; }
    {
        const { page, socket, heartbeat } = openedPage();
        assert.deepEqual(socket.sent.map(x => x.type), ['status']);
        assert(!page.element('arm').disabled && page.element('intensity').disabled);
        assert.equal(page.element('joystick').attributes['aria-disabled'], 'true');
        heartbeat(); assert.equal(socket.sent.at(-1).type, 'status');
        page.element('joystick').handlers.pointerdown(pointer(1, 260, 160));
        assert.equal(page.state.steering, 0);
        for (const [name, label] of [['FLYING', '扑翼运行'], ['RECOVERY', '姿态恢复'], ['AUTO', '姿态辅助']]) {
            socket.receive({ ...status, flight_state: name });
            assert.equal(page.element('flight-detail').textContent, label);
        }
        console.log('通过 页面启动不会自行解锁，未解锁摇杆不发送运动');
    }
    {
        const { page, socket, heartbeat } = openedPage();
        page.element('arm').handlers.click();
        const armPacket = socket.sent.at(-1);
        assert.equal(armPacket.type, 'arm');
        assert.equal(armPacket.intensity, 0); assert.equal(armPacket.steering, 0); assert.equal(armPacket.pitch_percent, 0);
        assert.equal(armPacket.generation, 1);
        socket.receive(armedStatus);
        page.element('intensity').handlers.input({ target: { value: '60' } });
        assert.equal(socket.sent.at(-1).type, 'arm');
        heartbeat();
        assert.equal(socket.sent.at(-1).intensity, 60); assert.equal(socket.sent.at(-1).generation, 2);
        console.log('通过 明确零强度双轴归零解锁，独立强度滑条在心跳合并发送');
    }
    {
        const { page, socket, pad, heartbeat } = openedPage(true);
        page.element('intensity').handlers.input({ target: { value: '60' } }); heartbeat();
        pad.handlers.pointerdown(pointer(1, 40, 160));
        assert.equal(socket.sent.at(-1).steering, -100); assert.equal(socket.sent.at(-1).pitch_percent, 0);
        pad.handlers.pointermove(pointer(1, 160, 40)); heartbeat();
        assert.equal(socket.sent.at(-1).steering, 0); assert.equal(socket.sent.at(-1).pitch_percent, -100);
        pad.handlers.pointermove(pointer(1, 160, 280)); heartbeat();
        assert.equal(socket.sent.at(-1).pitch_percent, 100);
        pad.handlers.pointermove(pointer(1, 260, 60)); heartbeat();
        assert.equal(socket.sent.at(-1).steering, 71); assert.equal(socket.sent.at(-1).pitch_percent, -71);
        pad.handlers.pointermove(pointer(1, 162, 162)); heartbeat();
        assert.equal(socket.sent.at(-1).steering, 0); assert.equal(socket.sent.at(-1).pitch_percent, 0);
        pad.handlers.pointermove(pointer(1, 80, 160)); pad.handlers.pointerup(pointer(1, 80, 160));
        assert.equal(socket.sent.at(-1).intensity, 60); assert.equal(socket.sent.at(-1).steering, 0); assert.equal(socket.sent.at(-1).pitch_percent, 0);
        console.log('通过 连续双轴方向、圆周限幅、中心死区和松手回中保留强度');
    }
    {
        const { socket, pad, heartbeat } = openedPage(true);
        pad.handlers.pointerdown(pointer(1, 160, 160));
        const count = socket.sent.length;
        for (let index = 0; index < 20; index++) pad.handlers.pointermove(pointer(1, 180 + index * 4, 100));
        assert.equal(socket.sent.length, count);
        heartbeat(); assert.equal(socket.sent.length, count + 1);
        assert(socket.sent.at(-1).steering > 70 && socket.sent.at(-1).pitch_percent < -40);
        console.log('通过 20 次高频拖动只发送一个最新心跳，不堆积控制帧');
    }
    {
        const { page, socket, pad } = openedPage(true);
        pad.handlers.pointerdown(pointer(1, 50, 160));
        pad.handlers.pointerdown(pointer(2, 260, 160, { isPrimary: false }));
        pad.handlers.pointermove(pointer(2, 260, 160)); pad.handlers.pointerup(pointer(2, 260, 160));
        assert.equal(page.state.pointerId, 1); assert.equal(page.state.steering, -100);
        pad.handlers.pointercancel(pointer(1, 50, 160));
        assert.equal(page.state.pointerId, null); assert.equal(socket.sent.at(-1).steering, 0);
        pad.handlers.pointerdown(pointer(3, 160, 260)); pad.handlers.lostpointercapture(pointer(3, 160, 260));
        assert.equal(socket.sent.at(-1).pitch_percent, 0);
        console.log('通过 多点触控只接受持有手指，取消和丢失捕获立即回中');
    }
    {
        const { page, socket, pad, heartbeat } = openedPage(true);
        page.element('intensity').handlers.input({ target: { value: '60' } }); heartbeat();
        pad.handlers.keydown(key('ArrowUp')); assert.equal(socket.sent.at(-1).pitch_percent, -100);
        pad.handlers.keydown(key('ArrowRight')); assert.equal(socket.sent.at(-1).steering, 71);
        pad.handlers.keyup(key('ArrowUp')); assert.equal(socket.sent.at(-1).pitch_percent, 0); assert.equal(socket.sent.at(-1).steering, 100);
        pad.handlers.keyup(key('ArrowRight')); assert.equal(socket.sent.at(-1).steering, 0);
        pad.handlers.keydown(key('ArrowLeft')); pad.handlers.blur();
        assert.equal(socket.sent.at(-1).steering, 0); assert.equal(socket.sent.at(-1).intensity, 60);
        page.element('flight-mode').handlers.change({ target: { value: 'auto' } });
        assert.equal(socket.sent.at(-1).auto_mode, true);
        pad.handlers.keydown(key('Escape')); assert.equal(socket.sent.at(-1).type, 'stop');
        console.log('通过 键盘双轴、松键和失焦回中，辅助模式与 Esc 停止');
    }
    {
        const { page, socket, heartbeat } = openedPage(true);
        socket.bufferedAmount = 2048;
        const count = socket.sent.length;
        page.element('intensity').handlers.input({ target: { value: '60' } }); heartbeat();
        assert.equal(socket.sent.length, count);
        page.element('stop').handlers.click();
        assert.equal(socket.sent.at(-1).type, 'stop');
        assert(!page.state.armed && page.state.intensity === 0 && page.state.steering === 0 && page.state.pitch === 0);
        console.log('通过 网络积压跳过普通帧，STOP 不受节流且清空所有控制量');
    }
    {
        const { page, socket, pad, heartbeat } = openedPage(true);
        page.element('intensity').handlers.input({ target: { value: '60' } });
        pad.handlers.pointerdown(pointer(1, 50, 100));
        page.document.hidden = true; page.docEvents.visibilitychange();
        assert.equal(socket.sent.at(-1).type, 'stop');
        assert(!page.state.armed && page.state.intensity === 0 && page.state.steering === 0 && page.state.pitch === 0);
        heartbeat(); assert.equal(socket.sent.at(-1).type, 'status');
        socket.receive({ ...status, stop_latched: true, generation: 3 }); socket.close();
        page.timeouts.find(x => x.ms === 1200).fn();
        const reconnected = page.sockets[1]; reconnected.open();
        reconnected.receive({ ...status, stop_latched: true, generation: 3 });
        assert.deepEqual(reconnected.sent.map(x => x.type), ['status']);
        assert(!page.state.armed && page.state.intensity === 0 && page.state.pitch === 0);
        page.document.hidden = false;
        page.element('arm').handlers.click(); reconnected.receive({ ...armedStatus, generation: 4 });
        page.windowEvents.pagehide(); assert.equal(reconnected.sent.at(-1).type, 'stop');
        console.log('通过 后台和离页清零停止，重连不会恢复解锁或旧摇杆');
    }
    {
        const { page, socket } = openedPage();
        socket.receive({ ...status, last_stop_reason: 'IMU 连续读取异常', stop_count: 2, flight_fault: 'NONE' });
        assert.equal(page.element('fault-detail').textContent, '无');
        assert.equal(page.element('last-stop-detail').textContent, 'IMU 连续读取异常');
        assert.equal(page.element('stop-history').hidden, false);
        assert(page.element('stop-history').textContent.includes('第 2 次'));
        assert(page.element('stop-history').textContent.includes('IMU 连续读取异常'));
        console.log('通过 当前保护恢复后仍醒目显示最后一次真实停止原因');
    }
}

try {
    header('esp_err.h', '#pragma once\ntypedef int esp_err_t;\n#define ESP_OK 0\n#define ESP_FAIL -1\n'
        + '#define ESP_ERR_INVALID_ARG 0x102\n#define ESP_ERR_INVALID_STATE 0x103\n#define ESP_ERR_NO_MEM 0x101\n');
    header('freertos/FreeRTOS.h', '#pragma once\n#define pdTRUE 1\n#define portMAX_DELAY 0xffffffffU\n');
    header('freertos/semphr.h', '#pragma once\ntypedef void *SemaphoreHandle_t;\n'
        + 'SemaphoreHandle_t xSemaphoreCreateMutex(void);\nint xSemaphoreTake(SemaphoreHandle_t, unsigned);\nint xSemaphoreGive(SemaphoreHandle_t);\n');
    const executable = path.join(temp, 'remote-state-test.exe');
    run(gcc, ['-std=c11', '-O2', '-Wall', '-Wextra', '-Werror', '-I', temp, '-I', main,
        path.join(main, 'remote_state.c'), path.join(__dirname, 'remote_state_test.c'), '-o', executable]);
    for (const name of cases) { run(executable, [name]); console.log(`通过 实际 C 遥控状态 / ${name}`); }
    const cjsonDir = 'D:/Espressif/frameworks/esp-idf-v5.5.5/components/json/cJSON';
    header('unistd.h', '#pragma once\nint test_close(int);\n#define close test_close\n');
    header('esp_log.h', '#pragma once\n#define ESP_LOGI(tag, ...) ((void)(tag))\n#define ESP_LOGW(tag, ...) ((void)(tag))\n');
    header('esp_timer.h', '#pragma once\n#include <stdint.h>\nint64_t esp_timer_get_time(void);\n');
    header('esp_http_server.h', '#pragma once\n#include <stdbool.h>\n#include <stddef.h>\n#include <stdint.h>\n#include "esp_err.h"\n'
        + '#define ESP_ERR_INVALID_SIZE 0x104\n#define HTTP_GET 0\n#define HTTPD_WS_TYPE_TEXT 1\n#define HTTPD_WS_TYPE_CLOSE 8\n#define HTTPD_WS_TYPE_PING 9\n#define HTTPD_WS_TYPE_PONG 10\n'
        + 'typedef void *httpd_handle_t;\ntypedef struct { int fd; } httpd_req_t;\n'
        + 'typedef struct { int type; uint8_t *payload; size_t len; } httpd_ws_frame_t;\n'
        + 'typedef struct { size_t stack_size; int max_uri_handlers; int max_open_sockets; void (*close_fn)(httpd_handle_t, int); } httpd_config_t;\n'
        + '#define HTTPD_DEFAULT_CONFIG() ((httpd_config_t){0})\n'
        + 'typedef struct { const char *uri; int method; esp_err_t (*handler)(httpd_req_t *); bool is_websocket; bool handle_ws_control_frames; } httpd_uri_t;\n'
        + 'int httpd_req_to_sockfd(httpd_req_t *);\nesp_err_t httpd_resp_set_type(httpd_req_t *, const char *);\n'
        + 'esp_err_t httpd_resp_set_hdr(httpd_req_t *, const char *, const char *);\nesp_err_t httpd_resp_send(httpd_req_t *, const char *, int);\n'
        + 'esp_err_t httpd_ws_recv_frame(httpd_req_t *, httpd_ws_frame_t *, size_t);\nesp_err_t httpd_ws_send_frame(httpd_req_t *, httpd_ws_frame_t *);\n'
        + 'esp_err_t httpd_start(httpd_handle_t *, const httpd_config_t *);\nesp_err_t httpd_stop(httpd_handle_t);\n'
        + 'esp_err_t httpd_register_uri_handler(httpd_handle_t, const httpd_uri_t *);\n');
    const webExecutable = path.join(temp, 'web-server-test.exe');
    run(gcc, ['-std=gnu11', '-O2', '-Wall', '-Wextra', '-Werror', '-I', temp, '-I', main, '-I', cjsonDir,
        path.join(main, 'remote_state.c'), path.join(__dirname, 'web_server_test.c'),
        path.join(cjsonDir, 'cJSON.c'), '-lm', '-o', webExecutable]);
    const webCases = ['protocol_validation', 'any_socket_stop_and_old_generation',
        'close_and_status_owner', 'idle_status_does_not_refresh_control', 'pitch_protocol_and_diagnostics'];
    for (const name of webCases) { run(webExecutable, [name]); console.log(`通过 实际 C WebSocket / ${name}`); }
    pageTests();
    console.log('遥控授权 10 项、WebSocket 5 项与网页 9 项场景全部通过。');
} finally {
    // 仅清理本脚本创建的已知绝对路径临时目录。
    fs.rmSync(temp, { recursive: true, force: true, maxRetries: 10, retryDelay: 100 });
}
