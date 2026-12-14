#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "remote_state.h"
#include "flight_params.h"
#include "freertos/semphr.h"

static int mutex_locked;

SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (void *)1; }
int xSemaphoreTake(SemaphoreHandle_t handle, unsigned delay)
{
    (void)delay;
    assert(handle != NULL);
    if (mutex_locked) return 0;
    mutex_locked = 1;
    return 1;
}
int xSemaphoreGive(SemaphoreHandle_t handle)
{
    assert(handle != NULL && mutex_locked);
    mutex_locked = 0;
    return 1;
}

static remote_snapshot_t snapshot(uint32_t now)
{
    remote_snapshot_t state;
    remote_state_snapshot(&state, now);
    return state;
}

static void init_ready(void)
{
    assert(remote_state_init() == ESP_OK);
    remote_state_publish(8000, true, 0, true, true, false);
    remote_state_publish_flight(true, true, false, false, "DISARMED", "STOP", "NONE");
}

static void arm(uint32_t now)
{
    remote_snapshot_t state = snapshot(now);
    assert(remote_state_accept_arm(7, state.generation, 0, 0, false, now) == ESP_OK);
}

static void test_boot_and_zero_required(void)
{
    assert(remote_state_init() == ESP_OK);
    remote_snapshot_t state = snapshot(10);
    assert(!state.control_armed && state.controller_fd == -1 && !state.flight_active);
    assert(!remote_state_begin_output(state.generation, 10));
    assert(remote_state_accept_control(60, 0, 10) == ESP_OK);
    assert(remote_state_accept_arm(7, state.generation, 0, 0, false, 10) == ESP_ERR_INVALID_STATE);
    remote_state_publish_flight(true, true, false, false, "DISARMED", "STOP", "NONE");
    assert(remote_state_accept_arm(7, state.generation, 60, 0, false, 10) == ESP_ERR_INVALID_ARG);
    assert(remote_state_accept_arm(7, state.generation, 0, 1, false, 10) == ESP_ERR_INVALID_ARG);
    arm(10);
    state = snapshot(10);
    assert(state.control_armed && state.intensity == 0 && state.steering == 0);
    assert(remote_state_accept_control(60, 0, 11) == ESP_ERR_INVALID_STATE);
}

static void test_owner_and_generation(void)
{
    init_ready();
    arm(100);
    remote_snapshot_t state = snapshot(100);
    assert(remote_state_accept_control_from(8, state.generation, 60, -30, false, 101) == ESP_ERR_INVALID_STATE);
    assert(remote_state_accept_control_from(7, state.generation - 1, 60, -30, false, 101) == ESP_ERR_INVALID_STATE);
    assert(remote_state_accept_control_from(7, state.generation, 60, -30, true, 101) == ESP_OK);
    state = snapshot(101);
    assert(state.intensity == 60 && state.steering == -30 && state.auto_mode);
    assert(remote_state_accept_control_from(7, state.generation, 101, 0, false, 102) == ESP_ERR_INVALID_ARG);
    remote_snapshot_t unchanged = snapshot(102);
    assert(unchanged.intensity == 60 && unchanged.steering == -30 && unchanged.auto_mode);
}

static void test_stop_and_rearm(void)
{
    init_ready();
    arm(100);
    remote_snapshot_t before = snapshot(100);
    remote_state_request_stop();
    remote_snapshot_t stopped = snapshot(101);
    assert(stopped.stop_latched && !stopped.control_armed && stopped.generation != before.generation);
    assert(stopped.intensity == 0 && stopped.steering == 0);
    assert(!remote_state_begin_output(before.generation, 101));
    assert(remote_state_accept_arm(7, stopped.generation, 0, 0, false, 101) == ESP_ERR_INVALID_STATE);
    assert(remote_state_take_stop_request());
    assert(!remote_state_take_stop_request());
    assert(remote_state_accept_arm(7, before.generation, 0, 0, false, 101) == ESP_ERR_INVALID_STATE);
    assert(remote_state_accept_arm(7, stopped.generation, 0, 0, false, 101) == ESP_OK);
    assert(remote_state_accept_control_from(7, before.generation, 100, 100, false, 102) == ESP_ERR_INVALID_STATE);
    remote_snapshot_t fresh = snapshot(102);
    assert(fresh.control_armed && fresh.intensity == 0 && fresh.steering == 0);
}

static void test_timeout_from_arm_and_control(void)
{
    init_ready();
    arm(100);
    remote_snapshot_t state = snapshot(100 + FLIGHT_REMOTE_TIMEOUT_MS);
    assert(state.command_fresh);
    assert(remote_state_begin_output(state.generation, 100 + FLIGHT_REMOTE_TIMEOUT_MS));
    remote_state_end_output();
    remote_state_expire_command(101 + FLIGHT_REMOTE_TIMEOUT_MS);
    state = snapshot(101 + FLIGHT_REMOTE_TIMEOUT_MS);
    assert(!state.control_armed && state.stop_latched && !state.command_fresh);
    assert(!strcmp(state.last_stop_reason, "遥控心跳超时"));
    assert(remote_state_take_stop_request());
    arm(1200);
    state = snapshot(1200);
    assert(remote_state_accept_control_from(7, state.generation, 60, 0, false, 1500) == ESP_OK);
    const uint32_t expired = 1501 + FLIGHT_REMOTE_TIMEOUT_MS;
    assert(remote_state_accept_control_from(7, state.generation, 60, 0, false, expired) == ESP_ERR_INVALID_STATE);
    assert(remote_state_take_stop_request());
    assert(!snapshot(expired).control_armed);
}

static void test_disconnect_owner_ap_and_reconnect(void)
{
    init_ready();
    arm(100);
    remote_snapshot_t state = snapshot(100);
    remote_state_disconnect_controller(9);
    assert(snapshot(101).control_armed);
    remote_state_disconnect_controller(7);
    assert(!snapshot(101).control_armed && remote_state_take_stop_request());
    assert(remote_state_accept_control_from(7, state.generation, 60, 0, false, 101) == ESP_ERR_INVALID_STATE);
    arm(110);
    remote_state_disconnect_all();
    assert(!snapshot(110).control_armed && remote_state_take_stop_request());
}

static void test_readiness_and_state_copy(void)
{
    init_ready();
    remote_snapshot_t state = snapshot(100);
    remote_state_publish_flight(true, false, false, false, "FAULT", "STOP", "BATTERY_INVALID");
    assert(remote_state_accept_arm(7, state.generation, 0, 0, false, 100) == ESP_ERR_INVALID_STATE);
    state = snapshot(100);
    assert(strcmp(state.flight_fault, "BATTERY_INVALID") == 0 && !state.flight_ready);
    char mode[] = "STRAIGHT";
    remote_state_publish_flight(true, true, true, true, "ACTIVE", mode, "NONE");
    mode[0] = 'X';
    state = snapshot(100);
    assert(strcmp(state.flight_mode, "STRAIGHT") == 0 && state.flight_active && state.flight_armed);
    arm(110);
    const uint32_t armed_generation = snapshot(110).generation;
    remote_state_publish_flight(true, false, false, false, "FAULT", "STOP", "BATTERY_INVALID");
    state = snapshot(110);
    assert(!state.control_armed && state.generation != armed_generation && remote_state_take_stop_request());
    assert(remote_state_accept_control_from(7, armed_generation, 60, 0, false, 111) == ESP_ERR_INVALID_STATE);
    const uint32_t fault_generation = state.generation;
    remote_state_publish_flight(true, false, false, false, "FAULT", "STOP", "BATTERY_INVALID");
    assert(snapshot(111).generation == fault_generation && !remote_state_take_stop_request());
}

static void test_uint32_wrap_and_output_lock(void)
{
    init_ready();
    arm(UINT32_MAX - 99);
    remote_snapshot_t state = snapshot(100);
    assert(state.command_age_ms == 200 && state.command_fresh);
    assert(remote_state_begin_output(state.generation, 100));
    assert(mutex_locked);
    remote_state_end_output();
    assert(!mutex_locked);
    remote_state_expire_command(FLIGHT_REMOTE_TIMEOUT_MS - 98);
    assert(remote_state_take_stop_request() && !snapshot(FLIGHT_REMOTE_TIMEOUT_MS - 98).control_armed);
}

static void test_pitch_axes_validation_and_clear(void)
{
    init_ready();
    remote_snapshot_t state = snapshot(100);
    assert(remote_state_accept_arm_axes(7, state.generation, 0, 0, -1, false, 100) == ESP_ERR_INVALID_ARG);
    arm(100);
    state = snapshot(100);
    assert(remote_state_accept_control_axes_from(7, state.generation, 60, -30, -70, false, 101) == ESP_OK);
    assert(snapshot(101).pitch_percent == -70);
    assert(remote_state_accept_control_axes_from(7, state.generation, 60, 0, 101, false, 102) == ESP_ERR_INVALID_ARG);
    assert(snapshot(102).pitch_percent == -70);
    assert(remote_state_accept_control_from(7, state.generation, 60, 0, false, 103) == ESP_OK);
    assert(snapshot(103).pitch_percent == 0);
    assert(remote_state_accept_control_axes_from(7, state.generation, 60, 30, 100, true, 104) == ESP_OK);
    remote_state_request_stop();
    state = snapshot(104);
    assert(!state.control_armed && state.intensity == 0 && state.steering == 0 && state.pitch_percent == 0);
}

static void test_persistent_stop_reason_and_count(void)
{
    init_ready(); arm(100);
    remote_state_request_stop_with_reason("测试原始停止原因");
    remote_snapshot_t state = snapshot(101);
    assert(state.stop_count == 1 && !strcmp(state.last_stop_reason, "测试原始停止原因"));
    const uint32_t generation = state.generation;
    assert(remote_state_take_stop_request());
    remote_state_request_stop_with_reason("后续重复故障");
    remote_state_disconnect_all();
    remote_state_disconnect_controller(7);
    remote_state_publish_flight(true, false, false, false, "FAULT", "STOP", "传感器异常");
    remote_state_publish_flight(true, true, false, false, "DISARMED", "STOP", "NONE");
    state = snapshot(102);
    assert(state.generation == generation && state.stop_count == 1 && !remote_state_take_stop_request());
    assert(!strcmp(state.last_stop_reason, "测试原始停止原因") && !strcmp(state.flight_fault, "NONE"));
    arm(103);
    assert(!strcmp(snapshot(103).last_stop_reason, "测试原始停止原因"));
    remote_state_publish_flight(true, false, false, false, "FAULT", "STOP", "新的电压异常");
    state = snapshot(104);
    assert(state.stop_count == 2 && !strcmp(state.last_stop_reason, "新的电压异常"));
}

static void test_old_task_timestamp_is_not_timeout(void)
{
    init_ready(); arm(1000);
    remote_snapshot_t state = snapshot(1000);
    assert(remote_state_accept_control_axes_from(7, state.generation, 60, -20, -30, false, 1001) == ESP_OK);
    remote_state_expire_command(1000);
    state = snapshot(1000);
    assert(state.control_armed && state.command_age_ms == 0 && state.command_fresh && state.stop_count == 0);
    assert(remote_state_begin_output(state.generation, 1000));
    remote_state_end_output();
    assert(remote_state_accept_control_axes_from(7, state.generation, 60, 20, 30, false, 1000) == ESP_OK);
    state = snapshot(1001 + FLIGHT_REMOTE_TIMEOUT_MS);
    assert(state.command_age_ms == FLIGHT_REMOTE_TIMEOUT_MS && state.control_armed);
    remote_state_expire_command(1002 + FLIGHT_REMOTE_TIMEOUT_MS);
    assert(!snapshot(1002 + FLIGHT_REMOTE_TIMEOUT_MS).control_armed);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    if (!strcmp(argv[1], "boot_and_zero_required")) test_boot_and_zero_required();
    else if (!strcmp(argv[1], "owner_and_generation")) test_owner_and_generation();
    else if (!strcmp(argv[1], "stop_and_rearm")) test_stop_and_rearm();
    else if (!strcmp(argv[1], "timeout_from_arm_and_control")) test_timeout_from_arm_and_control();
    else if (!strcmp(argv[1], "disconnect_owner_ap_and_reconnect")) test_disconnect_owner_ap_and_reconnect();
    else if (!strcmp(argv[1], "readiness_and_state_copy")) test_readiness_and_state_copy();
    else if (!strcmp(argv[1], "uint32_wrap_and_output_lock")) test_uint32_wrap_and_output_lock();
    else if (!strcmp(argv[1], "pitch_axes_validation_and_clear")) test_pitch_axes_validation_and_clear();
    else if (!strcmp(argv[1], "persistent_stop_reason_and_count")) test_persistent_stop_reason_and_count();
    else if (!strcmp(argv[1], "old_task_timestamp_is_not_timeout")) test_old_task_timestamp_is_not_timeout();
    else return 2;
    return 0;
}
