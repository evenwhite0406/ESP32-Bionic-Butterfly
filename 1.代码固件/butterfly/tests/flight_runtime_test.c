#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "flight_runtime.h"
#include "flight_params.h"
#include "remote_state.h"
#include "servo_pwm.h"
#include "board_pins.h"
#include "freertos/semphr.h"

static uint32_t clock_ms = 100;
static int boot_level = 1;
static int mutex_locked;
static unsigned give_count;
static unsigned stop_after_give;
static int commit_action;
static unsigned commit_delay_ms;
static unsigned locked_delay_ms;
static bool press_boot_when_locked;
static unsigned pwm_calls;
static unsigned stop_calls;
static unsigned init_calls;
static bool pwm_enabled;
static esp_err_t next_pwm_error;
static esp_err_t next_stop_error;
static esp_err_t init_error;
static uint16_t last_left, last_right;

SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (void *)1; }
int xSemaphoreTake(SemaphoreHandle_t handle, unsigned delay)
{
    (void)delay;
    assert(handle != NULL && !mutex_locked);
    mutex_locked = 1;
    return 1;
}
int xSemaphoreGive(SemaphoreHandle_t handle)
{
    assert(handle != NULL && mutex_locked);
    mutex_locked = 0;
    give_count++;
    if (stop_after_give && give_count == stop_after_give) {
        stop_after_give = 0;
        remote_state_request_stop();
    }
    return 1;
}

static remote_snapshot_t snapshot(void)
{
    remote_snapshot_t state;
    remote_state_snapshot(&state, clock_ms);
    return state;
}

int64_t esp_timer_get_time(void)
{
    if (mutex_locked && press_boot_when_locked) {
        boot_level = 0;
    }
    const int action = commit_action;
    commit_action = 0;
    if (action == 1 || action == 2) {
        remote_state_request_stop();
    }
    if (action == 2) {
        assert(remote_state_take_stop_request());
        remote_snapshot_t state = snapshot();
        assert(remote_state_accept_arm(8, state.generation, 0, 0, false, clock_ms) == ESP_OK);
        state = snapshot();
        assert(remote_state_accept_control_from(8, state.generation, 60, 0, false, clock_ms) == ESP_OK);
    }
    return (int64_t)(clock_ms + commit_delay_ms + (mutex_locked ? locked_delay_ms : 0)) * 1000;
}

esp_err_t gpio_config(const gpio_config_t *config)
{
    assert(config->pin_bit_mask == (1ULL << BOARD_BOOT_BUTTON_GPIO));
    assert(config->mode == GPIO_MODE_INPUT && config->pull_up_en == GPIO_PULLUP_ENABLE);
    return ESP_OK;
}
int gpio_get_level(int gpio) { assert(gpio == BOARD_BOOT_BUTTON_GPIO); return boot_level; }

esp_err_t servo_pwm_init_flight(void)
{
    assert(!mutex_locked);
    init_calls++;
    pwm_enabled = false;
    return init_error;
}
esp_err_t servo_pwm_set_pulses_us(uint16_t left, uint16_t right)
{
    // 每次最终提交都必须受网页授权互斥锁保护，禁止第二个来源直接写 PWM。
    assert(mutex_locked);
    assert(left >= FLIGHT_SERVO_MIN_US && left <= FLIGHT_SERVO_MAX_US);
    assert(right >= FLIGHT_SERVO_MIN_US && right <= FLIGHT_SERVO_MAX_US);
    pwm_calls++;
    last_left = left;
    last_right = right;
    if (next_pwm_error != ESP_OK) {
        const esp_err_t error = next_pwm_error;
        next_pwm_error = ESP_OK;
        // 生产驱动的失败返回契约会先尝试关闭全部输出。
        pwm_enabled = false;
        return error;
    }
    pwm_enabled = true;
    return ESP_OK;
}
esp_err_t servo_pwm_stop(void)
{
    assert(!mutex_locked);
    stop_calls++;
    pwm_enabled = false;
    const esp_err_t error = next_stop_error;
    next_stop_error = ESP_OK;
    return error;
}

static const imu_mpu6050_sample_t level_sample = { .accel_z = 16384 };
static const imu_calibration_t calibration = { .ready = true };

static void feed(uint32_t sample_ms)
{
    flight_runtime_feed_imu(&level_sample, &calibration, (int64_t)sample_ms * 1000);
}
static void tick(bool physical_ready)
{
    clock_ms += FLIGHT_CONTROL_DT_MS;
    feed(clock_ms);
    flight_runtime_update(clock_ms, physical_ready, physical_ready ? "NONE" : "BATTERY_INVALID");
}

static void initialize(void)
{
    assert(remote_state_init() == ESP_OK);
    assert(flight_runtime_init(clock_ms) == ESP_OK);
    feed(clock_ms);
    flight_runtime_update(clock_ms, true, "NONE");
    assert(init_calls == 1 && pwm_calls == 0 && !pwm_enabled);
    assert(snapshot().flight_ready && !snapshot().control_armed);
}
static uint32_t authorize(int strength)
{
    remote_snapshot_t state = snapshot();
    assert(remote_state_accept_arm(7, state.generation, 0, 0, false, clock_ms) == ESP_OK);
    state = snapshot();
    assert(remote_state_accept_control_from(7, state.generation, strength, 0, false, clock_ms) == ESP_OK);
    return state.generation;
}
static void start(void)
{
    initialize();
    authorize(60);
    tick(true);
    assert(pwm_enabled && pwm_calls == 1 && flight_runtime_is_active() && flight_runtime_is_armed());
}
static void assert_stopped(void)
{
    assert(!pwm_enabled && !flight_runtime_is_active() && !flight_runtime_is_armed());
    assert(!snapshot().control_armed);
}

static void test_boot_never_starts_and_arm_is_explicit(void)
{
    initialize();
    boot_level = 0; tick(true);
    boot_level = 1; tick(true);
    assert(!pwm_enabled && pwm_calls == 0 && !flight_runtime_is_armed());
    authorize(0); tick(true);
    assert(pwm_enabled && flight_runtime_is_armed() && !flight_runtime_is_active());
    assert(last_left == FLIGHT_LEFT_CENTER_US && last_right == FLIGHT_RIGHT_CENTER_US);
    remote_state_request_stop();
    flight_runtime_service_stop(clock_ms);
    assert_stopped();
}

static void test_stop_before_sensor_io(void)
{
    start();
    const unsigned writes = pwm_calls;
    remote_state_request_stop();
    flight_runtime_service_stop(clock_ms);
    assert_stopped();
    assert(pwm_calls == writes && stop_calls == 1);
    for (int step = 0; step < 4; ++step) tick(true);
    assert_stopped();
    assert(pwm_calls == writes);
}

static void test_owner_disconnect_stops_output(void)
{
    start();
    remote_state_disconnect_controller(8);
    flight_runtime_service_stop(clock_ms);
    assert(pwm_enabled);
    remote_state_disconnect_controller(7);
    flight_runtime_service_stop(clock_ms);
    assert_stopped();
    tick(true);
    assert_stopped();
}

static void test_control_timeout_revokes_and_never_resumes(void)
{
    start();
    const uint32_t deadline = 100 + FLIGHT_REMOTE_TIMEOUT_MS;
    while (clock_ms < deadline) tick(true);
    assert(pwm_enabled);
    tick(true);
    assert_stopped();
    const unsigned writes = pwm_calls;
    for (int step = 0; step < 4; ++step) tick(true);
    assert(pwm_calls == writes);
    authorize(60); tick(true);
    assert(pwm_enabled && pwm_calls == writes + 1);
}

static void test_physical_condition_failure_revokes(void)
{
    start();
    const uint32_t generation = snapshot().generation;
    tick(false);
    assert_stopped();
    assert(snapshot().generation != generation && !snapshot().flight_ready);
    tick(true);
    assert_stopped();
    assert(snapshot().flight_ready);
    authorize(60); tick(true);
    assert(pwm_enabled);
}

static void test_driver_update_and_stop_errors_latch(void)
{
    start();
    next_pwm_error = ESP_FAIL;
    tick(true);
    assert_stopped();
    assert(flight_runtime_has_driver_fault() && !snapshot().flight_ready);
    for (int step = 0; step < 4; ++step) tick(true);
    assert_stopped();
    remote_snapshot_t state = snapshot();
    assert(remote_state_accept_arm(7, state.generation, 0, 0, false, clock_ms) == ESP_ERR_INVALID_STATE);
}

static void test_driver_stop_error_latches(void)
{
    start();
    next_stop_error = ESP_FAIL;
    remote_state_request_stop();
    tick(true);
    assert_stopped();
    assert(flight_runtime_has_driver_fault() && !snapshot().flight_ready);
}

static void test_boot_only_stops_current_session(void)
{
    start();
    boot_level = 0; tick(true);
    assert_stopped();
    assert(!snapshot().flight_ready);
    remote_snapshot_t state = snapshot();
    assert(remote_state_accept_arm(7, state.generation, 0, 0, false, clock_ms) == ESP_ERR_INVALID_STATE);
    boot_level = 1; tick(true);
    assert_stopped();
    assert(snapshot().flight_ready);
}

static void test_imu_staleness_and_invalid_sample_revoke(void)
{
    start();
    for (unsigned step = 0; step <= FLIGHT_IMU_MAX_AGE_MS / FLIGHT_CONTROL_DT_MS; ++step) {
        clock_ms += FLIGHT_CONTROL_DT_MS;
        flight_runtime_update(clock_ms, true, "NONE");
    }
    assert_stopped();
    tick(true);
    tick(true);
    assert_stopped();
    authorize(60); tick(true);
    assert(pwm_enabled);
    flight_runtime_invalidate_imu();
    clock_ms += FLIGHT_CONTROL_DT_MS;
    flight_runtime_update(clock_ms, true, "NONE");
    assert_stopped();
}

static void test_control_cadence_gap_with_fresh_imu_revoke(void)
{
    start();
    const uint32_t previous = clock_ms;
    feed(previous + FLIGHT_CONTROL_MAX_GAP_MS);
    clock_ms = previous + FLIGHT_CONTROL_MAX_GAP_MS + FLIGHT_CONTROL_DT_MS;
    feed(clock_ms);
    flight_runtime_update(clock_ms, true, "NONE");
    assert_stopped();
    assert(!strcmp(snapshot().flight_fault, "控制节拍超时"));
    tick(true);
    assert_stopped();
}

static void test_stop_arrives_after_snapshot_is_not_lost(void)
{
    start();
    // service_stop 当前顺序：expire、take_stop、snapshot。注入 snapshot 返回后的 STOP。
    stop_after_give = give_count + 3;
    flight_runtime_service_stop(clock_ms);
    remote_snapshot_t state = snapshot();
    assert(!state.control_armed);
    assert(remote_state_accept_arm(7, state.generation, 0, 0, false, clock_ms) == ESP_ERR_INVALID_STATE);
    flight_runtime_service_stop(clock_ms);
    assert_stopped();
}

static void test_stop_before_final_commit_prevents_old_output(void)
{
    start();
    const unsigned writes = pwm_calls;
    commit_action = 1;
    tick(true);
    assert_stopped();
    assert(pwm_calls == writes);
}

static void test_new_generation_rejects_old_computed_output(void)
{
    start();
    const unsigned writes = pwm_calls;
    const uint32_t generation = snapshot().generation;
    commit_action = 2;
    tick(true);
    assert(!pwm_enabled && pwm_calls == writes && !flight_runtime_is_active());
    assert(snapshot().generation != generation);
}

static void test_commit_time_stale_imu_revokes_authorization(void)
{
    start();
    const unsigned writes = pwm_calls;
    commit_delay_ms = FLIGHT_IMU_MAX_AGE_MS + 1;
    tick(true);
    assert_stopped();
    assert(pwm_calls == writes && !snapshot().flight_ready);
    commit_delay_ms = 0;
    tick(true);
    assert_stopped();
    assert(pwm_calls == writes);
}

static void test_imu_expires_while_acquiring_output_lock(void)
{
    start();
    const unsigned writes = pwm_calls;
    locked_delay_ms = FLIGHT_IMU_MAX_AGE_MS + 1;
    tick(true);
    assert_stopped();
    assert(pwm_calls == writes && !snapshot().flight_ready && !mutex_locked);
    locked_delay_ms = 0;
    tick(true);
    assert_stopped();
}

static void test_boot_pressed_at_final_commit_stops(void)
{
    start();
    const unsigned writes = pwm_calls;
    press_boot_when_locked = true;
    tick(true);
    assert_stopped();
    assert(pwm_calls == writes && !snapshot().flight_ready && !mutex_locked);
    press_boot_when_locked = false;
    boot_level = 1;
    tick(true);
    assert_stopped();
}

static void test_short_imu_errors_preserve_authorization(void)
{
    start();
    const uint32_t generation = snapshot().generation;
    for (unsigned error = 1; error < FLIGHT_IMU_ERROR_CONFIRM_SAMPLES; ++error) {
        clock_ms += FLIGHT_CONTROL_DT_MS;
        assert(flight_runtime_note_imu_failure(clock_ms));
        flight_runtime_update(clock_ms, true, "NONE");
        assert(pwm_enabled && snapshot().control_armed);
        assert(snapshot().generation == generation);
    }
    tick(true);
    assert(pwm_enabled && snapshot().generation == generation && stop_calls == 0);
    // 成功读数清除连续错误计数，另一组孤立漏采不会累积为持续故障。
    clock_ms += FLIGHT_CONTROL_DT_MS;
    assert(flight_runtime_note_imu_failure(clock_ms));
    flight_runtime_update(clock_ms, true, "NONE");
    assert(pwm_enabled && snapshot().control_armed);
}

static void test_persistent_imu_errors_stop_without_auto_resume(void)
{
    start();
    for (unsigned error = 1; error <= FLIGHT_IMU_ERROR_CONFIRM_SAMPLES; ++error) {
        clock_ms += FLIGHT_CONTROL_DT_MS;
        const bool healthy = flight_runtime_note_imu_failure(clock_ms);
        assert(healthy == (error < FLIGHT_IMU_ERROR_CONFIRM_SAMPLES));
        flight_runtime_update(clock_ms, healthy, "IMU 连续读取失败");
    }
    assert_stopped();
    assert(strstr(snapshot().last_stop_reason, "IMU") != NULL);
    tick(true);
    assert_stopped();
    assert(snapshot().flight_ready);
    authorize(60); tick(true);
    assert(pwm_enabled);
}

static void test_single_imu_error_after_long_gap_stops(void)
{
    start();
    clock_ms += FLIGHT_IMU_MAX_AGE_MS + 1;
    assert(!flight_runtime_note_imu_failure(clock_ms));
    flight_runtime_update(clock_ms, false, "IMU 数据过期");
    assert_stopped();
    tick(true);
    assert_stopped();
}

static void test_short_scheduling_gap_keeps_flight(void)
{
    start();
    const uint32_t generation = snapshot().generation;
    clock_ms += 30;
    feed(clock_ms);
    flight_runtime_update(clock_ms, true, "NONE");
    assert(pwm_enabled && snapshot().control_armed && snapshot().flight_ready);
    assert(snapshot().generation == generation && stop_calls == 0);
    commit_delay_ms = FLIGHT_IMU_MAX_AGE_MS;
    tick(true);
    assert(pwm_enabled && snapshot().control_armed);
}

static void test_joystick_pitch_reaches_final_mixer(void)
{
    initialize();
    authorize(0);
    tick(true);
    remote_snapshot_t state = snapshot();
    assert(remote_state_accept_control_axes_from(7, state.generation, 0, 0, -100, false, clock_ms) == ESP_OK);
    tick(true);
    assert(last_left == FLIGHT_LEFT_CENTER_US + FLIGHT_FALLING_LEAF_MAX_US / 2);
    assert(last_right == FLIGHT_RIGHT_CENTER_US - FLIGHT_FALLING_LEAF_MAX_US / 2);
    assert(remote_state_accept_control_axes_from(7, state.generation, 0, 0, 100, false, clock_ms) == ESP_OK);
    tick(true);
    assert(last_left == FLIGHT_LEFT_CENTER_US - FLIGHT_FALLING_LEAF_MAX_US / 2);
    assert(last_right == FLIGHT_RIGHT_CENTER_US + FLIGHT_FALLING_LEAF_MAX_US / 2);
    assert(remote_state_accept_control_axes_from(7, state.generation, 0, 0, 0, false, clock_ms) == ESP_OK);
    tick(true);
    assert(last_left == FLIGHT_LEFT_CENTER_US && last_right == FLIGHT_RIGHT_CENTER_US);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    if (!strcmp(argv[1], "boot_never_starts_and_arm_is_explicit")) test_boot_never_starts_and_arm_is_explicit();
    else if (!strcmp(argv[1], "stop_before_sensor_io")) test_stop_before_sensor_io();
    else if (!strcmp(argv[1], "owner_disconnect_stops_output")) test_owner_disconnect_stops_output();
    else if (!strcmp(argv[1], "control_timeout_revokes_and_never_resumes")) test_control_timeout_revokes_and_never_resumes();
    else if (!strcmp(argv[1], "physical_condition_failure_revokes")) test_physical_condition_failure_revokes();
    else if (!strcmp(argv[1], "driver_update_and_stop_errors_latch")) test_driver_update_and_stop_errors_latch();
    else if (!strcmp(argv[1], "driver_stop_error_latches")) test_driver_stop_error_latches();
    else if (!strcmp(argv[1], "boot_only_stops_current_session")) test_boot_only_stops_current_session();
    else if (!strcmp(argv[1], "imu_staleness_and_invalid_sample_revoke")) test_imu_staleness_and_invalid_sample_revoke();
    else if (!strcmp(argv[1], "control_cadence_gap_with_fresh_imu_revoke")) test_control_cadence_gap_with_fresh_imu_revoke();
    else if (!strcmp(argv[1], "stop_arrives_after_snapshot_is_not_lost")) test_stop_arrives_after_snapshot_is_not_lost();
    else if (!strcmp(argv[1], "stop_before_final_commit_prevents_old_output")) test_stop_before_final_commit_prevents_old_output();
    else if (!strcmp(argv[1], "new_generation_rejects_old_computed_output")) test_new_generation_rejects_old_computed_output();
    else if (!strcmp(argv[1], "commit_time_stale_imu_revokes_authorization")) test_commit_time_stale_imu_revokes_authorization();
    else if (!strcmp(argv[1], "imu_expires_while_acquiring_output_lock")) test_imu_expires_while_acquiring_output_lock();
    else if (!strcmp(argv[1], "boot_pressed_at_final_commit_stops")) test_boot_pressed_at_final_commit_stops();
    else if (!strcmp(argv[1], "short_imu_errors_preserve_authorization")) test_short_imu_errors_preserve_authorization();
    else if (!strcmp(argv[1], "persistent_imu_errors_stop_without_auto_resume")) test_persistent_imu_errors_stop_without_auto_resume();
    else if (!strcmp(argv[1], "single_imu_error_after_long_gap_stops")) test_single_imu_error_after_long_gap_stops();
    else if (!strcmp(argv[1], "short_scheduling_gap_keeps_flight")) test_short_scheduling_gap_keeps_flight();
    else if (!strcmp(argv[1], "joystick_pitch_reaches_final_mixer")) test_joystick_pitch_reaches_final_mixer();
    else return 2;
    return 0;
}
