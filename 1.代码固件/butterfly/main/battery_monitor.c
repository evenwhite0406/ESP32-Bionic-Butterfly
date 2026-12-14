#include "battery_monitor.h"

#include "board_pins.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"

#define BATTERY_ADC_ATTEN ADC_ATTEN_DB_12
#define BATTERY_DIVIDER_RATIO 4
#define BATTERY_SAMPLE_COUNT 16

static adc_oneshot_unit_handle_t adc_handle;
static adc_cali_handle_t calibration_handle;
static adc_channel_t battery_channel;
static bool step_discarded_first;
static int step_raw_sum;
static int step_sample_count;

esp_err_t battery_monitor_init(void)
{
    if (adc_handle != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    adc_unit_t unit;
    esp_err_t err = adc_oneshot_io_to_channel(BOARD_BATTERY_ADC_GPIO, &unit, &battery_channel);
    if (err != ESP_OK) {
        return err;
    }
    if (unit != ADC_UNIT_1) {
        return ESP_ERR_INVALID_ARG;
    }

    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1,
    };
    err = adc_oneshot_new_unit(&unit_config, &adc_handle);
    if (err != ESP_OK) {
        return err;
    }

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = BATTERY_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    err = adc_oneshot_config_channel(adc_handle, battery_channel, &channel_config);
    if (err != ESP_OK) {
        adc_oneshot_del_unit(adc_handle);
        adc_handle = NULL;
        return err;
    }

    adc_cali_curve_fitting_config_t calibration_config = {
        .unit_id = ADC_UNIT_1,
        .chan = battery_channel,
        .atten = BATTERY_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    err = adc_cali_create_scheme_curve_fitting(&calibration_config, &calibration_handle);
    if (err != ESP_OK) {
        adc_oneshot_del_unit(adc_handle);
        adc_handle = NULL;
    }
    return err;
}

esp_err_t battery_monitor_read(battery_sample_t *sample)
{
    if (sample == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (adc_handle == NULL || calibration_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    // 高阻分压输入先舍弃一次转换，再对多次读数求平均。
    int ignored_raw;
    esp_err_t err = adc_oneshot_read(adc_handle, battery_channel, &ignored_raw);
    if (err != ESP_OK) {
        return err;
    }

    int raw_sum = 0;
    for (int i = 0; i < BATTERY_SAMPLE_COUNT; ++i) {
        int raw;
        err = adc_oneshot_read(adc_handle, battery_channel, &raw);
        if (err != ESP_OK) {
            return err;
        }
        raw_sum += raw;
    }

    int averaged_raw = raw_sum / BATTERY_SAMPLE_COUNT;
    int adc_mv;
    err = adc_cali_raw_to_voltage(calibration_handle, averaged_raw, &adc_mv);
    if (err != ESP_OK) {
        return err;
    }

    sample->adc_raw = averaged_raw;
    sample->adc_mv = adc_mv;
    sample->battery_mv = adc_mv * BATTERY_DIVIDER_RATIO;
    return ESP_OK;
}

esp_err_t battery_monitor_step(battery_sample_t *sample, bool *ready)
{
    if (sample == NULL || ready == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *ready = false;
    if (adc_handle == NULL || calibration_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    int raw = 0;
    esp_err_t err = adc_oneshot_read(adc_handle, battery_channel, &raw);
    if (err != ESP_OK) {
        step_discarded_first = false;
        step_raw_sum = 0;
        step_sample_count = 0;
        return err;
    }
    if (!step_discarded_first) {
        // 首次或异常恢复后舍弃第一笔高阻采样。
        step_discarded_first = true;
        return ESP_OK;
    }

    step_raw_sum += raw;
    step_sample_count++;
    if (step_sample_count < BATTERY_SAMPLE_COUNT) {
        return ESP_OK;
    }

    int averaged_raw = step_raw_sum / BATTERY_SAMPLE_COUNT;
    step_raw_sum = 0;
    step_sample_count = 0;

    int adc_mv = 0;
    err = adc_cali_raw_to_voltage(calibration_handle, averaged_raw, &adc_mv);
    if (err != ESP_OK) {
        return err;
    }

    sample->adc_raw = averaged_raw;
    sample->adc_mv = adc_mv;
    sample->battery_mv = adc_mv * BATTERY_DIVIDER_RATIO;
    *ready = true;
    return ESP_OK;
}
