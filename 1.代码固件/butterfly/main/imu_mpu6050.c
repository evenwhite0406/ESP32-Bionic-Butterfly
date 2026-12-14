#include "imu_mpu6050.h"

#include "board_pins.h"
#include "flight_params.h"
#include "sdkconfig.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MPU6050_I2C_ADDRESS 0x68
#define MPU6050_ALT_I2C_ADDRESS 0x69
#define MPU6050_WHO_AM_I_REGISTER 0x75
#define MPU6050_WHO_AM_I_EXPECTED 0x68
#define MPU6050_SMPLRT_DIV_REGISTER 0x19
#define MPU6050_CONFIG_REGISTER 0x1A
#define MPU6050_GYRO_CONFIG_REGISTER 0x1B
#define MPU6050_ACCEL_CONFIG_REGISTER 0x1C
#define MPU6050_ACCEL_XOUT_H_REGISTER 0x3B
#define MPU6050_PWR_MGMT_1_REGISTER 0x6B
#define MPU6050_I2C_TIMEOUT_MS 100
#ifdef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
#define MPU6050_SAMPLE_DIVIDER FLIGHT_MPU_SAMPLE_DIVIDER
#define MPU6050_SAMPLE_TIMEOUT_MS FLIGHT_MPU_READ_TIMEOUT_MS
#else
#define MPU6050_SAMPLE_DIVIDER 9U
#define MPU6050_SAMPLE_TIMEOUT_MS MPU6050_I2C_TIMEOUT_MS
#endif

static const char *TAG = "imu_mpu6050";
static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t device_handle;

static esp_err_t write_register(uint8_t address, uint8_t value)
{
    const uint8_t data[2] = {address, value};
    return i2c_master_transmit(device_handle, data, sizeof(data), MPU6050_I2C_TIMEOUT_MS);
}

static int16_t read_signed_be16(const uint8_t *data)
{
    return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

esp_err_t imu_mpu6050_init(uint8_t *who_am_i)
{
    if (who_am_i == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *who_am_i = 0;
    if (bus_handle != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    // 先把 AD0 固定为低电平，再访问地址 0x68。
    esp_err_t err = gpio_set_level(BOARD_IMU_AD0_GPIO, 0);
    if (err != ESP_OK) {
        return err;
    }

    const gpio_config_t ad0_config = {
        .pin_bit_mask = 1ULL << BOARD_IMU_AD0_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    err = gpio_config(&ad0_config);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(20));

    const i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = BOARD_IMU_SDA_GPIO,
        .scl_io_num = BOARD_IMU_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
    };
    err = i2c_new_master_bus(&bus_config, &bus_handle);
    if (err != ESP_OK) {
        return err;
    }

    // 先检查总线空闲电平和两个可能的地址，再读身份寄存器。
    ESP_LOGI(TAG, "I2C idle: SDA=%d, SCL=%d, AD0=%d",
             gpio_get_level(BOARD_IMU_SDA_GPIO),
             gpio_get_level(BOARD_IMU_SCL_GPIO),
             gpio_get_level(BOARD_IMU_AD0_GPIO));
    esp_err_t probe_68 = i2c_master_probe(bus_handle, MPU6050_I2C_ADDRESS,
                                          MPU6050_I2C_TIMEOUT_MS);
    esp_err_t probe_69 = i2c_master_probe(bus_handle, MPU6050_ALT_I2C_ADDRESS,
                                          MPU6050_I2C_TIMEOUT_MS);
    ESP_LOGI(TAG, "I2C address probe: 0x68=%s, 0x69=%s",
             esp_err_to_name(probe_68), esp_err_to_name(probe_69));
    if (probe_68 != ESP_OK) {
        if (probe_69 == ESP_OK) {
            ESP_LOGW(TAG, "AD0 is driven low, but only address 0x69 responds");
        }
        i2c_del_master_bus(bus_handle);
        bus_handle = NULL;
        return probe_68;
    }

    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_I2C_ADDRESS,
        .scl_speed_hz = 100000,
    };
    err = i2c_master_bus_add_device(bus_handle, &device_config, &device_handle);
    if (err != ESP_OK) {
        i2c_del_master_bus(bus_handle);
        bus_handle = NULL;
        return err;
    }

    const uint8_t register_address = MPU6050_WHO_AM_I_REGISTER;
    uint8_t received_id = 0;
    err = i2c_master_transmit_receive(device_handle, &register_address, 1,
                                      &received_id, 1, MPU6050_I2C_TIMEOUT_MS);
    if (err == ESP_OK) {
        *who_am_i = received_id;
        if (received_id != MPU6050_WHO_AM_I_EXPECTED) {
            err = ESP_ERR_INVALID_RESPONSE;
        }
    }

    if (err == ESP_OK) {
        // 唤醒传感器，并固定量程与低通滤波设置，便于比较原始计数。
        err = write_register(MPU6050_PWR_MGMT_1_REGISTER, 0x01);
    }
    if (err == ESP_OK) {
        err = write_register(MPU6050_GYRO_CONFIG_REGISTER, 0x00);
    }
    if (err == ESP_OK) {
        err = write_register(MPU6050_ACCEL_CONFIG_REGISTER, 0x00);
    }
    if (err == ESP_OK) {
        err = write_register(MPU6050_CONFIG_REGISTER, 0x03);
    }
    if (err == ESP_OK) {
        // DLPF 开启时采样率为 1000/(1+分频值)；正式模式 200 Hz，台架保持 100 Hz。
        err = write_register(MPU6050_SMPLRT_DIV_REGISTER, MPU6050_SAMPLE_DIVIDER);
    }
    if (err == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (err != ESP_OK) {
        i2c_master_bus_rm_device(device_handle);
        device_handle = NULL;
        i2c_del_master_bus(bus_handle);
        bus_handle = NULL;
    }
    return err;
}

esp_err_t imu_mpu6050_read(imu_mpu6050_sample_t *sample)
{
    if (sample == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (device_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    const uint8_t register_address = MPU6050_ACCEL_XOUT_H_REGISTER;
    uint8_t data[14];
    esp_err_t err = i2c_master_transmit_receive(device_handle, &register_address, 1,
                                                 data, sizeof(data), MPU6050_SAMPLE_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }

    sample->accel_x = read_signed_be16(&data[0]);
    sample->accel_y = read_signed_be16(&data[2]);
    sample->accel_z = read_signed_be16(&data[4]);
    sample->temperature = read_signed_be16(&data[6]);
    sample->gyro_x = read_signed_be16(&data[8]);
    sample->gyro_y = read_signed_be16(&data[10]);
    sample->gyro_z = read_signed_be16(&data[12]);
    return ESP_OK;
}
