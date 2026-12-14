#include "wifi_ap.h"

#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "lwip/ip4_addr.h"
#include "nvs_flash.h"
#include "remote_state.h"

#define AP_CHANNEL 1
#define AP_MAX_CLIENTS 1

static const char *TAG = "wifi_ap";
static char ap_ssid[32];
static atomic_bool client_connected;

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    (void)data;
    if (id == WIFI_EVENT_AP_STACONNECTED) {
        atomic_store(&client_connected, true);
        ESP_LOGI(TAG, "手机已连接飞控热点");
    } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
        atomic_store(&client_connected, false);
        remote_state_disconnect_all();
        ESP_LOGI(TAG, "手机已离开飞控热点");
    }
}

esp_err_t wifi_ap_start(void)
{
    const char *password = CONFIG_BUTTERFLY_AP_PASSWORD;
    const size_t password_len = strlen(password);
    if (password_len < 8 || password_len > 63) {
        ESP_LOGE(TAG, "热点密码长度必须为 8 到 63 字节");
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        // NVS 分区写满或格式升级时自动擦除重建，避免热点永久无法启动。
        ESP_LOGW(TAG, "NVS 分区需重新初始化，正在擦除重建");
        err = nvs_flash_erase();
        if (err == ESP_OK) {
            err = nvs_flash_init();
        }
    }
    if (err != ESP_OK) {
        return err;
    }
    err = esp_netif_init();
    if (err != ESP_OK) {
        return err;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK) {
        return err;
    }

    esp_netif_t *ap = esp_netif_create_default_wifi_ap();
    if (ap == NULL) {
        return ESP_FAIL;
    }

    // 固定热点地址，手机无需依赖串口日志查找 IP。
    err = esp_netif_dhcps_stop(ap);
    if (err != ESP_OK && err != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED) {
        return err;
    }
    esp_netif_ip_info_t ip = {0};
    IP4_ADDR(&ip.ip, 192, 168, 4, 1);
    IP4_ADDR(&ip.gw, 192, 168, 4, 1);
    IP4_ADDR(&ip.netmask, 255, 255, 255, 0);
    err = esp_netif_set_ip_info(ap, &ip);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_netif_dhcps_start(ap);
    if (err != ESP_OK) {
        return err;
    }

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&init);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL);
    if (err != ESP_OK) {
        return err;
    }
    uint8_t mac[6];
    err = esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    if (err != ESP_OK) {
        return err;
    }
    snprintf(ap_ssid, sizeof(ap_ssid), "Butterfly-FC-%02X%02X", mac[4], mac[5]);

    wifi_config_t config = {0};
    memcpy(config.ap.ssid, ap_ssid, strlen(ap_ssid));
    config.ap.ssid_len = strlen(ap_ssid);
    memcpy(config.ap.password, password, password_len);
    config.ap.channel = AP_CHANNEL;
    config.ap.max_connection = AP_MAX_CLIENTS;
    config.ap.authmode = WIFI_AUTH_WPA2_PSK;
    config.ap.pmf_cfg.capable = true;

    err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_wifi_set_mode(WIFI_MODE_AP);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_wifi_set_config(WIFI_IF_AP, &config);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_wifi_start();
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "飞控热点 %s 已启动，网页地址 http://192.168.4.1", ap_ssid);
    }
    return err;
}

bool wifi_ap_has_client(void)
{
    return atomic_load(&client_connected);
}

const char *wifi_ap_get_ssid(void)
{
    return ap_ssid;
}
