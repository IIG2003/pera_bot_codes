#pragma once
#include <cstddef>
#include <cstdint>
#include "esp_system.h"
#include "esp_wifi.h"

#define ESP_NOW_ETH_ALEN        6
#define ESP_NOW_KEY_LEN         16
#define ESP_NOW_MAX_DATA_LEN    250
#define ESP_ERR_ESPNOW_BASE     0x3066
#define ESP_ERR_ESPNOW_NOT_INIT (ESP_ERR_ESPNOW_BASE + 1)
#define ESP_ERR_ESPNOW_ARG      (ESP_ERR_ESPNOW_BASE + 2)
#define ESP_ERR_ESPNOW_NO_MEM   (ESP_ERR_ESPNOW_BASE + 3)
#define ESP_ERR_ESPNOW_FULL     (ESP_ERR_ESPNOW_BASE + 4)
#define ESP_ERR_ESPNOW_NOT_FOUND (ESP_ERR_ESPNOW_BASE + 5)

typedef enum { ESP_NOW_SEND_SUCCESS = 0, ESP_NOW_SEND_FAIL } esp_now_send_status_t;

struct esp_now_peer_info_t {
    uint8_t          peer_addr[ESP_NOW_ETH_ALEN];
    uint8_t          lmk[ESP_NOW_KEY_LEN];
    uint8_t          channel;
    wifi_interface_t ifidx;
    bool             encrypt;
    void            *priv;
};

struct esp_now_recv_info_t {
    uint8_t            *src_addr;
    uint8_t            *des_addr;
    wifi_pkt_rx_ctrl_t *rx_ctrl;
};

typedef void (*esp_now_recv_cb_t)(const esp_now_recv_info_t *info, const uint8_t *data, int len);
typedef void (*esp_now_send_cb_t)(const wifi_tx_info_t *info, esp_now_send_status_t status);

esp_err_t esp_now_init();
esp_err_t esp_now_deinit();
esp_err_t esp_now_set_pmk(const uint8_t *pmk);
esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t cb);
esp_err_t esp_now_register_send_cb(esp_now_send_cb_t cb);
esp_err_t esp_now_add_peer(const esp_now_peer_info_t *peer);
esp_err_t esp_now_del_peer(const uint8_t *addr);
bool      esp_now_is_peer_exist(const uint8_t *addr);
esp_err_t esp_now_send(const uint8_t *addr, const uint8_t *data, size_t len);
