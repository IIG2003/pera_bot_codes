#pragma once
#include <cstdint>
#include "esp_system.h"

typedef enum { WIFI_PS_NONE = 0, WIFI_PS_MIN_MODEM, WIFI_PS_MAX_MODEM } wifi_ps_type_t;
typedef enum { WIFI_IF_STA = 0, WIFI_IF_AP } wifi_interface_t;
typedef enum { WIFI_SECOND_CHAN_NONE = 0, WIFI_SECOND_CHAN_ABOVE, WIFI_SECOND_CHAN_BELOW } wifi_second_chan_t;
// Values = air rate in Mbps (the air simulator uses them for airtime)
typedef enum {
    WIFI_PHY_RATE_1M_L = 1, WIFI_PHY_RATE_2M_L = 2, WIFI_PHY_RATE_6M = 6, WIFI_PHY_RATE_9M = 9,
    WIFI_PHY_RATE_12M = 12, WIFI_PHY_RATE_18M = 18, WIFI_PHY_RATE_24M = 24, WIFI_PHY_RATE_54M = 54,
} wifi_phy_rate_t;

struct wifi_pkt_rx_ctrl_t {
    signed   rssi : 8;
    unsigned rate : 5;
    unsigned channel : 4;
};
struct wifi_tx_info_t {
    const uint8_t *des_addr;
};

esp_err_t esp_wifi_set_ps(wifi_ps_type_t type);
esp_err_t esp_wifi_set_promiscuous(bool en);
esp_err_t esp_wifi_set_channel(uint8_t primary, wifi_second_chan_t second);
esp_err_t esp_wifi_config_espnow_rate(wifi_interface_t ifx, wifi_phy_rate_t rate);
