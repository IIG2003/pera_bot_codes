#include "espnow_protocol.hpp"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <cstring>

namespace P = perabots::proto;

static constexpr uint32_t kUsbBaud = 921600;

namespace {

uint8_t           g_cam_mac[6]      = {};
uint8_t           g_pending_mac[6]  = {};
volatile bool     g_cam_paired      = false;
volatile bool     g_need_pair       = false;
volatile uint32_t g_last_rx_ms      = 0;
volatile uint32_t g_rx_total        = 0;
volatile uint32_t g_pair_acks       = 0;

uint8_t           g_ota_ack_buf[6]  = {};
volatile bool     g_ota_ack_ready   = false;

uint8_t           g_rx_buf[P::kMaxFrameBytes];
uint8_t           g_tx_buf[P::kMaxFrameBytes];
uint8_t           g_got_mask[(P::kMaxChunks + 7U) / 8U];
uint8_t           g_cur_fid         = 0;
bool              g_cur_active      = false; // Separate flag: every fid 0..255 is a real frame id
uint8_t           g_cur_total       = 0;
uint8_t           g_got_count       = 0;
size_t            g_cur_max_end     = 0;

volatile bool     g_frame_ready     = false;
volatile size_t   g_ready_len       = 0;
portMUX_TYPE      g_mux             = portMUX_INITIALIZER_UNLOCKED;

uint32_t          g_last_beacon_ms  = 0;

esp_err_t register_peer(const uint8_t *mac, bool encrypt) {
    if (esp_now_is_peer_exist(mac)) esp_now_del_peer(mac);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mac, 6);
    peer.ifidx   = WIFI_IF_STA;
    peer.channel = P::kEspNowChannel;
    peer.encrypt = encrypt;
    if (encrypt) memcpy(peer.lmk, P::kLmk, 16);
    return esp_now_add_peer(&peer);
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void on_espnow_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    const uint8_t *src_mac = info ? info->src_addr : nullptr;
#else
void on_espnow_recv(const uint8_t *src_mac, const uint8_t *data, int len) {
#endif
    if (!data || len < 4 || data[0] != P::kMagic0 || data[1] != P::kMagic1) return;
    g_rx_total++;

    if (data[2] == P::kPktPairAck && len >= 11 && src_mac) {
        g_pair_acks++;
        if (memcmp(data + 3, P::kPairToken, 8) == 0) {
            if (!g_cam_paired || memcmp(g_cam_mac, src_mac, 6) != 0) {
                memcpy(g_pending_mac, src_mac, 6);
                g_need_pair = true;
            }
        }
        return;
    }

    if (!g_cam_paired || !src_mac || memcmp(g_cam_mac, src_mac, 6) != 0) return;
    g_last_rx_ms = millis();

    if (data[2] == P::kPktOtaAck && len >= 6) {
        portENTER_CRITICAL_ISR(&g_mux);
        memcpy(g_ota_ack_buf, data, 6);
        g_ota_ack_ready = true;
        portEXIT_CRITICAL_ISR(&g_mux);
        return;
    }

    if (data[2] != P::kPktData || len < 8) return;

    const uint8_t  fid   = data[3];
    const uint8_t  idx   = data[4];
    const uint8_t  total = data[5];
    const uint16_t plen  = static_cast<uint16_t>(data[6]) | (static_cast<uint16_t>(data[7]) << 8);

    if (total == 0 || total > P::kMaxChunks || idx >= total) return;
    if (plen > P::kChunkPayload || static_cast<int>(8 + plen) > len) return;

    const size_t offset = static_cast<size_t>(idx) * P::kChunkPayload;
    if (offset + plen > P::kMaxFrameBytes) return;

    if (!g_cur_active || fid != g_cur_fid || total != g_cur_total) {
        g_cur_active  = true;
        g_cur_fid     = fid;
        g_cur_total   = total;
        g_got_count   = 0;
        g_cur_max_end = 0;
        memset(g_got_mask, 0, sizeof(g_got_mask));
    }

    const uint8_t bit = static_cast<uint8_t>(1U << (idx & 7U));
    if ((g_got_mask[idx >> 3] & bit) == 0) {
        memcpy(g_rx_buf + offset, data + 8, plen);
        g_got_mask[idx >> 3] |= bit;
        g_got_count++;
        if (offset + plen > g_cur_max_end) g_cur_max_end = offset + plen;
    }

    if (g_got_count == g_cur_total && g_cur_max_end > 10U) {
        portENTER_CRITICAL_ISR(&g_mux);
        if (!g_frame_ready) {
            memcpy(g_tx_buf, g_rx_buf, g_cur_max_end);
            g_ready_len   = g_cur_max_end;
            g_frame_ready = true;
        }
        portEXIT_CRITICAL_ISR(&g_mux);
        g_cur_active = false;
    }
}

} // namespace

void setup() {
    Serial.setTxBufferSize(4096);
    Serial.begin(kUsbBaud);
    delay(100);

    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.disconnect();
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(P::kEspNowChannel, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);
    WiFi.setTxPower(WIFI_POWER_17dBm);

    if (esp_now_init() == ESP_OK) {
        esp_now_set_pmk(P::kPmk);
        esp_wifi_config_espnow_rate(WIFI_IF_STA, WIFI_PHY_RATE_12M);
        esp_now_register_recv_cb(on_espnow_recv);
        register_peer(P::kBroadcastMac, false);
    }
}

void loop() {
    // Register encrypted peer in loop() — calling esp_now_add_peer inside RX ISR fails
    if (g_need_pair) {
        g_need_pair = false;
        memcpy(g_cam_mac, g_pending_mac, 6);
        g_cam_paired = (register_peer(g_cam_mac, true) == ESP_OK);
        g_last_rx_ms = millis();
    }

    // Beacon only while unpaired/idle so broadcasts never collide with incoming video
    const uint32_t now = millis();
    if ((!g_cam_paired || (now - g_last_rx_ms) > 2500U) && (now - g_last_beacon_ms) >= 500U) {
        g_last_beacon_ms = now;
        uint8_t beacon[11] = {P::kMagic0, P::kMagic1, P::kPktBeacon};
        memcpy(beacon + 3, P::kPairToken, 8);
        const esp_err_t rc = esp_now_send(P::kBroadcastMac, beacon, sizeof(beacon));
        if (!g_cam_paired) {
            Serial.printf("[DONGLE] beacon rc=%d paired=%d acks=%lu rx=%lu\n",
                          static_cast<int>(rc), g_cam_paired ? 1 : 0,
                          static_cast<unsigned long>(g_pair_acks),
                          static_cast<unsigned long>(g_rx_total));
        }
    }

    static uint8_t  s_ota_buf[250];
    static int      s_ota_state = 0;
    static uint16_t s_ota_need  = 0;
    static uint16_t s_ota_pos   = 0;

    // Bounded USB RX drain (max 512 bytes per loop)
    for (int n = 0; n < 512 && Serial.available(); ++n) {
        const uint8_t b = static_cast<uint8_t>(Serial.read());
        if (s_ota_state == 0) {
            if (b == P::kMagic0) {
                s_ota_buf[0] = b;
                s_ota_state  = 1;
            } else if (g_cam_paired) {
                const uint8_t pkt[4] = {P::kMagic0, P::kMagic1, P::kPktCmd, b};
                esp_now_send(g_cam_mac, pkt, sizeof(pkt));
            }
        } else if (s_ota_state == 1) {
            if (b == P::kMagic1) {
                s_ota_buf[1] = b;
                s_ota_state  = 2;
            } else {
                if (g_cam_paired) {
                    const uint8_t pkt1[4] = {P::kMagic0, P::kMagic1, P::kPktCmd, P::kMagic0};
                    esp_now_send(g_cam_mac, pkt1, sizeof(pkt1));
                    const uint8_t pkt2[4] = {P::kMagic0, P::kMagic1, P::kPktCmd, b};
                    esp_now_send(g_cam_mac, pkt2, sizeof(pkt2));
                }
                s_ota_state = 0;
            }
        } else if (s_ota_state == 2) {
            if (b == P::kPktOtaReq) {
                s_ota_buf[2] = b;
                s_ota_pos    = 3;
                s_ota_state  = 3;
            } else {
                s_ota_state = 0;
            }
        } else if (s_ota_state == 3) {
            s_ota_buf[s_ota_pos++] = b;
            if (s_ota_pos == 6) {
                s_ota_need = static_cast<uint16_t>(s_ota_buf[4]) | (static_cast<uint16_t>(s_ota_buf[5]) << 8);
                if (s_ota_need > 240U) {
                    s_ota_state = 0;
                } else if (s_ota_need == 0U) {
                    esp_now_send(g_cam_paired ? g_cam_mac : P::kBroadcastMac, s_ota_buf, 6);
                    s_ota_state = 0;
                } else {
                    s_ota_state = 4;
                }
            }
        } else if (s_ota_state == 4) {
            s_ota_buf[s_ota_pos++] = b;
            if (s_ota_pos >= static_cast<uint16_t>(6 + s_ota_need)) {
                esp_now_send(g_cam_paired ? g_cam_mac : P::kBroadcastMac, s_ota_buf, s_ota_pos);
                s_ota_state = 0;
            }
        }
    }

    if (g_ota_ack_ready) {
        uint8_t ack[6];
        portENTER_CRITICAL(&g_mux);
        memcpy(ack, g_ota_ack_buf, 6);
        g_ota_ack_ready = false;
        portEXIT_CRITICAL(&g_mux);
        Serial.write(ack, 6);
    }

    if (g_frame_ready) {
        size_t n = 0;
        portENTER_CRITICAL(&g_mux);
        n = g_ready_len;
        portEXIT_CRITICAL(&g_mux);

        if (n > 0) Serial.write(g_tx_buf, n);

        portENTER_CRITICAL(&g_mux);
        g_frame_ready = false;
        g_ready_len   = 0;
        portEXIT_CRITICAL(&g_mux);
    } else {
        delay(1);
    }
}
