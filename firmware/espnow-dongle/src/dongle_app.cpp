#include "espnow_protocol.hpp"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <atomic>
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

// Diagnostics: printed once per second as "@D{json}\n" between frames (Studio parses it)
volatile uint32_t g_dg_chunks       = 0; // Video chunks received from the paired cam
volatile uint32_t g_dg_frames_ok    = 0; // Frames fully reassembled
volatile uint32_t g_dg_incomplete   = 0; // Frames abandoned with chunks missing (RF loss)
volatile uint32_t g_dg_busy_drop    = 0; // Complete frames dropped: USB still writing the last one
volatile uint32_t g_dg_foreign      = 0; // Packets from an unpaired / other MAC
volatile int      g_dg_rssi         = 0; // dBm of the last packet from the cam
uint32_t          g_dg_usb_frames   = 0; // Frames written to USB
uint32_t          g_dg_usb_bytes    = 0;
uint32_t          g_dg_usb_us_max   = 0; // Longest Serial.write of a frame in the last second
uint32_t          g_dg_pairs        = 0;
uint32_t          g_dg_beacons      = 0;
uint32_t          g_dg_last_ms      = 0;
uint32_t          g_dg_cmd_ok       = 0; // Commands MAC-ACKed by the cam
uint32_t          g_dg_cmd_fail     = 0; // Commands lost after all retries
volatile uint32_t g_dg_telem        = 0; // Telemetry packets received

// Cam telemetry (kPktTelem) -> printed as "@T{...}\n" between frames. A queue, not one slot: the
// 20 Hz encoder lines arrive while loop() is busy writing a ~65 ms video frame to USB.
struct TelemMsg { uint8_t len; char buf[P::kChunkPayload]; };
TelemMsg          g_telem_q[8];
volatile uint8_t  g_telem_head = 0, g_telem_tail = 0;

// Send-completion tracking (same scheme as the cam): every send goes through tx()
std::atomic<uint32_t> g_tx_issued{0};
std::atomic<uint32_t> g_tx_completed{0};
volatile bool         g_tx_ok_ring[8] = {};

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
bool              g_espnow_ok       = false;
uint32_t          g_espnow_retry_ms = 0;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
void on_sent(const wifi_tx_info_t *, esp_now_send_status_t status) {
#else
void on_sent(const uint8_t *, esp_now_send_status_t status) {
#endif
    const uint32_t n = g_tx_completed.load(std::memory_order_relaxed) + 1U;
    g_tx_ok_ring[n & 7U] = (status == ESP_NOW_SEND_SUCCESS);
    g_tx_completed.store(n, std::memory_order_release);
}

uint32_t tx(const uint8_t *mac, const uint8_t *data, size_t len) {
    if (esp_now_send(mac, data, len) != ESP_OK) return 0;
    return g_tx_issued.fetch_add(1, std::memory_order_relaxed) + 1U;
}

// Unicast with confirmation: retries until the cam's radio MAC-ACKs it (3 tries, <= ~30 ms).
// Commands used to be sent once with the result ignored, so at weak RSSI a Flash / Resolution /
// WB click could vanish silently.
bool tx_reliable(const uint8_t *mac, const uint8_t *data, size_t len) {
    for (int attempt = 0; attempt < 3; ++attempt) {
        const uint32_t seq = tx(mac, data, len);
        if (seq == 0) { delay(1); continue; }
        const uint32_t t0 = micros();
        bool done = false;
        while (!(done = static_cast<int32_t>(g_tx_completed.load(std::memory_order_acquire) - seq) >= 0) &&
               (micros() - t0) < 10000U) {
            delayMicroseconds(50);
        }
        if (done && g_tx_ok_ring[seq & 7U]) { ++g_dg_cmd_ok; return true; }
    }
    ++g_dg_cmd_fail;
    return false;
}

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
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    if (info && info->rx_ctrl) g_dg_rssi = info->rx_ctrl->rssi;
#endif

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

    if (!g_cam_paired || !src_mac || memcmp(g_cam_mac, src_mac, 6) != 0) {
        g_dg_foreign = g_dg_foreign + 1;
        return;
    }
    g_last_rx_ms = millis();

    if (data[2] == P::kPktOtaAck && len >= 6) {
        portENTER_CRITICAL_ISR(&g_mux);
        memcpy(g_ota_ack_buf, data, 6);
        g_ota_ack_ready = true;
        portEXIT_CRITICAL_ISR(&g_mux);
        return;
    }

    if (data[2] == P::kPktTelem && len >= 4) {
        const size_t n = data[3];
        if (n > 0 && n <= P::kChunkPayload && static_cast<int>(4 + n) <= len) {
            portENTER_CRITICAL_ISR(&g_mux);
            const uint8_t h = g_telem_head, nh = static_cast<uint8_t>((h + 1U) & 7U);
            if (nh != g_telem_tail) {
                g_telem_q[h].len = static_cast<uint8_t>(n);
                memcpy(g_telem_q[h].buf, data + 4, n);
                g_telem_head = nh;
            }
            portEXIT_CRITICAL_ISR(&g_mux);
            g_dg_telem = g_dg_telem + 1;
        }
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

    g_dg_chunks = g_dg_chunks + 1;
    if (!g_cur_active || fid != g_cur_fid || total != g_cur_total) {
        if (g_cur_active && g_got_count < g_cur_total) g_dg_incomplete = g_dg_incomplete + 1;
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
        g_dg_frames_ok = g_dg_frames_ok + 1;
        if (!g_frame_ready) {
            memcpy(g_tx_buf, g_rx_buf, g_cur_max_end);
            g_ready_len   = g_cur_max_end;
            g_frame_ready = true;
        } else {
            g_dg_busy_drop = g_dg_busy_drop + 1;
        }
        portEXIT_CRITICAL_ISR(&g_mux);
        g_cur_active = false;
    }
}

} // namespace

// ESP-NOW bring-up; retried from loop() every 2 s if it fails (instead of a dongle that is
// silently dead until someone power-cycles it)
void start_espnow() {
    if (esp_now_init() == ESP_OK) {
        esp_now_set_pmk(P::kPmk);
        esp_wifi_config_espnow_rate(WIFI_IF_STA, WIFI_PHY_RATE_6M); // Match cam: more RF margin
        esp_now_register_recv_cb(on_espnow_recv);
        esp_now_register_send_cb(on_sent);
        g_espnow_ok = (register_peer(P::kBroadcastMac, false) == ESP_OK);
    }
    if (!g_espnow_ok) {
        esp_now_deinit();
        Serial.println("[DONGLE] ESP-NOW init failed - retrying in 2 s");
    }
}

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

    start_espnow();
}

void loop() {
    if (!g_espnow_ok) {
        if (millis() - g_espnow_retry_ms >= 2000U) {
            g_espnow_retry_ms = millis();
            start_espnow();
        }
        delay(10);
        return;
    }
    // Register encrypted peer in loop() — calling esp_now_add_peer inside RX ISR fails
    if (g_need_pair) {
        g_need_pair = false;
        memcpy(g_cam_mac, g_pending_mac, 6);
        g_cam_paired = (register_peer(g_cam_mac, true) == ESP_OK);
        g_last_rx_ms = millis();
        ++g_dg_pairs;
    }

    // Beacon only while unpaired/idle so broadcasts never collide with incoming video
    const uint32_t now = millis();
    // Re-beacon after 1 s of silence (was 2.5 s): the cam re-acquires quickly after an RF fade/reboot
    if ((!g_cam_paired || (now - g_last_rx_ms) > 1000U) && (now - g_last_beacon_ms) >= 500U) {
        g_last_beacon_ms = now;
        uint8_t beacon[11] = {P::kMagic0, P::kMagic1, P::kPktBeacon};
        memcpy(beacon + 3, P::kPairToken, 8);
        const esp_err_t rc = (tx(P::kBroadcastMac, beacon, sizeof(beacon)) != 0) ? ESP_OK : ESP_FAIL;
        ++g_dg_beacons;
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
                (void)tx_reliable(g_cam_mac, pkt, sizeof(pkt));
            }
        } else if (s_ota_state == 1) {
            if (b == P::kMagic1) {
                s_ota_buf[1] = b;
                s_ota_state  = 2;
            } else {
                if (g_cam_paired) {
                    const uint8_t pkt1[4] = {P::kMagic0, P::kMagic1, P::kPktCmd, P::kMagic0};
                    (void)tx_reliable(g_cam_mac, pkt1, sizeof(pkt1));
                    const uint8_t pkt2[4] = {P::kMagic0, P::kMagic1, P::kPktCmd, b};
                    (void)tx_reliable(g_cam_mac, pkt2, sizeof(pkt2));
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
                    (void)tx(g_cam_paired ? g_cam_mac : P::kBroadcastMac, s_ota_buf, 6);
                    s_ota_state = 0;
                } else {
                    s_ota_state = 4;
                }
            }
        } else if (s_ota_state == 4) {
            s_ota_buf[s_ota_pos++] = b;
            if (s_ota_pos >= static_cast<uint16_t>(6 + s_ota_need)) {
                (void)tx(g_cam_paired ? g_cam_mac : P::kBroadcastMac, s_ota_buf, s_ota_pos);
                s_ota_state = 0;
            }
        }
    }

    // 1 Hz diagnostics line. Written between frames (same loop), so it never splits a frame.
    if (now - g_dg_last_ms >= 1000U) {
        g_dg_last_ms = now;
        Serial.printf("@D{\"up\":%lu,\"paired\":%d,\"rxage\":%lu,\"rssi\":%d,\"rx\":%lu,\"chunks\":%lu,"
                      "\"fok\":%lu,\"finc\":%lu,\"fbusy\":%lu,\"foreign\":%lu,\"usbf\":%lu,\"usbb\":%lu,"
                      "\"usbmax\":%lu,\"pairs\":%lu,\"bcn\":%lu,\"packs\":%lu,\"heap\":%u,"
                      "\"cmdok\":%lu,\"cmdfail\":%lu,\"telem\":%lu}\n",
                      static_cast<unsigned long>(now / 1000U), g_cam_paired ? 1 : 0,
                      static_cast<unsigned long>(now - g_last_rx_ms), g_dg_rssi,
                      static_cast<unsigned long>(g_rx_total), static_cast<unsigned long>(g_dg_chunks),
                      static_cast<unsigned long>(g_dg_frames_ok), static_cast<unsigned long>(g_dg_incomplete),
                      static_cast<unsigned long>(g_dg_busy_drop), static_cast<unsigned long>(g_dg_foreign),
                      static_cast<unsigned long>(g_dg_usb_frames), static_cast<unsigned long>(g_dg_usb_bytes),
                      static_cast<unsigned long>(g_dg_usb_us_max), static_cast<unsigned long>(g_dg_pairs),
                      static_cast<unsigned long>(g_dg_beacons), static_cast<unsigned long>(g_pair_acks),
                      static_cast<unsigned>(ESP.getFreeHeap()),
                      static_cast<unsigned long>(g_dg_cmd_ok), static_cast<unsigned long>(g_dg_cmd_fail),
                      static_cast<unsigned long>(g_dg_telem));
        g_dg_usb_us_max = 0;
    }

    while (g_telem_tail != g_telem_head) {
        char t[P::kChunkPayload];
        size_t n = 0;
        portENTER_CRITICAL(&g_mux);
        const uint8_t tl = g_telem_tail;
        n = g_telem_q[tl].len;
        memcpy(t, g_telem_q[tl].buf, n);
        g_telem_tail = static_cast<uint8_t>((tl + 1U) & 7U);
        portEXIT_CRITICAL(&g_mux);
        Serial.write(reinterpret_cast<const uint8_t *>("@T"), 2);
        Serial.write(reinterpret_cast<const uint8_t *>(t), n);
        Serial.write('\n');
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

        if (n > 0) {
            const uint32_t t0 = micros();
            Serial.write(g_tx_buf, n);
            const uint32_t dt = micros() - t0;
            if (dt > g_dg_usb_us_max) g_dg_usb_us_max = dt;
            ++g_dg_usb_frames;
            g_dg_usb_bytes += n;
        }

        portENTER_CRITICAL(&g_mux);
        g_frame_ready = false;
        g_ready_len   = 0;
        portEXIT_CRITICAL(&g_mux);
    } else {
        delay(1);
    }
}
