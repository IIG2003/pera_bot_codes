#include "espnow_ota.hpp"
#include "espnow_protocol.hpp"

#include <Arduino.h>
#include <WiFi.h>
#include <Update.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <atomic>
#include <cstring>

namespace perabots::wireless {

namespace P = perabots::proto;

namespace {

StatusMsgFn       g_msg_cb         = nullptr;
uint8_t           g_dongle_mac[6]  = {};
uint8_t           g_pending_mac[6] = {};
volatile bool     g_paired         = false;
volatile bool     g_need_pair      = false;
volatile bool     g_send_pair_ack  = false;
volatile uint32_t g_last_link_ms   = 0;
// Command bytes from the dongle: a ring, not a single slot. Multi-byte lines ("!MOT,w\n") arrive
// within milliseconds while the camera loop may be busy sending a frame; one slot kept only the
// last byte.
volatile uint8_t  g_cmd_ring[64]   = {};
volatile uint8_t  g_cmd_head       = 0;   // Written by the Wi-Fi callback
volatile uint8_t  g_cmd_tail       = 0;   // Read by loop()
uint8_t           g_frame_id       = 0;

// Send-completion tracking. Every esp_now_send() from this module goes through tx(), which
// numbers it; on_sent() completes them in the same order. A video chunk waits for ITS OWN
// callback, so a late callback from a PAIR_ACK broadcast or OTA ack can't mark it delivered.
std::atomic<uint32_t> g_tx_issued{0};
std::atomic<uint32_t> g_tx_completed{0};
volatile bool         g_tx_ok_ring[8]  = {};
uint8_t               g_frame_fail_streak = 0; // Whole frames lost in a row (link really down)

// Diagnostics counters (see Stats in the header)
uint32_t          g_st_frames_ok = 0, g_st_frames_fail = 0, g_st_retries = 0, g_st_timeouts = 0;
uint32_t          g_st_pairs = 0;
volatile uint32_t g_st_beacons = 0, g_st_cmds = 0;
volatile int      g_st_rssi = 0;

volatile bool     g_ota_active     = false;
uint32_t          g_ota_last_ms    = 0;
uint8_t           g_ota_target     = 0;
uint16_t          g_ota_esp_seq    = 0;
uint32_t          g_ota_esp_crc    = 0;
uint32_t          g_ota_esp_exp    = 0;

uint8_t           g_ota_rx_buf[256] = {};
volatile int      g_ota_rx_len      = 0;
volatile bool     g_ota_rx_ready    = false;
portMUX_TYPE      g_ota_mux         = portMUX_INITIALIZER_UNLOCKED;

void notify(const char *s) {
    if (g_msg_cb) g_msg_cb(s);
}

void register_peer(const uint8_t *mac, bool encrypt) {
    if (esp_now_is_peer_exist(mac)) esp_now_del_peer(mac);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mac, 6);
    peer.ifidx   = WIFI_IF_STA;
    peer.channel = P::kEspNowChannel;
    peer.encrypt = encrypt;
    if (encrypt) memcpy(peer.lmk, P::kLmk, 16);
    esp_now_add_peer(&peer);
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
void on_sent(const wifi_tx_info_t *, esp_now_send_status_t status) {
#else
void on_sent(const uint8_t *, esp_now_send_status_t status) {
#endif
    const uint32_t n = g_tx_completed.load(std::memory_order_relaxed) + 1U;
    g_tx_ok_ring[n & 7U] = (status == ESP_NOW_SEND_SUCCESS);
    g_tx_completed.store(n, std::memory_order_release);
}

// Returns the send's sequence number, or 0 if esp_now_send() refused it (no callback will come)
uint32_t tx(const uint8_t *mac, const uint8_t *data, size_t len) {
    if (esp_now_send(mac, data, len) != ESP_OK) return 0;
    return g_tx_issued.fetch_add(1, std::memory_order_relaxed) + 1U;
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    const uint8_t *src_mac = info ? info->src_addr : nullptr;
#else
void on_recv(const uint8_t *src_mac, const uint8_t *data, int len) {
#endif
    if (!data || len < 4 || data[0] != P::kMagic0 || data[1] != P::kMagic1) return;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    if (info && info->rx_ctrl) g_st_rssi = info->rx_ctrl->rssi;
#endif

    if (data[2] == P::kPktBeacon && len >= 11 && src_mac) {
        if (memcmp(data + 3, P::kPairToken, 8) != 0) return;
        if (!g_paired || memcmp(g_dongle_mac, src_mac, 6) != 0) {
            memcpy(g_pending_mac, src_mac, 6);
            g_need_pair = true;
        }
        g_send_pair_ack = true;
        g_last_link_ms  = millis();
        g_frame_fail_streak = 0;
        g_st_beacons = g_st_beacons + 1; // Dongle is alive & asking: try ESP-NOW video again
    } else if (data[2] == P::kPktCmd) {
        if (!g_paired || !src_mac || memcmp(g_dongle_mac, src_mac, 6) != 0) return;
        const uint8_t h = g_cmd_head, nh = static_cast<uint8_t>((h + 1U) & 63U);
        if (nh != g_cmd_tail) { g_cmd_ring[h] = data[3]; g_cmd_head = nh; }
        g_last_link_ms = millis();
        g_frame_fail_streak = 0;
        g_st_cmds = g_st_cmds + 1;
    } else if (data[2] == P::kPktOtaReq && len <= static_cast<int>(sizeof(g_ota_rx_buf))) {
        if (!g_paired || !src_mac || memcmp(g_dongle_mac, src_mac, 6) != 0) return;
        g_last_link_ms = millis();
        portENTER_CRITICAL_ISR(&g_ota_mux);
        if (!g_ota_rx_ready) {
            memcpy(g_ota_rx_buf, data, static_cast<size_t>(len));
            g_ota_rx_len   = len;
            g_ota_rx_ready = true;
        }
        portEXIT_CRITICAL_ISR(&g_ota_mux);
    }
}

void send_ota_ack(uint8_t status, uint16_t seq) {
    if (!g_paired) return;
    uint8_t pkt[6] = {
        P::kMagic0, P::kMagic1, P::kPktOtaAck, status,
        static_cast<uint8_t>(seq & 0xFFU),
        static_cast<uint8_t>((seq >> 8) & 0xFFU)
    };
    (void)tx(g_dongle_mac, pkt, sizeof(pkt));
}

bool relay_ota_stm32(uint8_t sub, const uint8_t *payload, uint16_t plen,
                     uint32_t timeout_ms, uint8_t &out_status, uint16_t &out_seq) {
    while (Serial2.available()) (void)Serial2.read();

    uint8_t hdr[5] = {
        0xA5, 0x5A, sub,
        static_cast<uint8_t>(plen & 0xFFU),
        static_cast<uint8_t>((plen >> 8) & 0xFFU)
    };
    uint8_t x = sub ^ hdr[3] ^ hdr[4];
    for (uint16_t i = 0; i < plen; ++i) x ^= payload[i];

    Serial2.write(hdr, 5);
    if (plen > 0) Serial2.write(payload, plen);
    Serial2.write(x);
    Serial2.flush();

    const uint32_t t0 = millis();
    int state = 0;
    uint8_t resp[3] = {};
    while ((millis() - t0) < timeout_ms) {
        while (Serial2.available()) {
            const uint8_t b = static_cast<uint8_t>(Serial2.read());
            if (state == 0) { if (b == 0x5A) state = 1; }
            else if (state == 1) { state = (b == 0xA5) ? 2 : (b == 0x5A ? 1 : 0); }
            else {
                resp[state - 2] = b;
                ++state;
                if (state == 5) {
                    out_status = resp[0];
                    out_seq    = static_cast<uint16_t>(resp[1]) | (static_cast<uint16_t>(resp[2]) << 8);
                    return true;
                }
            }
        }
        delay(1);
    }
    return false;
}

void process_ota_packet(const uint8_t *pkt, int len) {
    if (len < 6) return;
    const uint8_t  sub  = pkt[3];
    const uint16_t plen = static_cast<uint16_t>(pkt[4]) | (static_cast<uint16_t>(pkt[5]) << 8);
    if (6 + plen > len) return;
    const uint8_t *payload = pkt + 6;
    g_ota_last_ms = millis();

    if (sub == P::kOtaBegin && plen >= 9) {
        g_ota_target = payload[0];
        uint32_t sz = 0, crc = 0;
        memcpy(&sz,  payload + 1, 4);
        memcpy(&crc, payload + 5, 4);
        g_ota_active = true;

        if (g_ota_target == P::kOtaTargetEsp32) {
            Update.abort();
            if (!Update.begin(sz)) {
                g_ota_active = false;
                send_ota_ack(P::kOtaAckFlash, 0);
                return;
            }
            g_ota_esp_seq = 0;
            g_ota_esp_crc = 0;
            g_ota_esp_exp = crc;
            notify("ESP32 OTA Updating...");
            send_ota_ack(P::kOtaAckOk, 0);
        } else if (g_ota_target == P::kOtaTargetStm32) {
            notify("STM32 OTA Updating...");
            uint8_t st = P::kOtaAckFlash;
            uint16_t rseq = 0;
            if (relay_ota_stm32(sub, payload, plen, 4000, st, rseq)) {
                if (st != P::kOtaAckOk) g_ota_active = false;
                send_ota_ack(st, rseq);
            } else {
                g_ota_active = false;
                send_ota_ack(P::kOtaAckBusy, 0);
            }
        }
    } else if (sub == P::kOtaData && plen >= 2 && g_ota_active) {
        if (g_ota_target == P::kOtaTargetEsp32) {
            const uint16_t seq = static_cast<uint16_t>(payload[0]) | (static_cast<uint16_t>(payload[1]) << 8);
            if (seq + 1U == g_ota_esp_seq) { send_ota_ack(P::kOtaAckOk, seq); return; }
            if (seq != g_ota_esp_seq)      { send_ota_ack(P::kOtaAckCrc, g_ota_esp_seq); return; }
            const size_t dlen = plen - 2U;
            if (Update.write(const_cast<uint8_t *>(payload + 2), dlen) != dlen) {
                Update.abort();
                g_ota_active = false;
                send_ota_ack(P::kOtaAckFlash, seq);
                return;
            }
            g_ota_esp_crc = P::crc32_update(g_ota_esp_crc, payload + 2, dlen);
            g_ota_esp_seq++;
            send_ota_ack(P::kOtaAckOk, seq);
        } else if (g_ota_target == P::kOtaTargetStm32) {
            uint8_t st = P::kOtaAckFlash;
            uint16_t rseq = 0;
            if (relay_ota_stm32(sub, payload, plen, 600, st, rseq)) send_ota_ack(st, rseq);
            else send_ota_ack(P::kOtaAckBusy, 0);
        }
    } else if (sub == P::kOtaEnd && plen >= 5 && g_ota_active) {
        if (g_ota_target == P::kOtaTargetEsp32) {
            uint32_t crc = 0;
            memcpy(&crc, payload + 1, 4);
            if (g_ota_esp_crc != crc || g_ota_esp_crc != g_ota_esp_exp || !Update.end(true)) {
                Update.abort();
                g_ota_active = false;
                send_ota_ack(P::kOtaAckCrc, 0);
                return;
            }
            send_ota_ack(P::kOtaAckDone, 0);
            delay(250);
            ESP.restart();
        } else if (g_ota_target == P::kOtaTargetStm32) {
            uint8_t st = P::kOtaAckFlash;
            uint16_t rseq = 0;
            if (relay_ota_stm32(sub, payload, plen, 4000, st, rseq)) send_ota_ack(st, rseq);
            else send_ota_ack(P::kOtaAckBusy, 0);
            g_ota_active = false;
            notify("STM32 OTA Done!");
        }
    }
}

} // namespace

void init(StatusMsgFn msg_cb, int tx_power_qdbm) {
    g_msg_cb = msg_cb;
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);             // Stop modem-sleep clock jitter on UART0 & ESP-NOW
    WiFi.disconnect();
    esp_wifi_set_ps(WIFI_PS_NONE);    // Keep radio awake for low-latency video frames
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(P::kEspNowChannel, WIFI_SECOND_CHAN_NONE); // Lock fixed RF channel
    esp_wifi_set_promiscuous(false);
    // Default 15 dBm; camera_app lowers it after a brownout reset so a weak supply can't
    // trap the camera in a brownout -> reboot -> brownout loop.
    WiFi.setTxPower(static_cast<wifi_power_t>(tx_power_qdbm));

    if (esp_now_init() == ESP_OK) {
        esp_now_set_pmk(P::kPmk);     // Hardware AES-128-CCMP encryption key
        // 6 Mbps OFDM: ~3 dB more sensitivity than 12M; still ~10x the ~0.6 Mbps the stream needs
        esp_wifi_config_espnow_rate(WIFI_IF_STA, WIFI_PHY_RATE_6M);
        esp_now_register_recv_cb(on_recv);
        esp_now_register_send_cb(on_sent); // Enables MAC-ACK pacing & per-chunk retry
        register_peer(P::kBroadcastMac, false); // Broadcast only for MAC-free pairing ACK
    }
}

// Once paired, stay paired: no fail-streak gate and no "no contact for 5 s" expiry. Both
// made the camera stop transmitting during an RF fade (video went to USB where nobody
// listens) until it happened to hear a dongle beacon, turning short fades into long freezes.
// Wired mode is selected explicitly by Studio's 'U' hold. A new dongle (other MAC) re-pairs
// through its beacons.
bool is_paired() {
    return g_paired;
}

bool send_telem(const char *json, size_t len) {
    if (!g_paired || !json || len == 0 || len > P::kChunkPayload) return false;
    uint8_t pkt[4 + P::kChunkPayload];
    pkt[0] = P::kMagic0;
    pkt[1] = P::kMagic1;
    pkt[2] = P::kPktTelem;
    pkt[3] = static_cast<uint8_t>(len);
    memcpy(pkt + 4, json, len);
    return tx(g_dongle_mac, pkt, 4 + len) != 0;   // 0 = ESP_ERR_ESPNOW_NO_MEM (queue full of video)
}

Stats stats() {
    Stats s;
    s.frames_ok      = g_st_frames_ok;
    s.frames_fail    = g_st_frames_fail;
    s.chunk_retries  = g_st_retries;
    s.chunk_timeouts = g_st_timeouts;
    s.pair_events    = g_st_pairs;
    s.beacons_rx     = g_st_beacons;
    s.cmds_rx        = g_st_cmds;
    s.rssi           = g_st_rssi;
    s.link_age_ms    = millis() - g_last_link_ms;
    s.fail_streak    = g_frame_fail_streak;
    s.paired         = g_paired;
    return s;
}

bool ota_active() {
    return g_ota_active;
}

char poll() {
    if (g_need_pair) {
        g_need_pair = false;
        memcpy(g_dongle_mac, g_pending_mac, 6);
        register_peer(g_dongle_mac, true);
        g_paired = true;
        ++g_st_pairs;
    }
    if (g_send_pair_ack) {
        g_send_pair_ack = false;
        uint8_t ack[11] = {P::kMagic0, P::kMagic1, P::kPktPairAck};
        memcpy(ack + 3, P::kPairToken, 8);
        (void)tx(P::kBroadcastMac, ack, sizeof(ack));
    }
    if (g_ota_rx_ready) {
        uint8_t tmp[256];
        int n = 0;
        portENTER_CRITICAL(&g_ota_mux);
        n = g_ota_rx_len;
        memcpy(tmp, g_ota_rx_buf, static_cast<size_t>(n));
        g_ota_rx_ready = false;
        portEXIT_CRITICAL(&g_ota_mux);
        process_ota_packet(tmp, n);
    }
    if (g_ota_active && (millis() - g_ota_last_ms) > 8000U) {
        Update.abort();
        g_ota_active = false;
    }
    char cmd = 0;
    const uint8_t t = g_cmd_tail;
    if (t != g_cmd_head) {
        cmd = static_cast<char>(g_cmd_ring[t]);
        g_cmd_tail = static_cast<uint8_t>((t + 1U) & 63U);
    }
    return cmd;
}

bool send_frame(const uint8_t *magic, const uint8_t *hdr,
                const uint8_t *meta, size_t meta_len,
                const uint8_t *jpg, size_t jpg_len) {
    const size_t total_bytes  = 4U + 6U + meta_len + jpg_len;
    const size_t total_chunks = (total_bytes + P::kChunkPayload - 1U) / P::kChunkPayload;
    if (total_chunks == 0 || total_chunks > P::kMaxChunks) return false;

    const uint8_t fid = g_frame_id++;
    uint8_t pkt[8 + P::kChunkPayload];

    auto read_byte = [&](size_t pos) -> uint8_t {
        if (pos < 4U) return magic[pos];
        pos -= 4U;
        if (pos < 6U) return hdr[pos];
        pos -= 6U;
        if (pos < meta_len) return meta[pos];
        pos -= meta_len;
        return jpg[pos];
    };

    for (size_t c = 0; c < total_chunks; ++c) {
        const size_t start = c * P::kChunkPayload;
        const size_t plen  = ((start + P::kChunkPayload) <= total_bytes)
                                 ? P::kChunkPayload
                                 : (total_bytes - start);
        pkt[0] = P::kMagic0;
        pkt[1] = P::kMagic1;
        pkt[2] = P::kPktData;
        pkt[3] = fid;
        pkt[4] = static_cast<uint8_t>(c);
        pkt[5] = static_cast<uint8_t>(total_chunks);
        pkt[6] = static_cast<uint8_t>(plen & 0xFFU);
        pkt[7] = static_cast<uint8_t>((plen >> 8) & 0xFFU);
        for (size_t i = 0; i < plen; ++i) pkt[8 + i] = read_byte(start + i);

        bool sent = false;
        for (int retry = 0; retry < 3 && !sent; ++retry) {
            if (retry > 0) ++g_st_retries;
            const uint32_t my_seq = tx(g_dongle_mac, pkt, 8 + plen);
            if (my_seq == 0) {
                delay(1);
                continue;
            }
            const uint32_t t0 = micros();
            bool done = false;
            while (!(done = static_cast<int32_t>(g_tx_completed.load(std::memory_order_acquire) - my_seq) >= 0) &&
                   (micros() - t0) < 8000U) {
                delayMicroseconds(50);
            }
            if (!done) ++g_st_timeouts;
            if (done && g_tx_ok_ring[my_seq & 7U]) sent = true;
        }
        if (!sent) {
            // Frame lost (RF fade): abort the rest of its chunks to save airtime; the next frame
            // is tried normally. The streak is diagnostics only (see is_paired()).
            if (g_frame_fail_streak < 255) ++g_frame_fail_streak;
            ++g_st_frames_fail;
            return false;
        }
    }

    g_frame_fail_streak = 0;
    g_last_link_ms = millis();
    ++g_st_frames_ok;
    return true;
}

} // namespace perabots::wireless
