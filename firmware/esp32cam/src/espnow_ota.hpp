#pragma once

#include <cstddef>
#include <cstdint>

namespace perabots::wireless {

using StatusMsgFn = void (*)(const char *);

// tx_power_qdbm: Wi-Fi TX power in 0.25 dBm units (60 = 15 dBm)
void init(StatusMsgFn msg_cb, int tx_power_qdbm = 60);
bool is_paired();
bool ota_active();

// Call from loop(): completes deferred AES-128 pairing, PAIR_ACK, OTA packets, returns the next queued
// command byte (or 0). Call repeatedly to drain the queue.
char poll();

// Sends complete Studio binary frame over 12 Mbps AES-128 ESP-NOW (MAC-ACK paced + 2-retry)
// Link diagnostics (shown in PeraBots Studio's diagnostics overlay / CSV log)
struct Stats {
    uint32_t frames_ok      = 0; // Whole frames delivered (every chunk MAC-ACKed)
    uint32_t frames_fail    = 0; // Frames abandoned after a chunk failed 3 tries
    uint32_t chunk_retries  = 0; // Extra chunk sends (2nd/3rd tries)
    uint32_t chunk_timeouts = 0; // Send callbacks that never arrived within 8 ms
    uint32_t pair_events    = 0; // (Re)pairings with the dongle
    uint32_t beacons_rx     = 0; // Dongle beacons heard (dongle is idle/unpaired when these flow)
    uint32_t cmds_rx        = 0; // Command packets heard from the dongle
    int      rssi           = 0; // dBm of the last packet heard from the dongle (0 = none yet)
    uint32_t link_age_ms    = 0; // Since last successful frame / packet from the dongle
    uint8_t  fail_streak    = 0;
    bool     paired         = false;
};
Stats stats();

// Telemetry JSON (<= 240 B) to the dongle. Returns false if the radio's TX queue was full (or
// unpaired): the caller keeps the message and retries on its next loop pass.
bool send_telem(const char *json, size_t len);

bool send_frame(const uint8_t *magic, const uint8_t *hdr,
                const uint8_t *meta, size_t meta_len,
                const uint8_t *jpg, size_t jpg_len);

} // namespace perabots::wireless
