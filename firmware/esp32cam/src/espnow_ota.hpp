#pragma once

#include <cstddef>
#include <cstdint>

namespace perabots::wireless {

using StatusMsgFn = void (*)(const char *);

void init(StatusMsgFn msg_cb);
bool is_paired();
bool ota_active();

// Call from loop(): completes deferred AES-128 pairing, PAIR_ACK, OTA packets, returns pending cmd (or 0)
char poll();

// Sends complete Studio binary frame over 12 Mbps AES-128 ESP-NOW (MAC-ACK paced + 2-retry)
bool send_frame(const uint8_t *magic, const uint8_t *hdr,
                const uint8_t *meta, size_t meta_len,
                const uint8_t *jpg, size_t jpg_len);

} // namespace perabots::wireless
