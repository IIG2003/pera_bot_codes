#pragma once

#include <cstddef>
#include <cstdint>

namespace perabots::proto {

inline constexpr uint8_t  kEspNowChannel   = 1U;
inline constexpr size_t   kChunkPayload    = 240U;
inline constexpr uint8_t  kMaxChunks       = 136U;  // 136 * 240 = 32,640 B max frame
inline constexpr size_t   kMaxFrameBytes   = 32768U;

inline constexpr uint8_t  kMagic0          = 'P';
inline constexpr uint8_t  kMagic1          = 'B';

// ESP-NOW packet types
inline constexpr uint8_t  kPktData         = 0x01U;
inline constexpr uint8_t  kPktCmd          = 0x03U;
inline constexpr uint8_t  kPktBeacon       = 0x04U;
inline constexpr uint8_t  kPktOtaReq       = 0x05U;
inline constexpr uint8_t  kPktOtaAck       = 0x06U;
inline constexpr uint8_t  kPktPairAck      = 0x07U;
inline constexpr uint8_t  kPktTelem        = 0x08U;  // Cam -> dongle: small JSON telemetry (5 Hz),
                                                     // independent of video frames

// OTA subcommands & status codes
inline constexpr uint8_t  kOtaBegin        = 0x10U;
inline constexpr uint8_t  kOtaData         = 0x11U;
inline constexpr uint8_t  kOtaEnd          = 0x12U;

inline constexpr uint8_t  kOtaTargetEsp32  = 1U;
inline constexpr uint8_t  kOtaTargetStm32  = 2U;

inline constexpr uint8_t  kOtaAckOk        = 0x00U;
inline constexpr uint8_t  kOtaAckBusy      = 0x01U;
inline constexpr uint8_t  kOtaAckCrc       = 0x02U;
inline constexpr uint8_t  kOtaAckFlash     = 0x03U;
inline constexpr uint8_t  kOtaAckDone      = 0x04U;

// Hardware AES-128-CCMP keys (PMK + LMK) & 8-byte MAC-free pairing token
inline constexpr uint8_t kPmk[16] = {
    'P','B','2','6','_','D','a','t','a','L','A','B','S','_','P','M'
};
inline constexpr uint8_t kLmk[16] = {
    'U','o','C','_','P','e','r','a','B','o','t','s','_','K','e','y'
};
inline constexpr uint8_t kPairToken[8] = {
    0xD4, 0x7A, 0x20, 0x26, 'D', 'L', 'A', 'B'
};
inline constexpr uint8_t kBroadcastMac[6] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

inline uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
    crc = ~crc;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
        }
    }
    return ~crc;
}

} // namespace perabots::proto
