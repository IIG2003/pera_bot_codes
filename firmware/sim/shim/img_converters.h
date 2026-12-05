#pragma once
#include <cstddef>
#include <cstdint>
#include "esp_camera.h"

// Encodes with macOS ImageIO; *out is malloc'd (firmware frees it)
bool fmt2jpg(uint8_t *src, size_t src_len, uint16_t width, uint16_t height, pixformat_t format,
             uint8_t quality, uint8_t **out, size_t *out_len);
