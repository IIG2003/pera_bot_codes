#pragma once
#include <cstddef>
#include <cstdint>

// OTA target: writes the image to $SIM_OTA_FILE (stage 3 verifies it)
class UpdateClass {
public:
    bool   begin(size_t size);
    size_t write(uint8_t *data, size_t len);
    bool   end(bool even_if_remaining = false);
    void   abort();
};
extern UpdateClass Update;
