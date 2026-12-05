#pragma once
#include <cstdint>

typedef int esp_err_t;
#define ESP_OK   0
#define ESP_FAIL -1

typedef enum {
    ESP_RST_UNKNOWN = 0, ESP_RST_POWERON, ESP_RST_EXT, ESP_RST_SW, ESP_RST_PANIC, ESP_RST_INT_WDT,
    ESP_RST_TASK_WDT, ESP_RST_WDT, ESP_RST_DEEPSLEEP, ESP_RST_BROWNOUT, ESP_RST_SDIO,
} esp_reset_reason_t;

// Set by the orchestrator (SIM_RESET_REASON) when it restarts a simulated board
esp_reset_reason_t esp_reset_reason();
