// PeraBots SIL (software-in-the-loop) shim: a minimal Arduino-ESP32 + FreeRTOS API on macOS.
// The real firmware sources compile against these headers unchanged; sim_core.cpp implements
// them with real-world timing (UART baud pacing, TX buffers, ESP-NOW airtime via the air process).
#pragma once

#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>

#include "esp_idf_version.h"
#include "esp_system.h"

// ---------------------------------------------------------------- time
uint32_t millis();
uint32_t micros();
void     delay(uint32_t ms);
void     delayMicroseconds(uint32_t us);

// ---------------------------------------------------------------- GPIO / LEDC (recorded only)
#define OUTPUT 0x03
#define INPUT  0x01
#define HIGH   0x1
#define LOW    0x0
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
bool ledcAttach(uint8_t pin, uint32_t freq, uint8_t resolution);
bool ledcWrite(uint8_t pin, uint32_t duty);

// ---------------------------------------------------------------- memory
void *ps_malloc(size_t n);
bool  psramFound();

// RTC no-init RAM: persisted across simulated resets (brownout / restart) by the shim
#define RTC_NOINIT_ATTR __attribute__((section("__DATA,__rtc_noinit")))

// ---------------------------------------------------------------- serial
#define SERIAL_8N1 0x800001c

class HardwareSerial {
public:
    explicit HardwareSerial(int index) : index_(index) {}
    void   setTxBufferSize(size_t n);
    void   setRxBufferSize(size_t n);
    void   begin(unsigned long baud, uint32_t config = SERIAL_8N1, int8_t rx = -1, int8_t tx = -1);
    int    available();
    int    read();
    size_t write(uint8_t b);
    size_t write(const uint8_t *buf, size_t n);
    size_t write(const char *s) { return write(reinterpret_cast<const uint8_t *>(s), std::strlen(s)); }
    size_t print(const char *s) { return write(s); }
    size_t println(const char *s = "") { size_t n = write(s); return n + write(reinterpret_cast<const uint8_t *>("\r\n"), 2); }
    size_t printf(const char *fmt, ...) __attribute__((format(printf, 2, 3)));
    void   flush();
    int    index() const { return index_; }
private:
    int index_;
};
extern HardwareSerial Serial;
extern HardwareSerial Serial2;

// ---------------------------------------------------------------- ESP class
class EspClass {
public:
    [[noreturn]] void restart();
    uint32_t getFreeHeap();
    uint32_t getMinFreeHeap();
    uint32_t getFreePsram();
};
extern EspClass ESP;

// ---------------------------------------------------------------- FreeRTOS subset
typedef uint32_t TickType_t;
typedef int      BaseType_t;
typedef void    *TaskHandle_t;
typedef std::timed_mutex *SemaphoreHandle_t;
#define pdTRUE  1
#define pdFALSE 0
#define pdPASS  1
#define portTICK_PERIOD_MS 1
#define pdMS_TO_TICKS(ms) (static_cast<TickType_t>(ms))
void vTaskDelay(TickType_t ticks);
BaseType_t xTaskCreatePinnedToCore(void (*fn)(void *), const char *name, uint32_t stack, void *arg,
                                   unsigned prio, TaskHandle_t *handle, int core);
SemaphoreHandle_t xSemaphoreCreateMutex();
BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t ticks);
BaseType_t xSemaphoreGive(SemaphoreHandle_t s);

struct portMUX_TYPE { std::recursive_mutex m; };
#define portMUX_INITIALIZER_UNLOCKED {}
#define portENTER_CRITICAL(mux)     ((mux)->m.lock())
#define portEXIT_CRITICAL(mux)      ((mux)->m.unlock())
#define portENTER_CRITICAL_ISR(mux) ((mux)->m.lock())
#define portEXIT_CRITICAL_ISR(mux)  ((mux)->m.unlock())

// ---------------------------------------------------------------- Arduino sketch entry points
void setup();
void loop();
