#pragma once
#include <cstddef>
#include <cstdint>
#include "esp_system.h"

typedef enum { PIXFORMAT_RGB565 = 0, PIXFORMAT_YUV422, PIXFORMAT_GRAYSCALE, PIXFORMAT_JPEG, PIXFORMAT_RGB888 } pixformat_t;
typedef enum { FRAMESIZE_96X96 = 0, FRAMESIZE_QQVGA, FRAMESIZE_QCIF, FRAMESIZE_HQVGA, FRAMESIZE_240X240, FRAMESIZE_QVGA } framesize_t;
typedef enum { CAMERA_FB_IN_PSRAM = 0, CAMERA_FB_IN_DRAM } camera_fb_location_t;
typedef enum { CAMERA_GRAB_WHEN_EMPTY = 0, CAMERA_GRAB_LATEST } camera_grab_mode_t;
typedef enum { LEDC_CHANNEL_0 = 0 } ledc_channel_t;
typedef enum { LEDC_TIMER_0 = 0 } ledc_timer_t;

#define OV3660_PID 0x3660

struct camera_config_t {
    int pin_pwdn, pin_reset, pin_xclk, pin_sccb_sda, pin_sccb_scl;
    int pin_d7, pin_d6, pin_d5, pin_d4, pin_d3, pin_d2, pin_d1, pin_d0;
    int pin_vsync, pin_href, pin_pclk;
    int xclk_freq_hz;
    ledc_timer_t ledc_timer;
    ledc_channel_t ledc_channel;
    pixformat_t pixel_format;
    framesize_t frame_size;
    int jpeg_quality;
    size_t fb_count;
    camera_fb_location_t fb_location;
    camera_grab_mode_t grab_mode;
};

struct camera_fb_t {
    uint8_t    *buf;
    size_t      len;
    size_t      width;
    size_t      height;
    pixformat_t format;
};

struct sensor_id_t { uint16_t PID; };
struct sensor_t {
    sensor_id_t id;
    int (*set_whitebal)(sensor_t *, int);
    int (*set_awb_gain)(sensor_t *, int);
    int (*set_wb_mode)(sensor_t *, int);
    int (*set_vflip)(sensor_t *, int);
    int (*set_saturation)(sensor_t *, int);
};

esp_err_t    esp_camera_init(const camera_config_t *config);
esp_err_t    esp_camera_deinit();
camera_fb_t *esp_camera_fb_get();
void         esp_camera_fb_return(camera_fb_t *fb);
sensor_t    *esp_camera_sensor_get();
