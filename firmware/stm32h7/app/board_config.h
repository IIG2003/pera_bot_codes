#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/*
 * PeraBots 2026 - STM32H743VIT6 Board Configuration
 *
 * Planned Peripheral Allocation:
 *   LED_USER     : PE3 (WeAct MiniSTM32H743 blue LED, active HIGH)
 *   I2C1         : 8x VL53L0X ToF sensors (shared bus) + 8x GPIO XSHUT pins
 *   I2C4 (PB6/7) : MPU-6050 IMU (0x68; MPU-6500/9250 spare supported) + SSD1306 OLED (0x3C)
 *   TIM2 / TIM3  : Left & Right N20 magnetic encoders (Hardware Encoder Mode)
 *   TIM4         : TB6612FNG Motor PWM (2 ch) + 4x GPIO direction pins
 *   TIM1 / TIM15 : 3x Claw/Lift Servos (50 Hz PWM)
 *   ADC1 (+DMA)  : 8-ch TCRT5000 IR line sensor array
 *   USARTx       : ESP32-CAM vision link (115200 baud, 3.3V direct)
 */

#define LED_BLINK_MS  200U

#endif /* BOARD_CONFIG_H */
