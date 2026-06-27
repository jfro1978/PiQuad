#pragma once

#include <cstdint>

namespace quad::config {

// ---------------- Pins ----------------
// Change these to match your wiring.
constexpr unsigned int I2C_PORT_INDEX = 0;
constexpr unsigned int I2C_SDA_PIN = 4;
constexpr unsigned int I2C_SCL_PIN = 5;
constexpr uint32_t I2C_BAUD_HZ = 400000;

constexpr unsigned int RX_PITCH_PIN    = 6;  // Channel 1
constexpr unsigned int RX_ROLL_PIN     = 7;  // Channel 2
constexpr unsigned int RX_THROTTLE_PIN = 8;  // Channel 3
constexpr unsigned int RX_YAW_PIN      = 9;  // Channel 4

constexpr unsigned int ESC_FRONT_RIGHT_PIN = 10;
constexpr unsigned int ESC_FRONT_LEFT_PIN  = 11;
constexpr unsigned int ESC_REAR_RIGHT_PIN  = 12;
constexpr unsigned int ESC_REAR_LEFT_PIN   = 13;

constexpr unsigned int STATUS_LED_PIN = 25;

// ---------------- Timing ----------------
constexpr uint32_t CONTROL_LOOP_US = 4000; // 250 Hz
constexpr uint32_t RX_FAILSAFE_US = 100000; // 100 ms without receiver update => disarm

// ---------------- PWM signal limits ----------------
constexpr uint16_t PWM_MIN_US = 1000;
constexpr uint16_t PWM_MID_US = 1500;
constexpr uint16_t PWM_MAX_US = 2000;
constexpr uint16_t PWM_ARM_MAX_THROTTLE_US = 1050;
constexpr uint16_t PWM_IDLE_ARMED_US = 1050; // Motor idle once armed. Set 1000 for no idle spin.
constexpr uint16_t PWM_MIX_MAX_THROTTLE_US = 1800; // leaves authority for stabilisation

// ---------------- Receiver mapping ----------------
constexpr float MAX_ROLL_RATE_DPS  = 250.0f;
constexpr float MAX_PITCH_RATE_DPS = 250.0f;
constexpr float MAX_YAW_RATE_DPS   = 180.0f;
constexpr uint16_t RX_DEADBAND_US = 8;

// ---------------- PID starting gains ----------------
// These are conservative placeholders. Tune with props removed first, then tethered.
constexpr float ROLL_KP  = 0.70f;
constexpr float ROLL_KI  = 0.00f;
constexpr float ROLL_KD  = 0.015f;

constexpr float PITCH_KP = 0.70f;
constexpr float PITCH_KI = 0.00f;
constexpr float PITCH_KD = 0.015f;

constexpr float YAW_KP   = 1.00f;
constexpr float YAW_KI   = 0.00f;
constexpr float YAW_KD   = 0.000f;

constexpr float PID_OUTPUT_LIMIT_US = 350.0f;
constexpr float PID_INTEGRAL_LIMIT = 100.0f;

}
