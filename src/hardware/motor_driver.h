#pragma once
#include <Arduino.h>
#include "../include/config.h"

namespace Motor_HAL {

    // =========================================================================
    // 1. HARDWARE PWM CONFIGURATION (LEDC)
    // =========================================================================
    // Channel 0 is reserved for the SMC Regulator in smc_regulator.h
    // We use Channels 1 and 2 for the Left and Right motor phases.
    constexpr uint8_t PWM_CH_R = 1;
    constexpr uint8_t PWM_CH_L = 2;
    constexpr uint32_t MOTOR_PWM_FREQ = 20000; // 20 kHz (Above human hearing, safe for BTS7960)
    constexpr uint8_t MOTOR_PWM_RES = 10;      // 10-bit (0 to 1023)

    // =========================================================================
    // 2. ENCODER STATE (Volatile Memory)
    // =========================================================================
    volatile int32_t encoder_ticks = 0;

    // =========================================================================
    // 3. ENCODER INTERRUPT SERVICE ROUTINES (ISRs)
    // =========================================================================
    // These must be marked IRAM_ATTR to execute directly from RAM, bypassing Flash.
    // We use a fast XOR logic approach for 4x quadrature decoding.

    void IRAM_ATTR encoder_ISR_A() {
        // Read both pins directly
        bool A = digitalRead(Config::Pins::ENCODER_A);
        bool B = digitalRead(Config::Pins::ENCODER_B);
        
        if (A != B) {
            encoder_ticks++;
        } else {
            encoder_ticks--;
        }
    }

    void IRAM_ATTR encoder_ISR_B() {
        bool A = digitalRead(Config::Pins::ENCODER_A);
        bool B = digitalRead(Config::Pins::ENCODER_B);
        
        if (A == B) {
            encoder_ticks++;
        } else {
            encoder_ticks--;
        }
    }

    // =========================================================================
    // 4. KINEMATIC CONVERSION
    // =========================================================================
    // Called by the 1 kHz timer to get the real-time angle for the PID controller
    inline float get_motor_angle_deg() {
        return (float)encoder_ticks * Config::Kinematics::DEGREES_PER_TICK;
    }

    // =========================================================================
    // 5. MOTOR ACTUATION (BANG-BANG / PID OUTPUT)
    // =========================================================================
    // Accepts a control signal from -100.0% (Full Reverse) to +100.0% (Full Forward)
    void set_motor_output(float control_signal_percent) {
        
        // Safety Clamping
        if (control_signal_percent > 100.0f) control_signal_percent = 100.0f;
        if (control_signal_percent < -100.0f) control_signal_percent = -100.0f;

        // Convert percentage to 10-bit PWM value (0 to 1023)
        uint32_t pwm_value = (uint32_t)(abs(control_signal_percent) * 10.23f);

        // H-Bridge Logic
        if (control_signal_percent > 0.1f) {
            // Forward
            ledcWrite(PWM_CH_L, 0);          // Turn off reverse phase
            ledcWrite(PWM_CH_R, pwm_value);  // Drive forward phase
        } 
        else if (control_signal_percent < -0.1f) {
            // Reverse
            ledcWrite(PWM_CH_R, 0);          // Turn off forward phase
            ledcWrite(PWM_CH_L, pwm_value);  // Drive reverse phase
        } 
        else {
            // Brake / Coast (Deadband)
            ledcWrite(PWM_CH_R, 0);
            ledcWrite(PWM_CH_L, 0);
        }
    }

    // Emergency Stop
    inline void stop_motor() {
        ledcWrite(PWM_CH_R, 0);
        ledcWrite(PWM_CH_L, 0);
    }

    // =========================================================================
    // 6. INITIALIZATION
    // =========================================================================
    void init_Motor() {
        // 1. Setup Enable Pins
        pinMode(Config::Pins::MOTOR_R_EN, OUTPUT);
        pinMode(Config::Pins::MOTOR_L_EN, OUTPUT);
        
        // Pull High to enable the BTS7960 driver chips
        digitalWrite(Config::Pins::MOTOR_R_EN, HIGH);
        digitalWrite(Config::Pins::MOTOR_L_EN, HIGH);

        // 2. Setup PWM Timers (ESP32 LEDC API)
        ledcSetup(PWM_CH_R, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
        ledcSetup(PWM_CH_L, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
        
        ledcAttachPin(Config::Pins::MOTOR_RPWM, PWM_CH_R);
        ledcAttachPin(Config::Pins::MOTOR_LPWM, PWM_CH_L);

        // Ensure motor is off at boot
        stop_motor();

        // 3. Setup Encoder Pins & Interrupts
        // Pins 34 and 35 are Input-Only and lack internal pull-ups.
        // Active Hall-effect encoders drive the signal directly, so standard INPUT is perfect.
        pinMode(Config::Pins::ENCODER_A, INPUT);
        pinMode(Config::Pins::ENCODER_B, INPUT);

        attachInterrupt(digitalPinToInterrupt(Config::Pins::ENCODER_A), encoder_ISR_A, CHANGE);
        attachInterrupt(digitalPinToInterrupt(Config::Pins::ENCODER_B), encoder_ISR_B, CHANGE);
    }

} // namespace Motor_HAL