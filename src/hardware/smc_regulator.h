#pragma once
#include <Arduino.h>
#include "../include/config.h"

namespace SMC_HAL {

    // =========================================================================
    // 1. INITIALIZATION
    // =========================================================================
    void init_SMC() {
        // 1. Setup the PWM timer for the 0-10V converter
        // Frequency is strictly locked to 2kHz in config.h to satisfy module hardware
        ledcSetup(Config::SMC::PWM_CHANNEL, Config::SMC::PWM_FREQ_HZ, Config::SMC::PWM_RESOLUTION);

        // 2. Attach the timer to the GPIO pin routing to the TXS0108E logic shifter
        ledcAttachPin(Config::Pins::SMC_PWM_OUT, Config::SMC::PWM_CHANNEL);

        // 3. Ensure the pneumatic valve is fully closed at boot
        ledcWrite(Config::SMC::PWM_CHANNEL, 0);
    }

    // =========================================================================
    // 2. PRESSURE CONTROL MATH (Linear Interpolation)
    // =========================================================================
    // Translates a target pressure in PSI directly into a 10-bit PWM duty cycle
    inline void set_pressure_psi(float target_psi) {

        // Safety Clamping: Never command more pressure than the regulator can handle
        if (target_psi < 0.0f) {
            target_psi = 0.0f;
        } else if (target_psi > Config::SMC::MAX_PRESSURE_PSI) {
            target_psi = Config::SMC::MAX_PRESSURE_PSI;
        }

        // Linear Mapping Math:
        // The ITV1030-312BL3 operates from 0.0 MPa to 0.5 MPa (0 to 72.5 PSI)
        // The 0-10V converter module outputs 0V to 10V linearly from 0 to 1023 (10-bit PWM)
        // Therefore: Duty Cycle = (Target PSI / Max PSI) * 1023
        
        float duty_cycle_ratio = target_psi / Config::SMC::MAX_PRESSURE_PSI;
        uint32_t pwm_value = (uint32_t)(duty_cycle_ratio * 1023.0f);

        // Write directly to the hardware register
        ledcWrite(Config::SMC::PWM_CHANNEL, pwm_value);
    }

    // =========================================================================
    // 3. EMERGENCY STOP
    // =========================================================================
    inline void stop_SMC() {
        ledcWrite(Config::SMC::PWM_CHANNEL, 0);
    }

} // namespace SMC_HAL