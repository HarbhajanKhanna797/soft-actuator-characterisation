#pragma once
#include <Arduino.h>
#include "../include/config.h"

namespace Control_Math {

    enum class TunerState : uint8_t {
        INACTIVE = 0,
        RELAY_ACTIVE = 1,
        ABORTED_SAFETY_TRIP = 99
    };

    class FractionalRelayTuner {
    private:
        TunerState state;
        bool first_run; // Clean handling of the initial velocity calculation
        
        // Tuning Parameters
        float target_setpoint;       
        float baseline_output;       
        float hysteresis;            
        float relay_amplitude;       
        
        // Relay State
        bool relay_is_high;
        
        // Safety Tracking
        float last_measurement;
        uint32_t last_time_us;

    public:
        // =====================================================================
        // HARDWARE SAFETY CONSTRAINT
        // Guarantee static instantiation for RTOS safety.
        // =====================================================================
        void* operator new(size_t) = delete;
        void* operator new[](size_t) = delete;

        FractionalRelayTuner() {
            state = TunerState::INACTIVE;
            first_run = true;
            target_setpoint = 0.0f;
            baseline_output = 0.0f;
            hysteresis = Config::Tuning::DEFAULT_HYSTERESIS_DEG; 
            relay_amplitude = Config::Tuning::RELAY_SWING_PERCENT; 
            relay_is_high = true;
            last_measurement = 0.0f;
            last_time_us = 0;
        }

        // =====================================================================
        // INITIALIZATION
        // Called by Core 0 when Octave sends the <T,...> command
        // =====================================================================
        void begin_tuning(float setpoint, float current_steady_state_pwm, float target_hysteresis, float swing_percent) {
            target_setpoint = setpoint;
            baseline_output = current_steady_state_pwm;
            hysteresis = target_hysteresis;
            relay_amplitude = swing_percent;
            
            relay_is_high = true; 
            first_run = true; // Reset the velocity tripwire logic
            last_time_us = micros();
            state = TunerState::RELAY_ACTIVE;
        }

        void stop() {
            state = TunerState::INACTIVE;
        }

        TunerState get_state() {
            return state;
        }

        // =====================================================================
        // THE MATH ENGINE (Executes in nanoseconds inside 1 kHz ISR)
        // =====================================================================
        inline float compute(float current_measurement) {
            
            if (state != TunerState::RELAY_ACTIVE) {
                return 0.0f; // Fail-safe output
            }

            uint32_t now = micros();
            float dt = (now - last_time_us) / 1000000.0f;
            if (dt <= 0.0f) dt = 0.001f; 
            last_time_us = now;

            // -----------------------------------------------------------------
            // SAFETY TRIPWIRE 1: Absolute Boundary Conditions
            // -----------------------------------------------------------------
            if (current_measurement > Config::Tuning::MAX_SAFE_ANGLE_DEG || 
                current_measurement < Config::Tuning::MIN_SAFE_ANGLE_DEG) {
                state = TunerState::ABORTED_SAFETY_TRIP;
                return 0.0f; 
            }

            // -----------------------------------------------------------------
            // SAFETY TRIPWIRE 2: Velocity / Mechanical Disconnect
            // -----------------------------------------------------------------
            float velocity = abs(current_measurement - last_measurement) / dt;
            
            if (!first_run && (velocity > Config::Tuning::MAX_VELOCITY_DPS)) {
                state = TunerState::ABORTED_SAFETY_TRIP;
                return 0.0f;
            }
            
            first_run = false;
            last_measurement = current_measurement;

            // -----------------------------------------------------------------
            // THE FRACTIONAL RELAY LOGIC (Åström-Hägglund)
            // -----------------------------------------------------------------
            if (current_measurement > (target_setpoint + hysteresis)) {
                relay_is_high = false; // Crosses upper boundary, drop output
            } 
            else if (current_measurement < (target_setpoint - hysteresis)) {
                relay_is_high = true;  // Crosses lower boundary, raise output
            }

            // -----------------------------------------------------------------
            // SAFETY TRIPWIRE 3: Output Clamping
            // -----------------------------------------------------------------
            float output = relay_is_high ? (baseline_output + relay_amplitude) : (baseline_output - relay_amplitude);

            if (output > 100.0f) output = 100.0f;
            if (output < -100.0f) output = -100.0f;

            return output;
        }
    };

} // namespace Control_Math