#pragma once
#include <Arduino.h>

namespace Control_Math {

    class PIDController {
    private:
        // Tuning Parameters
        float Kp;
        float Ki;
        float Kd;

        // Controller State
        float integral_sum;
        float previous_measurement; // CHANGED: Replaced previous_error
        uint32_t last_time_us;

        // Actuator Limits
        float out_min;
        float out_max;

    public:
        void* operator new(size_t) = delete;
        void* operator new[](size_t) = delete;

        PIDController(float min_output, float max_output) {
            Kp = 0.0f; 
            Ki = 0.0f; 
            Kd = 0.0f;
            
            integral_sum = 0.0f;
            previous_measurement = 0.0f; // CHANGED
            last_time_us = 0;
            
            out_min = min_output;
            out_max = max_output;
        }

        void set_gains(float p, float i, float d) {
            Kp = p;
            Ki = i;
            Kd = d;
        }

        // Must be called right before switching SystemMode from IDLE to RUN
        // Pass the current resting angle so the derivative doesn't kick on startup
        void reset(float current_measurement = 0.0f) { 
            integral_sum = 0.0f;
            previous_measurement = current_measurement; // CHANGED
            last_time_us = micros();
        }

        inline float compute(float setpoint, float measurement) {
            uint32_t now = micros();
            
            float dt = (now - last_time_us) / 1000000.0f;
            if (dt <= 0.0f || dt > 0.1f) {
                dt = 0.001f; 
            }
            last_time_us = now;

            float error = setpoint - measurement;

            // 1. Proportional
            float P = Kp * error;

            // 2. Integral
            integral_sum += error * dt;
            float I = Ki * integral_sum;

            // 3. Derivative on Measurement (Eliminates Derivative Kick)
            float D = -Kd * ((measurement - previous_measurement) / dt);
            previous_measurement = measurement;

            float output = P + I + D;

            // 4. Anti-Windup (Rollback)
            if (output > out_max) {
                output = out_max;
                integral_sum -= error * dt; 
            } else if (output < out_min) {
                output = out_min;
                integral_sum -= error * dt; 
            }

            return output;
        }
    };

} // namespace Control_Math