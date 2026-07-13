#pragma once
#include <Arduino.h>

namespace Control_Math {

    struct ScheduledGains {
        float Kp;
        float Ki;
        float Kd;
    };

    struct TuningProfile {
        float operating_pressure_psi;
        float Kp;
        float Ki;
        float Kd;
    };

    class GainScheduler {
    private:
        // Changed from a rigid requirement to a maximum ceiling (e.g., up to 10 points)
        static constexpr uint8_t MAX_PROFILES = 10;
        TuningProfile profiles[MAX_PROFILES];
        
        // Tracks exactly how many valid profiles have been loaded
        uint8_t active_profile_count; 

    public:
        void* operator new(size_t) = delete;
        void* operator new[](size_t) = delete;

        GainScheduler() {
            active_profile_count = 0;
            for (int i = 0; i < MAX_PROFILES; i++) {
                profiles[i] = {0.0f, 0.0f, 0.0f, 0.0f};
            }
        }

        // =====================================================================
        // POPULATE THE LOOKUP TABLE
        // =====================================================================
        void load_profile(uint8_t index, float psi, float p, float i, float d) {
            if (index < MAX_PROFILES) {
                profiles[index].operating_pressure_psi = psi;
                profiles[index].Kp = p;
                profiles[index].Ki = i;
                profiles[index].Kd = d;
                
                // Dynamically expand the active count
                if (index + 1 > active_profile_count) {
                    active_profile_count = index + 1;
                }
            }
        }

        // =====================================================================
        // THE INTERPOLATION ENGINE
        // =====================================================================
        ScheduledGains compute_gains(float target_psi) {
            
            // Fail-safe: No profiles loaded
            if (active_profile_count == 0) {
                return {0.0f, 0.0f, 0.0f};
            }

            // Fail-safe: Only 1 profile loaded (Cannot interpolate, just return it)
            if (active_profile_count == 1) {
                return {profiles[0].Kp, profiles[0].Ki, profiles[0].Kd};
            }

            // 1. Boundary Clamping (Lower Bound)
            if (target_psi <= profiles[0].operating_pressure_psi) {
                return {profiles[0].Kp, profiles[0].Ki, profiles[0].Kd};
            }

            // 2. Boundary Clamping (Upper Bound)
            if (target_psi >= profiles[active_profile_count - 1].operating_pressure_psi) {
                return {
                    profiles[active_profile_count - 1].Kp, 
                    profiles[active_profile_count - 1].Ki, 
                    profiles[active_profile_count - 1].Kd
                };
            }

            // 3. Piecewise Linear Interpolation
            for (int i = 0; i < active_profile_count - 1; i++) {
                
                float psi_low = profiles[i].operating_pressure_psi;
                float psi_high = profiles[i+1].operating_pressure_psi;

                if (target_psi >= psi_low && target_psi <= psi_high) {
                    
                    float pressure_span = psi_high - psi_low;
                    if (pressure_span <= 0.001f) {
                        return {profiles[i].Kp, profiles[i].Ki, profiles[i].Kd};
                    }

                    float ratio = (target_psi - psi_low) / pressure_span;

                    ScheduledGains interpolated;
                    interpolated.Kp = profiles[i].Kp + ratio * (profiles[i+1].Kp - profiles[i].Kp);
                    interpolated.Ki = profiles[i].Ki + ratio * (profiles[i+1].Ki - profiles[i].Ki);
                    interpolated.Kd = profiles[i].Kd + ratio * (profiles[i+1].Kd - profiles[i].Kd);

                    return interpolated;
                }
            }

            return {0.0f, 0.0f, 0.0f};
        }
    };

} // namespace Control_Math