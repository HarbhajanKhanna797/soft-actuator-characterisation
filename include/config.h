#pragma once
#include <Arduino.h>

namespace Config {

    // =========================================================================
    // 1. SYSTEM TIMING & DATA ACQUISITION
    // =========================================================================
    struct System {
        static constexpr uint32_t SERIAL_BAUD_RATE = 921600;

        // Hardware Timer Configuration
        static constexpr uint32_t TIMER_PRESCALER = 80;            
        
        // Data Acquisition Rate (Locked strictly to 1000 Hz)
        static constexpr uint32_t DAQ_FREQ_HZ = 1000;
        static constexpr uint32_t LOOP_DELAY_US = 1000000 / DAQ_FREQ_HZ; 

        // Ping-Pong Buffer Sizing (Holds exactly 1 second of data at 1 kHz)
        static constexpr uint16_t BUFFER_SIZE = 1000; 
    };

    // =========================================================================
    // 2. HARDWARE PIN MAPPING
    // =========================================================================
    struct Pins {
        static constexpr uint8_t I2C_SDA = 21;
        static constexpr uint8_t I2C_SCL = 22;

        static constexpr uint8_t MOTOR_RPWM = 25; 
        static constexpr uint8_t MOTOR_LPWM = 26; 
        static constexpr uint8_t MOTOR_R_EN = 27; 
        static constexpr uint8_t MOTOR_L_EN = 14; 

        // UPDATED: Moved to Input-Only Pins to free up GPIO 32
        static constexpr uint8_t ENCODER_A = 34;
        static constexpr uint8_t ENCODER_B = 35;

        static constexpr uint8_t SMC_PWM_OUT = 18; 

        // HX711 Shared Clock Pin (Routed through Shifter Channel A1)
        static constexpr uint8_t HX711_SCK = 17;

        // HX711 Data Pins Array (Routed through Shifter Channels A2-A5)
        static constexpr uint8_t HX711_DT[4] = {16, 19, 23, 32};
    };

    // =========================================================================
    // 3. SMC E/P REGULATOR COMMAND SETTINGS
    // =========================================================================
    struct SMC {
        static constexpr uint32_t PWM_FREQ_HZ = 2000;     
        static constexpr uint8_t  PWM_RESOLUTION = 10;    
        static constexpr uint8_t  PWM_CHANNEL = 0;        
        static constexpr float MAX_PRESSURE_PSI = 72.5f;  
    };

    // =========================================================================
    // 4. AUTO-TUNING PARAMETERS
    // =========================================================================
    struct Tuning {
        // Pneumatic Tuning
        static constexpr float HYSTERESIS_BAND_PSI = 0.5f; 
        static constexpr float RELAY_SWING_PERCENT = 5.0f; 
        static constexpr float MAX_SAFE_PSI_STEP = 15.0f;  

        // Mechanical Kinematic Safety Limits (For Auto-Tuner)
        static constexpr float MAX_SAFE_ANGLE_DEG = 90.0f;     
        static constexpr float MIN_SAFE_ANGLE_DEG = -10.0f;    
        static constexpr float MAX_VELOCITY_DPS = 500.0f;      

        // Relay Configuration
        // Tightened from 1.0 to 0.2 degrees due to the 264:1 gear ratio
        static constexpr float DEFAULT_HYSTERESIS_DEG = 0.2f;  
    };

    // =========================================================================
    // 5. MOTOR KINEMATICS
    // =========================================================================
    struct Kinematics {
        // The magnetic disk on the back of the 775 motor
        static constexpr float ENCODER_PPR = 7.0f;       
        
        // The 264K Planetary Gearbox reduction
        static constexpr float GEAR_RATIO = 264.0f;          
        
        // Final Output: 7 * 264 * 4 (Quadrature) = 7,392 ticks per final output revolution!
        // This yields an incredible precision of 0.048 degrees per tick.
        static constexpr float DEGREES_PER_TICK = 360.0f / (ENCODER_PPR * GEAR_RATIO * 4.0f); 
    };

    struct Sensors {
        // Change this number (1 to 4) before compiling for a specific physical setup.
        // It tells the polling task exactly how many channels to actually read.
        static constexpr uint8_t ACTIVE_LOAD_CELLS = 4; 
    };

    struct Calibration {
        // You will replace these four placeholders with the individual 
        // constants you calculate using your known calibration weight.
        static constexpr float HX711_SCALES[4] = {2280.0f, 2280.0f, 2280.0f, 2280.0f};
    };

} // namespace Config