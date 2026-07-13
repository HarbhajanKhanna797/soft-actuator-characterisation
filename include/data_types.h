#pragma once
#include <stdint.h>

// =========================================================================
// 1. SYSTEM STATE MACHINE
// =========================================================================
// Forced to 32-bit (uint32_t) to align perfectly in the binary struct memory
enum class SystemMode : uint32_t {
    IDLE = 0,             // System safe: Motors off, SMC regulator at 0V
    AUTO_TUNE = 1,        // Running the Biased Fractional Relay ISR
    CHARACTERIZE = 2,     // Running the automated pressure/angle sweep
    MANUAL_OVERRIDE = 3,  // Direct Octave/Python control of PWM/Valves (Debugging)
    ERR_LIMIT_BOUNDS = 98,// Fault: Shaft rotated past safe mechanical limits
    ERR_VELOCITY_TRIP = 99// Fault: Gearbox/encoder slipped (speed impossible)
};

// =========================================================================
// 2. THE TELEMETRY PAYLOAD (PING-PONG BUFFER ROW)
// =========================================================================
// The __attribute__((packed)) directive is critical. 
// It guarantees this struct is exactly 44 bytes long, preventing the compiler
// from injecting hidden padding bytes.

struct __attribute__((packed)) LogFrame {
    uint32_t timestamp_us;      
    
    // Pneumatic Telemetry
    float cmd_pressure;         // SMC Target (PSI)
    float reg_pressure;         // SMC Actual Monitor Output (PSI)
    float act_pressure;         // Sencoch Actuator Sensor (kPa or PSI)
    
    // Kinematic Telemetry
    float cmd_angle;            
    float meas_angle;           
    
    // Load Cell Array
    float load_cells[4];        

    // System Status
    uint32_t system_status;     // NEW: Tracks the current mode or specific error
};

// Mathematical verification for your Serial throughput:
// 1 Frame = 44 bytes.
// At 1000 Hz, you generate 44,000 bytes per second.
// 921600 Baud = ~92,160 bytes per second capacity.
// Conclusion: The serial pipeline will consume roughly 47.7% of its maximum bandwidth.