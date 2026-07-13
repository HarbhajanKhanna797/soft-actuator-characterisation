#pragma once
#include <Arduino.h>

// Bring in the configurations and shared data types
#include "../include/config.h"
#include "../include/data_types.h"

// Bring in the Hardware Abstraction Layer
#include "../hardware/adc_interface.h"
#include "../hardware/motor_driver.h"
#include "../hardware/smc_regulator.h"

// Bring in the Control Mathematics
#include "../control/pid_controller.h"
#include "../control/auto_tuner.h"
#include "../control/gain_scheduler.h"

namespace Core_DAQ {

    // =========================================================================
    // 1. GLOBAL SYSTEM STATE & MEMORY (Shared with Core 0 Serial Parser)
    // =========================================================================
    portMUX_TYPE paramMux = portMUX_INITIALIZER_UNLOCKED;

    float measured_angle;
    float measured_pressure;

    volatile SystemMode current_mode = SystemMode::IDLE;
    volatile float current_target_pressure = 0.0f;
    volatile float current_target_angle = 0.0f;
    
    // NEW: Jog Memory Bridge
    volatile uint16_t jog_ms_remaining = 0;
    volatile float jog_power = 0.0f;

    // Instantiate Control Objects (Statically allocated)
    Control_Math::PIDController motor_pid(-100.0f, 100.0f);
    Control_Math::FractionalRelayTuner auto_tuner;
    Control_Math::GainScheduler gain_scheduler;

    // =========================================================================
    // 2. THE PING-PONG BUFFER MEMORY ALLOCATION
    // =========================================================================
    LogFrame bufferA[Config::System::BUFFER_SIZE];
    LogFrame bufferB[Config::System::BUFFER_SIZE];

    volatile LogFrame* active_buffer = bufferA;     // Core 1 writes here
    volatile LogFrame* ready_buffer = nullptr;      // Core 0 reads from here

    volatile uint16_t buffer_index = 0;
    volatile bool buffer_ready_to_send = false;

    // Hardware Timer Pointer
    hw_timer_t * DAQ_Timer = NULL;

    // =========================================================================
    // 3. THE 1 kHz HARDWARE INTERRUPT (Runs on Core 1)
    // =========================================================================
    void IRAM_ATTR onTimerTrigger() {
        
        // 1. Capture exact start time
        uint32_t now_us = micros();

        // 2. Read instant telemetry from HAL bridges
        measured_angle = Motor_HAL::get_motor_angle_deg();
        measured_pressure = ADC_HAL::latest_pressure_read;

        // Variables to hold the actuator commands we are about to calculate
        float motor_command = 0.0f;
        float pressure_command = 0.0f;

        // 3. THE STATE MACHINE LOGIC
        switch (current_mode) {
            
            case SystemMode::IDLE:
                // NEW: Safely bump the motor for setup, bypassing PID
                if (jog_ms_remaining > 0) {
                    motor_command = jog_power;
                    jog_ms_remaining--;
                } else {
                    motor_command = 0.0f;
                }
                pressure_command = 0.0f;
                break;

            case SystemMode::AUTO_TUNE:
                // Run the fractional relay logic (safety limits built-in)
                motor_command = auto_tuner.compute(measured_angle);
                pressure_command = current_target_pressure; // Hold pressure steady

                // If the tuner safety trips, force system into fault state
                if (auto_tuner.get_state() == Control_Math::TunerState::ABORTED_SAFETY_TRIP) {
                    current_mode = SystemMode::ERR_VELOCITY_TRIP; // Uses the updated error code
                }
                break;

            case SystemMode::CHARACTERIZE:
                // Normal PID operation
                motor_command = motor_pid.compute(current_target_angle, measured_angle);
                pressure_command = current_target_pressure;
                break;

            case SystemMode::MANUAL_OVERRIDE:
                // Directly bypass the PID
                motor_command = current_target_angle; 
                pressure_command = current_target_pressure;
                break;

            // NEW: Explicitly handle the specific safety fault codes
            case SystemMode::ERR_LIMIT_BOUNDS:
            case SystemMode::ERR_VELOCITY_TRIP:
            default:
                motor_command = 0.0f;
                pressure_command = 0.0f;
                break;
        }

        // 4. Command the Hardware Actuators
        Motor_HAL::set_motor_output(motor_command);
        SMC_HAL::set_pressure_psi(pressure_command);

        // 5. Package the Telemetry Frame
        // NEW: Embed the system mode/error status so Python can catch it
        active_buffer[buffer_index].system_status = static_cast<uint32_t>(current_mode);
        
        active_buffer[buffer_index].timestamp_us = now_us;
        active_buffer[buffer_index].cmd_pressure = pressure_command;
        active_buffer[buffer_index].reg_pressure = ADC_HAL::latest_pressure_read;
        active_buffer[buffer_index].act_pressure = ADC_HAL::latest_actuator_pressure; 
        active_buffer[buffer_index].cmd_angle = current_target_angle;
        active_buffer[buffer_index].meas_angle = measured_angle;
        
        // Copy the fast load cell bridge array into the struct
        for(uint8_t i = 0; i < 4; i++) {
            active_buffer[buffer_index].load_cells[i] = ADC_HAL::latest_load_cells[i];
        }

        // 6. Advance Buffer and Swap if Full
        buffer_index++;
        if (buffer_index >= Config::System::BUFFER_SIZE) {
            ready_buffer = active_buffer; // Hand full buffer to Core 0
            
            // Toggle active buffer pointer
            active_buffer = (active_buffer == bufferA) ? bufferB : bufferA;
            
            buffer_index = 0;
            buffer_ready_to_send = true; // Flag Core 0 to wake up
        }
    }

    // =========================================================================
    // 4. DAQ INITIALIZATION
    // =========================================================================
    void init_DAQ_Timer() {
        DAQ_Timer = timerBegin(0, Config::System::TIMER_PRESCALER, true);
        timerAttachInterrupt(DAQ_Timer, &onTimerTrigger, true);
        timerAlarmWrite(DAQ_Timer, Config::System::LOOP_DELAY_US, true);
        timerAlarmEnable(DAQ_Timer);
    }

} // namespace Core_DAQ