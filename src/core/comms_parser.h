#pragma once
#include <Arduino.h>

// Bring in the configuration and shared DAQ state
#include "../include/config.h"
#include "../include/data_types.h"
#include "daq_timer.h" // Gives us access to Core_DAQ namespace

namespace Core_Comms {

    // =========================================================================
    // NON-BLOCKING STRING PARSER & SERIAL DUMP TASK (Runs on Core 0)
    // =========================================================================
    void Core0_Communications_Task(void *pvParameters) {
        
        char rx_buffer[64];
        uint8_t rx_index = 0;
        bool is_receiving = false;

        while (true) {
            // -----------------------------------------------------------------
            // 1. THE DATA EXHAUST (TX)
            // If the 1 kHz timer filled a buffer, dump it instantly as raw binary.
            // -----------------------------------------------------------------
            if (Core_DAQ::buffer_ready_to_send) {
                Serial.write((uint8_t*)Core_DAQ::ready_buffer, sizeof(LogFrame) * Config::System::BUFFER_SIZE);
                Core_DAQ::buffer_ready_to_send = false;
            }

            // -----------------------------------------------------------------
            // 2. THE COMMAND INGEST (RX)
            // Reads one byte at a time, assembling commands wrapped in < >
            // -----------------------------------------------------------------
            while (Serial.available() > 0) {
                char c = Serial.read();

                if (c == '<') {
                    is_receiving = true;
                    rx_index = 0;
                } 
                else if (c == '>') {
                    is_receiving = false;
                    rx_buffer[rx_index] = '\0';
                    
                    char* save_ptr;
                    char* token = strtok_r(rx_buffer, ",", &save_ptr);
                    
                    if (token == NULL) continue;
                    char cmdType = token[0];

                    // =========================================================
                    // COMMAND DICTIONARY
                    // =========================================================
                    
                    // Mode Change: <M,1>
                    if (cmdType == 'M') {
                        int mode = atoi(strtok_r(NULL, ",", &save_ptr));
                        
                        portENTER_CRITICAL(&Core_DAQ::paramMux);
                        Core_DAQ::current_mode = static_cast<SystemMode>(mode);
                        
                        // If entering characterize mode, reset the PID integral
                        if (Core_DAQ::current_mode == SystemMode::CHARACTERIZE) {
                            Core_DAQ::motor_pid.reset(Core_DAQ::measured_angle);
                        }
                        portEXIT_CRITICAL(&Core_DAQ::paramMux);
                    }
                    
                    // Set Target Pressure: <S,35.5>
                    else if (cmdType == 'S') {
                        float target_p = atof(strtok_r(NULL, ",", &save_ptr));
                        
                        portENTER_CRITICAL(&Core_DAQ::paramMux);
                        Core_DAQ::current_target_pressure = target_p;
                        
                        if (Core_DAQ::current_mode == SystemMode::CHARACTERIZE) {
                            Control_Math::ScheduledGains new_gains = Core_DAQ::gain_scheduler.compute_gains(target_p);
                            Core_DAQ::motor_pid.set_gains(new_gains.Kp, new_gains.Ki, new_gains.Kd);
                        }
                        portEXIT_CRITICAL(&Core_DAQ::paramMux);
                    }

                    // Set Target Angle: <A,90.0>
                    else if (cmdType == 'A') {
                        float target_a = atof(strtok_r(NULL, ",", &save_ptr));
                        portENTER_CRITICAL(&Core_DAQ::paramMux);
                        Core_DAQ::current_target_angle = target_a;
                        portEXIT_CRITICAL(&Core_DAQ::paramMux);
                    }

                    // Start Auto-Tuner: <T,target_angle,baseline_pwm,hysteresis,swing_percent>
                    else if (cmdType == 'T') {
                        float t_angle = atof(strtok_r(NULL, ",", &save_ptr));
                        float baseline = atof(strtok_r(NULL, ",", &save_ptr));
                        float hyst = atof(strtok_r(NULL, ",", &save_ptr));
                        float swing = atof(strtok_r(NULL, ",", &save_ptr));

                        portENTER_CRITICAL(&Core_DAQ::paramMux);
                        Core_DAQ::auto_tuner.begin_tuning(t_angle, baseline, hyst, swing);
                        Core_DAQ::current_mode = SystemMode::AUTO_TUNE;
                        portEXIT_CRITICAL(&Core_DAQ::paramMux);
                    }

                    // Load Gain Scheduler Profile: <G,index,psi,Kp,Ki,Kd>
                    else if (cmdType == 'G') {
                        int index = atoi(strtok_r(NULL, ",", &save_ptr));
                        float psi = atof(strtok_r(NULL, ",", &save_ptr));
                        float kp = atof(strtok_r(NULL, ",", &save_ptr));
                        float ki = atof(strtok_r(NULL, ",", &save_ptr));
                        float kd = atof(strtok_r(NULL, ",", &save_ptr));

                        portENTER_CRITICAL(&Core_DAQ::paramMux);
                        Core_DAQ::gain_scheduler.load_profile(index, psi, kp, ki, kd);
                        portEXIT_CRITICAL(&Core_DAQ::paramMux);
                    }

                    // =========================================================
                    // NEW: JOG MOTOR COMMAND: <J,power_percent>
                    // Only works in IDLE mode. Applies PWM for exactly 100ms.
                    // =========================================================
                    else if (cmdType == 'J') {
                        float power = atof(strtok_r(NULL, ",", &save_ptr));
                        portENTER_CRITICAL(&Core_DAQ::paramMux);
                        if (Core_DAQ::current_mode == SystemMode::IDLE) {
                            Core_DAQ::jog_power = power;
                            Core_DAQ::jog_ms_remaining = 100; // 100 microseconds = 100ms
                        }
                        portEXIT_CRITICAL(&Core_DAQ::paramMux);
                    }

                    // =========================================================
                    // NEW: ZERO / TARE SENSORS: <Z>
                    // MUST BE IN IDLE MODE. Pauses RTOS safely.
                    // =========================================================
                    else if (cmdType == 'Z') {
                        if (Core_DAQ::current_mode == SystemMode::IDLE) {
                            // 1. Pause the 1 kHz hardware timer
                            timerAlarmDisable(Core_DAQ::DAQ_Timer);
                            
                            // 2. Reset the encoder to Absolute Zero
                            Motor_HAL::encoder_ticks = 0;
                            Core_DAQ::measured_angle = 0.0f;
                            
                            // 3. Tare the analog and I2C sensors safely
                            ADC_HAL::tare_all_sensors();
                            
                            // 4. Restart the 1 kHz hardware timer
                            timerAlarmEnable(Core_DAQ::DAQ_Timer);
                        }
                    }
                } 
                else if (is_receiving && rx_index < 63) {
                    rx_buffer[rx_index++] = c;
                }
            }
            
            // -----------------------------------------------------------------
            // 3. RTOS WATCHDOG YIELD
            // -----------------------------------------------------------------
            vTaskDelay(pdMS_TO_TICKS(1)); 
        }
    }

} // namespace Core_Comms