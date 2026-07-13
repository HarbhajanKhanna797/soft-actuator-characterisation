#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <HX711.h>
#include "../include/config.h"

namespace ADC_HAL {

    // =========================================================================
    // 1. HARDWARE INSTANTIATION
    // =========================================================================
    Adafruit_ADS1115 ads_pressure; 
    HX711 hx_array[4]; // Instantiate exactly 4 HX711 objects in memory

    // =========================================================================
    // 2. THE VOLATILE MEMORY BRIDGE (Shared with Core 1 Hardware Timer)
    // =========================================================================
    volatile float latest_pressure_read = 0.0f;
    volatile float latest_actuator_pressure = 0.0f; 
    volatile float latest_load_cells[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    
    // NEW: Tracks the atmospheric bias of the Sencoch sensor at boot
    int16_t pressure_zero_offset = 0; 

    // =========================================================================
    // 3. CALIBRATION & CONVERSION MATH
    // =========================================================================
    inline float convert_to_psi(int16_t raw_adc) {
        float voltage = raw_adc * 0.0001875f; 
        return (voltage - 1.0f) * (72.5f / 4.0f); 
    }

    inline float convert_sencoch_to_kpa(int16_t raw_adc) {
        // NEW: Subtract the atmospheric offset before doing any math
        int16_t corrected_adc = raw_adc - pressure_zero_offset;
        float voltage = corrected_adc * 0.0001875f; 
        
        // Assuming standard 0.5V to 4.5V ratiometric scale for 0-200 kPa
        float voltage_range = 4.0f; // (4.5V - 0.5V)
        float kpa = ((voltage - 0.5f) / voltage_range) * 200.0f;
        
        // Prevent negative noise readings when fully depressurized
        return (kpa < 0.0f) ? 0.0f : kpa; 
    }

    // =========================================================================
    // 4. INITIALIZATION & TARING
    // =========================================================================
    void init_ADCs() {
        Wire.begin(Config::Pins::I2C_SDA, Config::Pins::I2C_SCL);
        Wire.setClock(400000); 
        
        if (!ads_pressure.begin(0x48)) {
            Serial.println("FATAL: Pressure ADC offline.");
            while (1); 
        }
        ads_pressure.setDataRate(RATE_ADS1115_860SPS);

        // Dynamically boot and tare all 4 active modules
        for (uint8_t i = 0; i < Config::Sensors::ACTIVE_LOAD_CELLS; i++) {
            hx_array[i].begin(Config::Pins::HX711_DT[i], Config::Pins::HX711_SCK);
            hx_array[i].set_scale(Config::Calibration::HX711_SCALES[i]);
            hx_array[i].tare(); 
        }
    }

    // NEW: Called by the <Z> command to zero out all sensors mid-test
    void tare_all_sensors() {
        Serial.println("Taring Sencoch Pressure Sensor...");
        int32_t accumulation = 0;
        for(uint8_t i = 0; i < 50; i++) {
            accumulation += ads_pressure.readADC_SingleEnded(1);
            delay(5);
        }
        pressure_zero_offset = (int16_t)(accumulation / 50);

        Serial.println("Taring Load Cells...");
        for (uint8_t i = 0; i < Config::Sensors::ACTIVE_LOAD_CELLS; i++) {
            hx_array[i].tare(); 
        }
        Serial.println("Sensors Zeroed Successfully.");
    }

    // =========================================================================
    // 5. THE FREERTOS POLLING TASK
    // =========================================================================
    void ADC_Polling_Task(void *pvParameters) {
        vTaskDelay(pdMS_TO_TICKS(500));

        while(true) {
            // 1. Read SMC Regulator Pressure (ADS1115 Channel 0)
            int16_t raw_reg = ads_pressure.readADC_SingleEnded(0);
            latest_pressure_read = convert_to_psi(raw_reg);

            // 2. Read Sencoch Actuator Pressure (ADS1115 Channel 1)
            int16_t raw_act = ads_pressure.readADC_SingleEnded(1);
            latest_actuator_pressure = convert_sencoch_to_kpa(raw_act);

            // 3. Poll all 4 chips rapidly. 
            // If one isn't ready, it skips it instantly, never blocking the RTOS.
            for (uint8_t i = 0; i < Config::Sensors::ACTIVE_LOAD_CELLS; i++) {
                if (hx_array[i].is_ready()) {
                    latest_load_cells[i] = hx_array[i].get_units(1);
                }
            }

            // 4. Zero-padding loop (Safely skips if ACTIVE_LOAD_CELLS == 4)
            for (uint8_t i = Config::Sensors::ACTIVE_LOAD_CELLS; i < 4; i++) {
                latest_load_cells[i] = 0.0f;
            }

            taskYIELD(); 
        }
    }

} // namespace ADC_HAL