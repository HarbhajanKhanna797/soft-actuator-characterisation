#include <Arduino.h>

// 1. Bring in the Configuration
#include "../include/config.h"

// 2. Bring in the Hardware Abstraction Layer
#include "hardware/adc_interface.h"
#include "hardware/motor_driver.h"
#include "hardware/smc_regulator.h"

// 3. Bring in the RTOS Cores
#include "core/daq_timer.h"
#include "core/comms_parser.h"

// Task Handles
TaskHandle_t ADC_TaskHandle = NULL;
TaskHandle_t Comms_TaskHandle = NULL;

void setup() {
    // =========================================================================
    // 1. COMMUNICATIONS INITIALIZATION
    // =========================================================================
    // Boot the serial pipeline at maximum reliable speed
    Serial.begin(Config::System::SERIAL_BAUD_RATE);
    
    // Give the USB-to-Serial chip a moment to stabilize
    vTaskDelay(pdMS_TO_TICKS(500));
    
    // =========================================================================
    // 2. HARDWARE INITIALIZATION
    // =========================================================================
    // Boot the I2C bus and lock in the 860 SPS hardware limit
    ADC_HAL::init_ADCs();
    
    // Boot the LEDC PWM timers, Enable pins, and Quadrature Interrupts
    Motor_HAL::init_Motor();
    
    // Boot the 2kHz 0-10V converter hardware PWM
    SMC_HAL::init_SMC();

    // =========================================================================
    // 3. FREERTOS TASK SPAWNING (Dual-Core Routing)
    // =========================================================================
    
    // Spawn the Non-Blocking Serial task on CORE 0
    // Arguments: Function, Name, Stack Size (Bytes), Params, Priority, Handle, Core ID
    xTaskCreatePinnedToCore(
        Core_Comms::Core0_Communications_Task,
        "Comms_Task",
        8192,             // 8 KB Stack (Plenty for string tokenization)
        NULL,
        1,                // Priority 1
        &Comms_TaskHandle,
        0                 // PINNED TO CORE 0
    );

    // Spawn the Asynchronous ADC Polling task on CORE 1
    xTaskCreatePinnedToCore(
        ADC_HAL::ADC_Polling_Task,
        "ADC_Poll",
        4096,             // 4 KB Stack
        NULL,
        2,                // Priority 2 (Higher than default Arduino loop)
        &ADC_TaskHandle,
        1                 // PINNED TO CORE 1
    );

    // =========================================================================
    // 4. START THE REAL-TIME ACQUISITION (CORE 1 ISR)
    // =========================================================================
    // This locks the hardware timer to 1 kHz. 
    // From this microsecond forward, the Ping-Pong buffer is filling.
    Core_DAQ::init_DAQ_Timer();
}

void loop() {
    // =========================================================================
    // 5. DESTRUCT THE ARDUINO LOOP
    // =========================================================================
    // In standard Arduino, the loop() function runs as a hidden FreeRTOS task 
    // on Core 1 at Priority 1. Since we have completely replaced it with our 
    // hardware timer and polling task, leaving this empty just wastes CPU cycles.
    // Calling vTaskDelete(NULL) safely destroys the default loop task entirely, 
    // freeing up RAM and guaranteeing zero interference with your 1 kHz DAQ.
    
    vTaskDelete(NULL); 
}