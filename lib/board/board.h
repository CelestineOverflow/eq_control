#ifndef PINS_H
#define PINS_H




// BTT SKR Pico Pin Definitions
// Based on Klipper configuration for RP2040

// ========================================
// STEPPER X AXIS
// ========================================
#define STEPPER_X_STEP_PIN      11
#define STEPPER_X_DIR_PIN       10
#define STEPPER_X_ENABLE_PIN    12
#define STEPPER_X_ENDSTOP_PIN   4

// ========================================
// STEPPER Y AXIS
// ========================================
#define STEPPER_Y_STEP_PIN      6
#define STEPPER_Y_DIR_PIN       5
#define STEPPER_Y_ENABLE_PIN    7
#define STEPPER_Y_ENDSTOP_PIN   3

// ========================================
// STEPPER Z AXIS
// ========================================
#define STEPPER_Z_STEP_PIN      19
#define STEPPER_Z_DIR_PIN       28
#define STEPPER_Z_ENABLE_PIN    2
#define STEPPER_Z_ENDSTOP_PIN   25  // Optional physical endstop

// ========================================
// EXTRUDER
// ========================================
#define EXTRUDER_STEP_PIN       14
#define EXTRUDER_DIR_PIN        13
#define EXTRUDER_ENABLE_PIN     15

// ========================================
// TMC2209 UART (Shared)
// ========================================
#define TMC_UART_RX_PIN         9
#define TMC_UART_TX_PIN         8

// TMC2209 UART Addresses
#define TMC_ADDR_STEPPER_X      0
#define TMC_ADDR_STEPPER_Z      1
#define TMC_ADDR_STEPPER_Y      2
#define TMC_ADDR_STEPPER_E      3

// TMC2209 Sense Resistor
#define TMC_R_SENSE             0.110f

// ========================================
// TEMPERATURE SENSORS
// ========================================
#define HOTEND_TEMP_PIN         27  // ADC1 - EPCOS 100K B57560G104F
#define BED_TEMP_PIN            26  // ADC0 - EPCOS 100K B57560G104F

// ========================================
// HEATERS
// ========================================
#define HOTEND_HEATER_PIN       23
#define BED_HEATER_PIN          21

// ========================================
// FANS
// ========================================
#define PART_COOLING_FAN_PIN    17
#define HOTEND_FAN_PIN          18
#define CONTROLLER_FAN_PIN      20

// ========================================
// PROBE / BLTouch (Optional)
// ========================================
#define BLTOUCH_SENSOR_PIN      22
#define BLTOUCH_CONTROL_PIN     29

// ========================================
// FILAMENT SENSOR
// ========================================
#define FILAMENT_RUNOUT_PIN     16

// ========================================
// NEOPIXEL / RGB LED
// ========================================
#define NEOPIXEL_PIN            24
#define NEOPIXEL_COUNT          1

// ========================================
// STEPPER MOTOR PARAMETERS
// ========================================
#define STEPPER_MICROSTEPS      16

// Motor current settings (mA) - for NEMA 11
// NEMA 11 motors typically range from 300-670mA
// Conservative starting values:
#define NEMA11_RUN_CURRENT_MA   500   // 500mA run current for NEMA 11
#define NEMA11_HOLD_CURRENT_MA  350   // 350mA hold current (70% of run)

// For NEMA 17 (if needed for extruder/Z):
#define NEMA17_RUN_CURRENT_MA   650
#define NEMA17_HOLD_CURRENT_MA  500

// ========================================
// DIRECTION PIN INVERSIONS
// ========================================
// Set to true if motor goes wrong direction
#define INVERT_X_DIR            true
#define INVERT_Y_DIR            true
#define INVERT_Z_DIR            false
#define INVERT_E_DIR            true

#endif // PINS_H