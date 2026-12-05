// This file is intended to include all commonly modified settings for Potatomelt

#ifndef MELTY_CONFIG_GUARD  // header guard
#define MELTY_CONFIG_GUARD

//----------ESP32 & SYSTEM SETTINGS----------
// Configured for ESP32 (ESP-WROOM-32 / ESP32 Dev Module, Arduino Core 3.3.12)

//----------DIAGNOSTICS----------
// #define JUST_DO_DIAGNOSTIC_LOOP                 // Disables the robot / just displays config / battery voltage / RC info via serial

//----------EEPROM (FLASH NVS STORAGE)----------
#define ENABLE_EEPROM_STORAGE                     // Saves calibration and zero-G offsets in flash
#define EEPROM_WRITTEN_SENTINEL_VALUE 03          // Changing this value will cause existing EEPROM values to be invalidated (revert to defaults)

//----------FEATURES---------
// 4-Channel FS2A PWM mode: CH3 (<1050 us disarmed, 1050..2000 us armed CCW spin), CH1/CH2 translation, CH4 heading trim
//#define USE_PID_THROTTLE_CONTROL                // Optional PID RPM throttle control (commented out by default so CH3 1050..2000 us maps directly to 1500..2000 us)

//----------ESC 400 HZ PWM SETTINGS (BIDIRECTIONAL 3D ESCs)----------
#define ESC_PWM_FREQ_HZ 400                       // 400 Hz PWM frequency (2500 us period)
#define ESC_PWM_RESOLUTION_BITS 16                // 16-bit timer resolution (0..65535)
#define ESC_PWM_PERIOD_US 2500.0f                 // Period in microseconds at 400 Hz
#define ESC_PWM_NEUTRAL_US 1500                   // 1500 us is 0% throttle (neutral / stop) on bidirectional 3D ESCs
#define ESC_PWM_MAX_CCW_US 2000                   // 2000 us is 100% Counterclockwise (CCW) throttle
#define ESC_PWM_MAX_CW_US 1000                    // 1000 us is 100% Clockwise / Flipped (CW) reverse throttle
#define ESC_ARM_HOLD_MS 1500                      // Time (ms) to hold 1500 us in setup() so ESCs arm cleanly on power-up
#define MOTOR_1_PWM_MULTIPLIER 1.0f               // Throttle multiplier around 1500 us neutral for Motor 1 (GPIO 18)
#define MOTOR_2_PWM_MULTIPLIER 0.76f              // Throttle multiplier around 1500 us neutral for Motor 2 (GPIO 19)

//----------SPIN CONTROL & ACCELEROMETER SETTINGS----------
// "DEFAULT" values are overriden by interactive config / stored in EEPROM
// To force these values to take effect after interactive config - increment EEPROM_WRITTEN_SENTINEL_VALUE
#define ACCEL_RADIUS 0.02f                      // Distance of H3LIS331DL accelerometer from center of rotation in METERS (2.91 cm = 0.0291 m)
#define DEFAULT_ACCEL_MOUNT_RADIUS_CM (ACCEL_RADIUS * 100.0f) // Mount radius in cm for legacy config storage compatibility
#define HEADING_OFFSET_DEG 0.0f                   // Angular offset in degrees (0.0 to 360.0) to tune forward drift direction in CCW spin
#define DEFAULT_LED_OFFSET_PERCENT 57             // Adjust to make heading LED line up with direction robot travels 0-99

#define DEFAULT_ACCEL_ZERO_G_OFFSET 0.0f          // Fallback resting offset (overridden at boot by 200-sample Z-axis startup calibration)
#define MAX_TARGET_RPM 3000.0                     // Target RPM at 100% throttle (1400KV motors on 3S typically spin 2000-2500 RPM)

//-----------PID tuning--------------
#define PID_KP 1.0                                // Proportional Gain - higher values give more sensitivity, lower values give more stability
#define PID_KI 0.4                                // Integral - damping on the rebound curves. Lower values = slower to respond, but less bounces
#define PID_KD 0.0                                // Derivative - useful to prevent overshoot of target value.

//------------TRANSLATIONAL DRIFT SETTINGS-----------
#define LEFT_RIGHT_HEADING_CONTROL_DIVISOR 2.0f   // How quick CH4 yaw heading precession trim is (larger values = slower)
#define MIN_TRANSLATION_RPM 400                   // Spin up symmetrically below this RPM (reduces spin-up time)

//----------PIN MAPPINGS (ESP32 ESP-WROOM-32)----------
#define HEADING_LED_PIN 23                        // Pin for heading LED (via MOSFET/driver)
#define MOTOR_PIN1 18                             // ESP32 GPIO 18 for Motor 1 (400 Hz PWM)
#define MOTOR_PIN2 19                             // ESP32 GPIO 19 for Motor 2 (400 Hz PWM)
#define BATTERY_ADC_PIN 36                        // ESP32 ADC1 GPIO 36 / VP (unused while battery monitoring is disabled)

// FlySky FS2A 4-Channel Standard RC PWM Input Pins
#define RC_CH1_PIN 33                             // CH1: Roll / Strafe Left-Right (1000..2000 us, center 1500 us)
#define RC_CH2_PIN 32                             // CH2: Pitch / Drive Forward-Back (1000..2000 us, center 1500 us)
#define RC_CH3_PIN 35                             // CH3: Throttle / Arm (<1050 us disarmed -> 1500 us stop; 1050..2000 us -> 1500..2000 us CCW)
#define RC_CH4_PIN 34                             // CH4: Yaw / Heading Precession Trim (1000..2000 us, center 1500 us)

//----------BATTERY MONITOR----------
//#define BATTERY_ALERT_ENABLED                     // if enabled - heading LED will flicker when battery voltage is low
//#define BATTERY_CRIT_HALT_ENABLED                 // if enabled - robot will halt (1500 us neutral) when battery voltage is critically low
#define VOLTAGE_DIVIDER 5.7f                      // Resistor divider ratio: e.g. 10k to GND, 47k to Bat+ (12.6V max -> 2.21V max)
#define BATTERY_CELL_COUNT 3                      // 3S LiPo (Tattu 550mAh 3S)
#define BATTERY_ADC_WARN_VOLTAGE_THRESHOLD 3.75f  // If voltage per cell drops below this value - alert is triggered (11.25V for 3S)
#define BATTERY_ADC_HALT_VOLTAGE_THRESHOLD 3.6f   // If voltage per cell drops below this value - stop the robot (10.8V for 3S)
#define BATTERY_UNPLUGGED_VOLTAGE_THRESHOLD 5.25f // Below this total voltage, assumes USB power only. Don't alarm.
#define ARDUINIO_VOLTAGE 3.3f                     // 3.3V reference for ESP32 ADC
#define LOW_BAT_REPEAT_READS_BEFORE_ALARM 20      // Requires this many ADC reads below threshold before alarming

//----------SAFETY----------
#define ENABLE_WATCHDOG                           // Uses ESP32 Task Watchdog Timer (TWDT)
#define WATCH_DOG_TIMEOUT_MS 3000                 // Timeout value for watchdog (3000ms)
#define RC_SIGNAL_TIMEOUT_MS 50                   // Maximum allowed gap (50 ms) between valid CH3 PWM pulses before failsafe (1500 us stop)
#define CONTROL_MOTION_TIMEOUT_MS 3000            // Legacy timeout constant

#endif
