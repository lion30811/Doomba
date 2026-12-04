#ifndef ACCEL_HANDLER_H
#define ACCEL_HANDLER_H

#include <SparkFun_LIS331.h>

// Set high enough to allow for G forces at top RPM
// LOW_RANGE  - +/-100g for the H3LIS331DL
// MED_RANGE  - +/-200g for the H3LIS331DL
// HIGH_RANGE - +/-400g for the H3LIS331DL
#define ACCEL_RANGE LIS331::HIGH_RANGE   

// Set to correspond to ACCEL_RANGE (100, 200, 400)
#define ACCEL_MAX_SCALE 400

// SparkFun default I2C address is 0x19 (Adafruit default is 0x18)
#define ACCEL_I2C_ADDRESS 0x19

// Number of stationary Z-axis samples averaged at boot to compute zOffset bias
#define ACCEL_BIAS_SAMPLE_COUNT 200

void init_accel();

// Returns raw uncalibrated Z-axis G reading directly from H3LIS331DL
float get_raw_accel_force_g();

// Returns the net radial G force magnitude: fabs(raw_z_g - zOffset)
float get_accel_force_g();

// Returns calibrated stationary Z-axis bias (zOffset) in G
float get_accel_z_offset();

// Returns angular velocity (omega) in rad/s using sqrt(fabs(accel) / ACCEL_RADIUS) with NaN protection
float get_angular_velocity_rad_s();

// Returns the raw RPM, uncorrected - derived from NaN-protected angular velocity
float get_uncorrected_rpm();

// Get the correction factor for a specified RPM
float get_correction_factor(float rpm);

// Set the correction factor for a specified RPM to the lookup table
void set_correction_factor(float rpm, float correction_factor);

// Blank the correction table for reconfiguration
void clear_correction_table();

// If the lookup table is full, evict existing entries one by one
void evict_record();

// Save accelerometer and correction params for future use
void save_parameters();

// Average 200 stationary Z-axis samples to set zOffset bias
void set_accel_zero_offset();

#endif
