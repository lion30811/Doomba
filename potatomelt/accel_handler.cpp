// This module interfaces with the SparkFun H3LIS331DL accelerometer (0x19, +/-400g)
// mounted vertically on the internal wall, using the Z-axis for radial acceleration,
// stationary Z-axis bias calibration (zOffset), NaN-protected angular velocity, and RPM.

#include <Arduino.h>
#include <math.h>
#include "melty_config.h"
#include "accel_handler.h"
#include "config_storage.h"
#include <Wire.h>
#include <SparkFun_LIS331.h>

LIS331 xl;

static float zOffset = DEFAULT_ACCEL_ZERO_G_OFFSET;

// 8 pairs of (raw RPM, correction factor)
static float correction_lookup_table[16];

// Stores the length of the correction table (0-16 by 2s)
static int correction_table_length = 0;

// Ring buffer eviction cursor when table is full
static int ring_buffer_position = 0;

void init_accel() {
  #ifdef ENABLE_EEPROM_STORAGE
    correction_table_length = load_correction_table(correction_lookup_table);
  #endif

  Wire.begin();
  Wire.setClock(400000);  // 400 kHz Fast I2C (~1 ms read time)

  xl.setI2CAddr(ACCEL_I2C_ADDRESS);
  xl.begin(LIS331::USE_I2C);

  // Set accelerometer to +/-400g scale
  xl.setFullScale(ACCEL_RANGE);

  // Perform 200-sample stationary startup bias calibration on the Z-axis
  set_accel_zero_offset();
}

// Reads raw Z-axis from H3LIS331DL and converts to G's
float get_raw_accel_force_g() {
  int16_t x, y, z;
  xl.readAxes(x, y, z);
  return xl.convertToG(ACCEL_MAX_SCALE, z);
}

// Returns net radial G force with zOffset bias subtracted and wrapped in fabs()
float get_accel_force_g() {
  return fabs(get_raw_accel_force_g() - zOffset);
}

float get_accel_z_offset() {
  return zOffset;
}

// Calculates angular velocity (rad/s) = sqrt(fabs(accel) / ACCEL_RADIUS) with NaN protection
float get_angular_velocity_rad_s() {
  float raw_z_g = get_raw_accel_force_g();
  float net_g = fabs(raw_z_g - zOffset);
  float accel_m_s2 = fabs(net_g * 9.80665f);
  float radius_m = max((float)ACCEL_RADIUS, 0.0001f);

  float omega = sqrtf(fabs(accel_m_s2 / radius_m));
  if (isnan(omega) || isinf(omega)) {
    return 0.0f;
  }
  return omega;
}

// Returns the raw RPM, uncorrected - derived from NaN-protected angular velocity
float get_uncorrected_rpm() {
  float omega = get_angular_velocity_rad_s();
  float rpm = omega * (60.0f / (2.0f * (float)PI));
  if (isnan(rpm) || isinf(rpm)) {
    return 0.0f;
  }
  return rpm;
}

// Get the correction factor for a specified RPM
float get_correction_factor(float rpm) {
  if (correction_table_length == 0) {
    return 0;
  }

  int i = 0;
  while (i < correction_table_length && correction_lookup_table[i] < rpm) {
    i += 2;
  }

  if (i == 0) {
    return correction_lookup_table[1];
  }

  if (i == correction_table_length) {
    return correction_lookup_table[i - 1];
  }

  if (correction_lookup_table[i - 2] == correction_lookup_table[i]) {
    return correction_lookup_table[i - 1];
  }

  float fac = (rpm - correction_lookup_table[i - 2]) / (correction_lookup_table[i] - correction_lookup_table[i - 2]);
  return correction_lookup_table[i - 1] + (fac * (correction_lookup_table[i + 1] - correction_lookup_table[i - 1]));
}

// Set the correction factor for a specified RPM to the lookup table
void set_correction_factor(float rpm, float correction_factor) {
  if (correction_table_length == 16) {
    evict_record();
  }

  int pos = correction_table_length;

  while (pos > 0 && rpm < correction_lookup_table[pos - 2]) {
    correction_lookup_table[pos] = correction_lookup_table[pos - 2];
    correction_lookup_table[pos + 1] = correction_lookup_table[pos - 1];
    pos -= 2;
  }

  correction_lookup_table[pos] = rpm;
  correction_lookup_table[pos + 1] = correction_factor;

  correction_table_length += 2;
}

void evict_record() {
  if (ring_buffer_position >= correction_table_length) {
    ring_buffer_position = 0;
  }
  for (int i = ring_buffer_position; i < correction_table_length - 2; i += 2) {
    correction_lookup_table[i] = correction_lookup_table[i + 2];
    correction_lookup_table[i + 1] = correction_lookup_table[i + 3];
  }

  correction_lookup_table[correction_table_length - 2] = 0;
  correction_lookup_table[correction_table_length - 1] = 0;

  correction_table_length -= 2;
  ring_buffer_position += 2;
}

void clear_correction_table() {
  for (int i = 0; i < 16; i++) {
    correction_lookup_table[i] = 0;
  }

  correction_table_length = 0;
  ring_buffer_position = 0;
}

// Store bias and lookup table in EEPROM for future use
void save_parameters() {
  #ifdef ENABLE_EEPROM_STORAGE
  save_accel_zero_g_offset(zOffset);
  save_correction_table(correction_lookup_table, correction_table_length);
  eeprom_write_sentinel();
  #endif
}

// Average 200 stationary samples from the H3LIS331DL Z-axis to compute zOffset bias
void set_accel_zero_offset() {
  const int offset_samples = ACCEL_BIAS_SAMPLE_COUNT;
  float sum = 0.0f;
  for (int i = 0; i < offset_samples; i++) {
    sum += get_raw_accel_force_g();
    delay(2);
  }
  zOffset = sum / (float)offset_samples;
}
