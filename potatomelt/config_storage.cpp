// Handles persistent storage of melty brain config on ESP32 Flash (EEPROM emulation)
#include "melty_config.h"

#ifdef ENABLE_EEPROM_STORAGE

#include <EEPROM.h>
#include <Arduino.h>
#include "config_storage.h"

#define EEPROM_SIZE 128

#define EEPROM_WRITTEN_SENTINEL1_VALUE EEPROM_WRITTEN_SENTINEL_VALUE
#define EEPROM_WRITTEN_SENTINEL2_VALUE EEPROM_WRITTEN_SENTINEL_VALUE

#define EEPROM_WRITTEN_SENTINEL_BYTE1_LOC 0
#define EEPROM_WRITTEN_SENTINEL_BYTE2_LOC 1

#define EEPROM_HEADING_LED_LOC 2

#define EEPROM_ACCEL_RADIUS_BYTE1_LOC 3
// 4 bytes for float radius (3-6)

#define EEPROM_ACCEL_OFFSET_BYTE1_LOC 7
// 4 bytes for float zero-G offset (7-10)

#define EEPROM_RPM_CORRECTION_LENGTH_LOC 11

// Start bytes for the lookup table (16 floats = 64 bytes)
#define EEPROM_RPM_CORRECTION_BYTE1_LOC 12

static bool eeprom_initialized = false;

static void ensure_eeprom_init() {
  if (!eeprom_initialized) {
    EEPROM.begin(EEPROM_SIZE);
    eeprom_initialized = true;
  }
}

void eeprom_write_sentinel() {
  ensure_eeprom_init();
  EEPROM.write(EEPROM_WRITTEN_SENTINEL_BYTE1_LOC, EEPROM_WRITTEN_SENTINEL1_VALUE);
  EEPROM.write(EEPROM_WRITTEN_SENTINEL_BYTE2_LOC, EEPROM_WRITTEN_SENTINEL2_VALUE);
  EEPROM.commit();
}

static int check_sentinel() {
  ensure_eeprom_init();
  if (EEPROM.read(EEPROM_WRITTEN_SENTINEL_BYTE1_LOC) != EEPROM_WRITTEN_SENTINEL1_VALUE) return 0;
  if (EEPROM.read(EEPROM_WRITTEN_SENTINEL_BYTE2_LOC) != EEPROM_WRITTEN_SENTINEL2_VALUE) return 0;
  return 1;
}

int load_correction_table(float *table) {
  ensure_eeprom_init();
  if (check_sentinel() != 1) {
    for (int i = 0; i < 16; i++) {
      table[i] = 0;
    }
    return 0;
  }

  int len = EEPROM.read(EEPROM_RPM_CORRECTION_LENGTH_LOC);
  if (len > 16 || len < 0) len = 0;

  for (int i = 0; i < 16; i++) {
    int addr = EEPROM_RPM_CORRECTION_BYTE1_LOC + i * sizeof(float);
    EEPROM.get(addr, table[i]);
  }
  return len;
}

void save_correction_table(float *table, int length) {
  ensure_eeprom_init();
  EEPROM.write(EEPROM_RPM_CORRECTION_LENGTH_LOC, (uint8_t)length);
  for (int i = 0; i < 16; i++) {
    int addr = EEPROM_RPM_CORRECTION_BYTE1_LOC + i * sizeof(float);
    EEPROM.put(addr, table[i]);
  }
  eeprom_write_sentinel();
}

int load_heading_led_offset() {
  ensure_eeprom_init();
  if (check_sentinel() != 1) return DEFAULT_LED_OFFSET_PERCENT;
  return EEPROM.read(EEPROM_HEADING_LED_LOC);
}

void save_heading_led_offset(int offset) {
  ensure_eeprom_init();
  EEPROM.write(EEPROM_HEADING_LED_LOC, (uint8_t)offset);
  eeprom_write_sentinel();
}

float load_accel_zero_g_offset() {
  ensure_eeprom_init();
  if (check_sentinel() != 1) return DEFAULT_ACCEL_ZERO_G_OFFSET;
  float accel_zero_g_offset = 0.0f;
  EEPROM.get(EEPROM_ACCEL_OFFSET_BYTE1_LOC, accel_zero_g_offset);
  return accel_zero_g_offset;
}

void save_accel_zero_g_offset(float offset) {
  ensure_eeprom_init();
  EEPROM.put(EEPROM_ACCEL_OFFSET_BYTE1_LOC, offset);
  eeprom_write_sentinel();
}

float load_accel_mount_radius() {
  ensure_eeprom_init();
  if (check_sentinel() != 1) return DEFAULT_ACCEL_MOUNT_RADIUS_CM;
  float accel_radius = DEFAULT_ACCEL_MOUNT_RADIUS_CM;
  EEPROM.get(EEPROM_ACCEL_RADIUS_BYTE1_LOC, accel_radius);
  return accel_radius;
}

#endif
