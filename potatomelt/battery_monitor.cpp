#include <Arduino.h>
#include "melty_config.h"
#include "battery_monitor.h"

// Returns battery voltage (ESP32 12-bit ADC: 0..4095, 3.3V full-scale)
float get_battery_voltage() {
  return (analogRead(BATTERY_ADC_PIN) * (ARDUINIO_VOLTAGE / 4095.0f)) * VOLTAGE_DIVIDER;
}

// Check for low battery - alarms after consecutive reads to prevent ADC noise false alarms
bool battery_voltage_low() {
  static int low_bat_count = 0;
  if (get_battery_voltage() < BATTERY_ADC_WARN_VOLTAGE_THRESHOLD * BATTERY_CELL_COUNT) {
    low_bat_count++;
  } else {
    low_bat_count = 0;
  }
  return (low_bat_count > LOW_BAT_REPEAT_READS_BEFORE_ALARM);
}

// Check for critically low battery
bool battery_voltage_crit() {
  static int crit_bat_count = 0;
  float v = get_battery_voltage();
  if (v < BATTERY_ADC_HALT_VOLTAGE_THRESHOLD * BATTERY_CELL_COUNT && v > BATTERY_UNPLUGGED_VOLTAGE_THRESHOLD) {
    crit_bat_count++;
  } else {
    crit_bat_count = 0;
  }
  return (crit_bat_count > LOW_BAT_REPEAT_READS_BEFORE_ALARM);
}
