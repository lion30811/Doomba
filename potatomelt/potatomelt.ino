#include <SparkFun_LIS331.h>
#include <Arduino.h>

// See melty_config.h for configuration parameters

#include "rc_handler.h"
#include "melty_config.h"
#include "motor_driver.h"
#include "accel_handler.h"
#include "spin_control.h"
#include "config_storage.h"
#include "led_driver.h"
#include "battery_monitor.h"

#ifdef ENABLE_TANK_MODE
#include "tank_control.h"
#endif

#ifdef ENABLE_WATCHDOG
#include <esp_task_wdt.h>
#endif

void service_watchdog() {
#ifdef ENABLE_WATCHDOG
  esp_task_wdt_reset();
#endif
}

// dumps out diagnostics info
static void echo_diagnostics() {
  Serial.print("Net Radial G: "); Serial.print(get_accel_force_g());
  Serial.print("  zOffset G: "); Serial.print(get_accel_z_offset());
  Serial.print("  RPM: "); Serial.print(get_uncorrected_rpm());
  Serial.print("  RC Health: "); Serial.print(rc_signal_is_healthy());
  Serial.print("  Armed: "); Serial.print(rc_is_armed());
  Serial.print("  CH1(Roll): "); Serial.print(rc_get_ch1_us());
  Serial.print("  CH2(Pitch): "); Serial.print(rc_get_ch2_us());
  Serial.print("  CH3(Thr): "); Serial.print(rc_get_ch3_us());
  Serial.print("  CH4(Yaw): "); Serial.print(rc_get_ch4_us());

#ifdef BATTERY_ALERT_ENABLED
  Serial.print("  Bat V: "); Serial.print(get_battery_voltage());
#endif 
  
#ifdef ENABLE_EEPROM_STORAGE  
  Serial.print("  Heading Offset Deg: "); Serial.print(HEADING_OFFSET_DEG);
#endif  
  float accel_corr = get_accel_correction_factor();
  float rpm_scale = max(1.0f + accel_corr, 0.1f);
  float eff_radius_cm = (ACCEL_RADIUS * 100.0f) / (rpm_scale * rpm_scale);
  Serial.print("  Config: "); Serial.print(get_config_mode());
  Serial.print("  Accel Corr: "); Serial.print(accel_corr, 4);
  Serial.print("  Eff Radius cm: "); Serial.print(eff_radius_cm, 2);
  Serial.print("  LED Offset %: "); Serial.print(get_led_offset_percent(), 1);
  Serial.print("  Spin Dir: "); Serial.print(rc_get_spin_dir() >= 0 ? "CCW(+1)" : "CW(-1)");
  Serial.println("");
}

// loops until a good RC signal is detected and throttle is disarmed (<1050 us)
static void wait_for_rc_good_and_zero_throttle() {
  while (rc_signal_is_healthy() == false || rc_is_armed()) {
    disable_spin(); // Outputs 1500 us neutral on both motor pins

    // "slow on/off" for LED while waiting for signal
    heading_led_on(0); delay(250);
    heading_led_off(); delay(250);
    
    // services watchdog and echo diagnostics while we are waiting for RC signal
    service_watchdog();
    echo_diagnostics();
  }
}

// Used to flash out max recorded RPM 100's of RPMs
static void display_rpm_if_requested() {
  if (rc_get_forback_bit() == RC_FORBACK_FORWARD) {
    delay(750);
    if (rc_get_forback_bit() == RC_FORBACK_FORWARD && !rc_is_armed()) {
      for (int x = 0; x < get_max_rpm() && !rc_is_armed(); x = x + 100) {
        service_watchdog();
        delay(600); heading_led_on(0);
        delay(20); heading_led_off();
      }
      delay(1500);
    }
  }
}

// checks if user has requested to enter / exit config mode
static void check_config_mode() {
  if (rc_get_forback_bit() == RC_FORBACK_BACKWARD) {
    delay(750);
    if (rc_get_forback_bit() == RC_FORBACK_BACKWARD) {
      toggle_config_mode(); 
      if (get_config_mode() == false) save_melty_config_settings();
      
      while (rc_get_forback_bit() == RC_FORBACK_BACKWARD) {
        service_watchdog();
      }
    }
  }    
}

static void check_accel_config_clear() {
  if (get_config_mode() && rc_get_accel_save()) {
    delay(750);
    if (rc_get_accel_save()) {
      clear_correction_table();
    }
  }
}

// Checks if user held CH1 (Roll) past SPIN_DIR_TOGGLE_THRESH_US while disarmed and CH2 neutral
// to toggle spin direction between Normal (+1 CCW) and Flipped (-1 CW).
static void check_spin_dir_toggle() {
  if (rc_is_armed() || rc_get_forback_bit() != RC_FORBACK_NEUTRAL) {
    return;
  }
  if (abs(rc_get_strafe_lr()) <= SPIN_DIR_TOGGLE_THRESH_US) {
    return;
  }

  unsigned long hold_start_ms = millis();
  while (millis() - hold_start_ms < SPIN_DIR_TOGGLE_HOLD_MS) {
    disable_spin();
    service_watchdog();
    delay(20);
    if (!rc_signal_is_healthy() || rc_is_armed() ||
        rc_get_forback_bit() != RC_FORBACK_NEUTRAL ||
        abs(rc_get_strafe_lr()) <= SPIN_DIR_TOGGLE_THRESH_US) {
      return;
    }
  }

  rc_toggle_spin_dir();

  // 3-flash confirmation burst on the heading LED
  for (int i = 0; i < 3; i++) {
    service_watchdog();
    heading_led_on(0); delay(60);
    heading_led_off(); delay(60);
  }

  while (rc_signal_is_healthy() && !rc_is_armed() && abs(rc_get_strafe_lr()) > SPIN_DIR_TOGGLE_THRESH_US) {
    disable_spin();
    service_watchdog();
    delay(20);
  }
}

// handles the bot when disarmed (CH3 < 1050 us, with RC signal healthy)
static void handle_bot_idle() {
  disable_spin(); // Outputs 1500 us neutral on both motor pins
  
  int idle_blink_on_ms = (rc_get_spin_dir() >= 0) ? 30 : 120;
  heading_led_on(0); delay(idle_blink_on_ms);
  heading_led_off(); delay(120);

  if (get_config_mode() == true) {
    heading_led_off(); delay(400);
    heading_led_on(0); delay(30);
    heading_led_off(); delay(140);
  }

  check_config_mode();
  check_spin_dir_toggle();
  check_accel_config_clear();
  display_rpm_if_requested();
  echo_diagnostics();
}

#ifdef BATTERY_CRIT_HALT_ENABLED
static void handle_battery_crit() {
  disable_spin(); // Outputs 1500 us neutral on both motor pins (10.8V 3S halt)
    
  // Morse 'B' (-...)
  heading_led_on(0); delay(300);
  heading_led_off(); delay(100);

  for(int i = 0; i < 3; i++) {
    heading_led_on(0); delay(100);
    heading_led_off(); delay(100);
  }

  delay(600);
  service_watchdog();
  echo_diagnostics();
}
#endif

// Arduino initial setup function
void setup() {
  Serial.begin(115200);

  // Initialize 400 Hz 16-bit PWM and hold 1500 us neutral on GPIO 18 & GPIO 19 immediately
  init_motors();
  init_led();

#ifdef ENABLE_WATCHDOG
  esp_task_wdt_config_t twdt_config = {
    .timeout_ms = WATCH_DOG_TIMEOUT_MS,
    .idle_core_mask = 0,
    .trigger_panic = true
  };
  if (esp_task_wdt_reconfigure(&twdt_config) != ESP_OK) {
    esp_task_wdt_init(&twdt_config);
  }
  esp_task_wdt_add(NULL);
#endif

  init_rc();
  // Initializes H3LIS331DL (0x19, +/-400g) and averages 200 stationary Z-axis samples for zOffset
  init_accel();
  
#ifdef ENABLE_EEPROM_STORAGE  
  load_melty_config_settings();
#endif

  // Hold 1500 us neutral during setup() so both bidirectional 3D ESCs arm cleanly on power-up
  unsigned long arm_start_ms = millis();
  while (millis() - arm_start_ms < ESC_ARM_HOLD_MS) {
    disable_spin();
    service_watchdog();
    delay(50);
  }

#ifdef JUST_DO_DIAGNOSTIC_LOOP
  while (1) {
    disable_spin();
    service_watchdog();
    echo_diagnostics();
    delay(250);
  }
#endif

  init_pid();
  init_spin_timer();

#ifdef VERIFY_RC_THROTTLE_ZERO_AT_BOOT 
  wait_for_rc_good_and_zero_throttle();
  delay(RC_SIGNAL_TIMEOUT_MS + 1);
  wait_for_rc_good_and_zero_throttle();
#endif
}

// main control loop
void loop() {
  service_watchdog();

#ifdef BATTERY_CRIT_HALT_ENABLED
  if(battery_voltage_crit()) {
    handle_battery_crit(); // Holds 1500 us neutral on both motors
    return;
  }
#endif

  if (rc_signal_is_healthy() == false) {
    disable_spin(); // Failsafe: holds 1500 us neutral on both motors
    
    heading_led_on(0); delay(30);
    heading_led_off(); delay(600);
    
    echo_diagnostics();
    return;
  }

#ifdef ENABLE_TANK_MODE
  if (rc_get_tank_mode()) {
    disable_spin();
    handle_tank_mode();
    return;
  }
#endif

  // Armed when CH3 >= 1050 us; Disarmed (1500 us stop on both motors) when CH3 < 1050 us
  if (rc_is_armed()) {
    enable_spin();
    spin_one_iteration();  
  } else {    
    handle_bot_idle(); // Holds 1500 us neutral on both motors
  }
}
