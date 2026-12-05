// This module handles calculation and timing loop for Counterclockwise (CCW) translational drift
// using 400 Hz bidirectional 3D ESCs (1500 us neutral/stop, 1501..2000 us CCW spin)
// and 4-channel FlySky FS2A PWM inputs (CH1 Roll, CH2 Pitch, CH3 Throttle/Arm, CH4 Yaw/Heading Trim).

#include <Arduino.h>
#include <math.h>
#include <esp_timer.h>
#include "melty_config.h"
#include "motor_driver.h"
#include "rc_handler.h"
#include "spin_control.h"
#include "accel_handler.h"
#include "config_storage.h"
#include "led_driver.h"
#include "battery_monitor.h"

#ifdef USE_PID_THROTTLE_CONTROL
#include <PID_v1.h>
#endif

#define ACCEL_MOUNT_RADIUS_MINIMUM_CM 0.2                 // Never allow interactive config to set below this value
#define LEFT_RIGHT_CONFIG_RADIUS_ADJUST_DIVISOR 100.0f    // How quick accel. radius is adjusted in config mode (larger values = slower)
#define LEFT_RIGHT_CONFIG_LED_ADJUST_DIVISOR 0.2f         // How quick LED heading is adjusted in config mode (larger values = slower)

#define MAX_TRANSLATION_ROTATION_INTERVAL_US ((1.0f / MIN_TRANSLATION_RPM) * 60.0f * 1000.0f * 1000.0f)
#define MAX_TRACKING_ROTATION_INTERVAL_US (MAX_TRANSLATION_ROTATION_INTERVAL_US * 2.0f)

static float led_offset_percent = DEFAULT_LED_OFFSET_PERCENT;

static unsigned int highest_rpm = 0;
static bool config_mode = false;   // true if we are in config mode

static float local_accel_correction_factor = 0.0f;

// Variables for the PID
double pid_current_rpm = 0.0;     // Input to the PID: Current RPM
double pid_target_rpm = 0.0;      // Setpoint for the PID: Target RPM
double pid_throttle_output = 0.0; // Output from the PID (0..1023)

#ifdef USE_PID_THROTTLE_CONTROL
PID throttle_pid(&pid_current_rpm, &pid_throttle_output, &pid_target_rpm, PID_KP, PID_KI, PID_KD, P_ON_E, DIRECT);
#endif

// Melty parameters initialized with safe 1500 us neutral values
melty_parameters_t melty_parameters = {
  false,                // spin_enabled
  1,                    // translation_enabled
  0,                    // throttle_perk
  ESC_PWM_NEUTRAL_US,   // throttle_high_pwm_us (1500 us)
  ESC_PWM_NEUTRAL_US,   // throttle_low_pwm_us (1500 us)
  100000,               // rotation_interval_us
  0,                    // led_start
  0,                    // led_stop
  0,                    // motor_start_phase_1
  50000,                // motor_start_phase_2
  0                     // led_shimmer
};

// Globals for CCW angular integration state
unsigned long start_time = 0;
unsigned long time_spent_this_rotation_us = 0;

static esp_timer_handle_t spin_timer_handle = NULL;
static void update_heading_led(struct melty_parameters_t melty_parameters, unsigned long time_spent_this_rotation_us);
static void get_melty_parameters(melty_parameters_t *melty_parameters);

// The 2000 Hz CCW spin control loop (runs in esp_timer high-priority task context)
static void IRAM_ATTR spin_timer_callback(void* arg) {
  (void)arg;
  if (!melty_parameters.spin_enabled) {
    return;
  }

  time_spent_this_rotation_us = micros() - start_time;

  if (melty_parameters.rotation_interval_us > 0) {
    while (time_spent_this_rotation_us >= melty_parameters.rotation_interval_us) {
      time_spent_this_rotation_us -= melty_parameters.rotation_interval_us;
      start_time += melty_parameters.rotation_interval_us;
    }
  }

  // Determine whether we are in the first 180-degree CCW half-rotation [phase_1, phase_2)
  // or the second 180-degree CCW half-rotation, accounting for wrap-around from HEADING_OFFSET_DEG + stick angle.
  bool in_first_half_rotation;
  if (melty_parameters.motor_start_phase_1 <= melty_parameters.motor_start_phase_2) {
    in_first_half_rotation = (time_spent_this_rotation_us >= melty_parameters.motor_start_phase_1 &&
                              time_spent_this_rotation_us < melty_parameters.motor_start_phase_2);
  } else {
    in_first_half_rotation = (time_spent_this_rotation_us >= melty_parameters.motor_start_phase_1 ||
                              time_spent_this_rotation_us < melty_parameters.motor_start_phase_2);
  }

  // Alternate high and low clamped pulse widths [1500..2000 us] across Motor 1 and Motor 2 every 180 deg
  if (in_first_half_rotation) {
    motors_on_direct(melty_parameters.throttle_high_pwm_us, melty_parameters.throttle_low_pwm_us);
  } else {
    motors_on_direct(melty_parameters.throttle_low_pwm_us, melty_parameters.throttle_high_pwm_us);
  }

  // Display heading LED at the target CCW rotational heading
  update_heading_led(melty_parameters, time_spent_this_rotation_us);
}

void init_spin_timer() {
  const esp_timer_create_args_t timer_args = {
    .callback = &spin_timer_callback,
    .arg = NULL,
    .dispatch_method = ESP_TIMER_TASK,
    .name = "spin_timer",
    .skip_unhandled_events = true
  };
  esp_timer_create(&timer_args, &spin_timer_handle);
  esp_timer_start_periodic(spin_timer_handle, 500); // 500 us = 2000 Hz
}

void init_pid() {
  #ifdef USE_PID_THROTTLE_CONTROL
  throttle_pid.SetOutputLimits(0.0, 1023.0);
  throttle_pid.SetSampleTime(20);
  #endif
}

static float get_safe_saved_correction_factor() {
  float saved = get_correction_factor(0.0f);
  if (isnan(saved) || isinf(saved)) {
    return 0.0f;
  }
  return constrain(saved, -0.90f, 4.0f);
}

// Loads settings from EEPROM
void load_melty_config_settings() {
#ifdef ENABLE_EEPROM_STORAGE
  led_offset_percent = constrain((float)load_heading_led_offset(), 0.0f, 99.0f);
  local_accel_correction_factor = get_safe_saved_correction_factor();
#endif
}

// Saves settings to EEPROM
void save_melty_config_settings() {
  clear_correction_table();
  set_correction_factor(0.0f, local_accel_correction_factor);
#ifdef ENABLE_EEPROM_STORAGE
  int led_offset_int = (int)lroundf(led_offset_percent) % 100;
  if (led_offset_int < 0) led_offset_int += 100;
  save_heading_led_offset(led_offset_int);
  save_parameters();
#endif
}

void toggle_config_mode() {
  config_mode = !config_mode;

  if (config_mode) {
    set_accel_zero_offset();
    local_accel_correction_factor = get_safe_saved_correction_factor();
  }
  highest_rpm = 0;
}

bool get_config_mode() {
  return config_mode;
}

float get_accel_correction_factor() {
  return config_mode ? local_accel_correction_factor : get_safe_saved_correction_factor();
}

float get_led_offset_percent() {
  return led_offset_percent;
}

int get_max_rpm() {
  return highest_rpm;
}

// Calculates rotation period for Counterclockwise (CCW) spin and applies CH4 Yaw heading precession trim
static void get_rotation_interval_us(melty_parameters_t *melty_parameters) {
  float rpm = get_uncorrected_rpm();
  if (isnan(rpm) || isinf(rpm) || rpm < 0.0f) {
    rpm = 0.0f;
  }

  pid_current_rpm = rpm;

  if (get_config_mode()) {
    rpm = rpm + rpm * local_accel_correction_factor;
  } else {
    rpm = rpm + rpm * get_correction_factor(rpm);
  }

  if (rpm > highest_rpm || highest_rpm == 0) highest_rpm = (unsigned int)rpm;

  // Apply CH4 (Yaw / Heading Precession Trim) for CCW rotation:
  // Left yaw (CH4 < 1500 us, negative) precesses heading CCW (with spin -> longer period / lower effective RPM),
  // Right yaw (CH4 > 1500 us, positive) precesses heading CW (against spin -> shorter period / higher effective RPM).
  if (melty_parameters->translation_enabled == 1 && rc_get_is_lr_in_normal_deadzone() == false) {
    float rpm_adjustment_factor = ((float)(rc_get_leftright() / (float)NOMINAL_PULSE_RANGE) / LEFT_RIGHT_HEADING_CONTROL_DIVISOR) * (float)rc_get_spin_dir();
    rpm = rpm + (rpm * rpm_adjustment_factor);
  }

  float safe_rpm = max(rpm, 1.0f);
  unsigned long instant_rotation_interval = (unsigned long)((1.0f / safe_rpm) * 60.0f * 1000.0f * 1000.0f);
  melty_parameters->rotation_interval_us = instant_rotation_interval;
}

// Performs changes to melty parameters when in config mode
static void handle_config_mode(melty_parameters_t *melty_parameters) {
  int forback = rc_get_forback_bit();

  // If forback neutral - adjust accelerometer correction factor via CH4
  if (forback == RC_FORBACK_NEUTRAL) {
    melty_parameters->translation_enabled = 0;

    if (rc_get_is_lr_in_config_deadzone() == false) {
      melty_parameters->led_shimmer = 1;
      float adjustment_factor = (float)(rc_get_leftright() / (float)NOMINAL_PULSE_RANGE) / LEFT_RIGHT_CONFIG_RADIUS_ADJUST_DIVISOR;
      local_accel_correction_factor = constrain(local_accel_correction_factor + adjustment_factor, -0.90f, 4.0f);
    }
  }

  // If forback backward - adjust LED heading offset via CH4 (don't translate)
  if (forback == RC_FORBACK_BACKWARD) {
    melty_parameters->translation_enabled = 0;

    if (rc_get_is_lr_in_config_deadzone() == false) {
      melty_parameters->led_shimmer = 1;
      float adjustment_factor = (float)(rc_get_leftright() / (float)NOMINAL_PULSE_RANGE);
      adjustment_factor = adjustment_factor / LEFT_RIGHT_CONFIG_LED_ADJUST_DIVISOR;
      led_offset_percent = led_offset_percent - adjustment_factor;

      if (led_offset_percent > 99.0f) led_offset_percent = 0.0f;
      if (led_offset_percent < 0.0f) led_offset_percent = 99.0f;
    }
  }
}

// Calculates all parameters needed for a single CCW rotation
static void get_melty_parameters(melty_parameters_t *melty_parameters) {
  melty_parameters->led_shimmer = 0;
  melty_parameters->translation_enabled = 1;

  // Combine interactive LED offset percent with HEADING_OFFSET_DEG from melty_config.h
  float heading_offset_deg_norm = fmodf((float)HEADING_OFFSET_DEG, 360.0f);
  if (heading_offset_deg_norm < 0.0f) {
    heading_offset_deg_norm += 360.0f;
  }
  float heading_offset_fraction = heading_offset_deg_norm / 360.0f;

  float led_offset_portion = fmodf((led_offset_percent / 100.0f) + heading_offset_fraction, 1.0f);
  if (led_offset_portion < 0.0f) {
    led_offset_portion += 1.0f;
  }

  if (get_config_mode() == true) {
    handle_config_mode(melty_parameters);
  }

  get_rotation_interval_us(melty_parameters);

  // Don't track heading if we are too slow
  if (melty_parameters->rotation_interval_us > (unsigned long)MAX_TRACKING_ROTATION_INTERVAL_US) {
    melty_parameters->rotation_interval_us = (unsigned long)MAX_TRACKING_ROTATION_INTERVAL_US;
  }

  // LED width changes with RPM
  float led_on_portion = (float)(pid_current_rpm / MAX_TARGET_RPM);
  if (led_on_portion < 0.10f) led_on_portion = 0.10f;
  if (led_on_portion > 0.90f) led_on_portion = 0.90f;

  unsigned long led_on_us = (unsigned long)(led_on_portion * melty_parameters->rotation_interval_us);
  unsigned long led_offset_us = (unsigned long)(led_offset_portion * melty_parameters->rotation_interval_us);

  long led_start_signed = (long)led_offset_us - (long)(led_on_us / 2);
  if (led_start_signed < 0) {
    led_start_signed += melty_parameters->rotation_interval_us;
  }
  melty_parameters->led_start = (unsigned long)led_start_signed;

  melty_parameters->led_stop = melty_parameters->led_start + led_on_us;
  if (melty_parameters->led_stop > melty_parameters->rotation_interval_us) {
    melty_parameters->led_stop -= melty_parameters->rotation_interval_us;
  }

  // 2D translational drift from CH1 (Roll / Strafe) and CH2 (Pitch / Forward-Back)
  int translate_mag = rc_get_translation_magnitude(); // 0..512
  float stick_angle_deg = rc_get_translation_angle_deg(); // 0..360 deg in CCW frame

  float total_phase_deg = fmodf(heading_offset_deg_norm + stick_angle_deg, 360.0f);
  if (total_phase_deg < 0.0f) {
    total_phase_deg += 360.0f;
  }
  float total_phase_fraction = total_phase_deg / 360.0f;

  // 180-degree half-rotation phase transition timing shifted by HEADING_OFFSET_DEG + 2D stick direction
  unsigned long phase_offset_us = (unsigned long)(total_phase_fraction * melty_parameters->rotation_interval_us);
  unsigned long half_rotation_us = melty_parameters->rotation_interval_us / 2;

  melty_parameters->motor_start_phase_1 = phase_offset_us % melty_parameters->rotation_interval_us;
  melty_parameters->motor_start_phase_2 = (melty_parameters->motor_start_phase_1 + half_rotation_us) % melty_parameters->rotation_interval_us;

  int raw_rc_throttle = rc_get_throttle_perk();
  melty_parameters->throttle_perk = raw_rc_throttle;

  // If disarmed (CH3 < 1050 us) or signal unhealthy, output 1500 us neutral on both motors
  if (!rc_is_armed() || raw_rc_throttle <= 0) {
    melty_parameters->throttle_high_pwm_us = ESC_PWM_NEUTRAL_US;
    melty_parameters->throttle_low_pwm_us = ESC_PWM_NEUTRAL_US;
  } else {
    int spin_dir = rc_get_spin_dir();
    #ifdef USE_PID_THROTTLE_CONTROL
    pid_target_rpm = MAX_TARGET_RPM * raw_rc_throttle / 1023.0;
    throttle_pid.Compute();
    int base_span_us = (int)((constrain(pid_throttle_output, 0.0, 1023.0) / 1023.0) * (ESC_PWM_MAX_CCW_US - ESC_PWM_NEUTRAL_US));
    int base_us = ESC_PWM_NEUTRAL_US + (spin_dir * base_span_us);
    #else
    // Direct mapping: CH3 1050..2000 us -> 1500..2000 us (Normal +1) or 1500..1000 us (Flipped -1)
    int base_us = rc_get_throttle_pwm_us();
    #endif
    if (spin_dir >= 0) {
      base_us = constrain(base_us, ESC_PWM_NEUTRAL_US, ESC_PWM_MAX_CCW_US);
    } else {
      base_us = constrain(base_us, ESC_PWM_MAX_CW_US, ESC_PWM_NEUTRAL_US);
    }

    // Pure spin below MIN_TRANSLATION_RPM or when CH1/CH2 translation stick is centered (translate_mag == 0)
    int delta_us = 0;
    if (melty_parameters->translation_enabled == 1 && translate_mag > 0 && pid_current_rpm >= MIN_TRANSLATION_RPM) {
      float trans_trim = rc_get_trans_trim();
      int active_span_us = abs(base_us - ESC_PWM_NEUTRAL_US);
      delta_us = (int)((translate_mag * active_span_us * trans_trim) / 1024.0f);
    }

    // Clamp both high and low phases within the active spin direction ([1500, 2000] Normal or [1000, 1500] Flipped)
    // so the slower motor coasts/brakes toward 1500 us neutral rather than reversing mid-spin.
    if (spin_dir >= 0) {
      melty_parameters->throttle_high_pwm_us = constrain(base_us + delta_us, ESC_PWM_NEUTRAL_US, ESC_PWM_MAX_CCW_US);
      melty_parameters->throttle_low_pwm_us  = constrain(base_us - delta_us, ESC_PWM_NEUTRAL_US, ESC_PWM_MAX_CCW_US);
    } else {
      melty_parameters->throttle_high_pwm_us = constrain(base_us - delta_us, ESC_PWM_MAX_CW_US, ESC_PWM_NEUTRAL_US);
      melty_parameters->throttle_low_pwm_us  = constrain(base_us + delta_us, ESC_PWM_MAX_CW_US, ESC_PWM_NEUTRAL_US);
    }
  }

#ifdef BATTERY_ALERT_ENABLED
  if (battery_voltage_low() == true) melty_parameters->led_shimmer = 1;
#endif
}

// Turns on heading LED at appropriate timing
static void update_heading_led(struct melty_parameters_t melty_parameters, unsigned long time_spent_this_rotation_us) {
  if (melty_parameters.led_start > melty_parameters.led_stop) {
    if (time_spent_this_rotation_us >= melty_parameters.led_start || time_spent_this_rotation_us <= melty_parameters.led_stop) {
      heading_led_on(melty_parameters.led_shimmer);
    } else {
      heading_led_off();
    }
  } else {
    if (time_spent_this_rotation_us >= melty_parameters.led_start && time_spent_this_rotation_us <= melty_parameters.led_stop) {
      heading_led_on(melty_parameters.led_shimmer);
    } else {
      heading_led_off();
    }
  }
}

// Cut the motors to 1500 us neutral!
void disable_spin() {
  #ifdef USE_PID_THROTTLE_CONTROL
  throttle_pid.SetMode(MANUAL);
  #endif

  melty_parameters.spin_enabled = false;
  melty_parameters.throttle_high_pwm_us = ESC_PWM_NEUTRAL_US;
  melty_parameters.throttle_low_pwm_us = ESC_PWM_NEUTRAL_US;
  motors_off();
}

void enable_spin() {
  if (!melty_parameters.spin_enabled) {
    #ifdef USE_PID_THROTTLE_CONTROL
    throttle_pid.SetMode(AUTOMATIC);
    #endif

    start_time = micros();
    melty_parameters.spin_enabled = true;
  }
}

void spin_one_iteration(void) {
  get_melty_parameters(&melty_parameters);
  delay(20);
}
