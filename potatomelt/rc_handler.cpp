// This module handles 4-channel standard RC PWM input from a FlySky FS2A 4CH receiver
// using hardware pin CHANGE interrupts on GPIO 33 (CH1), GPIO 32 (CH2), GPIO 35 (CH3), and GPIO 34 (CH4).

#include <Arduino.h>
#include <math.h>
#include "rc_handler.h"
#include "melty_config.h"
#include "motor_driver.h"

// Volatile ISR state for measuring high pulse widths in microseconds
static volatile uint32_t ch1_rise_us = 0;
static volatile uint32_t ch2_rise_us = 0;
static volatile uint32_t ch3_rise_us = 0;
static volatile uint32_t ch4_rise_us = 0;

static volatile int ch1_pulse_us = CENTER_RC_PULSE_US; // CH1: Roll / Strafe Left-Right
static volatile int ch2_pulse_us = CENTER_RC_PULSE_US; // CH2: Pitch / Drive Forward-Back
static volatile int ch3_pulse_us = 0;                  // CH3: Throttle / Arm (0 until valid signal received)
static volatile int ch4_pulse_us = CENTER_RC_PULSE_US; // CH4: Yaw / Heading Precession Trim

static volatile uint32_t ch3_last_valid_us = 0;
static volatile bool ch3_ever_valid = false;
static volatile int spin_dir = 1; // +1 = Normal CCW (1500..2000 us), -1 = Flipped CW (1500..1000 us)

static void IRAM_ATTR isr_ch1() {
  uint32_t now = micros();
  if (digitalRead(RC_CH1_PIN) == HIGH) {
    ch1_rise_us = now;
  } else {
    uint32_t width = now - ch1_rise_us;
    if (width >= MIN_VALID_RC_PULSE_US && width <= MAX_VALID_RC_PULSE_US) {
      ch1_pulse_us = (int)width;
    }
  }
}

static void IRAM_ATTR isr_ch2() {
  uint32_t now = micros();
  if (digitalRead(RC_CH2_PIN) == HIGH) {
    ch2_rise_us = now;
  } else {
    uint32_t width = now - ch2_rise_us;
    if (width >= MIN_VALID_RC_PULSE_US && width <= MAX_VALID_RC_PULSE_US) {
      ch2_pulse_us = (int)width;
    }
  }
}

static void IRAM_ATTR isr_ch3() {
  uint32_t now = micros();
  if (digitalRead(RC_CH3_PIN) == HIGH) {
    ch3_rise_us = now;
  } else {
    uint32_t width = now - ch3_rise_us;
    ch3_pulse_us = (int)width;
    if (width >= MIN_VALID_RC_PULSE_US && width <= MAX_VALID_RC_PULSE_US) {
      ch3_last_valid_us = now;
      ch3_ever_valid = true;
    }
  }
}

static void IRAM_ATTR isr_ch4() {
  uint32_t now = micros();
  if (digitalRead(RC_CH4_PIN) == HIGH) {
    ch4_rise_us = now;
  } else {
    uint32_t width = now - ch4_rise_us;
    if (width >= MIN_VALID_RC_PULSE_US && width <= MAX_VALID_RC_PULSE_US) {
      ch4_pulse_us = (int)width;
    }
  }
}

void init_rc(void) {
  pinMode(RC_CH1_PIN, INPUT);
  pinMode(RC_CH2_PIN, INPUT);
  pinMode(RC_CH3_PIN, INPUT);
  pinMode(RC_CH4_PIN, INPUT);

  attachInterrupt(digitalPinToInterrupt(RC_CH1_PIN), isr_ch1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RC_CH2_PIN), isr_ch2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RC_CH3_PIN), isr_ch3, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RC_CH4_PIN), isr_ch4, CHANGE);
}

int rc_get_ch1_us() { return ch1_pulse_us; }
int rc_get_ch2_us() { return ch2_pulse_us; }
int rc_get_ch3_us() { return ch3_pulse_us; }
int rc_get_ch4_us() { return ch4_pulse_us; }

unsigned long compute_checksum() {
  return (unsigned long)ch1_pulse_us * 64 +
         (unsigned long)ch2_pulse_us * 16 +
         (unsigned long)ch3_pulse_us * 4 +
         (unsigned long)ch4_pulse_us;
}

// Verify CH3 (Throttle) has received a valid pulse (900..2100 us) within the last 50 ms.
// On timeout or out-of-range pulse, immediately command 1500 us neutral on both ESCs.
bool rc_signal_is_healthy() {
  uint32_t now_us = micros();
  uint32_t last_valid = ch3_last_valid_us;
  int current_ch3 = ch3_pulse_us;
  bool ever_valid = ch3_ever_valid;

  bool pulse_in_range = (current_ch3 >= MIN_VALID_RC_PULSE_US && current_ch3 <= MAX_VALID_RC_PULSE_US);
  bool within_timeout = ever_valid && ((now_us - last_valid) <= (uint32_t)(RC_SIGNAL_TIMEOUT_MS * 1000UL));

  if (!pulse_in_range || !within_timeout) {
    motors_off(); // Immediately command 1500 us neutral on both ESCs
    return false;
  }
  return true;
}

// CH3 < 1050 us is disarmed; CH3 >= 1050 us (with healthy signal) is armed
bool rc_is_armed() {
  if (!rc_signal_is_healthy()) {
    return false;
  }
  return (ch3_pulse_us >= ARM_THROTTLE_THRESHOLD_US);
}

// Returns 0 when disarmed (CH3 < 1050 us), or 1..1023 mapped from CH3 (1050..2000 us)
int rc_get_throttle_perk() {
  if (!rc_is_armed()) {
    return 0;
  }
  int clamped_us = constrain(ch3_pulse_us, ARM_THROTTLE_THRESHOLD_US, FULL_THROTTLE_PULSE_LENGTH);
  int perk = ((clamped_us - ARM_THROTTLE_THRESHOLD_US) * 1023) / (FULL_THROTTLE_PULSE_LENGTH - ARM_THROTTLE_THRESHOLD_US);
  return max(1, constrain(perk, 0, 1023));
}

// Maps CH3 directly to 1500 us when disarmed (<1050 us), or 1500..2000 us (Normal +1) / 1500..1000 us (Flipped -1) when armed (1050..2000 us)
int rc_get_throttle_pwm_us() {
  if (!rc_is_armed()) {
    return ESC_PWM_NEUTRAL_US;
  }
  int dir = (spin_dir >= 0) ? 1 : -1;
  int clamped_us = constrain(ch3_pulse_us, ARM_THROTTLE_THRESHOLD_US, FULL_THROTTLE_PULSE_LENGTH);
  int span_us = ((clamped_us - ARM_THROTTLE_THRESHOLD_US) * (ESC_PWM_MAX_CCW_US - ESC_PWM_NEUTRAL_US)) /
                (FULL_THROTTLE_PULSE_LENGTH - ARM_THROTTLE_THRESHOLD_US);
  int pwm_us = ESC_PWM_NEUTRAL_US + (dir * span_us);
  if (dir >= 0) {
    return constrain(pwm_us, ESC_PWM_NEUTRAL_US, ESC_PWM_MAX_CCW_US);
  }
  return constrain(pwm_us, ESC_PWM_MAX_CW_US, ESC_PWM_NEUTRAL_US);
}

// CH1 Roll / Strafe Left-Right displacement from 1500 us center (-500..+500 us)
int rc_get_strafe_lr() {
  if (!rc_signal_is_healthy()) return 0;
  int clamped = constrain(ch1_pulse_us, MIN_RC_PULSE_LENGTH, MAX_RC_PULSE_LENGTH);
  int disp = clamped - CENTER_RC_PULSE_US;
  if (abs(disp) < LR_NORMAL_DEADZONE_WIDTH) return 0;
  return disp;
}

// CH2 Pitch / Forward-Back displacement from 1500 us center (-500..+500 us)
int rc_get_forback_trans() {
  if (!rc_signal_is_healthy()) return 0;
  int clamped = constrain(ch2_pulse_us, MIN_RC_PULSE_LENGTH, MAX_RC_PULSE_LENGTH);
  int disp = clamped - CENTER_FORBACK_PULSE_LENGTH;
  if (abs(disp) < LR_NORMAL_DEADZONE_WIDTH) return 0;
  return disp;
}

// 2D translation magnitude combining CH1 (Roll) and CH2 (Pitch), scaled 0..512
int rc_get_translation_magnitude() {
  int dx = rc_get_strafe_lr();
  int dy = rc_get_forback_trans();
  if (dx == 0 && dy == 0) return 0;
  float mag_us = sqrtf((float)(dx * dx + dy * dy));
  int mag_scaled = (int)((min(mag_us, 500.0f) / 500.0f) * 512.0f);
  return constrain(mag_scaled, 0, 512);
}

// 2D translation angle in degrees (0..360 deg in spin frame: 0 = Pitch Forward, 90 = Roll Left in CCW / reversed for Flipped CW)
float rc_get_translation_angle_deg() {
  int dx = rc_get_strafe_lr();
  int dy = rc_get_forback_trans();
  if (dx == 0 && dy == 0) return 0.0f;
  int dir = (spin_dir >= 0) ? 1 : -1;
  // atan2(-dx * dir, dy): Forward (dx=0, dy>0) -> 0 deg; keeps lateral strafe world-consistent when spin direction flips
  float angle_rad = atan2f((float)(-dx * dir), (float)dy);
  float angle_deg = angle_rad * (180.0f / (float)PI);
  if (angle_deg < 0.0f) {
    angle_deg += 360.0f;
  }
  return angle_deg;
}

// Returns RC_FORBACK_FORWARD, RC_FORBACK_BACKWARD or RC_FORBACK_NEUTRAL based on CH2 Pitch
rc_forback rc_get_forback_bit() {
  if (!rc_signal_is_healthy()) return RC_FORBACK_NEUTRAL;
  int rc_forback_offset = ch2_pulse_us - CENTER_FORBACK_PULSE_LENGTH;

  if (rc_forback_offset > FORBACK_MIN_THRESH_PULSE_LENGTH) return RC_FORBACK_FORWARD;
  if (rc_forback_offset < (FORBACK_MIN_THRESH_PULSE_LENGTH * -1)) return RC_FORBACK_BACKWARD;
  return RC_FORBACK_NEUTRAL;
}

// CH4 Yaw / Heading LED Precession Trim displacement from 1500 us center (-500..+500 us)
int rc_get_leftright() {
  if (!rc_signal_is_healthy()) return 0;
  int clamped = constrain(ch4_pulse_us, MIN_RC_PULSE_LENGTH, MAX_RC_PULSE_LENGTH);
  return clamped - CENTER_LEFTRIGHT_PULSE_LENGTH;
}

bool rc_get_is_lr_in_config_deadzone() {
  return (abs(rc_get_leftright()) < LR_CONFIG_MODE_DEADZONE_WIDTH);
}

bool rc_get_is_lr_in_normal_deadzone() {
  return (abs(rc_get_leftright()) < LR_NORMAL_DEADZONE_WIDTH);
}

// No 5th+ aux channels on FlySky FS2A 4CH receiver
bool rc_get_tank_mode() {
  return false;
}

bool rc_get_accel_save() {
  return false;
}

int rc_get_spin_dir() {
  return spin_dir; // +1 = Normal CCW, -1 = Flipped CW
}

void rc_set_spin_dir(int dir) {
  spin_dir = (dir < 0) ? -1 : 1;
}

void rc_toggle_spin_dir() {
  spin_dir = (spin_dir >= 0) ? -1 : 1;
}

float rc_get_trans_trim() {
  return DEFAULT_TRANSLATION_TRIM;
}
