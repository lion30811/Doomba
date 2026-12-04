// This module handles interfacing to the two bidirectional (3D) brushless ESCs via 400 Hz PWM (ESP32 Core 3.x LEDC API)
#include <Arduino.h>
#include "melty_config.h"
#include "led_driver.h"
#include "motor_driver.h"

// Convert pulse width in microseconds (1500 to 2000 us) to 16-bit duty cycle for 400 Hz (2500 us period)
uint32_t us_to_duty(int us) {
  return (uint32_t)((us / 2500.0f) * 65535.0f);
}

// Convert 0..1023 perK throttle to 1500..2000 us for CCW spin on bidirectional 3D ESCs.
// 1500 us is neutral / stop; 1501..2000 us is CCW spin. Never outputs < 1500 us.
int perk2pwm_us(int throttle_perk) {
  if (throttle_perk <= 0) {
    return ESC_PWM_NEUTRAL_US;
  }
  int us = ESC_PWM_NEUTRAL_US + (throttle_perk * (ESC_PWM_MAX_CCW_US - ESC_PWM_NEUTRAL_US)) / 1023;
  return constrain(us, ESC_PWM_NEUTRAL_US, ESC_PWM_MAX_CCW_US);
}

// Legacy alias returning 1500..2000 us pulse width
int perk2dshot(int throttle_perk) {
  return perk2pwm_us(throttle_perk);
}

void motors_on(int motor_one_throttle_perk, int motor_two_throttle_perk) {
  motors_on_direct(perk2pwm_us(motor_one_throttle_perk), perk2pwm_us(motor_two_throttle_perk));
}

// Send microsecond pulse widths directly to the motors, strictly clamped to [1500, 2000] us
// so the slower wheel coasts/brakes to 1500 us neutral instead of reversing (< 1500 us).
void motors_on_direct(int motor_one_us, int motor_two_us) {
  int m1_us = constrain(motor_one_us, ESC_PWM_NEUTRAL_US, ESC_PWM_MAX_CCW_US);
  int m2_us = constrain(motor_two_us, ESC_PWM_NEUTRAL_US, ESC_PWM_MAX_CCW_US);
  ledcWrite(MOTOR_PIN1, us_to_duty(m1_us));
  ledcWrite(MOTOR_PIN2, us_to_duty(m2_us));
}

void configure_motors(int config_code) {
  (void)config_code;
  motors_off();
}

// Set both motors to 1500 us neutral (0% throttle on bidirectional 3D ESCs)
void motors_off() {
  ledcWrite(MOTOR_PIN1, us_to_duty(ESC_PWM_NEUTRAL_US));
  ledcWrite(MOTOR_PIN2, us_to_duty(ESC_PWM_NEUTRAL_US));
}

void init_motors() {
  // Attach 400 Hz PWM (2500 us period) with 16-bit resolution using ESP32 Core 3.3.x API
  ledcAttach(MOTOR_PIN1, ESC_PWM_FREQ_HZ, ESC_PWM_RESOLUTION_BITS);
  ledcAttach(MOTOR_PIN2, ESC_PWM_FREQ_HZ, ESC_PWM_RESOLUTION_BITS);
  // Immediately output 1500 us neutral so bidirectional ESCs arm safely
  motors_off();
}
