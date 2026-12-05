#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <stdint.h>

// Initialize motor outputs using ESP32 Core 3.x 400 Hz 16-bit LEDC PWM and output 1500 us neutral
void init_motors();

// Convert pulse width in microseconds (1000..2000 us) to 16-bit duty cycle at 400 Hz (2500 us period)
uint32_t us_to_duty(int us);

// Write pulse widths in microseconds directly to both motors, applying MOTOR_1_PWM_MULTIPLIER /
// MOTOR_2_PWM_MULTIPLIER around 1500 us neutral and clamping to [1000, 2000] us
void motors_on_direct(int motor_one_us, int motor_two_us);

// Convert 0..1023 throttle perK to 1500..2000 us and output to both motors
void motors_on(int motor_one_throttle_perk, int motor_two_throttle_perk);

// Convert perK throttle (0..1023) to CCW PWM microseconds (1500..2000 us)
int perk2pwm_us(int throttle_perk);
int perk2dshot(int throttle_perk);

// Placeholder for legacy config signature; holds 1500 us neutral
void configure_motors(int config_code);

// Immediately set both motors to 1500 us neutral / stop
void motors_off();

#endif
