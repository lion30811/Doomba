#ifndef SPIN_CONTROL_H
#define SPIN_CONTROL_H

// Does translational drift rotation (robot spins and computes updated parameters)
void spin_one_iteration(void);

// Stop spinning and output 1500 us neutral to both motors
void disable_spin();

// Allow spinning! If the throttle is at 0, the bot still outputs 1500 us neutral
void enable_spin();

// Returns maximum rotation speed since last entering config mode
int get_max_rpm();

// Toggles configuration mode
void toggle_config_mode();

// Returns true if in configuration mode
bool get_config_mode();

// Returns active accelerometer correction factor (config factor in config mode, stored factor in normal mode)
float get_accel_correction_factor();

// Returns current heading LED offset percentage (0..99)
float get_led_offset_percent();

// Triggers load of melty parameters
void load_melty_config_settings();

// Saves melty parameters
void save_melty_config_settings();

// Sets up the 2000 Hz timer callback for melty drive hot loop
void init_spin_timer();

// Sets up the PID controller
void init_pid();

// Holds melty parameters used to determine timing for current CCW spin cycle
// All time offsets are in microseconds
struct melty_parameters_t {
  bool spin_enabled;                  // Authorization for the hot loop to spin
  int translation_enabled;            // Authorization for the spinning bot to translate
  int throttle_perk;                  // Stores throttle out of 0-1024
  int throttle_high_pwm_us;           // High phase motor pulse width in us, clamped to [1500, 2000]
  int throttle_low_pwm_us;            // Low phase motor pulse width in us, clamped to [1500, 2000]
  unsigned long rotation_interval_us; // Time for 1 CCW rotation of robot
  unsigned long led_start;            // Offset for beginning of LED beacon
  unsigned long led_stop;             // Offset for end of LED beacon
  unsigned long motor_start_phase_1;  // Time offset (us) for 0..180 deg CCW half-rotation (shifted by HEADING_OFFSET_DEG)
  unsigned long motor_start_phase_2;  // Time offset (us) for 180..360 deg CCW half-rotation

  int led_shimmer;                    // LED is shimmering to indicate status to the user
};

#endif
