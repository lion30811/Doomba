#ifndef RC_HANDLER_H
#define RC_HANDLER_H

// Used to return forward / back control stick position (CH2 Pitch)
typedef enum {
    RC_FORBACK_FORWARD = 1,     // Control stick pushed forward
    RC_FORBACK_NEUTRAL = 0,     // Control stick neutral
    RC_FORBACK_BACKWARD = -1    // Control stick held back
} rc_forback;

// Attach CHANGE interrupts to RC_CH1_PIN (33), RC_CH2_PIN (32), RC_CH3_PIN (35), RC_CH4_PIN (34)
void init_rc();

// Returns true if CH3 has received a valid pulse (900..2100 us) within the last 50 ms.
// If unhealthy, immediately commands 1500 us neutral on both ESCs and returns false.
bool rc_signal_is_healthy();

// Raw pulse width getters in microseconds
int rc_get_ch1_us(); // CH1: Roll / Strafe Left-Right
int rc_get_ch2_us(); // CH2: Pitch / Drive Forward-Back
int rc_get_ch3_us(); // CH3: Throttle / Arm
int rc_get_ch4_us(); // CH4: Yaw / Heading Precession Trim

// Compute a checksum for the current position of the 4 channels
unsigned long compute_checksum();

// Returns true when RC signal is healthy and CH3 >= 1050 us
bool rc_is_armed();

// Returns 0 when disarmed (CH3 < 1050 us), or (1..1023) mapped from CH3 (1050..2000 us)
int rc_get_throttle_perk();

// Maps CH3 directly to 1500 us when disarmed (<1050 us), or 1500..2000 us (Normal +1) / 1500..1000 us (Flipped -1) when armed
int rc_get_throttle_pwm_us();

// CH1 (Roll / Strafe Left-Right) offset from 1500 us center (-500..+500 us)
int rc_get_strafe_lr();

// CH2 (Pitch / Forward-Back) offset from 1500 us center (-500..+500 us)
int rc_get_forback_trans();

// Combined 2D translation magnitude from CH1 (Roll) and CH2 (Pitch), scaled 0..512
int rc_get_translation_magnitude();

// Combined 2D translation direction angle in degrees (0..360 deg, 0 = Pitch Forward, 90 = Roll Left / CCW)
float rc_get_translation_angle_deg();

// Returns RC_FORBACK_FORWARD, RC_FORBACK_NEUTRAL or RC_FORBACK_BACKWARD from CH2 Pitch
rc_forback rc_get_forback_bit();

// CH4 (Yaw / Heading Precession Trim) offset from 1500 us center (-500..+500 us)
int rc_get_leftright();

// Returns spin direction multiplier (+1 for Normal CCW, -1 for Flipped CW)
int rc_get_spin_dir();
void rc_set_spin_dir(int dir);
void rc_toggle_spin_dir();

// Returns true if CH4 Yaw / Heading Trim stick movement is within deadzone thresholds
bool rc_get_is_lr_in_config_deadzone();
bool rc_get_is_lr_in_normal_deadzone();

// 4-Channel receiver stubs (no 5th+ aux channels on FS2A 4CH)
bool rc_get_tank_mode();
bool rc_get_accel_save();
float rc_get_trans_trim();

#define DEFAULT_TRANSLATION_TRIM 2.0f

// Valid RC PWM pulse bounds in microseconds (900..2100 us)
#define MIN_VALID_RC_PULSE_US 900
#define MAX_VALID_RC_PULSE_US 2100

// Nominal RC pulse range (1000..2000 us)
#define MIN_RC_PULSE_LENGTH 1000
#define MAX_RC_PULSE_LENGTH 2000
#define NOMINAL_PULSE_RANGE (MAX_RC_PULSE_LENGTH - MIN_RC_PULSE_LENGTH)

// CH3 Arming & Throttle thresholds in microseconds
#define ARM_THROTTLE_THRESHOLD_US 1050            // CH3 < 1050 us = disarmed (1500 us stop); CH3 1050..2000 us = armed CCW spin
#define IDLE_THROTTLE_PULSE_LENGTH 1050
#define FULL_THROTTLE_PULSE_LENGTH 2000

// Center pulse width for CH1, CH2, CH4
#define CENTER_RC_PULSE_US 1500
#define CENTER_LEFTRIGHT_PULSE_LENGTH 1500
#define CENTER_FORBACK_PULSE_LENGTH 1500

#define FORBACK_MIN_THRESH_PULSE_LENGTH 100       // Offset from 1500 us to trigger forward/back bit in config mode
#define LR_CONFIG_MODE_DEADZONE_WIDTH 100         // Deadzone for CH4 in config mode (in us)
#define LR_NORMAL_DEADZONE_WIDTH 25               // Deadzone for normal drive / heading trim (in us)
#define SPIN_DIR_TOGGLE_THRESH_US 250             // CH1 offset from 1500 us (>50% stick) required to toggle spin direction while disarmed
#define SPIN_DIR_TOGGLE_HOLD_MS 600               // Hold duration (ms) on CH1 while disarmed to toggle spin direction

#endif
