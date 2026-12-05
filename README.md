# Doomba

ESP32 drive controller firmware for the **Doomba** meltybrain (translational drift) combat robot.

> [!WARNING]
> Meltybrain combat robots spin at high RPM and store significant kinetic energy. This firmware is provided **as-is** without warranty of fitness for any purpose. Always test without blades/weapons or on a secure test rig, and verify failsafe and arming behavior before powering motors.

## Attribution & License

This project is forked from and preserves the commit history of **[PotatoMelt](https://github.com/skysdottir/PotatoMelt)**, which was heavily based on **[OpenMelt2](https://github.com/nothinglabs/openmelt2)**.

Licensed under the **GNU Lesser General Public License v2.1 (LGPL-2.1)** — see [LICENSE](LICENSE).

---

## Key Changes from Upstream PotatoMelt

- **ESP32 Hardware Port (`ESP-WROOM-32` / ESP32 Dev Module, Arduino Core 3.3.12)**
  - Replaced AVR/ATmega32u4 timers, DShot/PWM, and watchdog code with ESP32 Core 3.x `ledcAttach`/`ledcWrite` PWM, an `esp_timer` **2000 Hz** (`500 us`) spin control loop, and the ESP32 Task Watchdog Timer (`esp_task_wdt`, `3000 ms` timeout).
  - Uses ESP32 Flash `EEPROM` emulation (`128` bytes) for persistent heading LED offset, accelerometer zero-G bias, and RPM correction lookup table storage.
  - Configured battery monitoring for ESP32 12-bit ADC (`0..4095` at `3.3V`).
  - Added `#undef OPEN_DRAIN` in `lib/SparkFun_LIS331_Arduino_Library/src/SparkFun_LIS331.h` to resolve a macro conflict with the ESP32 Arduino core.
- **400 Hz Bidirectional (3D) ESC PWM**
  - Replaced DShot output with **400 Hz 16-bit PWM** (`2500 us` period) tailored for bidirectional 3D brushless ESCs (`1500 us` neutral/stop, `1501..2000 us` counterclockwise spin).
  - Motor pulse widths (`throttle_high_pwm_us` and `throttle_low_pwm_us`) are strictly clamped to `[1500, 2000] us` so the slower wheel coasts/brakes toward `1500 us` neutral rather than reversing mid-spin.
  - Holds `1500 us` neutral for `ESC_ARM_HOLD_MS` (`1500 ms`) during `setup()` so bidirectional ESCs arm cleanly on power-up.
- **FlySky FS2A 4-Channel RC PWM & 2D Translational Drift**
  - Replaced IBus serial input with hardware `CHANGE` pin interrupts on 4 standard RC PWM channels (`CH1` Roll, `CH2` Pitch, `CH3` Throttle/Arm, `CH4` Yaw/Heading Trim) plus a `50 ms` `CH3` signal timeout failsafe.
  - Added full **2D translational drift** mixing (`CH1` Roll + `CH2` Pitch vector magnitude and `atan2f` phase angle) shifted by `HEADING_OFFSET_DEG`.
  - Direct `CH3` throttle mapping (`1050..2000 us` -> `1500..2000 us` CCW) is enabled by default, with optional PID RPM control (`USE_PID_THROTTLE_CONTROL` in `potatomelt/melty_config.h`).
- **SparkFun H3LIS331DL (`±400g`) Z-Axis Radial Sensing**
  - Configured for a vertically mounted SparkFun H3LIS331DL (`ACCEL_I2C_ADDRESS = 0x19`, `±400g` `HIGH_RANGE`, `400 kHz` Fast I2C, `ACCEL_RADIUS = 0.0291f` m / `2.91 cm`).
  - Reads the **Z-axis** for radial acceleration, performs a **200-sample** stationary startup bias calibration (`zOffset`) at boot (and upon entering config mode), and wraps angular velocity / RPM math with `fabs()` and `isnan`/`isinf` protection.

---

## Hardware & Pinout

Configured in [`potatomelt/melty_config.h`](potatomelt/melty_config.h) for an **ESP32 Dev Module (`esp32:esp32:esp32`)**:

| Signal / Peripheral | ESP32 Pin | Details |
| :--- | :--- | :--- |
| **RC CH1 (Roll / Strafe L/R)** | `GPIO 33` (`D33`) | `1000..2000 us` (center `1500 us`) |
| **RC CH2 (Pitch / Fwd-Back)** | `GPIO 32` (`D32`) | `1000..2000 us` (center `1500 us`) |
| **RC CH3 (Throttle / Arm)** | `GPIO 35` (`D35`) | `<1050 us` disarmed (`1500 us` stop); `1050..2000 us` armed CCW spin |
| **RC CH4 (Yaw / Heading Trim)** | `GPIO 34` (`D34`) | `1000..2000 us` (center `1500 us`) |
| **Motor 1 ESC** | `GPIO 18` | 400 Hz 16-bit PWM (`1500..2000 us`) |
| **Motor 2 ESC** | `GPIO 19` | 400 Hz 16-bit PWM (`1500..2000 us`, `0.76x` throttle calibration multiplier `MOTOR_2_PWM_MULTIPLIER` around `1500 us` neutral) |
| **Heading LED** | `GPIO 23` | Driven via MOSFET/driver |
| **Battery Voltage ADC** | `GPIO 36` (`VP`) | Disabled by default in `melty_config.h`; 12-bit ADC1 input, `3.3V` ref, `5.7x` divider (e.g. `47kΩ` to `Bat+`, `10kΩ` to `GND`) |
| **H3LIS331DL Accelerometer** | Default Wire I2C (`GPIO 21` SDA / `GPIO 22` SCL) | Address `0x19` (`400 kHz`), `±400g` Z-axis radial, `2.91 cm` radius |

---

## Controls & Configuration Mode

### Normal Operation (CCW / Flipped CW Spin)
- **Arm & Spin (`CH3`)**: Keep `CH3 < 1050 us` to remain disarmed (`1500 us` neutral on both ESCs). Raising `CH3 >= 1050 us` arms Normal CCW spin (`1500..2000 us`), or Flipped CW reverse spin (`1500..1000 us`) when toggled.
- **Toggle Spin Direction (Inverted / Flipped)**: While **disarmed** with `CH2` centered, hold **`CH1` (Right stick) left or right** (>50%) for **~600 ms** until the heading LED flashes **3 times** to toggle between Normal (`CCW`) and Flipped (`CW`) spin. While disarmed in Flipped mode, the idle LED uses a longer blink (`120 ms` vs `30 ms`); rebooting resets spin direction to Normal (`CCW`).
- **2D Translation (`CH1` + `CH2`)**: Above `MIN_TRANSLATION_RPM` (`400 RPM`), pushing Pitch (`CH2`) and/or Roll (`CH1`) translates in the corresponding direction while spinning.
- **Heading Precession Trim (`CH4`)**: While spinning, nudging `CH4` left/right adjusts effective RPM slightly to precess the heading LED and forward drift direction.
- **Max RPM Blink Readout**: While disarmed, hold `CH2` forward for ~750 ms to blink out the highest recorded RPM since last entering config mode (one flash per `100 RPM`).

### Config Mode (4-Channel Setup)
1. **Enter Config Mode**: With the robot **disarmed and stationary**, hold `CH2` back for ~750 ms until released. The LED switches from a single blink to a **double blink**, and the accelerometer snapshots 200 stationary Z-axis samples for `zOffset`.
2. **Adjust Accelerometer Correction**: While spinning in config mode with `CH2` centered (`RC_FORBACK_NEUTRAL`), nudge `CH4` left/right to tune the active accelerometer correction factor until the heading LED stops precessing.
3. **Adjust Heading LED Offset**: While spinning in config mode, hold `CH2` back (`RC_FORBACK_BACKWARD`) and move `CH4` left/right to rotate `led_offset_percent` until the LED aligns with the actual forward drift direction (compile-time `HEADING_OFFSET_DEG` in `melty_config.h` can also be used for fixed phase tuning).
4. **Exit & Save**: Spin down to a stop (`CH3 < 1050 us`) and hold `CH2` back again for ~750 ms to exit config mode and commit settings to ESP32 Flash.

> [!NOTE]
> Exiting Config Mode automatically saves both `led_offset_percent` and the single-point accelerometer correction factor (`local_accel_correction_factor`) to ESP32 Flash. Because the FlySky FS2A is a 4-channel receiver, auxiliary channel functions (`rc_get_accel_save()` and `rc_get_tank_mode()`) are stubbed to `false`, so multi-point correction table capture/clear buttons from 6+ channel setups remain inactive unless mapped to an auxiliary input.

---

## Safety & Failsafes

- **Power-On ESC Arming Hold**: Holds `1500 us` neutral for `1500 ms` (`ESC_ARM_HOLD_MS`) during `setup()`.
- **RC Loss Failsafe**: `RC_SIGNAL_TIMEOUT_MS` (`50 ms`) checks that `CH3` receives valid pulses (`900..2100 us`); any timeout or out-of-range pulse immediately commands `motors_off()` (`1500 us` neutral).
- **3S LiPo Battery Monitor** (`3` cells, `5.7x` divider):
  - **Low-Voltage Warning**: Below `3.75V/cell` (`11.25V`) for `20` consecutive reads — shimmers the heading LED.
  - **Critical-Voltage Halt**: Below `3.60V/cell` (`10.80V`) for `20` consecutive reads (and above `5.25V` total so USB-only bench testing is unaffected) — cuts both motors to `1500 us` neutral and blinks Morse `'B'` (`-...`).
- **Task Watchdog**: `esp_task_wdt` configured for `3000 ms` (`WATCH_DOG_TIMEOUT_MS`) with panic reset enabled.

---

## Building, Flashing & Diagnostics

1. Open [`potatomelt/potatomelt.ino`](potatomelt/potatomelt.ino) in **Arduino IDE** or the **VS Code Arduino** extension (configured in `.vscode/arduino.json` for `esp32:esp32:esp32`).
2. Use the **ESP32 Arduino Core 3.3.x** (`3.3.12` tested).
3. Ensure the bundled [`lib/SparkFun_LIS331_Arduino_Library`](lib/SparkFun_LIS331_Arduino_Library) is used (it contains the ESP32 `OPEN_DRAIN` macro fix). If enabling `USE_PID_THROTTLE_CONTROL` in `potatomelt/melty_config.h`, install the Arduino `PID` library (`PID_v1.h`).
4. Connect over Serial at **`115200` baud** to inspect diagnostics (`Net Radial G`, `zOffset G`, `RPM`, `RC Health`, `Armed`, `CH1..CH4`, `Bat V`, `Heading Offset Deg`). Uncomment `#define JUST_DO_DIAGNOSTIC_LOOP` in `potatomelt/melty_config.h` for motor-disabled bench verification.
