# Bench checklist

The flight code has only been tested on a PC. Work through this in order when parts arrive.
Do everything here with **no motor and no pyro charges** anywhere near the board.

## Do not fly until

- [ ] The controls team's orientation code is in `estimate_tilt()` in `FlightControl.c`. Until then tilt is
      always 0 and the servos only react to rotation, so the rocket **cannot** hold itself upright.
- [ ] The PID gains are retuned. The current ones came from a simulation of a 1.2 kg, 20 N rocket.
- [ ] Every box below is ticked.

## 1. Board setup

- [ ] Open `flight_computer_software.ioc` in CubeMX. It was edited by hand, so check that it opens without
      warnings and matches the pins below, then generate code and check that `git diff` shows nothing surprising.
- [ ] Build in STM32CubeIDE, Debug and Release.

| Pin | Use |
| :-- | :-- |
| PA2 / PA3 | radio UART: TX to Heltec GPIO47, RX to Heltec GPIO48 |
| PA4, PA5, PA6, PA7 | flash CS, SCK, MISO, MOSI |
| PB0 / PB1 | X servo / Y servo |
| PB5 | gimbal release servo (reserved, not running yet) |
| PB6 / PB7 | I2C SCL / SDA for the IMU and barometer |
| PC0 | status LED |
| PC5 / PC6 | IMU INT1 / INT2 (inputs, not used by the code yet) |
| PC7 | barometer INT (input, not used by the code yet) |
| PA11 / PA12 | USB-C D- and D+, to download and erase the log |

## 2. First power-up

- [ ] Status LED: slow blink means the IMU, barometer and flash are all working. Fast blink means one failed.
      The laptop program shows which one.
- [ ] No blink at all: the 8 MHz crystal may not be starting.

## 3. Sensors

- [ ] Rocket pointing nose up and still: Z acceleration reads about +1 g, X and Y about 0.
      If not, fix the `FC_IMU_...` settings in `FlightControl.h`.
- [ ] Gyro zero: power up with the rocket **still** for the first second, every gyro value then reads within about
      0.5 deg/s of 0. Power up while moving it: it starts anyway, just without the zero.
- [ ] Turn the rocket about each axis by hand: the matching gyro value moves, and its sign follows the right-hand rule.
- [ ] Altitude reads about 0 m, and goes up by about 2 to 3 m one floor up. Do this soon after power-up,
      because the pad altitude slowly re-zeroes in PAD_IDLE.
- [ ] The electronics bay has vent holes. A sealed bay hides altitude changes from the barometer.

## 4. Servos (horns off first)

- [ ] Both servos sit at centre in PAD_IDLE. Fit the horns so the motor points straight.
- [ ] Measure how far the gimbal moves per servo degree and set `SERVO_X_DEG_PER_GIMBAL_DEG` and `SERVO_Y_...`.
- [ ] Check that the gimbal cannot hit the body tube at 5 degrees.
- [ ] Check the steering direction on both axes. While steering, the motor must swing so its thrust pushes
      the rocket **back** against the rotation. If it is backwards, flip `FC_PID_X_SIGN` or `FC_PID_Y_SIGN`.
      The servos only steer in POWERED_ASCENT, so lower `FC_LAUNCH_ACCEL_G` for this test and **put it back**.

## 5. Radio and arming

- [ ] Antennas on both Heltecs **before** power.
- [ ] Telemetry arrives at about 20 packets a second with few lost.
- [ ] The rocket always powers up DISARMED.
- [ ] Arm, then disarm. The laptop only shows ARMED after the rocket confirms.
- [ ] Unplug the rocket: the laptop shows CONNECTION LOST and UNKNOWN within about a second.
- [ ] Range test outdoors, farther than the rocket will ever fly.

## 6. Logging

- [ ] Shake test: a false launch starts logging, then returns to PAD_IDLE about 10 seconds after it goes still.
      Carry it up and down some stairs after the shake too, it must still get back to PAD_IDLE.
- [ ] Unplug and replug the IMU and the barometer while running: both must come back by themselves.
- [ ] The flash is **never erased automatically**. It holds about 27 minutes of flight. Download and erase
      it with a USB cable and the laptop program (next section) before the chip fills up.
- [ ] Time one pass of the main loop with a scope or logic analyzer. It must stay under 10 ms.

### Download and erase over USB

The board's USB-C port is its own serial port (USB id `0483:5740`, named "CCR Flight Computer").
None of this has run on real hardware yet.

- [ ] Plug into the laptop: the port appears within a few seconds. Note the serial number, it must be the same
      after unplugging and on another computer.
- [ ] Make a log (shake test above), wait for PAD_IDLE, then download it. Download it a second time: both files
      must be identical, and the records must decode with no skipped bytes. Note how fast it is (expect well
      over 100 KB/s).
- [ ] With the log still there, power cycle, then make another short log and download: the new records come
      after the old ones.
- [ ] Erase. The progress counts up (about 0.15 s for each 64 KB of log), the log size ends at 0, and a new
      shake test logs again **without** restarting the board.
- [ ] Erase again and cut the power half way. After restarting, the log is shorter and still downloads. Erase
      once more before flying: a block that lost power half way may not hold data reliably until it has.
- [ ] While armed, an erase is refused. After a shake test (not in PAD_IDLE yet) requests are refused.
- [ ] Shake the board hard during a long erase: it detects a launch, the servos steer as usual, and the log
      downloads with the records from after the erase stopped.
- [ ] Unplug and replug USB several times while running, also in the middle of a download: the status LED and
      radio telemetry carry on, and the port comes back every time.
- [ ] Power from a USB charger (no computer), and from the battery with no cable: behaves the same.
- [ ] Keep the port open in a program that never reads it: telemetry and the status LED carry on.
- [ ] Time the main loop with the scope **while a download is running**: still a pass every 10 ms.

## 7. On the pad

- [ ] The laptop shows PAD_IDLE and every sensor OK. After a bump it can take about 20 seconds to get back to
      PAD_IDLE. If it does not, power cycle the rocket.
