# DeskDozer firmware

This folder holds the firmware for the DeskDozer robot. It is plain C written directly against the registers of the AVR128DB48 Curiosity Nano, with no vendor libraries. The Sprint 1 build covers wheel speed control with encoder feedback, the cliff brake, gyro bias calibration and the upload of one object from the web app.

## Where things stand

The normal build boots on a USB-powered AVR128DB48 Curiosity Nano. On November 18, 2026, the bare board scanned its four disconnected cliff inputs, kept the motors locked and exchanged task packets over USB. Motion, braking latency and sensor calibration still need the assembled robot. See the [bench results and serial captures](../validation/sprint1/nano-2026-11-18/README.md).

The following checks run on a laptop.

1. The code compiles for the AVR128DB48 with no warnings.
2. Every module passes its unit tests, which run on the laptop with `make test`. The drivers are tested there against fake chip registers.
3. The speed controller meets the settling requirement of SRS-02 when it runs against a simple motor model over a wide range of motor parameters. That is a simulation. It tells us the logic and the units are right, but it says nothing about how the real motors behave.
4. In the MPLAB X simulator the control task starts every 10 ms and one pass takes a few hundred microseconds. The simulator does not model the ADC scan or the UART properly, so the cliff unlock and the serial link can only be confirmed on the board.

For robot-level results in a sprint review or final report, use the measurement procedures below.

## How the firmware works

![How the DeskDozer firmware is connected](docs/firmware-diagram.svg)

The diagram reads from left to right. Hardware on the left raises interrupts, and each interrupt handler does one small job and hands its result to the main loop. The main loop does the real work in two rhythms. Every 10 ms it runs the control tick, which turns encoder counts into wheel speeds, runs the PI loops and writes new duty values to the motor driver. In the time between two ticks it handles serial input one byte at a time and advances the IMU driver by one step.

The orange path is the one to remember. The cliff sensors and the STOP button do not wait for the main loop. Their interrupt handlers brake both motors themselves and set the motor lock, and from then on the control loop is not allowed to drive the motors until someone clears the lock with the `c` command. This is what lets the robot stop at a table edge even if the main loop is busy or stuck.

## How the firmware works

![How the DeskDozer firmware is connected](docs/firmware-diagram.svg)

The diagram reads from left to right. Hardware on the left raises interrupts, and each interrupt handler does one small job and hands its result to the main loop. The main loop does the real work in two rhythms. Every 10 ms it runs the control tick, which turns encoder counts into wheel speeds, runs the PI loops and writes new duty values to the motor driver. In the time between two ticks it handles serial input one byte at a time and advances the IMU driver by one step.

The orange path is the one to remember. The cliff sensors and the STOP button do not wait for the main loop. Their interrupt handlers brake both motors themselves and set the motor lock, and from then on the control loop is not allowed to drive the motors until someone clears the lock with the `c` command. This is what lets the robot stop at a table edge even if the main loop is busy or stuck.

## How the code is organized

The source is split into three folders by what the code is allowed to touch. That split is also what makes most of it testable on a laptop.

| Folder | What lives there | Touches hardware |
| --- | --- | --- |
| `src/` | `main.c`, which sets everything up and runs the main loop, `commands.c` for the serial commands and everything that gets printed, `config.h` for every tunable number and `pins.h` for the pin map | yes |
| `src/drivers/` | one file per peripheral: the 1 ms timer, both UARTs, the motor PWM, the encoders, the button, the ADC, the I2C bus and the IMU | yes |
| `src/control/` | the logic that decides what the robot does: quadrature decoding, speed estimation, the PI loop, the drive modes, the cliff decision, the gyro bias and the loop timing statistics | no |
| `src/comms/` | everything about text going in and out: command parsing, the object packet, and the report lines | no |
| `test/` | unit tests for every folder above, a motor model that lets the real drive code run on a laptop, and fake chip registers that let the drivers run there too | |
| `docs/` | the firmware diagram shown above | |
| `tools/` | Python scripts for recording, checking and plotting logs | |

If you are new to the code, read `src/main.c` first. It is short, and it shows the order in which things are initialized and what happens on every 10 ms tick. After that, `src/control/drive.c` is where the motion behavior lives. Every header starts with a comment that explains what its file is for, so skimming the headers of a folder is a quick way to get an overview.

## Wiring

The [pinout and circuit diagrams](../output/pdf/deskdozer-pinout-and-circuits.pdf) show the Nano headers from the component side, both power configurations and the point-to-point wiring for each breakout. Page 3 covers the four cliff sensors. Asterisks on the pinout identify proposed connections that need additional firmware.

| Pin | Connects to | Notes |
| --- | --- | --- |
| PB0 and PB1 | the debugger on the Nano, which shows up as a serial port over USB | 115200 baud, no wiring needed |
| PB2 | SW0, the button on the Nano | used as STOP |
| PB3 | LED0, the LED on the Nano | blinks once a second while the firmware runs |
| PB4 | TB6612 STBY | add a 1 kΩ resistor from STBY to GND (HRS-10) |
| PC0 and PC1 | TB6612 PWMA and PWMB | 20 kHz, left and right motor |
| PC2 and PC3 | TB6612 AIN1 and AIN2 | left motor |
| PC6 and PC7 | TB6612 BIN1 and BIN2 | right motor |
| PC4 and PC5 | ESP32-C3 RX and TX | the Wi-Fi bridge, described in [PROTOCOL.md](PROTOCOL.md) |
| PF2 and PF3 | left encoder, both channels | either order works |
| PF4 and PF5 | right encoder, both channels | either order works |
| PD0 to PD3 | the four cliff sensor outputs | QRE1113 analog breakouts |
| PD4 | FSR divider | only read for now, not used for control |
| PA2 and PA3 | IMU SDA and SCL | the bus needs pullup resistors to 3.3 V |
| PE3 | logic analyzer | toggles each time the control task starts (SRS-01) |

A few details are easy to get wrong, so they are worth a second look before power goes on.

The Adafruit N20 motors use unusual wire colors. Black is the encoder supply and blue is ground. White and red are the motor itself, and yellow and green are the two encoder outputs.

The encoders must be powered from 3.3 V. Their outputs are pulled up to whatever supplies them, so feeding them 5 V would put 5 V on the MCU pins.

The TB6612 takes the 5 V motor rail on VM and 3.3 V on VCC. The motors should never be powered from the Nano.

PA0, PA1, PF0 and PF1 do not reach the edge connector because the crystals on the Nano use them. The PORTD pins on the edge are also not in numeric order, so wire by the printed labels and not by counting positions.

## Build and flash

You need MPLAB X with XC8, which is the course toolchain, and avrdude, which installs with `brew install avrdude`.

```sh
cd firmware
make            # build build/deskdozer.hex
make test       # run the unit tests on the laptop, no board needed
make flash      # program the board over USB
```

Quit MPLAB X before flashing, because only one program can hold the debugger at a time.

## Talking to the robot

`tools/capture.py` works as both a serial terminal and a recorder. It only needs Python 3 and runs on macOS and Linux.

```sh
python3 tools/capture.py term
```

Type `?` to see the command list. An empty line stops the motors, which makes the Enter key the fastest way to stop from the keyboard. Pressing SW0 on the board stops them as well. As an extra safeguard, any line the firmware cannot understand also stops the robot if it is moving, since that line may have been a mistyped stop.

If you would rather use another serial monitor, set it to 115200 baud and turn DTR on. The debugger on the Nano does not pass any data until DTR is asserted.

| Command | What it does |
| --- | --- |
| `x` or an empty line | stop and brake |
| `c` | unlock the motors, which only works while the cliff sensors read safe and SW0 is released |
| `a` | print the ADC readings, the cliff state and the thresholds |
| `k N trip clear` | set the thresholds of cliff sensor N, where N is 0 to 3 and the values are ADC counts |
| `d L R [ms]` | drive with a fixed duty and no feedback, from -1000 to 1000 |
| `v L R [ms]` | drive at fixed wheel speeds in mm/s with the PI loop |
| `s V [ms]` | run the SRS-02 step test from rest to V mm/s and log it |
| `r MM [V]` | drive straight for MM mm and log it |
| `w [max]` | sweep the duty in ten steps, then suggest PI gains |
| `g [kp ki kff off]` | show the PI gains, or set them |
| `l 0` or `l 1` | turn telemetry off or on |
| `t` | print the timing statistics of the control loop, then reset them |
| `e` and `z` | print the encoder counts and distances since the last `z`, and zero them |
| `i` | print the configuration and the UART error counters |
| `b` | restart the gyro calibration |
| `y 0` or `y 1` | turn the gyro log off or on |
| `o` | show the last uploaded object |

Each line the robot sends starts with a letter that identifies it. The formats are listed at the top of [src/comms/report.h](src/comms/report.h).

## Watching the blade force sensor

`tools/fsr_viewer.html` shows the FSR on PD4 live, for bench checks and demos. Open the file in Chrome or Edge, which can talk to serial ports, press Connect and choose the Nano's `/dev/cu.usbmodem…` port. Close `capture.py`, MPLAB X and any other terminal first, because only one program can hold the port. The page needs no internet and no Python packages.

With the current firmware the page sends `a` 25 times a second and reads the fifth ADC value of each `A` line, which is PD4. Nothing it sends moves the motors, and it shows whether the motors are locked. With the Sprint 2 firmware, choose "Sprint 2 sensor stream" to get the 100 Hz `N` lines instead.

The raw ADC counts and the voltage are what the robot measured. The force in newtons comes from a calibration table, and until you calibrate it is the datasheet estimate that `config.h` starts with. To calibrate for HRS-05, put each known load on the center of the blade (0, 51, 102, 204 and 510 g for 0, 0.5, 1, 2 and 5 N), press Capture, lift the load off, and repeat five times per load. The page checks that every reading at one load is below every reading at the next heavier load, can apply the table to its own force readout, and prints the lines to copy into `FSR_CAL_RAW`, `FSR_CAL_MN` and the `BLADE_*` thresholds in `config.h`. Download captures saves the 25 readings for the validation table.

Start recording and Download CSV save a session, and a saved CSV or a serial log with `A` or `N` lines can be loaded back to replay it. "Try simulated input" draws made-up data so the page can be tried without the robot. It is labeled as simulated wherever it appears, so never present it as a measurement.

The contact and overload flags on the page are worked out in the browser from the samples it receives. They use the firmware's levels but are not the firmware's own flags, and the serial link adds its own delay, so the SRS-06 timing still needs the oscilloscope.

## The motor lock

The motors are locked every time the board boots. They also lock when a cliff sensor trips, when SW0 is pressed, when the ADC stops updating or when the serial input gets corrupted. The only way to unlock them is the `c` command, and it only works while all four cliff sensors read safe and SW0 is released. The `a` command shows what each sensor currently reads.

On a bench where the cliff sensors are not wired yet, the four inputs float high. The firmware reads that as an edge under every sensor, so `c` will refuse. To get around this, tie PD0, PD1, PD2 and PD3 to GND with jumper wires, which makes them read as a solid surface. Only do this with the wheels off the ground or with the robot on the floor, because in that state nothing will stop it at the edge of a table. Take the jumpers out again once the sensors are installed.

The same thing happens when the sensors are installed but the robot is lifted or sitting on a stand, because sensors that face open air also read as an edge. In that case hold a flat white card a few millimeters under all four sensors, check with `a` that every cliff reading is below its clear threshold, and then send `c`. The card removes the edge protection just like the jumpers do, so take it away before the robot goes back on a table. Keep in mind that picking the robot up always locks it again, so it needs a new `c` after it is put down.

## First power up

Work through these steps in order and keep the wheels off the ground at the start.

1. **Flash and connect.** Run `make flash` and then `python3 tools/capture.py term`. You should see `# DeskDozer ready, motors locked`, a `# reset flags` line and a line that starts with `C,`. LED0 should blink once a second. The Nano has no reset button, so if you missed the startup text, unplug the USB cable and plug it back in, or simply send `i` to print the `C,` line again.
2. **Unlock.** Send `a` to look at the cliff readings and then `c`. The reply should start with `# unlocked`. If it says `# locked`, see the section on the motor lock above.
3. **PWM and direction.** Send `d 300 300 2000`. Both wheels should turn forward at 30 % duty for two seconds. If one of them turns backward, flip its `MOTOR_*_SIGN` in [src/config.h](src/config.h) and flash again. If you have a scope handy, PC0 and PC1 should show a 20 kHz square wave.
4. **Encoder direction.** Send `z`, turn each wheel forward by hand, then send `e`. Both counts should go up. If one goes down, flip its `ENC_*_SIGN`. The last number on the `E` line counts decoding errors and should stay at 0.
5. **Encoder resolution.** Send `z`, turn one wheel through ten full turns by hand, then send `e`. The first two numbers are the left and right counts since the `z`, and the count of the wheel you turned should be close to 28000. A count close to 14000 means these are the 1:50 motors, so set `GEAR_RATIO` to 50. For any other value, set `ENC_COUNTS_PER_WHEEL_REV` to the count divided by ten.
6. **Stop button.** Send `d 300 300 5000` and press SW0 while the wheels are turning. They should stop immediately and the terminal should print `# STOP button`. Unlock again with `c`.
7. **Wheel diameter.** Put the robot on the floor and send `z`. Push it by hand along a ruler for 500 mm and send `e`. If the reported distance does not match, scale `WHEEL_DIAMETER_UM` by the true distance divided by the reported one.
8. **Gains.** Put the robot on the mat with about half a meter of free space ahead and send `w`. It steps through ten duty levels over six seconds and then prints a `g ...` command. Typing that command applies the suggested gains. Once you are happy with them, copy the two numbers into `PI_KP_Q8` and `PI_KI_Q8` in config.h so they survive a reset.
9. **Speed control.** Send `v 60 60 2000`. The robot should hold a steady 60 mm/s. A `# STALL` message means a wheel stayed below 20 % of its target for 400 ms, which usually points to that motor's power or its encoder.

## Recording results for Sprint Review 1

Raw logs go under `validation/sprint1/` at the top of the repository. `capture.py` refuses to overwrite an existing log, so each run needs its own file name.

```sh
V=../validation/sprint1

# Duty sweep and the gains it suggests
python3 tools/capture.py run "w" --log $V/sweep.log

# SRS-02: five steps at each speed. Put the robot back at its start before each one.
python3 tools/capture.py steps 100 --count 5 --log-prefix $V/step_cruise
python3 tools/capture.py steps 60  --count 5 --log-prefix $V/step_push
# Then five more at 60 mm/s with the reference block against the blade
python3 tools/capture.py steps 60  --count 5 --log-prefix $V/step_push_block

# Loop timing for SRS-01: 60 s with the wheels running and off the ground
python3 tools/capture.py timing --seconds 60 --during "v 100 100 30000" --log $V/timing.log

# 500 mm straight run. Mark the start and measure the real distance with a ruler.
python3 tools/capture.py run "r 500" --log $V/run500.log

# Check and plot
python3 tools/analyze.py --check steps  $V/step_cruise_1.log
python3 tools/analyze.py --check timing $V/timing.log
python3 tools/plot.py $V/*.log
```

`analyze.py` prints PASS, FAIL or INSUFFICIENT for each step and for the timing capture. `plot.py` writes a PNG next to each log and needs matplotlib.

The `steps` command sends `c` for you after each time you put the robot back, because lifting it locks the motors. If the cliff sensors do not read safe at that point, it tells you and waits until they do.

It helps to be clear about what these logs prove and what they leave open.

| Requirement | What the log gives you | What the requirement still needs |
| --- | --- | --- |
| SRS-01 | every control period as measured by the firmware, along with its own minimum, maximum and count | the logic analyzer capture of PE3 during a full run with the display, the Wi-Fi link and the planner active |
| SRS-02 | the commanded and measured speed of both wheels at 100 Hz for each step | all fifteen steps, taken after the encoder constants have been calibrated |
| 500 mm run | the distance according to the encoders | the ruler measurement from the center of the robot to the target (SRS-03) |
| SRS-07 and SRS-12 | nothing, because these are timing requirements | oscilloscope captures of the sensor or the button against the motor driver inputs |

SRS-07 also asks for a few cliff approaches with the main loop blocked. There is a separate build for that, and it has its own flash command so that it cannot be confused with the normal firmware.

```sh
make flash-cliff-block-test
```

This build freezes the main loop as soon as the motors are driven, which leaves the interrupt as the only thing that can brake. Because the loop is frozen, the PI controller cannot run, so the only motion command it accepts is `d`. Use the duty that gave about 100 mm/s in your sweep, for example `d 700 700 5000`, and keep a hand near the robot. After a run the firmware no longer answers, and unplugging and replugging the USB cable brings it back. When the captures are done, run `make flash` to put the normal firmware back on the board.

## Tests

`make test` builds and runs everything below on the laptop in well under a minute. No board is needed.

| Test program | What it covers |
| --- | --- |
| `test_units` | quadrature decoding, speed estimation, the PI loop, the sweep fit, number formatting, command parsing and the loop timing statistics |
| `test_drive_sim` | the real drive code against the motor model: step tests over a wide range of motors, straight runs, stall and lock handling, a motor wired backwards and a long storm of random commands |
| `test_packet`, `test_console` | the object packet parser and the way commands and packets share one serial port |
| `test_sensors` | the cliff decision, the gyro bias and the IMU driver against a fake I2C bus |
| `test_report` | the exact text of every line the robot prints, since the Python tools depend on it |
| `test_drv_motion`, `test_drv_uart`, `test_drv_adc_twi` | the register level drivers: what each one writes to the chip and how it reacts to what it reads |
| `test_main` | the start-up order, the main loop and the 10 ms control tick in `main.c`, including the lock that follows a missed tick |
| `test_commands` | every serial command, the lock and unlock rules and every way of stopping. It ends with a fuzzer that feeds random input and checks the safety rules after every byte. It is built a second time the way the SRS-07 test firmware is built. |
| `test_*.py` | the capture, analysis, plotting and upload scripts, and the logic of the force viewer (run in Node, skipped without it) |

The driver tests work by pointing every chip register at ordinary memory, which is set up in `test/fake_avr/`. A test can then set a register, call a driver function or an interrupt handler, and look at what was written. This checks the logic of a driver but not the chip itself. A fake register does not clear a flag when a 1 is written to it, for example, so whether the real hardware behaves the way a driver assumes can only be confirmed on the board.

To see how much of the firmware the tests actually execute, run `make coverage`. It rebuilds the tests with coverage instrumentation, prints a table with one row per source file, and writes a listing to `build/cov/lines.txt` in which every line that never ran has a count of 0. At the moment the only lines that never run are ones a laptop cannot reach, such as the handler for unexpected interrupts, which ends in a reset.

For a longer fuzzing session, give the fuzzer the number of bytes per seed and the number of seeds.

```sh
build/host/test_commands 5000000 20
```

## Trying the tools without a robot

`make sim-log` builds a small laptop program that prints lines in the same format as the robot, using the motor model in place of real motors.

```sh
make sim-log
build/host/sim_log step 60 > /tmp/step60.log
python3 tools/analyze.py --check steps /tmp/step60.log
python3 tools/plot.py /tmp/step60.log
```

The first line of its output says that the data is simulated, and the plots carry the same label. These files are only for getting familiar with the tools and should never be saved under `validation/`.

## If something is wrong

| Symptom | Likely cause |
| --- | --- |
| Nothing shows up in the terminal | DTR is off, MPLAB X is holding the port, or the wrong `/dev/cu.usbmodem*` device is selected |
| `# WARNING: VDDIO2 is low` | PORTC has no supply. Check that R204 is still on the Nano. |
| `c` answers `# locked` | a cliff input reads as an edge (send `a` to see which one), SW0 is held down, or the ADC is not updating |
| A motion command answers `# err: motors locked` | something locked the motors since the last `c`, most often lifting the robot. Send `a`, then `c`. |
| The wheels do not turn and `# STALL` appears | there is no 5 V on VM, STBY is not reaching 3.3 V, or an encoder is not counting (check with `e`) |
| The startup text appears again in the middle of a run, with `# reset flags 1` | the supply sagged and the chip restarted. The brownout detector is off with the factory fuses, so this shows up as a plain power on reset. |
| `# UART input lost: motors locked` | a garbled or very long line arrived. Send `c` and repeat the command. |
| The speed is steady but wrong | `ENC_COUNTS_PER_WHEEL_REV` or `WHEEL_DIAMETER_UM` still needs calibrating |
| The speed oscillates | the gains are too high. Run `w` again, or halve the first two numbers of `g`. |
