# Final Project

**Team Number:** 20

**Team Name:** Powerpuff Girls

| Team Member Name | Email Address                  |
| ---------------- | ------------------------------ |
| Minwoo Park      | mwpark@engineering.upenn.edu   |
| Aliya Abedeen    | abedeen@engineering.upenn.edu  |
| Kushal Garg      | kushalx@engineering.upenn.edu  |

**GitHub Repository URL:** https://github.com/upenn-embedded/ese5190f26-finalproject-t20

**GitHub Pages Website URL:** [for final submission]*

## Final Project Proposal

### 1. Abstract

DeskDozer is a book-sized wheeled robot that rearranges a desk by pushing objects instead of grasping them. The user photographs the desk with a phone, marks where each object should go in a web app, and presses START. The robot then plans its own collision-free route to each object, pushes it into its assigned spot with its floating front blade, and returns HOME when every object is placed.

It tracks its position with wheel encoders fused with a gyro, sees objects ahead with an analog IR rangefinder, feels contact and overload through a force sensor behind the blade, and stops at desk edges using reflectance cliff sensors handled in an interrupt. An ESP32-C3 only relays commands over Wi-Fi. All sensing, planning and control run in bare-metal, register-level C on a single AVR128DB48.

### 2. Motivation

Keeping a desk organized is a small chore that comes back all day. Moving objects into specific places takes time, especially when you want your desk arranged a certain way. A robot that can follow a layout chosen by the user could make this task much easier.

DeskDozer lets the user take a picture of their desk, upload it to an app, and choose where each object should go. The robot then plans a path to each object and pushes it into its assigned position using a small blade. Pushing (non-prehensile manipulation) avoids the need for grasping, while allowing the robot to move objects to different locations.

The project is interesting because it makes the hard parts of embedded robotics work together on one 8-bit MCU: closed-loop motor control, sensor fusion, analog signal conditioning, path planning, and a safety path that stops the robot before a wheel leaves the desk, whatever the rest of the firmware is doing.

Intended purpose: a customizable desk organizer. Take a picture, choose where your things should go, press START, and come back to a desk arranged the way you wanted.

### 3. System Block Diagram

The system contains three clearly separated parts: (1) a phone browser for uploading the photo, (2) a laptop-hosted web app for converting the annotated photo to board coordinates, and (3) the robot, which independently executes the accepted task. A Wi-Fi UART bridge transfers small commands. It does not plan or control motion.

![Proposed hardware and data architecture](images/block-diagram.png)

*Figure 1. Proposed hardware and data architecture. Sensor and control code runs on the AVR. The ESP32-C3 forwards communications only.*

**Power.** A USB-C power bank feeds a USB-C PD breakout fixed at 5 V. The manual allows power banks, while raw Li-ion and LiPo cells would need a safety exception.

- Motor branch: Schottky diode + 470 µF bulk capacitor → TB6612FNG motor supply. The N20 motors are rated 4.5-6 V, so they run directly from 5 V.
- Sensor branch: 5 V to the Sharp IR sensor (needs 4.5-5.5 V), with a 10 µF capacitor at the sensor.
- 3.3 V LDO (≥ 500 mA): MCU, IMU, display, cliff sensors, encoders and the FSR divider.
- A resistor divider lets the ADC watch the 5 V rail. TB6612 STBY has a pull-down, so the motors stay off while the MCU boots or resets.

**Interfaces.**

| Device                    | Signal                       | MCU peripheral                                   | Rate                           |
| ------------------------- | ---------------------------- | ------------------------------------------------ | ------------------------------ |
| 2× wheel encoders (A/B)  | Digital quadrature           | Pin-change interrupts, both edges (4× decoding) | Every edge                     |
| Sharp GP2Y0A41SK0F        | Analog, about 0.4-2.7 V     | ADC0 12-bit, round-robin ISR                     | 1 kHz sampled, 50 Hz filtered  |
| Round FSR (blade force)     | Analog                       | RC filter → on-chip op-amp → ADC0              | 1 kHz sampled, 100 Hz filtered |
| 4× QRE1113 cliff sensors | Analog                       | ADC0 round-robin, threshold checked in the ISR   | 1 kHz each                     |
| 5 V rail monitor          | Analog divider               | ADC0                                             | 10 Hz                          |
| LSM6DSOX IMU              | I2C, 400 kHz                 | TWI0                                             | 104 Hz                         |
| 1.8" ST7735R display      | SPI                          | SPI0                                             | 5 Hz partial redraws           |
| TB6612FNG motor driver    | 2× PWM, 4× direction, STBY | TCA0 at 20 kHz + GPIO                            | 100 Hz updates                 |
| Piezo buzzer              | Square wave                  | TCB1                                             | On events                      |
| START / MODE buttons      | Digital                      | Pin interrupts, debounced in the 10 ms tick      | On press                       |
| Debug telemetry           | UART, 115200 baud            | USART to the Nano's virtual COM port             | 100 Hz                         |
| ESP32-C3 Wi-Fi bridge     | USART1 RX/TX, 115200 baud    | Task upload + status packets                     | On Demand, 5 Hz (Status).      |

**Firmware architecture.** Bare-metal C in three layers: register-level drivers (PWM, tick, ADC sequencer, op-amp, TWI, SPI, UART, TB6612, encoders, LSM6DSOX, ST7735) → services (wheel PI, encoder/gyro odometry, contact detection, cliff interlock, protocol, path planning) → application logic (bounded grid A\*, push-side selection, waypoint follower, state machine, UI). The 100 Hz motion task has priority over display and radio work.

- ISRs stay short: count encoder edges, store ADC samples, set the 10 ms tick flag. The one exception is safety: a cliff reading short-brakes both motors inside the ADC ISR, independent of the main loop.
- A cooperative scheduler in main() runs control and odometry at 100 Hz, the planner at 20 Hz and the UI at 5 Hz. Display drawing and I2C reads are split into steps of 0.4 ms or less, so they cannot push the control loop past its ±0.5 ms jitter budget (SRS-01).

**Planner states.**

1. Idle → Wait for the user to upload a desk photo, assign object destinations in the app, and press START.
2. Calibrate: hold still 2 s to measure gyro bias.
3. Plan: calculate a collision-free path to each object and determine the pushing direction needed to reach its assigned destination.
4. Navigate: drive toward the selected object at 150 mm/s while avoiding other objects and desk edges.
5. Approach: align behind the object and slow to 60 mm/s when within 150 mm.
6. Push at 60 mm/s: on blade contact (≥ 0.5 N), push the object along the planned path toward its assigned position.
7. Reposition: if another pushing direction is needed, retreat, navigate around the object, and approach from the next side.
8. Repeat for the remaining objects, updating the planned object positions after each push. After the last object, return HOME.
   - Overload or stall at any point → Blocked: stop, back off 30 mm, mark the object as blocked, and re-plan for the next object.
   - Cliff from any state → brake (already done in the ISR) → Recover: back away from the edge and re-plan.
   - All objects placed → Complete: return HOME and send completion status to the app.

**Course requirement coverage.**

| Manual requirement          | How DeskDozer meets it                                                                                                                                                                                                                                                                               |
| --------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| At least 3 topics           | Timers: TCA0 20 kHz dual PWM, TCB0 10 ms tick, TCB1 tones. Interrupts: encoder decoding, ADC sequencing with the in-ISR cliff brake. Noise filtering and signal conditioning: IR and FSR analog front ends plus digital filtering. Advanced: A\* path planning and encoder + gyro sensor fusion |
| At least 2 output devices   | 2 drive motors via TB6612FNG, ST7735 display, piezo buzzer                                                                                                                                                                                                                                           |
| At least 2 input devices    | Wheel encoders, IMU, IR rangefinder, FSR, 4 cliff sensors, buttons                                                                                                                                                                                                                                   |
| Analog sensor               | Sharp IR rangefinder, FSR and QRE1113 cliff sensors, all on the ADC                                                                                                                                                                                                                                  |
| I2C or SPI device           | LSM6DSOX IMU (I2C) and ST7735 display (SPI)                                                                                                                                                                                                                                                          |
| Exceeds Lab 3: Theremin     | Coupled closed loops, sensor fusion, a 7-channel ADC pipeline, an interrupt safety path and a planner on one MCU                                                                                                                                                                                     |
| Bare-metal register-level C | Every driver written from datasheets, with no external libraries planned (lab-provided code may be reused, as the manual allows)                                                                                                                                                                          |

### 4. Design Sketches

DeskDozer is a two-deck robot about 160 mm wide and 220 mm long. Its critical part is the floating pusher blade, and everything else is placed to keep the wheels on the desk and weight on the drive wheels.

![DeskDozer layout, top and side views](images/design-layout.png)

*Figure 2. Top view (upper deck removed, dashed parts sit under the lower deck) and side view, in mm.*

![Example of one flow on the tabletop mat](images/push-flow-example.png)

*Figure 3. Example of one flow. Each arrow is a straight push. The robot must move around a block between differently oriented objects.*

**Manufacturing.** Laser-cut 3 mm acrylic decks, 3D-printed PLA parts (blade, sensor pockets and motor clamps) and a perfboard carrier for the MCU.

### 5. Software Requirements Specification (SRS)

Ten requirements cover timing, control, localization, path planning, contact sensing, safety, the app, the Wi-Fi link and the end-to-end task. Each has a measurement we can show at a sprint review.

**5.1 Definitions, Abbreviations**

| Term                     | Definition                                                                                                                                                                          |
| ------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Tabletop frame           | Demo surface with (0,0) at front-left, x to right and y toward back.                                                                                                                       |
| HOME                     | Marked robot-center pose near the front-left of the board, with heading aligned with the y-axis.                                                                                         |
| Fiducial / rectification | Known corner marker used to compute a planar pixel-to-millimeter perspective transform.                                                                                             |
| Target region            | User-assigned 50 mm-radius circle around a desired block-center position.                                                                                                           |
| Push segment             | One straight motion against a block with a constant robot heading.                                                                                                                  |
| Staging pose             | Safe robot position directly opposite the desired direction of a push.                                                                                                              |
| Occupancy grid           | 50 mm cells labeling blocked and robot-traversable space. Obstacles include clearance margins.                                                                                      |
| Pose / slip / stall      | Pose=(x,y,heading). Slip=encoder distance less real travel. Stall=measured wheel speed below 20% of demand for 400 ms.                                                              |
| Abbreviations            | ADC: analog-to-digital converter, FSR: force-sensitive resistor, PI: proportional-integral, PWM: pulse-width modulation, ISR: interrupt service routine, A\*: graph-search planner. |

**5.2 Functionality**

| ID     | Description                                                                                                                                                                                                                             |
| ------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| SRS-01 | The robot shall run its motor control and sensor readings smoothly without delays. **Validation:** Measure the timing of the control system while all components are running.                                                      |
| SRS-02 | The robot shall maintain accurate wheel speeds while driving and pushing objects. **Validation:** Compare the expected and actual wheel speeds during movement.                                                                    |
| SRS-03 | The robot shall drive straight and make accurate turns to reach planned positions. **Validation:** Test straight movements and turns over 10 trials and measure errors.                                                            |
| SRS-04 | The app shall identify object positions and assigned destinations from an uploaded phone photo. **Validation:** Compare the positions shown in the app with actual object locations on the desk.                                   |
| SRS-05 | The robot shall plan paths to objects while avoiding obstacles and desk edges. **Validation:** Test different object arrangements and check whether the robot finds safe paths.                                                    |
| SRS-06 | The robot shall detect when it contacts an object and stop if the object is too difficult to push. **Validation:** Test with movable and heavy objects and record the robot's response.                                            |
| SRS-07 | The robot shall stop immediately when it detects a desk edge or when the STOP button is pressed. **Validation:** Test multiple edge approaches and STOP button presses.                                                            |
| SRS-08 | The robot shall push 4 objects into their assigned positions and return HOME within 8 minutes, succeeding in at least 8 out of 10 trials. **Validation:** Perform 10 runs with different object arrangements and record the results. |
| SRS-09 | The robot shall receive instructions from the app and send progress updates through Wi-Fi. **Validation:** Send different tasks and test communication during operation.                                                           |
| SRS-10 | The app shall show the robot's current state, object progress, and task completion. **Validation:** Check that the app displays the correct information during a full run.                                                         |

### 6. Hardware Requirements Specification (HRS)

Eight requirements pin down the drivetrain, the blade, the sensing chains, the Wi-Fi bridge, power integrity and the mechanical envelope.

**6.1 Definitions, Abbreviations**

| Term               | Meaning                                                                                                      |
| ------------------ | ------------------------------------------------------------------------------------------------------------ |
| CPR                | Encoder quadrature counts per wheel revolution. Verify the selected gearmotor variant and decode convention. |
| Wheel track        | Distance between wheel contact patches, used in differential-drive odometry.                                 |
| Lead distance      | Distance from the nearest wheel/caster to the cliff sensor in the direction of travel.                       |
| Radio bridge       | ESP32-C3 running vendor AT/network firmware and forwarding packets to the AVR UART.                          |
| Safe object region | Photo-mapped region where selected object and goal positions leave room for staging and stopping.            |
| ODR / cutoff       | IMU output data rate / analog filter -3 dB cutoff frequency.                                                 |

**6.2 Functionality**

| ID     | Description                                                                                                                                                                                                                                                                                                                                             |
| ------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| HRS-01 | Two encoded N20 6 V gearmotors with approximately 34 mm rubber wheels and a TB6612FNG at 5 V shall move the chassis at 80 mm/s unloaded and push an 80 g block at >= 30 mm/s on the prepared mat. **Validation:** Time 500 mm unloaded traversals and straight 200 mm pushes, and record wheel slip and motor current.                                 |
| HRS-02 | Four QRE1113 reflectance sensors shall be mounted approximately 3 +/- 1 mm above the matte mat with at least 35 mm travel lead before a wheel/caster reaches the edge. **Validation:** Use a raised demo board. Verify 20 forward and 20 reverse edge approaches, all wheels staying on the surface.                                               |
| HRS-03 | The concave blade shall have a face width of 160 +/- 5 mm with 20 mm forward wings, height of 45 +/- 5 mm, <= 3 mm bottom clearance, and a guided travel transmitting push load to the FSR. **Validation:** Calipers, photo of guide motion, repeatability test with three known loads.                                                                                      |
| HRS-04 | The FSR channel (Alpha MF01A-N-221-A01, rated 0.3-10 N) shall distinguish first contact around 0.4 N and increase monotonically over 0.4-5 N. The Sharp IR sensor shall detect the centered, 30 mm-tall reference block over its calibrated near-field range. **Validation:** Five force load/unload cycles and IR ruler tests at 60, 100, 150, and 200 mm, documenting false detections. |
| HRS-05 | The LSM6DSOX on TWI0 at up to 400 kHz shall provide gyro-Z samples at >= 104 Hz. Encoder and gyro signals shall remain accessible to the 100 Hz controller. **Validation:** 30 s stationary gyro bias/noise log and a sensor-read timing trace with drive motors active.                                                                                |
| HRS-06 | An ESP32-C3 module with compatible ESP-AT firmware shall communicate with the AVR over 3.3 V UART. Its own regulator shall support >= 500 mA and adequate local decoupling. **Validation:** Transmit 100 consecutive checksummed four-block assignments and reproduce Wi-Fi reconnect behavior.                                                     |
| HRS-07 | The 5 V power bus shall remain within 4.75-5.25 V during normal operation without MCU reset. The TB6612 STBY pulldown shall keep motors disabled at boot, and a power bank shall support >= 30 min of repeated operation. **Validation:** Oscilloscope motor-start waveform, power monitor, boot pin test, and 30 min bench soak.                      |
| HRS-08 | The chassis shall target <= 160 x 220 x 110 mm, <= 1.0 kg, with a 160 mm concave front blade. The mat shall provide a measured 1016 x 762 mm plane with four printed corner fiducials. **Validation:** Measure final envelope/weight, then check marker locations and board coordinate calibration using a ruler.                                             |

### 7. Bill of Materials (BOM)

Most parts can come from the Detkin inventory. The purchase list is the encoder motors, reflectance sensors, FSR, IR sensor, PD breakout and ESP32-C3 module, plus spares. All come from approved vendors, and we will check the Final Project Peripherals Inventory first and submit every order before the Nov 16 cutoff.

| Component                                                                                                                               | Qty         | Why we need it                                                                                                                       | Source                                                                                                                                  |
| --------------------------------------------------------------------------------------------------------------------------------------- | ----------- | ------------------------------------------------------------------------------------------------------------------------------------ | --------------------------------------------------------------------------------------------------------------------------------------- |
| AVR128DB48 Curiosity Nano                                                                                                               | 1 + 1 spare | One MCU with about 40 I/O, 16 KB SRAM, 12-bit ADC and on-chip op-amps. An ATmega328PB would run out of pins for this sensor set      | Detkin lab                                                                                                                              |
| [N20 6 V 1:100 gearmotor with magnetic encoder (Adafruit 4639)](https://www.adafruit.com/product/4639)                                   | 2 + 1 spare | Drive and odometry: 4.5-6 V, about 100 mA running and 200 mA stalled, two hall sensors on a 3-5 V supply (HRS-01, SRS-02, SRS-03)  | Adafruit or DigiKey. Out of stock at Adafruit on Oct 21, so the fallback is the [1:50 version](https://www.adafruit.com/product/4638), in stock |
| [TB6612FNG dual H-bridge breakout (Adafruit 2448)](https://www.adafruit.com/product/2448)                                                | 1           | PWM + direction, short brake for cliff stops, STBY for a safe boot (SRS-07, HRS-07)                                                  | Adafruit                                                                                                                                |
| [LSM6DSOX 6-DoF IMU breakout (Adafruit 4438)](https://www.adafruit.com/products/4438)                                                    | 1           | Gyro yaw rate for heading, our I2C device (HRS-05)                                                                                   | Adafruit                                                                                                                                |
| [Sharp GP2Y0A41SK0F IR distance sensor, 4-30 cm](https://www.sparkfun.com/products/12728)                                               | 1           | Item detection ahead of the blade, our main analog sensor (HRS-04)                                                               | SparkFun or DigiKey                                                                                                                     |
| [Round FSR, 0.3-10 N, Alpha MF01A-N-221-A01 (Adafruit 166)](https://www.adafruit.com/product/166) | 1 + 1 spare | Blade contact and overload sensing (SRS-06, HRS-04) | Adafruit |
| [QRE1113 analog line-sensor breakout (SparkFun ROB-09453)](https://www.sparkfun.com/sparkfun-line-sensor-breakout-qre1113-analog.html)   | 4 + 1 spare | Cliff detection at a 3 mm optimal sensing distance (SRS-07, HRS-02)                                                                      | SparkFun                                                                                                                                |
| [1.8&#34; 128 × 160 ST7735R display (Adafruit 358)](https://www.adafruit.com/product/358)                                               | 1           | Robot status and alerts, our SPI device                                                                                         | Detkin inventory or Adafruit                                                                                                            |
| [USB-C PD breakout, HUSB238 (Adafruit 5807)](https://learn.adafruit.com/adafruit-husb238-usb-type-c-power-delivery-breakout), set to 5 V | 1           | Power input from a power bank (HRS-07)                                                                                               | Adafruit                                                                                                                                |
| 3.3 V LDO regulator, ≥ 500 mA                                                                                                          | 1           | MCU and sensor rail (HRS-07)                                                                                                         | Detkin lab                                                                                                                              |
| USB-C power bank, ≥ 10,000 mAh, about 90 × 60 × 22 mm                                                                                | 1 + 1 spare | Protected energy source that fits crosswise behind the axle. The manual allows power banks but not raw Li-ion or LiPo cells (HRS-07) | Team-owned                                                                                                                              |
| Piezo buzzer, 2 tactile buttons, Schottky diode, capacitors (470 µF, 10 µF, filter), resistors                                        | Assorted    | Alerts, UI, power and filtering                                                                                                      | Detkin lab                                                                                                                              |
| 2 wheels (about 34 mm, rubber tire, 3 mm D-shaft) and a ball caster                                                                     | 1 set       | Traction for pushing and three-point support (HRS-01)                                                                                | Adafruit, or Amazon (non-electronic)                                                                                                    |
| ESP32-C3 UART-capable Wi-Fi module or breakout                                                                                          | 1           | Receives the accepted task from the app and forwards compact packets to the AVR. Use a known ESP-AT-compatible module (SRS-09, HRS-06)                             | Adafruit, DigiKey                                                                                                                       |

BOM sheet: https://docs.google.com/spreadsheets/d/14xS3OfRABmguI7j-LyaCmMwxKaoaFIPd/edit?usp=sharing&ouid=102798630324755042572&rtpof=true&sd=true

### 8. Final Demo Goals

We will demo on a tabletop using a prepared 1016 x 762 mm mat. Four calibration markers will be placed at the corners to help the app identify object positions from a phone picture.

- Setup: Place at least 4 small objects in different positions on the board. The user takes a picture with their phone, uploads it to the app, and assigns a destination to each block. The robot starts from a marked HOME position.
- Run (about 5-8 minutes): The user presses START in the app. The robot plans paths to each object, navigates around obstacles, and pushes each object into its assigned position. After moving all 4 objects, it returns HOME. The app displays the robot's progress throughout the run.
- Safety demos: The robot approaches the board edge and automatically stops before falling. A heavy object is placed in its path to demonstrate overload detection, causing the robot to stop and report the blockage.
- Constraints: The demo uses lightweight objects on a flat, light-colored surface with enough space between objects for the robot to navigate. The phone picture must clearly show the four calibration markers. Objects must remain stationary after the picture is taken.
- Stretch goals if time allows: Organizing more than 4 objects, supporting objects of different shapes and sizes, and improving path planning to handle more complicated arrangements.

### 9. Sprint Planning

Every part and spare is ordered right after approval, so nothing waits on the Nov 16 order cutoff, and each sprint verifies at least one SRS and one HRS.

| Milestone        | Functionality Achieved                                                                                                                                                                                                         | Distribution of Work                                                  |
| ---------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | --------------------------------------------------------------------- |
| Parts + bring-up | By Nov 6: Approve revised BOM, source ESP32-C3 + regulator, print the 160 mm blade, create 4-marker mat, run UART tick and set up web app skeleton.                                                                                | M1: AVR setup. M2: force/cliff + mat. M3: app / power / CAD.          |
| Sprint #1        | Nov 13: Drive + encoder PI at 100 Hz, calibrated gyro and cliff brake, phone photo upload and marker rectification, and one valid object coordinate packet delivered over wireless or USB fallback. SRS-01/02/04/07, HRS-02/05/06. | M1: drive. M2: sensors. M3: app + Wi-Fi + power.                      |
| Sprint #2        | Nov 20: A\* route to contact side, FSR-confirmed 150-200 mm straight push, reverse and retreat. Two-segment push planner in software test harness. SRS-03/05/06, HRS-03/04.                                                    | M1: A\* and motion. M2: contact and tests. M3: blade and integration. |
| MVP Demo         | Nov 20: Single photo-assigned object: upload -> plan -> navigate -> push to named target. Independently demonstrate cliff stop. Log a basic position error and video.                                                          | All: integrated rehearsal and report.                                 |
| Final Demo       | Per course schedule: Four independent user-assigned blocks, up to two straight segments per block, return HOME, 10 validation trials, complete SRS/HRS evidence and app UI polish.                                              | M1: tuning. M2: safety/test data. M3: app / chassis / video.          |

Roles: M1 [Minwoo Park] handles motion and onboard path planning. M2 [Aliya Abedeen] handles sensing, calibration and safety. M3 [Kushal Garg] handles the phone web app, wireless transport, power and mechanics. Each low-level driver is reviewed by a second team member. All team members must be able to explain the AVR code, and the phone-side app must never hide the required embedded behavior.

**This is the end of the Project Proposal section. The remaining sections will be filled out based on the milestone schedule.**

## Sprint Review #1

### Last week's progress

### Current state of project

### Next week's plan

## Sprint Review #2

### Last week's progress

### Current state of project

### Next week's plan

## MVP Demo

## Final Report

Don't forget to make the GitHub pages public website!
If you’ve never made a GitHub pages website before, you can follow this webpage (though, substitute your final project repository for the GitHub username one in the quickstart guide):  [https://docs.github.com/en/pages/quickstart](https://docs.github.com/en/pages/quickstart)

### 1. Video

### 2. Images

### 3. Results

#### 3.1 Software Requirements Specification (SRS) Results

| ID     | Description                                                                                               | Validation Outcome                                                                          |
| ------ | --------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------- |
| SRS-01 | The IMU 3-axis acceleration will be measured with 16-bit depth every 100 milliseconds +/-10 milliseconds. | Confirmed, logged output from the MCU is saved to "validation" folder in GitHub repository. |

#### 3.2 Hardware Requirements Specification (HRS) Results

| ID     | Description                                                                                                                        | Validation Outcome                                                                                                      |
| ------ | ---------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------- |
| HRS-01 | A distance sensor shall be used for obstacle detection. The sensor shall detect obstacles at a maximum distance of at least 10 cm. | Confirmed, sensed obstacles up to 15cm. Video in "validation" folder, shows tape measure and logged output to terminal. |
|        |                                                                                                                                    |                                                                                                                         |

### 4. Conclusion

## References
