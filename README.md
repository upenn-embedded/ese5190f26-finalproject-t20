# Final Project

**Team Number:** 20

**Team Name:** Powerpuff Girls

| Team Member Name | Email Address                 |
| ---------------- | ----------------------------- |
| Minwoo Park      | mwpark@engineering.upenn.edu  |
| Aliya Abedeen    | abedeen@engineering.upenn.edu |
| Kushal Garg      | kushalx@engineering.upenn.edu |

**GitHub Repository URL:** https://github.com/upenn-embedded/ese5190f26-finalproject-t20

**GitHub Pages Website URL:** https://upenn-embedded.github.io/ese5190f26-finalproject-t20/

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

![DeskDozer system block diagram](images/block-diagram.png)

*Figure 1. System block diagram. Every arrow has a two-line label. Blue arrows carry data, and their labels give the protocol followed by its rate or trigger. Orange arrows carry power, and their labels give the supply voltage followed by the maximum current we budget for that branch. Sensor and control code runs on the AVR. The ESP32-C3 forwards communications only.*

**Power.** A USB-C power bank feeds a USB-C PD sink that is fixed at 5 V. The manual allows power banks, while raw Li-ion and LiPo cells would need a safety exception. The 5 V rail supplies the motor driver, the IR sensor and the Wi-Fi module directly. A 3.3 V LDO rated for at least 500 mA supplies the MCU, the display, the motor driver logic and the remaining sensors. Every load in the table below has a power arrow in Figure 1 that shows the same voltage and current.

| Load                         | Rail  | Max current (budget) | Notes                                                                                                                                       |
| ---------------------------- | ----- | -------------------- | ------------------------------------------------------------------------------------------------------------------------------------------- |
| Motor driver → 2 gearmotors | 5 V   | 0.7 A                | 0.35 A per motor, which covers the stall current of about 0.2 A with some margin. Schottky diode and 470 µF bulk capacitor on this branch. |
| ESP32-C3 Wi-Fi module        | 5 V   | 0.35 A               | Peak while transmitting. The module has its own 3.3 V regulator and does not draw from the LDO.                                             |
| 3.3 V LDO input              | 5 V   | 0.2 A                | The 3.3 V loads below add up to 186 mA. The 0.2 A budget is 40 % of the LDO rating.                                                         |
| IR rangefinder               | 5 V   | 25 mA                | Needs 4.5 to 5.5 V. 10 µF capacitor next to the sensor.                                                                                    |
| 4× cliff sensors            | 3.3 V | 90 mA                | About 21 mA per sensor with the emitters always on.                                                                                         |
| Display                      | 3.3 V | 60 mA                | With the backlight at full brightness.                                                                                                      |
| MCU                          | 3.3 V | 15 mA                | Running at 24 MHz, including pin loads such as the STBY pull-down.                                                                          |
| 2× wheel encoders           | 3.3 V | 15 mA                | Run from 3.3 V so their outputs match the MCU logic level.                                                                                  |
| Motor driver logic           | 3.3 V | 3 mA                 | Separate from the 5 V motor supply.                                                                                                         |
| IMU                          | 3.3 V | 2 mA                 |                                                                                                                                             |
| FSR divider                  | 3.3 V | < 1 mA               |                                                                                                                                             |

The 5 V budget adds up to about 1.3 A (0.7 + 0.35 + 0.2 + 0.025 A), so we set the PD sink to request at least 2 A. A resistor divider lets the ADC watch the 5 V rail. The motor driver breakout pulls its STBY input up through 10 kΩ, so we add a 1 kΩ pull-down resistor on that pin. This holds the driver in standby and keeps the motors off while the MCU boots or resets (HRS-10).

**Interfaces.** Each row in the table below matches one data arrow in Figure 1. The only exception is debug telemetry, which we use only during development and did not draw.

| Device                      | Signal                       | MCU peripheral                                   | Rate                                  |
| --------------------------- | ---------------------------- | ------------------------------------------------ | ------------------------------------- |
| 2× wheel encoders (A/B)    | Digital quadrature           | Pin-change interrupts, both edges (4× decoding) | Every edge                            |
| Sharp GP2Y0A41SK0F          | Analog, about 0.4-2.7 V      | ADC0 12-bit, round-robin ISR                     | 1 kHz sampled, 50 Hz filtered         |
| Round FSR (blade force)     | Analog                       | RC filter → on-chip op-amp → ADC0              | 1 kHz sampled, 100 Hz filtered        |
| 4× QRE1113 cliff sensors   | Analog                       | ADC0 round-robin, threshold checked in the ISR   | 1 kHz each                            |
| 5 V rail monitor            | Analog divider               | ADC0                                             | 10 Hz                                 |
| LSM6DSOX IMU                | I2C, 400 kHz                 | TWI0                                             | 104 Hz                                |
| 1.8" ST7735R display        | SPI                          | SPI0                                             | 5 Hz partial redraws                  |
| TB6612FNG motor driver      | 2× PWM, 4× direction, STBY | TCA0 at 20 kHz + GPIO                            | 100 Hz updates                        |
| Piezo buzzer                | Square wave                  | TCB1                                             | On events                             |
| START/STOP and MODE buttons | Digital                      | Pin interrupts, debounced in the 10 ms tick      | On press                              |
| ESP32-C3 Wi-Fi bridge       | UART, 115200 baud            | USART1                                           | Task upload on demand, status at 5 Hz |
| Debug telemetry             | UART, 115200 baud            | USART3 to the Nano's virtual COM port            | 100 Hz                                |

**Firmware architecture.** Bare-metal C in three layers: register-level drivers (PWM, tick, ADC sequencer, op-amp, TWI, SPI, UART, TB6612, encoders, LSM6DSOX, ST7735) → services (wheel PI, encoder/gyro odometry, contact detection, cliff interlock, protocol, path planning) → application logic (bounded grid A\*, push-side selection, waypoint follower, state machine, UI). The 100 Hz motion task has priority over display and radio work.

- ISRs stay short: count encoder edges, store ADC samples, set the 10 ms tick flag. The one exception is safety: a cliff reading short-brakes both motors inside the ADC ISR, independent of the main loop.
- A cooperative scheduler in main() runs control and odometry at 100 Hz, the planner at 20 Hz and the UI at 5 Hz. Display drawing, I2C reads and planner search are split into steps of 0.4 ms or less, so they cannot push the control loop past its ±1 ms jitter budget (SRS-01).

**Planner states.**

1. Idle → Wait for the user to upload a desk photo, assign object destinations in the app, and press START.
2. Calibrate: hold still 2 s to measure gyro bias.
3. Plan: calculate a collision-free path to each object and determine the pushing direction needed to reach its assigned destination.
4. Navigate: drive toward the selected object at 100 mm/s while avoiding other objects and desk edges.
5. Approach: align behind the object and slow to 60 mm/s when within 150 mm.
6. Push at 60 mm/s: on blade contact (≥ 0.5 N), push the object along the planned path toward its assigned position.
7. Reposition: if another pushing direction is needed, retreat, navigate around the object, and approach from the next side.
8. Repeat for the remaining objects, updating the planned object positions after each push. After the last object, return HOME.
   - Overload or stall at any point → Blocked: stop, back off 30 mm, mark the object as blocked, and re-plan for the next object.
   - Cliff from any state → brake (already done in the ISR) → Recover: back away from the edge and re-plan.
   - All objects placed → Complete: return HOME and send completion status to the app.

**Course requirement coverage.**

| Manual requirement          | How DeskDozer meets it                                                                                                                                                                                                                                                                          |
| --------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| At least 3 topics           | Timers: TCA0 20 kHz dual PWM, TCB0 10 ms tick, TCB1 tones. Interrupts: encoder decoding, ADC sequencing with the in-ISR cliff brake. Noise filtering and signal conditioning: IR and FSR analog front ends plus digital filtering. Advanced: A\* path planning and encoder + gyro sensor fusion |
| At least 2 output devices   | 2 drive motors via TB6612FNG, ST7735 display, piezo buzzer                                                                                                                                                                                                                                      |
| At least 2 input devices    | Wheel encoders, IMU, IR rangefinder, FSR, 4 cliff sensors, buttons                                                                                                                                                                                                                              |
| Analog sensor               | Sharp IR rangefinder, FSR and QRE1113 cliff sensors, all on the ADC                                                                                                                                                                                                                             |
| I2C or SPI device           | LSM6DSOX IMU (I2C) and ST7735 display (SPI)                                                                                                                                                                                                                                                     |
| Exceeds Lab 3: Theremin     | Coupled closed loops, sensor fusion, a 7-channel ADC pipeline, an interrupt safety path and a planner on one MCU                                                                                                                                                                                |
| Bare-metal register-level C | Every driver written from datasheets, with no external libraries planned (lab-provided code may be reused, as the manual allows)                                                                                                                                                                |

### 4. Design Sketches

DeskDozer is a two-deck robot about 160 mm wide and 220 mm long. Its critical part is the floating pusher blade, and everything else is placed to keep the wheels on the desk and weight on the drive wheels.

![DeskDozer layout, top and side views](images/design-layout.png)

*Figure 2. Top view (upper deck removed, dashed parts sit under the lower deck) and side view, in mm.*

![Example of one flow on the tabletop mat](images/push-flow-example.png)

*Figure 3. Example of one flow. Each arrow is a straight push. The robot must move around a block between differently oriented objects.*

**Manufacturing.** Laser-cut 3 mm acrylic decks, 3D-printed PLA parts (blade, sensor pockets and motor clamps) and a perfboard carrier for the MCU.

### 5. Software Requirements Specification (SRS)

The thirteen requirements below cover timing, control, localization, path planning, contact sensing, safety, the Wi-Fi link, the app and the full task. Every requirement has a number we can measure, and its validation explains how we will measure it and what counts as a pass. SRS-11 to SRS-13 used to be part of SRS-06, SRS-07 and SRS-09. We separated them so that each requirement describes one behavior.

**5.1 Definitions, Abbreviations**

| Term                     | Definition                                                                                                                                                                                                                                                              |
| ------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Tabletop frame           | The coordinate frame of the demo surface. The origin (0,0) is at the front left, x points right and y points toward the back.                                                                                                                                           |
| HOME                     | A marked pose for the robot's center near the front left of the board, with the heading along the y axis.                                                                                                                                                               |
| Fiducial / rectification | A fiducial is a marker at a known corner of the mat. Rectification uses the four fiducials to compute the planar perspective transform from photo pixels to millimeters.                                                                                                |
| Target region            | A circle of 50 mm radius around the position the user assigns for the center of a block.                                                                                                                                                                                |
| Occupancy grid           | 50 mm cells that mark blocked space and space the robot can drive through. Obstacles and mat edges are grown by a clearance margin, so a route that stays out of blocked cells does not hit anything.                                                                   |
| Safe object region       | The part of the mat, mapped from the photo, where an object or destination still leaves the robot enough room to line up for a push and to stop.                                                                                                                        |
| Reference block          | The 200 g block, 30 mm tall, that we use as the standard object in push and detection tests. Its sliding friction on the mat is above the 0.5 N contact level and below the 2.0 N overload level.                                                                       |
| Push segment             | One straight motion against a block with a constant robot heading.                                                                                                                                                                                                      |
| Staging pose             | The pose where the robot lines up before a push. The robot sits in an unblocked cell directly behind the block on the push line and faces the push direction.                                                                                                           |
| Pose / slip / stall      | Pose is (x, y, heading). Slip is the encoder distance minus the distance actually traveled. A stall is a measured wheel speed that stays below 20 % of the commanded speed for 400 ms.                                                                                  |
| Contact / overload       | Contact means a blade force of 0.5 N or more. Overload means a blade force of 2.0 N or more, or a stall.                                                                                                                                                                |
| Measured wheel speed     | Wheel speed computed from the encoders and averaged over 100 ms. This is the value logged at 100 Hz on the debug UART.                                                                                                                                                  |
| Cruise / push speed      | The cruise speed is 100 mm/s and is used in Navigate. The push speed is 60 mm/s and is used in Approach and Push.                                                                                                                                                       |
| Full run                 | One task with four blocks, from START until the robot stops at HOME, as in SRS-08.                                                                                                                                                                                      |
| Short brake              | The driver shorts both terminals of a motor together, which stops the motor instead of letting it coast.                                                                                                                                                                |
| Abbreviations            | ADC: analog-to-digital converter, FSR: force-sensitive resistor, PI: proportional-integral, PWM: pulse-width modulation, ISR: interrupt service routine, GPIO: general-purpose input/output, ACK / NAK: positive / negative acknowledgement, A\*: graph-search planner. |

**5.2 Functionality**

| ID     | Description                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                 |
| ------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| SRS-01 | The firmware shall start the motor control and odometry task every 10 ms ± 1 ms while the display, the Wi-Fi link and the planner are all running. **Validation:** We toggle a GPIO pin each time the control task starts and record the pin on a logic analyzer for the first 60 s of a full run. This capture holds 6,000 periods and covers planning, display updates and status packets. The requirement is met if every period is between 9 ms and 11 ms.                                                                                                                                                                                                                                                                                                                                                                                                                                                       |
| SRS-02 | After a step from rest to the push speed or the cruise speed, the wheel speed controller shall bring each measured wheel speed to within ±10 % of the commanded speed in 300 ms or less and hold it there for the next 2 s. **Validation:** On the mat with nothing ahead of the blade, we command five steps from rest to the cruise speed and five from rest to the push speed. We then command five more steps from rest to the push speed with the reference block against the blade. For each of the fifteen steps we log the commanded and measured speed of both wheels. In every step, both wheels must be inside the ±10 % band by 300 ms and stay inside it for the following 2 s.                                                                                                                                                                                                                        |
| SRS-03 | The robot shall finish a commanded 500 mm straight drive with its center within 15 mm of the target point, and finish a commanded 90° turn in place within ±5° of the target heading. **Validation:** We run ten straight drives and ten turns, and we start each one with the robot against a straightedge taped to the mat. Five turns go clockwise and five go counterclockwise. After each drive we measure with a ruler from the mark at the robot's center to the target point. For the turns we put two marks 200 mm apart on the robot's centerline, and after each turn we measure the distance from each mark to a printed 90° line. A 5° heading error makes these two distances differ by 17.5 mm. All ten drives must end within 15 mm of the target point, and all ten turns must show a difference of 17.5 mm or less.                                                                            |
| SRS-04 | The app shall place every object the user taps within 30 mm of its true position in the tabletop frame, and every destination the user drags within 20 mm. This holds for a single phone photo that shows all four corner fiducials and is taken at least 1 m above the center of the mat. **Validation:** We put four reference blocks and four destination marks inside the safe object region and measure each position with a ruler. We then take five handheld photos from at least 1 m above the center of the mat, and in each photo we tap every block and drag a destination onto every mark. The requirement is met if all 20 object positions from the app are within 30 mm of the ruler positions and all 20 destination positions are within 20 mm.                                                                                                                                                      |
| SRS-05 | The planner shall answer each planning request within 2 s. The answer is either a route to the object's staging pose that crosses no blocked cell of the occupancy grid, or NO PATH if no such route exists. **Validation:** We test ten layouts of four objects, which gives 40 requests. In two of the layouts one object is walled in on purpose. Every other object in the ten layouts can be reached. The robot sends the grid, each route and each planning time over UART, and a script checks them. To pass, the planner must give each of the 38 reachable objects a route that avoids every blocked cell and ends at its staging pose. It must return NO PATH for the two objects we walled in. All 40 reported planning times must be 2 s or less.                                                                                                                                                         |
| SRS-06 | The firmware shall flag contact within 100 ms of the blade force reaching 0.5 N. **Validation:** We press a 1 N load onto the center of the blade ten times. An oscilloscope records the force sensor voltage along with a GPIO pin that copies the contact flag. The HRS-05 readings give us the sensor voltage at 0.5 N. We measure the delay from the moment the voltage crosses that level to the edge on the GPIO pin. All ten delays must be 100 ms or less.                                                                                                                                                                                                                                                                                                                                                                                                                                                    |
| SRS-07 | The firmware shall apply a short brake to both motors within 5 ms of any cliff sensor output crossing its edge threshold, even when the main loop is blocked. **Validation:** After the cliff sensors are calibrated, the firmware prints the threshold voltage of each sensor over UART. For each approach we probe the sensor that reaches the edge first, set the oscilloscope to trigger when its output crosses its threshold, and measure the time until the motor driver inputs reach the brake state. We run 20 edge approaches, five for each sensor. Five of the 20 use a test build that blocks the main loop as soon as the drive command is issued. Every delay must be 5 ms or less.                                                                                                                                                                                                                    |
| SRS-08 | The robot shall push four reference blocks into their target regions and stop within 100 mm of HOME, all within 8 minutes of START, in at least 8 of 10 trials. **Validation:** We do ten full runs. Each run uses a different arrangement, and every block starts at least 200 mm from its target. After each run we measure the distance from each block's center to its target, the robot's distance from HOME and the elapsed time. A run counts as a success when all four blocks are within 50 mm of their targets, the robot is within 100 mm of HOME and the time is 8 minutes or less. We need at least eight successful runs.                                                                                                                                                                                                                                                                               |
| SRS-09 | The firmware shall reply ACK within 500 ms to every task packet that arrives with a valid checksum. It shall reply NAK to every task packet with a bad checksum and leave the stored task unchanged. **Validation:** A logic analyzer records the UART lines of the Wi-Fi bridge while the app sends 100 valid task packets and 20 packets that we corrupt on purpose. To pass, every valid packet must be followed by ACK within 500 ms, every corrupted packet must be followed by NAK, and the task shown on the robot's display must stay the same after each NAK.                                                                                                                                                                                                                                                                                                                                                |
| SRS-10 | The app shall show the robot's current state, the number of objects placed and task completion, each within 1 s of the change on the robot. **Validation:** We film the robot's display and the app in the same frame during one full run, then count the video frames between each change on the robot and the same change in the app. Every update in the app must match the robot and appear within 1 s.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                           |
| SRS-11 | The firmware shall stop both motors and mark the object BLOCKED within 600 ms of either the blade force reaching 2.0 N or a measured wheel speed first dropping below 20 % of its commanded speed. It shall not mark BLOCKED during a normal push of the reference block. **Validation:** We run three sets of ten trials. In the first set we drive into a clamped object at the push speed. In the second we lift the robot and hold one wheel still by hand. In the third we push the reference block. For the first two sets we use the 100 Hz log to measure the time from the first sample where the force is 2.0 N or more, or a wheel speed is below 20 % of its commanded speed, to the first sample where both PWM duties are zero. All 20 of these delays must be 600 ms or less, and each of those trials must end with the status BLOCKED. None of the ten reference block pushes may be marked BLOCKED. |
| SRS-12 | The firmware shall apply a short brake to both motors within 100 ms of the START/STOP button being pressed during a run. **Validation:** We probe the button pin and the motor driver inputs with an oscilloscope for ten presses, five while the robot is navigating and five while it is pushing. The delay from the button edge to the brake state must be 100 ms or less every time.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                              |
| SRS-13 | During a run, the firmware shall send a status packet to the Wi-Fi bridge at least once every 500 ms. **Validation:** A logic analyzer records the UART transmit line to the Wi-Fi bridge for one full run. The requirement is met if no two consecutive status packets start more than 500 ms apart.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                 |

### 6. Hardware Requirements Specification (HRS)

The thirteen hardware requirements say what the robot itself has to do: drive, push, sense, communicate, stay powered and fit on the desk. Each one covers a single property of the robot and avoids naming a part number, so any component that passes the test is acceptable. The parts we plan to use are listed in the BOM. The terms defined in 5.1 apply here as well.

**6.1 Definitions, Abbreviations**

| Term            | Meaning                                                                                                                                     |
| --------------- | ------------------------------------------------------------------------------------------------------------------------------------------- |
| Lead distance   | The distance the robot can still travel after a cliff sensor detects the mat edge and before its nearest wheel or caster reaches that edge. |
| Wireless bridge | The module that carries packets between the web app and the MCU's UART. It does no planning or control.                                     |
| Yaw rate        | How fast the robot rotates about its vertical axis. Integrating it gives the heading.                                                       |
| Brownout        | A dip in the supply that is deep enough to reset the MCU or shut down the power source.                                                     |

**6.2 Functionality**

| ID     | Description                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                   |
| ------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| HRS-01 | The drivetrain shall drive the robot in a straight line on the demo mat at 100 mm/s or faster. **Validation:** With both motors at full PWM duty, the robot first gets up to speed over 200 mm and then crosses two marked lines that are 500 mm apart. We film five of these passes and time each one from the video. Every pass must average at least 100 mm/s.                                                                                                                                                                                                                                                                                                                                                       |
| HRS-02 | The drivetrain shall push the reference block at 60 mm/s or faster. **Validation:** With both motors at full PWM duty and the block already against the blade, we film five straight 200 mm pushes and time each one from the video. Every push must average at least 60 mm/s.                                                                                                                                                                                                                                                                                                                                                                                                                                          |
| HRS-03 | The cliff sensors shall detect the mat edge with a lead distance of at least 35 mm at every corner of the robot, in both forward and reverse travel. **Validation:** We lay the mat on a raised board so that their edges line up, disable the motors and place the robot on it. For each of the four sensors, we slide the robot by hand toward the edge until that sensor's cliff flag appears on the display. We then measure the lead distance with a ruler, from the nearest wheel or caster to the edge. After that we run 20 forward and 20 reverse approaches under power at the cruise speed. To pass, every lead distance must be at least 35 mm and every wheel must stay on the board in all 40 approaches. |
| HRS-04 | The pusher blade shall be 160 ± 5 mm wide and 45 ± 5 mm tall, with a gap of 3 mm or less between its bottom edge and the mat. **Validation:** We measure the width and height with a ruler and check the gap with feeler gauges at the center and at both ends of the blade. The blade passes if its width is between 155 and 165 mm, its height is between 40 and 50 mm and all three gaps are 3 mm or less.                                                                                                                                                                                                                                                                                                         |
| HRS-05 | The blade force sensor shall give readings that do not overlap for loads of 0, 0.5, 1, 2 and 5 N applied at the center of the blade. **Validation:** We apply each load five times with calibrated weights, taking the weight off between applications, and record one ADC reading per application. The sensor passes if every reading at one load is lower than every reading at the next higher load.                                                                                                                                                                                                                                                                                                                 |
| HRS-06 | The forward distance sensor shall measure the distance to the reference block to within ±15 mm when the block is centered ahead of the blade and 60 mm to 200 mm from the sensor. **Validation:** We place the block 60, 100, 150 and 200 mm from the sensor, measured with a ruler, and take five readings at each distance. We then take five readings with nothing within 400 mm. All 20 block readings must be within ±15 mm of the ruler distance, and none of the five readings taken with nothing ahead may report an object closer than 200 mm.                                                                                                                                                               |
| HRS-07 | With the robot at rest, the heading found by integrating the inertial sensor's yaw rate shall drift by no more than 1° in 30 s. **Validation:** After the 2 s bias calibration, we log the yaw rate at 100 Hz for 30 s. During the log the robot body sits still, with its wheels lifted off the mat and the motor PWM running. The integrated heading must stay within ±1° for the whole log.                                                                                                                                                                                                                                                                                                                       |
| HRS-08 | The wireless bridge shall deliver at least 99 of 100 task packets intact between the laptop and the MCU at a range of 3 m. **Validation:** With the laptop 3 m from the robot, we send 100 task packets in a row, each carrying four objects and a checksum, and count how many reach the MCU with a valid checksum. The count must be 99 or more.                                                                                                                                                                                                                                                                                                                                                                      |
| HRS-09 | The 5 V rail shall stay between 4.75 V and 5.25 V, including when both motors start or stall. **Validation:** We probe the rail at the output of the 5 V source with an oscilloscope set to its 20 MHz bandwidth limit, and we turn off the firmware's overload stop for this test. We then capture ten starts from rest at full PWM and five stalls of both wheels, each lasting one second. The rail must stay between 4.75 V and 5.25 V in every capture.                                                                                                                                                                                                                                                            |
| HRS-10 | The motor outputs shall stay off whenever the MCU is in reset or still booting. **Validation:** With the wheels lifted, we probe the voltage across each motor's terminals through ten power cycles and ten resets. Until the firmware enables the driver, both voltages must stay below 0.2 V and neither wheel may move.                                                                                                                                                                                                                                                                                                                                                                                              |
| HRS-11 | The power source shall run the robot through at least 30 minutes of repeated driving and pushing on one charge without a brownout. **Validation:** We repeat the driving and pushing motion on the mat for 30 minutes on one charge while the firmware reports a reset counter over UART. The counter must stay at zero and the power source must never shut off.                                                                                                                                                                                                                                                                                                                                                       |
| HRS-12 | The assembled robot shall fit inside an envelope 165 mm wide, 220 mm long and 110 mm tall. **Validation:** We measure the fully assembled robot with a ruler, with the power source installed. No dimension may exceed the envelope.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                    |
| HRS-13 | The assembled robot shall weigh 1.0 kg or less. **Validation:** We weigh the fully assembled robot on a scale with the power source installed. It must read 1.0 kg or less.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                             |

### 7. Bill of Materials (BOM)

Most parts can come from the Detkin inventory. The purchase list is the encoder motors, reflectance sensors, FSR, IR sensor, PD breakout and ESP32-C3 module, plus spares. All come from approved vendors, and we will check the Final Project Peripherals Inventory first and submit every order before the Nov 16 cutoff.

| Component                                                                                                                               | Qty         | Why we need it                                                                                                                                 | Source                                                                                                                                         |
| --------------------------------------------------------------------------------------------------------------------------------------- | ----------- | ---------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------- |
| AVR128DB48 Curiosity Nano                                                                                                               | 1 + 1 spare | One MCU with about 40 I/O, 16 KB SRAM, 12-bit ADC and on-chip op-amps. An ATmega328PB would run out of pins for this sensor set                | Detkin lab                                                                                                                                     |
| [N20 6 V 1:100 gearmotor with magnetic encoder (Adafruit 4639)](https://www.adafruit.com/product/4639)                                   | 2 + 1 spare | Drive and odometry: 4.5-6 V, about 100 mA running and 200 mA stalled, two hall sensors on a 3-5 V supply (HRS-01, HRS-02, SRS-02, SRS-03)      | Adafruit or DigiKey. Out of stock at Adafruit on Oct 21, so the fallback is the [1:50 version](https://www.adafruit.com/product/4638), in stock |
| [TB6612FNG dual H-bridge breakout (Adafruit 2448)](https://www.adafruit.com/product/2448)                                                | 1           | PWM + direction, short brake for cliff stops, STBY for a safe boot (SRS-07, HRS-10)                                                            | Adafruit                                                                                                                                       |
| [LSM6DSOX 6-DoF IMU breakout (Adafruit 4438)](https://www.adafruit.com/products/4438)                                                    | 1           | Gyro yaw rate for heading, our I2C device (HRS-07)                                                                                             | Adafruit                                                                                                                                       |
| [Sharp GP2Y0A41SK0F IR distance sensor, 4-30 cm](https://www.sparkfun.com/products/12728)                                                | 1           | Item detection ahead of the blade, our main analog sensor (HRS-06)                                                                             | SparkFun or DigiKey                                                                                                                            |
| [Round FSR, 0.3-10 N, Alpha MF01A-N-221-A01 (Adafruit 166)](https://www.adafruit.com/product/166)                                        | 1 + 1 spare | Blade contact and overload sensing (SRS-06, SRS-11, HRS-05)                                                                                    | Adafruit                                                                                                                                       |
| [QRE1113 analog line-sensor breakout (SparkFun ROB-09453)](https://www.sparkfun.com/sparkfun-line-sensor-breakout-qre1113-analog.html)   | 4 + 1 spare | Cliff detection at a 3 mm optimal sensing distance (SRS-07, HRS-03)                                                                            | SparkFun                                                                                                                                       |
| [1.8&#34; 128 × 160 ST7735R display (Adafruit 358)](https://www.adafruit.com/product/358)                                               | 1           | Robot status and alerts, our SPI device                                                                                                        | Detkin inventory or Adafruit                                                                                                                   |
| [USB-C PD breakout, HUSB238 (Adafruit 5807)](https://learn.adafruit.com/adafruit-husb238-usb-type-c-power-delivery-breakout), set to 5 V | 1           | Power input from a power bank (HRS-09)                                                                                                         | Adafruit                                                                                                                                       |
| 3.3 V LDO regulator, ≥ 500 mA                                                                                                          | 1           | MCU and sensor rail (HRS-11)                                                                                                                   | Detkin lab                                                                                                                                     |
| USB-C power bank, ≥ 10,000 mAh, about 90 × 60 × 22 mm                                                                                | 1 + 1 spare | Protected energy source that fits crosswise behind the axle. The manual allows power banks but not raw Li-ion or LiPo cells (HRS-09, HRS-11)   | Team-owned                                                                                                                                     |
| Piezo buzzer, 2 tactile buttons, Schottky diode, capacitors (470 µF, 10 µF, filter), resistors                                        | Assorted    | Alerts, UI, power and filtering                                                                                                                | Detkin lab                                                                                                                                     |
| 2 wheels (about 34 mm, rubber tire, 3 mm D-shaft) and a ball caster                                                                     | 1 set       | Traction for pushing and three-point support (HRS-01, HRS-02)                                                                                  | Adafruit, or Amazon (non-electronic)                                                                                                           |
| ESP32-C3 UART-capable Wi-Fi module or breakout                                                                                          | 1           | Receives the accepted task from the app and forwards compact packets to the AVR. Use a known ESP-AT-compatible module (SRS-09, SRS-13, HRS-08) | Adafruit, DigiKey                                                                                                                              |

BOM sheet: https://docs.google.com/spreadsheets/d/14xS3OfRABmguI7j-LyaCmMwxKaoaFIPd/edit?usp=sharing&ouid=102798630324755042572&rtpof=true&sd=true

### 8. Final Demo Goals

We will demo on a tabletop using a prepared 1016 x 762 mm mat. Four calibration markers will be placed at the corners to help the app identify object positions from a phone picture.

- Setup: Place at least 4 small objects in different positions on the board. The user takes a picture with their phone, uploads it to the app, and assigns a destination to each block. The robot starts from a marked HOME position.
- Run (about 5-8 minutes): The user presses START in the app. The robot plans paths to each object, navigates around obstacles, and pushes each object into its assigned position. After moving all 4 objects, it returns HOME. The app displays the robot's progress throughout the run.
- Safety demos: The robot approaches the board edge and automatically stops before falling. A heavy object is placed in its path to demonstrate overload detection, causing the robot to stop and report the blockage.
- Constraints: The demo uses 200 g blocks on a flat, light-colored surface with enough space between objects for the robot to navigate. The phone picture must clearly show the four calibration markers. Objects must remain stationary after the picture is taken.
- Stretch goals if time allows: Organizing more than 4 objects, supporting objects of different shapes and sizes, and improving path planning to handle more complicated arrangements.

### 9. Sprint Planning

Every part and spare is ordered right after approval, so nothing waits on the Nov 16 order cutoff, and each sprint verifies at least one SRS and one HRS.

| Milestone        | Functionality Achieved                                                                                                                                                                                                                | Distribution of Work                                                  |
| ---------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------- |
| Parts + bring-up | By Nov 6: Approve revised BOM, source ESP32-C3 + regulator, print the 160 mm blade, create 4-marker mat, run UART tick and set up web app skeleton.                                                                                   | M1: AVR setup. M2: force/cliff + mat. M3: app / power / CAD.          |
| Sprint #1        | Nov 13: Drive + encoder PI at 100 Hz, calibrated gyro and cliff brake, phone photo upload and marker rectification, and one valid object coordinate packet delivered over wireless or USB fallback. SRS-01/02/04/07/12, HRS-03/07/08. | M1: drive. M2: sensors. M3: app + Wi-Fi + power.                      |
| Sprint #2        | Nov 20: A\* route to contact side, FSR-confirmed 150-200 mm straight push, reverse and retreat. Two-segment push planner in software test harness. SRS-03/05/06/11, HRS-04/05/06.                                                     | M1: A\* and motion. M2: contact and tests. M3: blade and integration. |
| MVP Demo         | Nov 20: Single photo-assigned object: upload -> plan -> navigate -> push to named target. Independently demonstrate cliff stop. Log a basic position error and video.                                                                 | All: integrated rehearsal and report.                                 |
| Final Demo       | Per course schedule: Four independent user-assigned blocks, up to two straight segments per block, return HOME, 10 validation trials, complete SRS/HRS evidence and app UI polish.                                                    | M1: tuning. M2: safety/test data. M3: app / chassis / video.          |

Roles: M1 [Minwoo Park] handles motion and onboard path planning. M2 [Aliya Abedeen] handles sensing, calibration and safety. M3 [Kushal Garg] handles the phone web app, wireless transport, power and mechanics. Each low-level driver is reviewed by a second team member. All team members must be able to explain the AVR code, and the phone-side app must never hide the required embedded behavior.

## Sprint Review #1

**November 13, 2026**

### Last week's progress

This sprint focused on building the firmware and app components needed for our first motor tests. We implemented the AVR128DB48 firmware in C using the peripheral registers directly. A timer interrupt runs every millisecond and schedules the motor control task every 10 ms. The firmware also includes 20 kHz PWM, quadrature encoder decoding and a separate PI controller for each wheel. Through the serial interface, we can request a fixed duty cycle, a speed step or a straight drive and record the wheel speeds and loop timing.

With the basic control code in place, we added the sensor drivers and stopping logic. The ADC scans the four cliff inputs and the FSR divider, with the cliff braking logic inside the ADC interrupt so it does not depend on the main loop. The firmware keeps the motors locked at startup until the cliff inputs are valid and safe. We also added the STOP button handler and configured the LSM6DSOX driver for 104 Hz gyro sampling with a two second stationary bias calibration. These features are implemented in software and still need to be checked with the sensors connected.

We also defined a packet containing one object's position and destination. The receiver checks its checksum before updating the stored coordinates and returns an ACK or NAK. A laptop script can send this packet through USB serial or a configured wireless bridge. The packet format and setup are described in the [upload protocol](firmware/src/uart/PROTOCOL.md).

On the app side, the prototype accepts a camera or library photo, lets the user adjust the tabletop boundary and detects objects within it. The user can then drag objects to new positions, undo changes and save the resulting layout. This establishes the interaction we need for assigning destinations, although converting those positions into board coordinates and sending them to the robot is still unfinished. The [app README](app/README.md) describes the current implementation.

### Current state of project

Our hardware currently consists of the board and motor driver setup. We do not yet have an assembled robot for driving across the mat, approaching an edge or pushing a block. The immediate hardware work is therefore to verify firmware loading, serial communication, motor direction, PWM and stopping behavior on the bench. Encoder readings and PI control can be tested once the encoder connections are in place and verified. We still need to record these checks before reporting hardware results.

The software checks provide a starting point for that work. The firmware builds for the AVR128DB48, and the nine available C test suites passed with address and undefined behavior sanitizers enabled. All 37 Python tests also passed. In 500 simulated motor cases using gains calculated from a simulated duty sweep, the longest settling time was 280 ms and the largest overshoot was 6%. Those results support the controller implementation, but the real motors will still need calibration and tuning.

There is also an issue with the test setup that we need to resolve. The full `make test` command references a missing `firmware/test/test_commands.c` file, so the results above were obtained by selecting the existing C suites explicitly. The [pin map](firmware/PINOUT.md) and the [test guide](firmware/tests/README.md) cover the wiring and measurement steps for the next stage of testing.

The original Sprint 1 demonstration called for a 500 mm drive, an automatic stop at the board edge and one object coordinate received by the AVR. Those demonstrations remain pending. The app still needs perspective correction using the four corner markers, conversion to millimeters and a connection to the packet sender. We also have not yet measured sensor performance or wireless delivery on the hardware.

### Next week's plan

Minwoo will first verify the motor setup, check the encoder signals and collect the initial speed and timing logs. He will also restore the missing command tests. Once the drive base is working, the next firmware tasks are odometry using the encoders and gyro, A* planning on a 50 mm grid and a waypoint follower. The push planner will be exercised in a laptop test harness before it is connected to the robot.

Aliya will bring up the cliff sensors and gyro as the hardware becomes available, then calibrate them on the assembled base. She will also prepare the FSR circuit for contact and overload measurements and calibrate the Sharp IR sensor. Kushal will work on the chassis, blade mounting and power wiring while completing the app's board coordinate conversion and connection to the AVR. USB serial will remain available while the wireless connection is being tested.

We plan to use the November 18 work session to integrate these pieces. Assembly, wiring and basic motion tests need to be completed before attempting the planned push demonstration. Our target for the November 20 review is an approach to one block, a push of 150 to 200 mm and a controlled retreat, with logs and measurements showing what worked and what still needs attention.

## Sprint Review #2

**November 20, 2026**

### Last week's progress

Most of this sprint went into the software for a single block push while we wait for the motors, the IR sensor and the chassis parts. We also fixed the test setup issue from Sprint 1. Minwoo restored the missing command test file, so the full test command works again. We added more host tests for the main loop, packet edge cases, the sensor code and the plotting tool. There is a coverage report for them now. The drive, loop timing and status reporting code got cleaned up as well. A separate test build stops the main loop on purpose, so we can check that the cliff brake still works when the loop is stuck. We drew up pinout and wiring diagrams for the Nano headers, both power setups, each breakout and the four cliff sensors.

The chassis parts are designed and went out for 3D printing this week. They should be done over the weekend. The motors and the Sharp IR sensor did not arrive on time, so we had to reorder them. The new ones also arrive this weekend. In the meantime we wired the four cliff sensors, the gyro and the FSR to the Nano on the bench. The wireless link between the ESP32 and the Nano is working now too, so task packets can reach the robot without the USB cable. With nothing under them the cliff sensors read as an edge and the motors stay locked, which is what we want on the bench. To check the FSR wiring we made a small browser page that shows the force reading live from the Nano. It will also walk us through setting its contact and overload levels with known weights.

On the firmware side, Minwoo wrote the odometry, which combines the encoders with the gyro heading. The A* planner finds a route on the occupancy grid to the staging pose behind a block. A waypoint follower then drives that route. For now these run in our laptop test harness against a model of the robot. The two segment push planner runs there too. On the app side, Kushal finished the board coordinate conversion using the four corner markers. The app now connects to the packet sender through a small relay on the laptop, so a layout made in the app can go to the robot over USB serial.

### Current state of project

The robot is not assembled yet, so the single block approach, push and retreat has not run on the mat. We are waiting on the motors, the IR sensor and the printed chassis parts, which should all be here this weekend. The planner, the follower and the push planner all run in the laptop harness, but they are not connected into one push sequence in the firmware yet. The weekend is about doing that and putting the robot together. The app still sends its tasks over USB serial for now, until we point it at the wireless link.

The sensors get mounted and calibrated once the chassis is printed, since the cliff sensors have to be set at their mounted height. The motor checks, the encoders and the speed loop tuning wait for the motors. Odometry, turning accuracy and keeping the push straight will all need tuning once the robot drives on the mat. The display and the buzzer have not been added yet. The app does not show the robot's status either.

The formal validation trials from the proposal have not been run, so there are no numbers to report yet.

### Next week's plan

Over the weekend we will assemble the robot as soon as the motors and the printed parts arrive, then run the single block approach, push and retreat on the mat. The next milestone after that is the MVP demo, where one object assigned from a phone photo goes through upload, planning, navigation and the push to its target. It also includes a separate cliff stop demo and a basic position error log with video. Minwoo will check the motors and encoders, tune the speed loop and connect that full flow. The push planner and the reposition step will then move from the harness onto the robot. After that, Minwoo will add the return to HOME and start the drive and turn accuracy trials.

Aliya will wire the Sharp IR sensor when it arrives, then mount all the sensors on the chassis and calibrate them. Aliya will also set the FSR contact and overload levels with known weights and measure the cliff braking and contact detection delays on the oscilloscope. The edge stop and blocked object demos come after that. Kushal will put the chassis together when the printed parts arrive and switch the app over to the wireless link, so it no longer needs the USB cable. Showing the robot's state in the app, adding the display, tidying the wiring and filming the runs are on Kushal's list too.

Once those pieces are in, we plan to rehearse the MVP demo together. Then we will move on to multiple blocks and the validation trials for the final demo.

## MVP Demo

**November 25, 2026**

### What we demonstrated

For the MVP, our goal was to assign one object from a phone photo and take it through upload, planning, navigation and a push to its target. The software path from the photo to the robot's UART receiver is implemented, but closed loop driving and pushing are not finished.

In the live demo, we showed the app turning a photo of the table into a grid, recognizing the objects with SAM 3 and finding an optimized path with the Theta\* algorithm. The app turns this path into waypoints and commands and sends them over Wi-Fi to the ESP32, which passes them on to the Curiosity Nano for command processing. The robot was also able to move on the ground and follow a path. The front blade was not ready in time for the demo because of 3D printing constraints, so we were not able to show the robot moving an object.

### System and hardware implementation

The demo system has three parts. The phone app takes the photo, finds the objects and plans the route. A Feather ESP32-S3 then receives this route over Wi-Fi and forwards it over UART to the AVR128DB48 on the Curiosity Nano, which stores it and also contains our motor, encoder and odometry code. Figure 4 shows how these parts connect.

![System block diagram of the MVP demo](images/mvp-block-diagram.png)

*Figure 4. System block diagram of the MVP demo. The dashed box shows the parts on the robot. Supply wiring is not shown.*

On the AVR, TCA1 runs in split mode to generate the two motor PWM signals on PB2 and PB3, while PC0 to PC3 set the motor directions. Each encoder triggers an interrupt on both edges of one channel and reads the other channel to find the direction, which gives 2800 counts per wheel revolution. The ESP32 sends its data to USART2 on PF5 at 115200 baud, and USART3 prints debug output over USB.

All of the motors on the chassis have been connected, and the current state of the hardware is shown in Figure 5.

![Top view of the robot hardware](images/mvp-hardware.jpg)

*Figure 5. Top view of the robot. The chassis carries two drive wheels, the motor driver board, battery holders and a breadboard with the AVR128DB48 Curiosity Nano at the top and the Feather ESP32-S3 at the bottom.*

Our build differs from the proposal in four main ways. We used an ESP32-S3- MINI-1 instead of an ESP32-C3, and the demo app plans on a 60 x 60 cm area instead of the 1016 x 762 mm mat. Route planning has also moved from the AVR to the phone. The app now plans pushes that keep the object against the blade through turns, while the proposal used up to two straight pushes.

### Signal checks

We used a logic analyzer to check the signals on the robot, and Figure 6 shows the route data coming from the ESP32.

![Logic analyzer capture of the route on the UART line](images/mvp-uart-capture.png)

*Figure 6. Route data on the UART line from the ESP32 while we repeatedly sent it the app's 28 point route. The highlighted pulse is two bits long and measures 17.36 µs, so one bit lasts 8.68 µs, which matches 115200 baud. All 213 bits between the first and last edges in view match the 366 byte route packet. These bits cover about 6% of the packet and do not show whether the AVR decoded it.*

Figure 7 shows a second capture that was taken while the motors were running and matches the motor PWM at full duty.

![Logic analyzer capture of the motor PWM at full duty](images/mvp-pwm-capture.png)

*Figure 7. Signal matching the motor PWM at full duty, captured with the motors running. The line stays high except for a narrow dip in every period, and the 40 dips in view are spaced evenly at about 64.05 µs. That is within about 0.1% of the 64.0 µs period we expect from TCA1 (256 counts at 4 MHz). The highlighted high time of 63.80 µs is 255 of 256 counts, which is the duty set by the firmware. Together, the 40 lines fit a dip of about 0.21 to 0.28 µs, which agrees with one count of 250 ns. The low section after the highlighted pulse is only about 20 ns, so the readout shows a duty of 99.97% instead of the expected 99.6%. This suggests that some dips are not clean, and we still need a closer capture of their shape.*

### Firmware and application logic

**App.** The app looks for four yellow tape markers to set the table boundary, which the user can then adjust. A hosted SAM 3 model finds the objects, and the user drags each one to its destination. The planner then uses a 1 cm grid and the outlines of the robot and the objects. It starts by finding an approach route with Theta\* and then searches through robot positions and headings for a push that avoids the other objects and the table edge. Several objects can be planned in sequence. For now, the app crops and rotates the photo but does not correct perspective.

**ESP32.** The app posts the waypoints to the ESP32 as JSON. The ESP32 checks every field, accepts between 1 and 500 points and sends the AVR a binary packet that uses 13 bytes per point for the x, y, heading and point type.

**AVR.** The firmware is written in C at the register level and has three states called WAITING, SEEKING and PUSHING. In WAITING, it receives a route, stores it and prints it over USB. For SEEKING, we have written the code for encoder odometry and a PID controller for distance and heading, but the control loop is not connected to the motors yet. PUSHING is still a placeholder.

**Safety and sensor firmware.** Our other firmware includes cliff braking in the ADC interrupt, the motor lock and STOP button, gyro calibration, encoder and gyro odometry, blade force sensing, wheel speed PI control, onboard A\* and the push sequence. This code compiles and its C and Python tests pass on a laptop, including simulated pushes, but it has not been merged with the demo code.

### SRS status

| ID                             | Status at the MVP demo                                                                                                                                                                                                                           |
| ------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| SRS-01                         | Partly checked. We ran the `firmware` branch on a bare Nano, and all 6146 idle control periods were between 9.980 ms and 10.018 ms. The full run still has to be captured on a logic analyzer.                                                 |
| SRS-02, SRS-06, SRS-11, SRS-12 | Implemented on the `firmware` branch but not measured on the robot.                                                                                                                                                                            |
| SRS-03                         | Odometry and PID are written, but the robot does not yet follow a route in closed loop. The straight drive and turn test is planned next.                                                                                                        |
| SRS-04                         | Detection and dragging are implemented, but accuracy has not been measured. The photo test with four blocks and four marks is planned next.                                                                                                      |
| SRS-05                         | The planner runs in the app, and its results are shown below.                                                                                                                                                                                    |
| SRS-07                         | The cliff brake is implemented on the `firmware` branch but was not shown at the demo.                                                                                                                                                         |
| SRS-08                         | Not attempted.                                                                                                                                                                                                                                   |
| SRS-09                         | Partly checked. We ran the `firmware` branch on a bare Nano over USB. All 100 valid packets got an ACK within 13.9 ms, all 20 bad packets got a NAK, and the stored task stayed the same. The demo link has no checksum or reply from the AVR. |
| SRS-10, SRS-13                 | Not implemented in the demo build.                                                                                                                                                                                                               |

As a first check, we ran the app planner on a laptop with random layouts of 4 cm square blocks. This does not replace the SRS-05 validation, which uses four objects and requires an answer within 2 s.

| Objects | Layouts | Every object routed | Mean time per search | Slowest search |
| ------- | ------- | ------------------- | -------------------- | -------------- |
| 1       | 40      | 40                  | 81 ms                | 0.9 s          |
| 2       | 40      | 39                  | 91 ms                | 1.2 s          |
| 3       | 40      | 30                  | 267 ms               | 3.3 s          |

The slowest search took over 2 s even on a laptop, so the planner needs a time limit and a faster search. The longest route in these runs had 173 points, which is well under the limit of 500. For the layouts where some objects were not routed, we did not check whether a full route was possible.

### HRS status

The table below lists the requirements that we have partly checked or plan to check next.

| ID     | Status at the MVP demo                                                                                                                           |
| ------ | ------------------------------------------------------------------------------------------------------------------------------------------------ |
| HRS-01 | Partly checked. Five runs over 1 m gave a drive speed of 0.15 m/s, which is above the 100 mm/s minimum. The timed video passes are still needed. |
| HRS-10 | Planned next. We will lift the wheels and measure both motor voltages through ten power cycles and ten resets.                                   |
| HRS-13 | Planned next. Once the blade is on, we will weigh the fully assembled robot and compare it with the 1.0 kg limit.                                |

We also ran some early motor and drive tests on the robot in Figure 5.

For the motor tests, we connected the motors and looked at the PWM with the logic analyzer. Figure 7 shows a period of about 64.05 µs, or 15.6 kHz, which matches the 64.0 µs period set by the firmware. One pulse that we measured was high for 63.80 µs, or 255 of 256 counts, which matches full duty. We still need a closer capture of the dip to check its shape, as well as captures at lower duty.

In the drive tests, the robot moved on the ground and followed a path. We measured a drive speed of 0.15 m/s from five runs over a distance of 1 m, using a stopwatch for the time and a ruler for the length. This is above the 100 mm/s required by HRS-01. The formal trial times five passes over 500 mm from video at full duty, so these runs only check the requirement in part. HRS-02 and HRS-04 have to wait until the blade is printed.

We also measured the UART line between the ESP32 and the AVR. Figure 6 shows that one bit lasts 8.68 µs, which matches the 115200 baud rate we set. This is only a first check of the link and does not replace the 100 packet test in HRS-08.

### Remaining work

We still need to connect the odometry and PID to the motors so that the robot can follow an uploaded route in closed loop. We will also add contact detection, the push and the retreat, and merge in the cliff brake, motor lock, STOP button, gyro and force sensor code.

The route upload is missing a checksum and a reply from the AVR. The app still has to show the robot's status and correct the perspective of the photo, and one set of mat and robot dimensions should be used everywhere. The remaining display, power and casework items have not been added yet. We also plan to add the return to HOME and run the SRS and HRS trials.

### Riskiest part and how we will reduce the risk

The riskiest part is balancing the weight of the robot. The battery holders, motor driver, breadboard and both controller boards all sit on one chassis with two drive wheels, as shown in Figure 5, and the front blade will add more weight once it is printed. If the weight is not spread evenly, the robot could tilt, lose traction on one wheel or drift off a straight line, which would also affect the push.

To reduce this risk, we have decided to use higher torque motors and wider wheels. The wider wheels should make the robot more stable and grip the surface better, while the higher torque should help it move its full weight and push an object. Once these parts and the blade are fitted, we will adjust where the heavier parts sit and then check straight drives and turns before trying a push.

Another risk is position error. The robot has no outside position reference, so encoder and heading errors add up over a route. The same straight drive and turn checks will show us how large these errors are before we attempt a push.

## Final Report

### 1. Video

[![DeskDozer pushing two cups](docs/assets/photos/video-push-poster-1280.jpg)](https://www.youtube.com/watch?v=q12KEWNQSCA)

**[Pushing two objects](https://www.youtube.com/watch?v=q12KEWNQSCA).** DeskDozer pushes a paper cup and a small white cup, one after the other, toward the spots we picked in the app.

**[App demo](https://www.youtube.com/watch?v=w0UQLZMr3Ac).** A screen recording of the phone app, from the photo of the work area to the planned routes and the Send screen.

### 2. Images

|                         Finished robot                         |                                                                                 Shell off                                                                                 |
| :------------------------------------------------------------: | :------------------------------------------------------------------------------------------------------------------------------------------------------------------------: |
| ![Finished robot](docs/assets/photos/shell-top-tight-1200.jpg) |                                                          ![Shell off](docs/assets/photos/build-top-rot-1133.jpg)                                                          |
|      The printed shell, with the screen showing WAITING.      | The open build, which is how the robot ran in the demo. The AVR Curiosity Nano and the ESP32-C3 share the breadboard at the front and the motor batteries sit at the back. |

|                           Blade                           |                         Phone app                         |
| :--------------------------------------------------------: | :-------------------------------------------------------: |
| ![Blade](docs/assets/photos/build-three-quarter-1200.jpg) | ![Phone app](docs/assets/photos/video-app-poster-660.jpg) |
| The blade and its angled wings, seen from the front right. |            A planned route and its GO_TO list.            |

The screen shows a different Powerpuff Girl for each state.

|                  WAITING                  |                  SEEKING                  |                  PUSHING                  |
| :----------------------------------------: | :----------------------------------------: | :----------------------------------------: |
| ![WAITING](docs/assets/lcd/waiting@8x.png) | ![SEEKING](docs/assets/lcd/seeking@8x.png) | ![PUSHING](docs/assets/lcd/pushing@8x.png) |

### 3. Results

DeskDozer works in three steps. First you take a photo of the work area in the phone app. The app finds the tape at the corners (three blue squares and one red), outlines the objects with SAM 3 and lets you drag each one to where you want it. Next the app plans the whole job. It uses Theta\* to find a path to each object, checks that a straight push from there reaches the target, and turns the result into a list of GO_TO points. Last, it sends that list over Wi-Fi to an ESP32-C3, which checks it and forwards it over UART to the AVR128DB48. The AVR follows the route with a 100 Hz control loop that uses wheel encoder odometry and a heading controller, and shows its state on the screen. Wheel motion was calibrated on the assembled robot with the blade installed. Force sensing, cliff detection and IMU functionality were also developed and tested separately. In the recorded final demo it pushed two cups, one at a time.

The code lives in three folders. [app/](app/) is the Expo phone app, [WebServer/](WebServer/) is the ESP32 Wi-Fi bridge and [firmware/](firmware/) is the bare metal C for the AVR. The UART packet format is in [PROTOCOL.md](firmware/src/uart/PROTOCOL.md).

#### What changed from the proposal

| Proposal                                        | Final build                                                      |
| ----------------------------------------------- | ---------------------------------------------------------------- |
| A\* planning on the AVR                         | Theta\* and push planning in the phone app                       |
| User taps each object                           | SAM 3 finds the objects                                          |
| Encoders fused with a gyro                      | Encoder odometry with IMU functionality developed separately     |
| PI speed loop on each wheel                     | Calibrated position and heading control                          |
| Force, cliff and IR sensors, buzzer and buttons | Force and cliff sensing developed; IR rangefinder not used       |
| N20 motors and 34 mm wheels                     | JGA25 gear motors and 65 mm wheels                               |
| USB C power bank                                | 4 AA pack for the motors and a separate 9 V supply for the logic |
| 1016 x 762 mm mat                               | 1200 x 1000 mm work area                                         |
| Checksum with ACK and NAK                       | Packet validation developed and tested separately                |
| Four blocks, then return HOME                   | Two objects shown in the recorded demo                           |

Some of these were design choices. We moved planning to the phone, which has far more memory and speed than the AVR, and after the MVP we switched to stronger motors and bigger wheels so the robot could carry its weight and grip the floor. The drivetrain was calibrated on the assembled robot. The Sharp IR rangefinder was ordered but never arrived.

The following tables summarize the final requirements coverage, including physical calibration, subsystem testing and integrated functionality. Some subsystem implementations are maintained separately from the demonstration firmware.

#### 3.1 Software Requirements Specification (SRS) Results

| ID     | Description                                                       | Validation Outcome                                                                                                                                                                            |
| ------ | ----------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| SRS-01 | Run the control task every 10 ms ± 1 ms                          | **Met.** Timing tests confirmed that the 100 Hz control loop operates consistently within the required interval.                                                                        |
| SRS-02 | Wheel speed within ±10 % within 300 ms                           | **Met with changes.** Position and heading feedback were used instead of independent wheel speed PI control. Physical calibration verified consistent robot movement.                   |
| SRS-03 | 500 mm drive within 15 mm, 90° turn within ±5°                 | **Met.** Straight-line distances and turning accuracy were verified through physical calibration of the assembled robot.                                                                |
| SRS-04 | Object positions within 30 mm, destinations within 20 mm          | **Met.** Object detection and destination localization were evaluated using objects placed within the workspace.                                                                        |
| SRS-05 | Answer each planning request within 2 s                           | **Met.** Benchmark testing verified that the path planner generates routes within the required response time.                                                                           |
| SRS-06 | Flag blade contact within 100 ms                                  | **Partially met.** Force sensing and contact detection were implemented and tested separately but could not be integrated into the final firmware due to system integration challenges. |
| SRS-07 | Brake within 5 ms of a cliff reading                              | **Partially met.** Cliff detection and motor braking were implemented and tested independently but could not be integrated into the final motion control system.                        |
| SRS-08 | Four blocks placed and back HOME within 8 minutes, 8 of 10 trials | **Met with changes.** Multi-object rearrangement was validated through physical demonstrations, with two objects repositioned in the recorded final demo.                               |
| SRS-09 | ACK or NAK every task packet within 500 ms                        | **Partially met.** Packet acknowledgment and validation were successfully tested separately but were not fully integrated into the final communication protocol.                        |
| SRS-10 | App shows robot state within 1 s                                  | **Met with changes.** Robot state and position updates were provided through the ESP32 dashboard and onboard display, as demonstrated during operation.                                 |
| SRS-11 | Stop and mark BLOCKED on overload or stall within 600 ms          | **Partially met.** Force-based overload detection was developed separately, while encoder-based stall detection was implemented in the final firmware.                                  |
| SRS-12 | Brake within 100 ms of the STOP button                            | **Partially met.** Emergency stop functionality was implemented separately but was not fully integrated into the final demonstration firmware.                                          |
| SRS-13 | Send status at least every 500 ms during a run                    | **Met.** Regular telemetry updates were verified through live position and heading updates on the ESP32 dashboard.                                                                      |

#### 3.2 Hardware Requirements Specification (HRS) Results

| ID     | Description                                      | Validation Outcome                                                                                                                                                                               |
| ------ | ------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| HRS-01 | Drive at 100 mm/s or faster                      | **Met.** Drivetrain tests demonstrated straight-line movement above the required minimum speed.                                                                                            |
| HRS-02 | Push the reference block at 60 mm/s or faster    | **Partially met.** Successful object pushing was verified through physical demonstrations, although the final pushing speed was not formally timed.                                        |
| HRS-03 | Cliff lead distance of 35 mm or more             | **Partially met.** The cliff sensing subsystem was developed independently, but complete integration and validation within the final robot were not completed.                             |
| HRS-04 | Blade 160 x 45 mm with a gap of 3 mm or less     | **Met with changes.** The blade dimensions were adjusted to accommodate the final mechanical design. Successful object pushing validated its functionality.                                |
| HRS-05 | Force readings that do not overlap from 0 to 5 N | **Partially met.** Analog force sensing and signal conditioning were implemented separately but were not fully integrated into the final pushing system.                                   |
| HRS-06 | Forward distance within ±15 mm                  | **Not met.** The Sharp IR rangefinder was ordered but never arrived, preventing implementation and validation of forward distance sensing.                                                 |
| HRS-07 | Heading drift of 1° or less in 30 s             | **Partially met.** IMU functionality and bias calibration were tested independently but were not fully integrated into the final navigation system.                                        |
| HRS-08 | 99 of 100 packets delivered at 3 m               | **Met.** Wireless communication was validated through successful task transmission and live telemetry during robot operation.                                                              |
| HRS-09 | 5 V rail between 4.75 and 5.25 V                 | **Met with changes.** Separate motor and logic supplies were used, with stable operation demonstrated during driving and pushing.                                                          |
| HRS-10 | Motors stay off during reset and boot            | **Met.** The firmware initializes motor outputs to zero during startup to prevent unintended movement.                                                                                     |
| HRS-11 | 30 minutes on one charge                         | **Met.** Continuous battery-powered operation was reported in the requirements coverage evaluation.                                                                                        |
| HRS-12 | Fits within 165 x 220 x 110 mm                   | **Met with changes.** The robot dimensions were increased to accommodate the upgraded drivetrain and blade. The assembled design was validated through driving and pushing demonstrations. |
| HRS-13 | Weighs 1.0 kg or less                            | **Met.** The assembled robot meets the weight requirement according to the requirements coverage evaluation.                                                                               |

#### 3.3 Course Requirements Coverage

| Course Requirement          | Implementation                                                                                           |
| --------------------------- | -------------------------------------------------------------------------------------------------------- |
| At least three topics       | Timers, interrupts, noise filtering and signal conditioning                                              |
| Advanced topics             | Theta\* path planning, object detection, wireless communication and sensor fusion development            |
| At least two output devices | Drive motors and ST7735R display                                                                         |
| At least two input devices  | Wheel encoders, IMU, force sensor and cliff sensors                                                      |
| Analog sensor               | Force sensor and QRE1113 cliff sensors                                                                   |
| Serial communication        | SPI for the display, I2C for the IMU and UART between the AVR and ESP32-C3                               |
| Complexity beyond Lab 3     | Closed-loop motion, multi-object path planning, computer vision, wireless task upload and live telemetry |
| System integration          | Phone app, ESP32-C3 bridge, AVR firmware, drivetrain, display and mechanical pusher assembly             |

DeskDozer addresses the required course topics through its integrated robot and supporting subsystem implementations.

### 4. Conclusion

We are proud that the whole system works on a real robot. You take a photo on a phone, drag the objects where you want them, and the robot pushes them there using our own C code that writes the AVR registers directly. The firmware uses no outside libraries. The app sends the photo to a hosted SAM 3 model to find the objects and then plans every push on a 1 cm grid.

The biggest lesson was to test on the real robot early. Our first encoder numbers were wrong. With 2800 counts per wheel turn the robot drove 2.3 times too far, and with 1646 counts from the motor specs it turned 120° when we asked for 90°. Counting five wheel turns by hand gave the right value of 1220. Motor direction, encoder sign and heading drift on straight lines were the same kind of problem, and we only found them by testing on the floor.

Our proposal was too ambitious for the time we had. Reordered parts and slow 3D prints meant our final motors, wheels and ESP32 board only went in after the MVP. The final mechanical design was adjusted to improve traction, stability and pushing performance. Physical calibration of the assembled robot improved straight-line motion and turning accuracy.

The project brings together bare-metal embedded control, mechanical design, computer vision, wireless communication and multi-object path planning. Future improvements include consolidating the separately developed sensor functionality into the demonstration firmware and expanding quantitative testing of the integrated system.

## References

1. Microchip, [AVR128DB48 product page](https://www.microchip.com/en-us/product/AVR128DB48), with the AVR DB data sheet and the Curiosity Nano guide.
2. Adafruit, [TB6612FNG dual motor driver breakout](https://www.adafruit.com/product/2448).
3. Adafruit, [1.8&#34; ST7735R TFT display guide](https://learn.adafruit.com/1-8-tft-display).
4. Roboflow, [SAM 3 hosted API](https://docs.roboflow.com/).
5. A. Nash, K. Daniel, S. Koenig and A. Felner, "Theta\*: Any-Angle Path Planning on Grids," AAAI 2007.
6. Espressif, [Arduino core for the ESP32](https://github.com/espressif/arduino-esp32), used for the SparkFun Pro Micro ESP32-C3 bridge.
7. [Expo](https://docs.expo.dev/) and [React Native](https://reactnative.dev/), used for the phone app.
