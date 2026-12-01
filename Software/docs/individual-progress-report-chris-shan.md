# Individual Progress Report

**Chris Shan | ECE 445 Robotic Lamp | November 2026**

## Introduction

Our ECE 445 project is a robotic lamp that can respond to hand gestures and direct its light toward a user's finger on a table. The intended system uses a camera and Raspberry Pi for vision and high-level control, with an ESP32 handling the motors and lighting. The servos and lamp use 12 V, the Raspberry Pi uses 5 V, and the ESP32 uses 3.3 V, so the power system must support these loads while the arm is moving.

My responsibilities have included both the power system and the algorithms that connect camera observations to lamp motion. On the hardware side, I designed the power schematic, selected and ordered the first components, laid out the power section of the first PCB, and helped correct the second revision. My teammates worked more on the MCU and communication circuits, and we coordinated the connector pinouts, supply connections, and shared grounds. On the software side, I developed and tested the arm model, inverse kinematics, motor calibration interface, camera-to-table mapping, and continuous fingertip-following loop.

The software prototype can now operate the physical arm using vision on the Pi and kinematics running on my laptop through a direct USB servo driver. This is a development configuration; it does not establish that the final PCB and ESP32 motor-control path have been integrated successfully. The main remaining hardware problem is an unresolved 12 V rail short. The main remaining software work is quantitative tracking verification and integration with the final embedded control system.

## Power circuit design

I started with a 12 V input because it could directly supply the servos and the lamp. In the schematic, the supply comes through J2 and a 20 A fuse, F1, before reaching the main 12V_Protected rail. From there it splits into the servo branches, the LED branch, and two buck-converter branches. I used separate fuses on the branches so that they could be isolated during troubleshooting. A fuse also gives some protection during a fault, but I learned that it does not make an undersized PCB trace safe by itself. The trace and connector still have to tolerate the current before the fuse opens.

The two logic supplies are made independently. For the Raspberry Pi, I used a TLVM13660 buck power module (U8 in the schematic) to step the input down to roughly 5 V [1]. For the ESP32, U5 is a separate buck converter that provides 3.3 V, with a 10 µH inductor, input and output capacitors, and a feedback network. Keeping the regulators on different branches makes it easier to test them separately and reduces the chance that one bad component takes down the entire low-voltage system. I designed the surrounding circuits and their placement in the power section, not the MCU communication logic itself.

For the servo outputs, each three-pin connector carries power, ground, and the servo data signal. The power is distributed through separately fused outputs, while the data signal is handled by the communication circuit my teammates designed. This division meant that I had to coordinate connector pinouts and shared ground connections with them. The servo supply traces were especially important because the motors can draw more current when they start moving or encounter resistance than when they are sitting still.

The lamp's 12 V output is switched with an AO3400A N-channel MOSFET (Q1) [2]. The ESP32 drives its gate through a 100 Ω resistor, and a 100 kΩ pull-down keeps the MOSFET off when that GPIO is not driving it. This lets the ESP32 control the LED using PWM without sending the lamp current through a microcontroller pin. I also included the fuse on the LED supply path. I still need to verify the actual LED current and the MOSFET temperature during operation.

## Component selection and PCB layout

Another part of my work was purchasing the first wave of components. I had to turn the schematic into a list of parts we could actually buy and assemble. This meant checking things such as voltage and current ratings, package sizes, connector styles, and whether the footprint on the PCB matched the part we ordered. A component can look correct in the schematic and still be impossible to solder onto the board if the package is wrong. I spent time resolving these details before the first board was assembled.

I also placed and routed the power components on the first PCB. Doing the PCB was quite different from drawing the schematic. In the schematic, two nodes are simply connected; on the board, the connection has a width, a length, sometimes a via, and a physical route around other components. I had to think about where the power entered, how it reached the separate branches, and where the current returned through ground. This was one of the parts of the project where I learned the most from actually building something instead of only designing it on a screen.

## What went wrong with the first board

Our first PCB had a serious wiring problem and did not work as expected. While checking the design, I noticed that some of the traces carrying power were much too thin. I had paid attention to whether the nets connected, but not enough attention to whether the copper carrying those nets could handle the current. That is an easy mistake to miss in a layout editor, because a thin line can look perfectly fine until you think about the actual current flowing through it.

The basic relationship is R = ρL/(wt), where L is trace length, w is width, t is copper thickness, and ρ is copper resistivity. The heat generated in the trace is P = I²R. For example, a 50 mm long trace made from 35 µm thick copper would have a resistance of about 0.123 Ω if it were only 0.20 mm wide. At 2 A, it would dissipate about 0.49 W. Widening the same trace to 1.0 mm lowers the estimated resistance to about 0.0246 Ω and the power loss to about 0.098 W. These are example calculations, not measurements of our first board, but they show why width matters so much for the servo power wiring. They also do not replace a proper trace-current and temperature-rise check.

For the second PCB, I went back through the wiring connection by connection. My main focus was correcting the power traces and checking that the routes made sense physically, not just electrically. This took much longer than I expected. Some connections were crowded around very small IC pads and were difficult to see clearly in the layout, so my teammates helped rebuild parts of those regions while I continued reviewing the larger power paths and their return routes. I had also designed the first board's component placement, so the revision forced me to reconsider where some parts belonged instead of simply redrawing the same wires.

We have also encountered a separate short-circuit problem during assembly and testing. After a momentary short at a motor connector, we found that the 12 V and ground rails measured as shorted. Moving the components to a new board did not immediately eliminate that symptom. This suggests that at least one damaged component or an assembly fault might still be involved, but we have not isolated the exact cause yet. I do not want to treat the short as solved just because the routing was revised.

## Power-hardware testing and verification

So far, the most useful hardware results have been from debugging rather than from a finished full-system test. The first board exposed the trace-width problem, which I addressed in the second revision. The later rail-to-ground short has made it clear that we still need to check the assembled hardware systematically. We have not yet completed the full set of voltage, current, ripple, and load tests, so I cannot report those as successful results.

My next step is to test the board without the Raspberry Pi, ESP32, motors, or lamp connected. With power off, I will first measure resistance between 12V_IN and ground and check whether the reading remains close to zero after capacitors settle. If it does, I will isolate the individual branches at their fuse connections. That should tell us whether the fault is in the servo distribution, an input capacitor, one of the buck converters, or the LED branch. I will inspect and repair the affected branch before applying power again. Because of the short, it would not be safe to reconnect the full 12 V supply just to see what happens.

Once the short is cleared, I plan to use a current-limited bench supply to test the regulators one at a time. For the 5 V and 3.3 V rails, I will record the input voltage and current, output voltage at the regulator, and output voltage at the connector. Then I can repeat the measurements with representative loads and check for voltage droop. As a starting design calculation, a 5 V load drawing 3 A requires 15 W. If the converter were 90% efficient, the corresponding input current from 12 V would be 15/(0.90 × 12), or approximately 1.39 A. This is a power-budget estimate, not a current we have measured. It helps establish what to expect when the circuit is working.

After the regulators pass, I will test the MOSFET-switched LED with PWM and verify that it stays off when the control pin is inactive. I will then power one servo connector at a time, watching the supply voltage and current during movement. The final test will be to operate the motors and LED while monitoring the 5 V and 3.3 V supplies for dips or resets. A steady voltage with no load would be encouraging, but it would not prove that the board works when the lamp actually moves.

## Kinematics and motion-control software

Alongside the power system, I developed the software that connects a detected fingertip to the motion of the lamp. This work included modeling the arm, calibrating the motor references, calculating inverse kinematics, building a live visualization, and integrating the camera with continuous motion. The final architecture uses the Raspberry Pi for vision and high-level commands and the ESP32 for motor and lighting control. During development, I ran the kinematics and interface on my laptop and communicated directly with the servos through a USB serial driver. This allowed me to test the algorithms separately from the custom PCB and ESP32 communication circuit.

### Arm model and inverse kinematics

The mechanism has four motorized joints: a base rotation and three parallel pitch joints. I modeled the three moving segments as 149.91 mm, 120.25 mm, and 58.96 mm long, with the shoulder axis approximately 100 mm above the table. I defined the world origin on the table directly beneath the base rotation axis, with positive Z upward. The straight-up configuration is the user-facing HOME position, with all four joint angles equal to zero. The forward-kinematics calculation includes an internal 90-degree shoulder offset so that this convenient reference still corresponds to the physical geometry.

Forward kinematics converts measured joint angles into the camera position and light direction. Inverse kinematics works in the opposite direction: it finds joint configurations for a requested position and orientation. Multiple configurations can satisfy the same endpoint requirement, so selecting a solution is part of the problem [6]. For this arm, I subtract the final head segment from the desired camera position, solve the remaining two-link geometry, and calculate the wrist angle needed for the requested light direction. The implementation considers both elbow branches and base-plane branches, including folded configurations, and checks accepted solutions using forward kinematics.

For the user interface, I expressed the task as illuminating a point on the table. The inputs are the target coordinates, light elevation, camera-side azimuth, and optionally the camera-to-target distance. If the target is **T**, the selected distance is D, and the unit vector from the target toward the camera is **v**, the desired camera position is

\[
\mathbf{p}_{camera}=\mathbf{T}+D\mathbf{v}.
\]

For elevation e above the table and camera-side azimuth a,

\[
\mathbf{v}=(\cos e\cos a,\;\cos e\sin a,\;\sin e).
\]

The light travels in direction −**v**. This definition makes camera-side azimuth zero mean that the camera is on the positive-X side of the target. Defining the direction explicitly resolved a problem where the model selected a position on the opposite side of the target from the one I intended.

The arm cannot realize every combination of table point, distance, and orientation. The software first attempts the requested angles. If angle substitution is enabled, it searches for a nearby feasible direction while keeping the table target and requested distance fixed. It ranks feasible candidates primarily by total joint travel from the measured posture, followed by the largest individual joint move and camera distance from the base. This reduces unnecessary changes between IK branches, although the bounded angle search is not a proof of a globally optimal solution.

### Encoder calibration and live visualization

The mathematical model initially did not match the physical arm. Some motor directions were reversed, and the original angle reference displayed the upright arm as horizontal. I built a live 3D viewer that continuously reads actual encoder positions and draws the corresponding joints and links. Hold and Free controls let me compare individual physical joint movements with the model. Through this process, I corrected the direction signs and made all public HOME angles zero in the straight-up posture.

Another issue appeared when a joint crossed the encoder's 0/4095 boundary. A continuous physical movement could appear as a large angle jump. I separated continuous joint-angle calculations from the encoded motor command and updated the constraint handling accordingly. Physical testing also showed that accepting a wrapped angle mathematically did not guarantee that the servo would travel along the intended short path. I therefore retained a guard against unverified boundary-crossing moves and adjusted the shoulder encoder reference to place the normal workspace away from that boundary.

The interface now displays the measured arm in green and a calculated IK goal in red. I can select a point on the table, calculate and inspect the goal, and then command movement. The viewer also includes editable joint constraints, HOME realignment, fault rechecking, and shared motor-speed controls. Normal movement and HOME have separate speed settings. Both currently allow 0.1–60 degrees/s in software, with defaults of 14 and 4 degrees/s, respectively; the higher settings still need systematic physical verification.

## Camera calibration and fingertip localization

I used MediaPipe Hand Landmarker for hand detection and landmark estimation [5]. The tracking path uses the index fingertip, landmark 8, as its target. I did not use the model's relative hand-depth output as a measured distance from the camera. Instead, I designed the application around the assumption that the intended target is on the tabletop. This converts a monocular camera ray into a table position, which is sufficient for directing the lamp toward a finger touching or pointing near the surface.

I developed a four-mark alignment tool to establish the relationship between camera pixels and viewing directions. First, I capture an image containing four marks on the table and select their image locations. I then aim the camera's center crosshair at each physical mark and record the measured arm pose. Forward kinematics supplies the camera origin and center-ray intersection with the table. The tool also supports entering surveyed table coordinates manually. The four correspondences establish a reference planar mapping; homographies provide the projective relationship between points on planes [7].

A mapping tied to one camera pose cannot be applied unchanged after the arm moves. To handle this, the software converts the calibration into a reusable pixel-to-ray matrix expressed in the rigid head frame. For pixel coordinates (u, v), it obtains a direction proportional to

\[
\mathbf{d}_{head}\propto A[u,\;v,\;1]^T.
\]

It then rotates this direction into the world frame using the measured joint posture and uses the current forward-kinematics camera position as the ray origin. With world-frame camera position **p** and direction **d**, the tabletop intersection is

\[
\lambda=\frac{z_{table}-p_z}{d_z},\qquad
\mathbf{T}=\mathbf{p}+\lambda\mathbf{d}.
\]

The calculation rejects rays that do not intersect the table in front of the camera. The saved fitted parameters can be reused after restoring the same physical HOME reference, without requiring the original four marks to remain on the table. This assumes that the camera mounting, arm geometry, image size, and image rotation remain consistent.

The Pi camera path is configured for 640 × 480 images at 10 frames/s, continuous autofocus, and a 180-degree rotation to account for the mounting. Image and fingertip data reach the laptop through a local HTTP connection forwarded over SSH. I also matched image timestamps to recent encoder samples so that a frame captured while the arm was moving would use an appropriate camera pose. The projected fingertip is displayed on the same table grid as the arm.

## Continuous finger following and motion safeguards

My initial idea was to center the camera on the finger, calculate its position, and then move the lamp into an illuminating posture. I changed the design because that would alternate between aiming for a measurement and aiming the light. With the calibrated pixel-to-ray model, the finger can be localized anywhere within the camera image, so the software can update the target while the arm is moving.

The current follow loop smooths the projected table position and updates motor goals at up to five times per second. It does not wait for one movement to finish before calculating the next goal. The smoothing time constant is 0.15 s, and a 3 mm target deadband reduces repeated corrections for small fluctuations. These are controller settings, not measured tracking-accuracy results. When selecting a new detection, the system requires three distinct frames spanning at least 0.15 s.

I also revised how the system handles an unavailable target. If the finger disappears, the arm continues toward its last validated goal and stays there while tracking remains enabled. When a confirmed detection returns, target updates resume automatically. An unreachable point is skipped without disabling the next IK calculation. This distinction was important during testing: an invalid target should not prevent a later valid target from being followed.

Motor and geometry faults are handled separately from missing detections. The software checks joint limits, tabletop clearance, and distances between nonadjacent link centerlines. Before issuing a new goal, it checks a range of independent joint positions covering the current pose, previous goals, and proposed goals, because the four motors do not necessarily move together. The current geometric model uses line segments with clearance margins; it does not fully represent brackets, cables, or the dimensions of every physical component.

During tracking, a static start-to-goal interval check produced unwanted stops when a joint continued moving briefly after a target reversal. I replaced that tracking-specific check with feedback monitoring for excessive movement, unexpected changes to acknowledged goal registers, and unsafe swept or remaining motion. Temperature, load, voltage, and communication checks remain active. The current temperature and load thresholds require sustained readings for 5 s and 1.5 s, respectively. STOP controls are available in the interface and through Space or Escape. These are software safeguards, and a hold command still depends on successful motor communication.

## Software verification and remaining limitations

I verified the software in stages. First, I checked forward and inverse kinematics against one another, including both elbow branches, encoder conversion, and unreachable targets. Next, I compared manually positioned joints with the encoder-driven model to correct the references and directions. For camera calibration, I used a same-point test: I clicked a stationary physical mark before and after moving the camera and compared the calculated table coordinates. I then displayed the detected index fingertip on the table grid before enabling motor following. Finally, I tested physical finger-following behavior and revised the handling of target loss, unreachable targets, and retargeting faults.

One software regression run passed 185 automated tests. The tests include kinematics, command encoding, speed selection, mocked motor execution, tracking loss and reacquisition, and recovery from an unreachable target to a reachable one. Those tests verify software behavior; they do not establish physical tracking accuracy or certify the arm's mechanical safety. The later separate HOME-speed setting was also checked through the interface tests.

The following numbers describe the implemented configuration and verification status:

| Item | Current result or configuration |
|---|---|
| Arm geometry | Three modeled segments: 149.91, 120.25, and 58.96 mm; shoulder height approximately 100 mm |
| Camera capture | Configured for 640 × 480 at 10 frames/s |
| Follow updates | Scheduled at up to 5 Hz; actual rate depends on capture, communication, and planning |
| Target smoothing | 0.15 s time constant and 3 mm update deadband |
| Automated regression | 185 tests passed in a recorded development run |
| Physical operation | Manual IK and continuous finger following exercised on the arm |
| Absolute accuracy and latency | Controlled measurements still needed |
| Final ESP32/PCB integration | Not established by the laptop-to-servo tests |

The main remaining software work is quantitative verification and final-system integration. I need to measure table-position error against independent ruler-measured points, repeat the measurements at different arm poses, and record end-to-end tracking delay. Camera calibration currently depends on the arm model and approximates the wide-angle optics; it is not an independent measurement of all mechanical errors. Link flex, backlash, mounting offsets, and autofocus changes can affect the result. A fingertip above the table is also projected onto the table rather than measured at its true height. These limitations need to be characterized before I can report a tracking-accuracy specification.

## Remaining work and conclusion

I have completed the main power schematic, purchased the first components, created the initial power layout, and worked through substantial corrections in the second PCB revision. I have also implemented the software path from camera pixels to a table target, inverse kinematics, and physical arm movement. The strongest software result is a working finger-following prototype that can update goals while the arm moves. The main hardware result so far is identifying problems and revising the design; assembled-board verification is still behind schedule.

My plan for the next lab session is to isolate the 12 V short with the external loads disconnected, inspect the affected branch, and repair or replace the failed parts. During the following bench-test session, after the short is cleared, I plan to verify the 5 V and 3.3 V outputs under representative loads, check the LED switching circuit, and then test individual servo outputs. These steps depend on the repairs succeeding; I cannot assign a reliable completion date until the fault is isolated.

In parallel, I plan to use an independently measured table grid to record camera-position error across several arm postures and test tracking at different speeds. Once the power board passes its separate tests, I will work with my teammates to integrate the high-level algorithm with the ESP32 communication and motor-control path and run combined motor, lighting, and logic-supply tests. The intended final system also needs the control algorithm running without the laptop's graphical interface. The final integration test must demonstrate that the lamp follows the intended target while its electrical supplies remain stable.

This project has shown me how strongly physical construction and software conventions affect one another. A thin power trace can undermine an otherwise reasonable schematic. A reversed encoder sign or an ambiguous azimuth definition can make a valid mathematical result move the arm in the wrong direction. Building the live model and testing individual interfaces helped me find those problems before treating the complete system as finished.

There is also a safety responsibility. The lamp combines moving joints with a 12 V supply capable of substantial current. The IEEE Code of Ethics emphasizes public safety and honest reporting of technical limitations [3]. For this project, that means isolating electrical faults before powering the board, using current-limited supplies during debugging, keeping motor limits and stop controls active, and clearly distinguishing software checks from physical verification. I should not describe a regulator load test, tracking-accuracy requirement, or final embedded integration as passed until we have recorded the corresponding measurements.

## References

[1] Texas Instruments, "TLVM13660: 36-V input, 6-A buck power module," product page and data sheet. https://www.ti.com/product/TLVM13660

[2] Alpha & Omega Semiconductor, "AO3400A: 30 V N-channel MOSFET," data sheet. https://www.aosmd.com/sites/default/files/res/datasheets/AO3400A.pdf

[3] IEEE, "IEEE Code of Ethics." https://www.ieee.org/about/corporate/governance/p7-8.html

[4] ECE 445, "Individual Progress Report," University of Illinois Urbana-Champaign. https://courses.grainger.illinois.edu/ece445/guidelines/individual-progress-report.asp

[5] Google AI Edge, "Hand landmarks detection guide for Python," MediaPipe documentation. https://developers.google.com/edge/mediapipe/solutions/vision/hand_landmarker/python

[6] K. Hauser, *Robotic Systems*, Chapter 6, "Inverse Kinematics." https://motion.cs.illinois.edu/RoboticSystems/InverseKinematics.html

[7] OpenCV, "Basic concepts of the homography explained with code." https://docs.opencv.org/4.x/d9/dab/tutorial_homography.html
