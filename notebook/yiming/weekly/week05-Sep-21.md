# Week 5 - Sep 21-27, 2026

This week focused on preliminary actuator selection, preparation of the team contract, and division of the custom PCB into its major functional subsystems.

## Task 1 - Preliminary Servo Evaluation

**Date:** Sep 21  
**Objective:** Evaluate whether a servo available from the machine shop could support the robotic lamp arm.

After communicating with the machine shop, we obtained a Hitec HS-311 standard PWM servo for evaluation. According to the manufacturer's specification sheet, the HS-311 operates from 4.8-6.0 V. At 6.0 V, its stall torque is 3.7 kgf·cm, while its peak-efficiency torque is approximately 0.7 kgf·cm.[1]

![HS-311 servo provided for preliminary evaluation](../assets/week05/hs-311-servo.jpg)

**Figure 1.** Hitec HS-311 servo obtained through the machine shop for preliminary actuator evaluation.

To perform an early screening calculation, I considered a conservative load case for one of the arm's load-bearing joints. Assuming only a 0.25 kg lamp head located 20 cm from the joint axis, the static torque would be

$$
\tau_{load} = m g r = (0.25\ \mathrm{kg})(9.81\ \mathrm{m/s^2})(0.20\ \mathrm{m})
= 0.49\ \mathrm{N\cdot m} \approx 5.0\ \mathrm{kgf\cdot cm}.
$$

Applying a preliminary safety factor of 1.5 gives

$$
\tau_{required} = 1.5\tau_{load} = 0.74\ \mathrm{N\cdot m}
\approx 7.5\ \mathrm{kgf\cdot cm}.
$$

The HS-311's 3.7 kgf·cm stall rating was already below the 5.0 kgf·cm static estimate and provided only about half of the 7.5 kgf·cm requirement with the safety factor. Stall torque also cannot be treated as a normal continuous operating point. In addition, this simplified estimate did not include the weights of the arm links, wiring, camera, mounting hardware, or other downstream components. We therefore decided not to use the HS-311 in the final arm and continued searching for a higher-torque actuator.

## Task 2 - Team Contract

**Due date:** Sep 25  
**Objective:** Establish expectations for communication, task ownership, and collaboration within the team.

The team jointly edited the team contract. My main contribution was proposing that tasks and messages should be distinguished by urgency. For routine matters, members could respond according to the normal project schedule. For urgent issues that could block another member's work or affect an approaching deadline, team members should respond within approximately two to three hours whenever possible. The group should then work out an initial solution, identify the next actions, and assign clear responsibilities rather than leaving the issue unresolved in the group chat.

## Task 3 - Initial PCB Subsystem Planning

**Objective:** Divide the custom PCB into functional sections before beginning detailed schematic design.

Through group discussion, we divided the PCB into two major subsystems: power delivery and data/control transmission.

The power-delivery subsystem was further divided into several functions:

1. the external DC input and initial power distribution;
2. a regulated 6 V high-current rail for the servos;
3. a regulated 3.3 V rail for the ESP32-S3 and other logic circuitry; and
4. local decoupling and power connections for the individual devices.

The data/control subsystem was organized around three main interfaces: communication between the Raspberry Pi and the ESP32-S3, communication between the ESP32-S3 and the motors, and a PWM output from the ESP32-S3 for controlling the lamp. Dividing the PCB this way helped separate the high-current motor power path from the lower-power digital and control signals and made the next schematic-design tasks easier to assign.

## Reference

[1] Hitec Commercial Solutions, ["HS-311 General Specification, Version 2.2"](https://www.hiteccs.com/public/uploads/data_sheet/HCS_HS-311_Specsheetv2.2_102-1729889658.pdf), accessed Nov 27, 2026.
