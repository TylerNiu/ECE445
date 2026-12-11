# Week 12 - Nov 9-15, 2026

This week focused on completing the external mechanical structure of the arm and collecting the physical parameters needed for inverse kinematics.

## Task 1 - Arm Structure Design and Assembly

**Objective:** Complete and assemble the visible mechanical structure of the robotic arm, excluding the base design.

I completed the external structural design for the main arm, forearm, and lamp-head sections and assembled the printed components with the four STS3215 motors. The finished structure enclosed or covered most of the motor bodies and wiring while preserving the required joint motion. The two long side panels formed the main arm, the shorter upper section connected the forearm to the lamp head, and the final joint supported the light and camera assembly.

This version allowed us to inspect the proportions, joint clearances, cable paths, and alignment of the complete arm before implementing coordinated IK movement. The base visible in the photograph was used to support the assembly, but base appearance and enclosure design were not part of this week's structural-design work.

![Completed external structure and assembly of the robotic arm](../assets/week12/completed-arm-structure.jpg)

**Figure 1.** Completed external structure of the main arm, forearm, and lamp-head sections assembled with the joint motors.

## Task 2 - Mechanical Measurements for IK

**Objective:** Measure the link geometry and joint ranges required to convert a desired lamp-head position into safe servo commands.

Chris and I worked together to prepare the mechanical parameters for inverse kinematics. My contribution was measuring the distances between the joint axes and helping determine the usable motion range of each joint. The measured link lengths were:

- ID2 to ID3, main arm: **149.91 mm**;
- ID3 to ID4, forearm: **120.25 mm**; and
- ID4 to the lamp-head/camera reference point: **58.96 mm**.

The maximum straight-line distance from the ID2 axis to the camera reference point was therefore

$$L_{total}=149.91+120.25+58.96=329.12\text{ mm}.$$

These measurements defined the link lengths used in the IK configuration instead of estimating the arm from the CAD model alone.

## Task 3 - Joint Range Calibration

**Objective:** Record a safe home position, usable motion range, and direction convention for all four joints.

We used the Waveshare Bus Servo Adapter through USB-C to read the STS3215 position values directly while the motors received power from the separate 12 V supply. We recorded a HOME position, released only one joint at a time, manually moved that joint to both safe mechanical boundaries, read the RAW encoder values, and then returned the joint to a supported position. The approximate angular change was calculated using

$$\Delta\theta=\Delta RAW\left(\frac{360^\circ}{4096}\right).$$

After recording the physical boundaries, we reduced each range slightly to create round-number software limits with additional clearance from the mechanical endpoints:

| Servo | Joint function | HOME RAW | Software-safe RAW range | Approx. safe travel |
|---|---|---:|---:|---:|
| ID 1 | Base rotation | 2967 | 1975-3909 | 170° |
| ID 2 | Main-arm joint | 862 | 93-1685 | 140° |
| ID 3 | Forearm joint | 2096 | 1236-2942 | 150° |
| ID 4 | Lamp-head tilt | 1326 | 1006-2257 | 110° |

The direction check showed that increasing the RAW value rotated ID1 toward the left and moved ID2, ID3, and ID4 upward in the assembled orientation. These directions, HOME values, link lengths, and safe limits provided the minimum physical configuration needed before Chris and I could begin testing constrained IK motion.

### Outcome

By the end of the week, I had completed and assembled the arm's visible mechanical structure, excluding the base design. I also worked with Chris to measure the arm geometry and calibrate all four joint ranges. The resulting measurements replaced estimated dimensions with physical values and established conservative boundaries for the next IK implementation stage.

### References

1. Waveshare, [ST3215 Servo Documentation](https://docs.waveshare.com/ST3215_Servo).
2. Waveshare, [Bus Servo Adapter (A) Documentation](https://docs.waveshare.com/Bus_Servo_Adapter_(A)).

