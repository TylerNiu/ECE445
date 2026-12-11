# Week 7 - Oct 5-11, 2026

This week, the team finalized the image-processing architecture and selected the joint servo. I also began contributing to the mechanical structure of the robotic lamp.

## Task 1 - Processing Architecture and Servo Selection

**Objective:** Finalize the division of control tasks and select a servo with sufficient voltage and torque capability for the arm joints.

The team confirmed that a Raspberry Pi 5 would perform the camera-image processing and visual recognition. The Raspberry Pi would determine the requested target or motion and communicate that information to the ESP32-S3. The ESP32-S3 would then handle the lower-level control and communicate with the joint motors to move the robotic arm.

My main component-selection contribution was identifying the 12 V ST3215 serial-bus servo for the arm joints.[1] It had two important advantages over the earlier HS-311 option:

1. **Simpler power distribution:** The servo could operate directly from the project's 12 V supply, so a separate 12 V-to-6 V converter was no longer required for the motors. Each servo could instead be connected to the 12 V distribution through its own fuse. The wiring and fuse still needed to account for the servo's 2.7 A stall current.
2. **Higher available torque:** The manufacturer specifies a rated load of 10 kgf·cm and a stall torque of 30 kgf·cm at 12 V. The 30 kgf·cm stall value is approximately

$$
30\ \mathrm{kgf\cdot cm}\times0.0981\approx2.94\ \mathrm{N\cdot m}.
$$

The rated 10 kgf·cm value was also above the preliminary 7.5 kgf·cm joint requirement estimated in Week 5. This gave the ST3215 substantially more torque capability than the HS-311, while its serial data interface also supported multiple addressed servos on a shared bus.

## Task 2 - Beginning the Mechanical Structure Design

**Objective:** Find usable servo geometry and mounting components as a starting point for the lamp's joint structure.

I began taking responsibility for part of the mechanical structure design. I searched online for publicly shared CAD resources and found a servo model together with bracket and mounting-accessory models compatible with the selected motor. These models provided the motor dimensions, output-shaft location, and mounting-hole geometry needed to begin arranging the joints.

Rather than treating the downloaded parts as a finished lamp design, I used them as reference geometry and reusable mounting components. The next mechanical task was to determine how the brackets should be arranged into the lamp's base, arm links, and rotating joints while maintaining sufficient clearance and range of motion.

![CAD models of the servo mounting brackets](../assets/week07/st3215-servo-brackets-cad.png)

**Figure 1.** Publicly shared CAD models of mounting brackets considered for the ST3215 joint structure.

### Outcome

By the end of the week, the main computing roles were defined: the Raspberry Pi 5 would handle visual processing, while the ESP32-S3 would control the actuators and lamp. The 12 V ST3215 was selected as the joint servo, and the first reusable CAD resources for the mechanical structure had been collected for further design work.

## Reference

[1] Waveshare, ["ST3215 Servo Product Overview"](https://docs.waveshare.com/ST3215_Servo), including operating-voltage, torque, current, feedback, and serial-bus specifications.
