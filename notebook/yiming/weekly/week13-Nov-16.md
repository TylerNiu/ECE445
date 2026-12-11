# Week 13 - Nov 16-22, 2026

This week focused on developing the inverse-kinematics control path, finalizing the intended user interactions, correcting cable-length problems in the assembled arm, and completing the printed base enclosure.

## Task 1 - Direct Serial-Bus IK Development

**Objective:** Help Chris develop and debug the arm's inverse-kinematics algorithm using the measured geometry and joint limits from the previous week.

Chris and I worked together on the software IK implementation. During this development stage, we did not repeatedly compile and upload the motion code to the ESP32. Instead, the Raspberry Pi communicated with the daisy-chained STS3215 motors through the Waveshare serial Bus Servo Adapter:

```text
Raspberry Pi -> USB-C -> Waveshare Bus Servo Adapter
             -> STS3215 serial bus -> motors ID1-ID4
```

The motors continued to use the separate 12 V supply. This direct arrangement made debugging faster because we could modify and rerun the Python control program without reflashing the ESP32 after every change.

For the planar arm calculation, the measured main-arm length $L_1=149.91$ mm and forearm length $L_2=120.25$ mm were used with the target coordinates $(x,y)$. The core two-link IK relation was

$$\cos\theta_3=\frac{x^2+y^2-L_1^2-L_2^2}{2L_1L_2},$$

followed by

$$\theta_2=\operatorname{atan2}(y,x)-\operatorname{atan2}(L_2\sin\theta_3,L_1+L_2\cos\theta_3).$$

The calculated angles were then converted to servo RAW targets and restricted by the HOME positions and software-safe ranges measured in Week 12. My contribution included checking the physical dimensions and ranges used by the software and helping Chris compare the calculated motion with the real arm.

## Task 2 - Final User-Interaction Definition

**Objective:** Decide how the user would control the completed lamp without exposing the underlying motor commands.

We defined the final interaction around three user-level functions:

- gesture control for turning the lamp on and off;
- gesture-based switching between operating modes; and
- a hand-following mode in which the camera identifies the hand position and the arm uses constrained IK to adjust the lamp direction.

This separated user intent from individual joint commands. The gesture-recognition layer selected the function or mode, while the motion-control layer generated coordinated motor targets within the measured limits.

## Task 3 - Cable-Length Problems in the First Exterior Assembly

**Objective:** Remove wiring constraints that reduced the usable motion of the assembled arm.

After completing the first exterior structure, I found two mechanical-integration problems:

1. The Raspberry Pi camera flex cable was too short. Its tension restricted the rotation of motor M1 and could pull on the camera connector as the base rotated.
2. The servo-bus cable between M2 and M3 did not provide enough slack for the full forearm movement, limiting the usable range of the smaller arm section.

I corrected the camera problem by adding a CSI/DSI extension board and a longer camera-cable path. I also revised the M2-to-M3 cable routing and provided additional cable length so the wire could follow the joint motion instead of acting as a mechanical stop.

![CSI/DSI extension board used for the Raspberry Pi camera cable](../assets/week13/csi-dsi-camera-extender.png)

**Figure 1.** CSI/DSI extension board used to extend the Raspberry Pi camera connection and reduce cable tension during M1 rotation.

## Task 4 - Base Enclosure Design and Printing

**Objective:** Design a base that could contain the electronics and provide the required connector and cable access.

I designed the base enclosure using the measured size and position of the custom PCB, Raspberry Pi, power and data connectors, and the cables entering the rotating arm. The design included internal mounting features, openings for connectors and wiring, ventilation slots, the central arm-rotation opening, and a removable cover. I then printed the enclosure and cover for the next system-integration stage.

![Printed base enclosure and cover](../assets/week13/printed-base-enclosure.jpg)

**Figure 2.** Printed base enclosure and cover with internal mounting features, connector openings, ventilation, and the central arm interface.

### Outcome

By the end of the week, Chris and I had established a direct Raspberry Pi-to-servo debugging path for the constrained IK algorithm and defined the lamp's final user-interaction functions. I also removed two cable-length constraints from the arm and completed the design and printing of the electronics base enclosure.

### References

1. Waveshare, [ST3215 Servo Documentation](https://docs.waveshare.com/ST3215_Servo).
2. Waveshare, [Bus Servo Adapter (A) Documentation](https://docs.waveshare.com/Bus_Servo_Adapter_(A)).

