# Week 2 - Aug 31-Sep 6, 2026

## Project Direction: Robot Desk Lamp with User Interaction

**Team members:** Chris Shan, Yiming Niu, and Qianyu Li  
**Status:** Selected as the team's new project direction.

### Problem

After discontinuing the automated microscope idea, we selected a robotic desk lamp as our new project direction. A conventional desk lamp requires the user to reach for the lamp and physically bend or rotate its arm whenever the desired lighting position changes. This can be inconvenient when the user is working with both hands, holding an object, or trying to maintain a particular posture. Our goal was to build a lamp that could reposition itself in response to a simple one-handed command and direct its light toward a user-specified location on the desk.

### Proposed solution

We proposed a 3-4 degree-of-freedom articulated robotic desk lamp controlled by a custom ESP32-S3 PCB. The planned mechanism included base rotation, an upper-arm joint, and lamp-head tilt, with the possibility of adding an elbow or forearm joint if additional range of motion was needed. Servo motors would actuate the joints so the light could cover different areas of the workspace.

The user-interaction method had not yet been finalized. The initial post identified three candidate approaches: time-of-flight distance sensing, camera-based hand tracking, and a phone-based Bluetooth Low Energy remote. We planned to compare their feasibility before choosing the primary method. Regardless of the input method, the interaction module would generate a target direction, the controller would calculate the required joint angles through inverse kinematics, and the servos would move the lamp toward the requested position. New sensor readings would then be used to correct the lamp's orientation in a closed loop.

### System organization

The project was organized around three major areas:

- **Mechanical structure and joint actuation:** Design the articulated lamp structure, select the servos, and provide reliable joint control. An external high-current supply would power the motors separately from the logic electronics.
- **User interaction and tracking:** Determine where the user wanted the light to point through hand tracking, distance sensing, gestures, or a BLE control interface. This subsystem would provide the target used by the motion controller.
- **Control PCB and power management:** Design an ESP32-S3-based board to coordinate sensing, inverse-kinematics calculations, servo commands, wireless communication, and power distribution. Separate logic and motor power paths were planned to reduce interference and prevent brownouts.

### Initial evaluation standards

At this stage, we planned to evaluate the project by checking whether the joints could move together through their intended ranges and position the light across the desk workspace. We also wanted the selected interaction method to identify the user's target direction reliably, with an initial success-rate goal of at least 80%. The power system needed to remain stable while the servos were moving, without brownouts, overheating, or MCU resets. For closed-loop control, the lamp was expected to reach the requested orientation within an acceptable tolerance in at least 80% of the tests.

### Outcome

By the end of this week, the robotic desk lamp had become our new working project concept. The proposal gave us a clearer balance between custom hardware, mechanical design, embedded control, and user interaction than the previous microscope idea. The next steps were to determine the most practical interaction method, finalize the number and arrangement of joints, estimate servo torque and power requirements, and begin defining the custom control PCB.

