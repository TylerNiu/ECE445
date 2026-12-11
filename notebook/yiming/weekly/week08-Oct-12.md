# Week 8 - Oct 12-18, 2026

This week focused on the Breadboard Demo and the first complete mechanical layout for the four-motor prototype.

## Task 1 - Breadboard Demo

**Objective:** Demonstrate the complete communication path from visual input to an ESP32-controlled hardware output.

My hardware-preparation contribution was purchasing the ESP32-S3 development board and preparing the Raspberry Pi 5, Raspberry Pi Camera Module 3, and Waveshare Bus Servo Adapter (A) for system integration.[1][2] I also assembled the physical breadboard setup by installing the ESP32-S3 development board, placing the three LED outputs, and completing the connections needed for the communication test.

![ESP32-S3 development board used for the Breadboard Demo](../assets/week08/esp32-s3-development-board.png)

**Figure 1.** ESP32-S3 development board prepared for the Breadboard Demo.

![Waveshare Bus Servo Adapter (A)](../assets/week08/waveshare-bus-servo-adapter-a.png)

**Figure 2.** Waveshare Bus Servo Adapter (A) prepared for later communication with the serial-bus servos.

For the demo, the camera captured the user's hand gesture and the Raspberry Pi performed the visual recognition. Different gestures were mapped to different command values and transmitted from the Raspberry Pi to the ESP32-S3. The ESP32-S3 decoded the received command and turned on one of three corresponding LEDs.

The LEDs served as simple substitutes for the final actuator commands. This test demonstrated the complete path

$$
\text{gesture}\rightarrow\text{camera}\rightarrow\text{Raspberry Pi}\rightarrow\text{ESP32-S3}\rightarrow\text{LED output}.
$$

The successful LED response showed that the vision program, command mapping, Pi-to-ESP32 communication, and ESP32 output control could operate together before the motors were connected.

## Task 2 - First Four-Motor Mechanical Layout

**Objective:** Define the main mechanical sections and the approximate position and purpose of each joint motor.

I divided the first prototype into three main structural sections: the base, articulated arm, and lamp head. I selected a four-motor arrangement and assigned an initial function to each motor:

1. **Base motor:** rotate the entire arm left and right around the vertical axis;
2. **Shoulder motor:** raise and lower the main arm relative to the base;
3. **Elbow motor:** change the arm's reach and the height of the lamp head; and
4. **Lamp-head motor:** tilt the lamp head to adjust the final direction of the light.

These positions defined the first four-degree-of-freedom mechanical prototype. The arrangement could still be revised after checking joint clearance, range of motion, structural interference, and the load applied to the lower joints.

I also purchased four 12 V ST3215 servos for the prototype. Using the same servo family for all four joints simplified mechanical mounting, electrical interfacing, and serial-bus control.

### Outcome

By the end of the week, we had demonstrated the end-to-end visual communication path with three LED outputs. The first mechanical structure and four joint functions were also defined, and the four selected servos had been purchased for the next stage of integration.

## References

[1] Raspberry Pi, ["Camera Module 3 Documentation"](https://www.raspberrypi.com/documentation/accessories/camera-module-3.html).

[2] Waveshare, ["Bus Servo Adapter (A) Product Description"](https://docs.waveshare.com/Bus_Servo_Adapter_A).
