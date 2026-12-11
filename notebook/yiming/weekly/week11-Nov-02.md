# Week 11 - Nov 2-8, 2026

This week focused on converting the gesture-to-LED demonstration into gesture-controlled lamp movement and completing the Raspberry Pi-to-ESP32-to-servo communication chain.

## Task 1 - ESP32-to-Servo Control on the Custom Board

**Objective:** Confirm that the ESP32-S3 on our custom PCB could communicate with and move an STS3215 servo before adding the vision commands.

We first tested one motor through the servo-data circuit on the custom board. The interface used the following ESP32-S3 signals:

- GPIO40 for servo transmit;
- GPIO39 for servo receive;
- GPIO38 for the half-duplex transmit-enable signal; and
- a 1 Mbps servo-bus baud rate.

The test program pinged motor ID 1, read its current position, enabled torque, commanded a small low-speed movement, returned the motor to its starting position, and then disabled torque. The motor moved successfully. This confirmed that the ESP32 pins, half-duplex direction-control circuit, 1 Mbps communication, motor power, and basic position commands were working together.

## Task 2 - Gesture-to-Motion Integration

**Objective:** Replace the breadboard demo's gesture-to-LED mapping with a gesture-to-motor-action mapping for the robotic lamp.

Chris and I worked together on this integration. The Raspberry Pi continued to perform camera-based gesture recognition, but instead of selecting one of three LEDs, each recognized gesture generated a command for the ESP32. The ESP32 then translated the command into a small movement of the corresponding servo:

- `Thumb_Up` commanded motor ID 1;
- `Victory` commanded motor ID 2;
- `Open_Palm` commanded motor ID 4; and
- `Closed_Fist` issued a hold command and disabled motor torque.

The initial motion amplitude was limited to approximately 10 degrees. Each movement returned to its starting position so that we could verify the command mapping without making a large or unpredictable arm movement.

The Raspberry Pi and ESP32 communicated through a 3.3 V UART connection:

```text
Pi physical pin 8  (TX) -> ESP32 GPIO16 (RX)
Pi physical pin 10 (RX) <- ESP32 GPIO17 (TX)
Pi GND                  -> ESP32 GND
```

This completed the main functional path:

```text
camera gesture -> Raspberry Pi recognition -> UART command
               -> ESP32 command handling -> servo-bus command -> lamp movement
```

## Task 3 - Communication and Safety Checks

**Objective:** Confirm the complete command path while preventing repeated or uncontrolled movements during testing.

We added several checks around the motion commands:

- the ESP32 verified that motor IDs 1, 2, and 4 were online before accepting the arm command;
- one continuous gesture triggered only one movement instead of repeatedly commanding the motor every video frame;
- the Raspberry Pi sent a periodic heartbeat, and the ESP32 disabled torque and left the armed state if the heartbeat was missing for more than 1.5 seconds;
- each test movement returned to its original position and then disabled that motor's torque; and
- a hold command could stop the motion path and release the motors.

During the integrated test, the Raspberry Pi received repeated `OK PING` responses and then `OK ARM` from the ESP32. These responses confirmed the bidirectional Pi-ESP32 UART link and showed that the ESP32 had detected motor IDs 1, 2, and 4. Together with the earlier physical movement test, this verified the complete Pi-to-ESP32-to-motor communication loop needed for gesture-controlled lamp motion.

### Outcome

By the end of this work, Chris and I had extended the breadboard demonstration from gesture-controlled LEDs to gesture-controlled lamp actions. The vision result could be transmitted from the Raspberry Pi to the ESP32, converted into a bounded motor command, executed by the selected servo, and monitored through heartbeat and acknowledgement messages.

### References

1. Raspberry Pi, [UART Configuration](https://www.raspberrypi.com/documentation/computers/configuration.html#configuring-uarts).
2. Raspberry Pi, [GPIO and Pin Functions](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html).
3. FTServo, [FTServo Arduino Library](https://github.com/ftservo/FTServo_Arduino).
4. Waveshare, [ST3215 Servo Documentation](https://docs.waveshare.com/ST3215_Servo).

