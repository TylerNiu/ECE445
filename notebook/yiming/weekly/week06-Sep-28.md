# Week 6 - Sep 28-Oct 4, 2026

This week focused on preparing the design document and developing the first detailed schematic for the custom control PCB. My main responsibility was the ESP32-S3 MCU section, including the USB-C interface, Raspberry Pi communication, servo communication, and the PWM control signal for the lamp.

## Sep 28-Oct 2 - MCU and Data-Interface Design

**Objective:** Define the ESP32-S3 connections and create the schematic interfaces required for programming, communication, servo control, and lamp control.

### ESP32-S3 MCU section

I designed the MCU section around the ESP32-S3-WROOM-1-N16R8. In addition to the module's 3.3 V supply, decoupling, enable, and boot/reset connections, I assigned signals for the following functions:

- `PI_TX` and `PI_RX` for data communication between the Raspberry Pi and ESP32-S3;
- `SERVO_TX`, `SERVO_RX`, and `SERVO_TX_EN` for the half-duplex servo data interface;
- USB `D+` and `D-` for programming and native USB communication;
- `VBUS_SENSE` for detecting the USB supply; and
- `LED_PWM` for controlling the lamp output through PWM.

This organization allowed the ESP32-S3 to act as the low-level controller between the higher-level Raspberry Pi processing, the servo bus, and the lamp driver.

### Daisy-chained servo data interface

The selected servo communication method used a shared half-duplex data line so that multiple servos could be connected in a daisy chain. I designed the direction-control circuit using two Texas Instruments three-state buffers: the SN74LVC1G126 and SN74LVC1G125.[1][2]

The SN74LVC1G126 provides the transmit path from `SERVO_TX` to the shared servo data line, while the SN74LVC1G125 provides the receive path from the shared line to `SERVO_RX`. The two devices have opposite output-enable behavior. The common `SERVO_TX_EN` signal can therefore enable the transmit buffer while disabling the receive buffer, or place the transmit output in its high-impedance state while enabling reception. This prevents the ESP32-S3 transmit output from continuously driving the shared line when a servo is returning data. A pull-down resistor gives the direction-control signal a defined default state, and each buffer has a local 0.1 uF decoupling capacitor.

The two buffer ICs do not themselves create the physical daisy chain; instead, they provide the controlled half-duplex interface between the ESP32-S3 and the single shared data bus used by the daisy-chained servos.

### USB-C interface

I also designed the USB-C communication and programming interface. This part of the work built on the USB circuit from the earlier individual CAD assignment, which helped me understand the connector pin mapping, USB data pair, configuration-channel resistors, and protection components. I then checked the design against the ESP32-S3 documentation and component datasheets.[3][4][5]

The USB4105-GF-A connector's two `D+` contacts were joined together, as were its two `D-` contacts, so that the connection would work in either plug orientation. The `CC1` and `CC2` pins each used a 5.1 kOhm pull-down resistor. The USB data pair was connected to the ESP32-S3 native USB pins through 22 Ohm series resistors and an ESD protection device. Espressif identifies GPIO19 and GPIO20 as the native USB `D-` and `D+` pins and recommends reserving 22 Ohm or 33 Ohm series resistors near the device.[3] A resistor divider generated `VBUS_SENSE` so that the MCU could monitor whether USB VBUS was present.

For the 75 kOhm and 100 kOhm VBUS sensing divider,

$$
V_{BUS\_SENSE}=5\ \mathrm{V}\times\frac{100\ \mathrm{k\Omega}}{75\ \mathrm{k\Omega}+100\ \mathrm{k\Omega}}\approx2.86\ \mathrm{V}.
$$

This is above the ESP32-S3 minimum high-level input threshold of approximately $0.75\times3.3\ \mathrm{V}=2.48\ \mathrm{V}$ while remaining below the 3.3 V logic supply.[4]

![MCU, servo-data, Raspberry Pi data, and USB-C schematic](../assets/week06/mcu-usbc-servo-data-schematic.png)

**Figure 1.** My Week 6 schematic sections for the half-duplex servo-data interface, ESP32-S3 MCU, Raspberry Pi data connection, and USB-C interface.

### Outcome

By the end of the week, the main MCU signal assignments and external communication interfaces had been captured in the schematic. The design connected the Raspberry Pi, ESP32-S3, daisy-chained servo bus, USB-C port, and lamp PWM output in one control architecture. These sections were ready to be integrated with the team's power-delivery schematic and reviewed as part of the design document.

## References

[1] Texas Instruments, ["SN74LVC1G126 Single Bus Buffer Gate With 3-State Output"](https://www.ti.com/lit/ds/symlink/sn74lvc1g126.pdf), datasheet.

[2] Texas Instruments, ["SN74LVC1G125 Single Bus Buffer Gate With 3-State Output"](https://www.ti.com/lit/ds/symlink/sn74lvc1g125.pdf), datasheet.

[3] Espressif Systems, ["ESP32-S3 Hardware Design Guidelines - USB"](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32s3/schematic-checklist.html#usb).

[4] Espressif Systems, ["ESP32-S3-WROOM-1 and ESP32-S3-WROOM-1U Datasheet"](https://www.espressif.com/sites/default/files/documentation/esp32-s3-wroom-1_wroom-1u_datasheet_en.pdf).

[5] Global Connector Technology, ["USB4105 USB Type-C Receptacle Datasheet"](https://www.mouser.com/catalog/specsheets/Global_Connector_Technology_usb4105.pdf).
