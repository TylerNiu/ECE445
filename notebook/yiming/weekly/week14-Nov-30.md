# Week 14 - Nov 30-Dec 6, 2026

This week focused on assembling and debugging the second PCB, completing the final exterior design, and presenting the integrated robotic lamp in the mock and final demonstrations.

## Task 1 - Second PCB Assembly

**Objective:** Assemble the revised PCB and verify that the power and indicator sections operated as intended.

The three team members assembled the second PCB using the same rotating workflow as the first version. At each stage:

1. one person read the schematic and called out the component reference and value;
2. one person located the required component; and
3. one person placed the component onto the solder-pasted footprint.

We rotated these roles during assembly so that the solder-paste, component-identification, placement, and checking work was distributed equally. After placement, the PCB was reflowed and the remaining through-hole parts were soldered as needed.

## Task 2 - LED Polarity Debugging

**Objective:** Determine why none of the newly added power-indicator LEDs illuminated after the board was powered.

When the completed PCB was first powered, none of the status LEDs turned on. Because all indicators were dark, the initial concern was that one or more power branches were not operating. We measured the outputs with a multimeter and found that the 12 V, Raspberry Pi, and ESP32 supply rails all matched their expected voltages. This showed that the power converters were working and narrowed the problem to the indicator circuits or their assembly.

The issue was finally traced to reversed LED polarity. An LED is a diode and only conducts normally from its anode to its cathode. The surface-mount LEDs had been placed with their cathode marks opposite the intended PCB orientation, so the correct rail voltages were present but the LEDs could not conduct in the forward direction.

![General SMD LED polarity and footprint-alignment guide](../assets/week14/smd-led-polarity.svg)

**Figure 1.** General SMD LED polarity check. The package's cathode mark must match the cathode side of the PCB footprint; the exact marking must be confirmed from the selected LED datasheet.

This debugging step also showed why an indicator LED should not be used as the only evidence that a rail is missing. Direct voltage measurements separated the functioning power system from the incorrectly oriented visual indicators.

## Task 3 - Final Exterior and Internal Layout

**Objective:** Complete the final mechanical enclosure while allowing all electronics and moving cables to operate without interference.

I completed the final exterior design after the second PCB and the camera-cable extension had been added to the system. Compared with the earlier version, the final design reserved internal space and routing paths for all power, servo-bus, UART, camera, and lamp wiring. It also included a defined mounting position for the second-version camera-cable extension so that the connector and flex cable would remain supported and would not interfere with joint rotation.

The PCB, Raspberry Pi, power connectors, cable bend radii, and rotating-arm interface were considered together instead of treating the enclosure as a separate cosmetic shell. This revision created a cleaner external appearance while keeping the internal wiring serviceable and reducing tension on moving cables.

![Final assembled lamp and exploded mechanical views](../assets/week14/final-exploded-view.png)

**Figure 2.** Final assembled robotic lamp and two exploded views showing the lamp head, arm links, joint motors, rotating base interface, internal electronics, and enclosure.

## Task 4 - Mock Presentation, Mock Demo, and Final Demo

**Objective:** Present the completed design and demonstrate the integrated system under the course evaluation schedule.

The team completed the mock presentation and mock demonstration, using them to practice explaining the system architecture, individual subsystems, design decisions, and user interaction. We then incorporated the final preparation work and successfully completed the final demonstration of the robotic desk lamp.

The final demo brought together the mechanical arm, custom PCB and power system, Raspberry Pi vision processing, gesture-based interaction, constrained motor control, lamp control, and the completed enclosure. The demonstration proceeded successfully and represented the first full presentation of the integrated project rather than an isolated subsystem test.

### Outcome

By the end of the week, the second PCB had been assembled and electrically checked, and the apparent power-indicator failure had been isolated to reversed LED polarity rather than incorrect rail voltages. I also completed the final exterior and internal-layout revision, and the team completed the mock presentation, mock demo, and final demonstration successfully.

### References

1. DigiKey, [Determining LED Polarity](https://forum.digikey.com/t/determining-led-polarity/981).
2. LITEON, [LTST-C171 Series SMD LED Datasheet](https://optoelectronics.liteon.com/upload/download/DS22-2000-118/LTST-C171KGKT.pdf).

