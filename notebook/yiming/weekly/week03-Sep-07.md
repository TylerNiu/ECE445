# Week 3 - Sep 7-13, 2026

This week included both team project planning and an individual CAD design assignment.

## Task 1 - Project Proposal Design Discussion

### Objective

Our team continued developing the robot desk lamp proposal and focused on two unresolved architectural decisions: how many motors and degrees of freedom the lamp should have, and which user-interaction method should control the lamp.

### Motor count and degrees of freedom

The number of motors directly affected the lamp's range of motion. Using too few motors would reduce the available degrees of freedom and could prevent the lamp head from reaching some positions or orientations smoothly. A design with more joints would provide greater flexibility and allow the light to cover a larger portion of the workspace.

However, adding more motors also introduced important disadvantages. Each additional servo increased the weight carried by the lower joints, which in turn increased the torque required from the base and arm motors. More motors also increased the peak current demand, mechanical complexity, wiring, and control complexity. We therefore needed to balance workspace coverage and flexibility against weight, current consumption, structural strength, and implementation risk. We selected a three-motor design as the baseline that the project needed to complete reliably. Our stretch goal was to add a fourth motor if the schedule, mechanical load, and power budget allowed, providing an additional degree of freedom and greater positioning flexibility.

### User-interaction method

The initial proposal included three possible interaction methods:

1. **Camera-based visual tracking:** A camera would detect the user's hand or pointing direction. This could support natural interaction, but it would require image processing, sufficient computing resources, and reliable performance under different lighting and backgrounds.
2. **Phone-based BLE control:** A mobile interface would send commands through Bluetooth Low Energy. This approach would be easier to implement and test, but it would be less natural because the user would need to operate a phone rather than point directly at the desired location.
3. **ToF distance sensing:** A multi-zone Time-of-Flight sensor, such as the VL53L5CX, could measure the distance to a hand across multiple regions. It required less computation than camera vision, but its angular resolution and ability to infer a precise pointing direction still needed to be evaluated.

No interaction method was finalized during this discussion. The purpose was to identify the technical tradeoffs and determine what needed to be tested before committing to one approach.

## Task 2 - Individual STM32 CAD Design Assignment

### Objective

The second major task was my individual CAD assignment. Following the course instructions, I completed an STM32-based PCB in KiCad to become familiar with the KiCad workflow and learn the basic PCB design process. This included schematic capture, footprint assignment, component placement, routing, copper zones, and design-rule checking. The assignment also introduced core circuit blocks such as the STM32 microcontroller, power regulation, USB, programming and communication interfaces, indicators, connectors, and mounting features.

![STM32 CAD PCB layout](../assets/week03/stm32-cad-pcb-layout.png)

*Figure 1. My completed PCB layout for the individual ECE 445 CAD assignment.*

### Design challenge

One of the main challenges I encountered was adding and verifying the copper layer. Although I created copper zones in the layout, the copper did not fully fill the intended plane. This could create disconnected copper regions, reduce the quality of current return paths, and make the completed layout different from the intended design.

I learned that defining a copper zone was not sufficient by itself. The filled result also needed to be inspected after routing or changing the design rules. A complete check included refilling the zones, looking for isolated or blocked areas, verifying clearances around traces and pads, and confirming plane continuity before the final DRC and submission.

### Outcome

This assignment provided practical experience with component placement, two-layer routing, power distribution, mounting constraints, copper zones, and PCB design-rule checks. The difficulty with the copper layer became a specific point that I learned to inspect more carefully in later PCB work.

