# Week 9 - Oct 19-25, 2026

This week focused on assembling and bringing up the custom PCB and completing the first basic mechanical prototype of the robotic lamp.

## Task 1 - PCB Assembly and Initial Power Tests

**Objective:** Assemble the custom PCB and verify the output voltages of its three main power subsystems.

The three team members completed the solder-paste application, component placement, and reflow process together. During component placement, we divided the work into three rotating roles:

1. one person read the schematic and called out the component reference and value;
2. one person located the required part from the organized component collection; and
3. one person placed the component onto the pasted PCB footprint.

We rotated these roles throughout the process so that the assembly work was distributed evenly among all three team members. After all surface-mount components had been placed, the board was heated in the reflow oven to solder the components.

![Custom control PCB after component placement and reflow](../assets/week09/assembled-control-pcb.jpg)

**Figure 1.** Team 23 custom control PCB after component placement and reflow assembly.

After assembly, we performed initial voltage checks on the three major power sections:

- the lamp and motor outputs measured approximately **12 V**;
- the Raspberry Pi supply measured **5.12 V**; and
- the ESP32-S3 supply measured approximately **3.3 V**.

These measurements confirmed that the three power sections were producing voltages close to their intended nominal values before further subsystem integration and functional testing.

## Task 2 - Basic Mechanical Prototype

**Objective:** Build the simplest complete arm structure needed to test whether the selected motors and joints could produce the intended lamp motion.

I completed the first basic version of the mechanical structure for my assigned part of the project. The main arm used two parallel beams to support the longer link and keep the joint aligned. The shorter arm section used a simple rectangular connecting block between the motor assemblies. I combined these parts with the base, joint motors, and lamp head to create a complete physical prototype.

The purpose of this version was not to finalize the appearance or structural details. It provided a quick platform for checking whether the joint arrangement could move, whether the links interfered with one another, and whether the motors could support the assembled structure. The results from this prototype would guide later revisions to the link geometry, stiffness, clearance, and cable routing.

![First basic mechanical prototype of the robotic lamp](../assets/week09/basic-mechanical-prototype.jpg)

**Figure 2.** First basic mechanical prototype using parallel main-arm beams and a simple connecting block for the shorter arm section.

### Outcome

By the end of the week, the custom PCB had been assembled and its 12 V, 5.12 V, and 3.3 V power sections had been checked. I also completed the first full mechanical prototype, creating a physical platform for the next stage of motor-control and movement testing.
