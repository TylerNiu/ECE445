# Week 4 - Sep 14-20, 2026

This week included submission of the formal project proposal and completion of the soldering assignment.

## Task 1 - Formal Project Proposal

**Due date:** Sep 18  
**Objective:** Convert the initial project post into a more detailed engineering proposal for the robot desk lamp.

Compared with the initial project post, the proposal defined a more specific control architecture. During our early discussion, we considered using an ESP32-S3-N16R8 to process the camera images directly. Its 16 MB flash and 8 MB PSRAM could support low-resolution image frames and lightweight vision processing, making it a possible way to reduce the number of separate processing boards.

In this early single-controller concept, the ESP32-S3 would interpret the camera input, perform the motion-control calculations, and communicate with a dedicated PWM servo driver through I2C. The PWM driver would then generate the individual control signals for the three or four servos.

My contribution to the interaction-method discussion was researching and proposing Time-of-Flight (ToF) sensing as another candidate. A ToF sensor could provide distance measurements without requiring the ESP32-S3 to process full camera images. However, our team had not previously used this type of sensor, and its stability and ability to identify the user's intended target had not yet been verified. We therefore included both the limited prior experience and the uncertain sensing performance as risks that needed to be considered when comparing the interaction methods.

The servos were planned to operate from a regulated 6 V rail, while the ESP32-S3 and associated logic circuitry would operate from a separate 3.3 V rail. Separating the high-current servo supply from the logic supply was intended to reduce the effect of servo current transients on the controller. This represented our early proposal-stage design and provided a concrete architecture that could later be evaluated and revised during component selection.

## Task 2 - Soldering Assignment

**Due date:** Sep 18  
**Objective:** Practice the PCB assembly and inspection techniques needed for later project work.

The three team members divided the assembly work equally. We first used a stencil to apply solder paste to the PCB pads. We then placed the surface-mount components under a microscope and put the populated board into the reflow oven. After reflow, the remaining pins were soldered by hand.

The most challenging step was applying solder paste for the STM32 and positioning the chip. Its pins and pads were very fine, so paste connecting adjacent pads could create a solder bridge and short circuit. The STM32 also had to be aligned carefully: if it was offset from the footprint, some pins might not make the intended connections, while others could become bridged during reflow. This required careful control of the paste application, precise placement under the microscope, and close inspection before reflow.

![STM32 placement inspected under the microscope](../assets/week04/stm32-soldering-microscope.jpg)

**Figure 1.** Microscope inspection of the fine-pitch STM32 pins during the soldering assignment.

