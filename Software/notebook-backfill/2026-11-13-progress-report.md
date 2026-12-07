# November 13, 2026 - Progress report and remaining work

**Chris Shan** | Reconstructed November 30 from the saved progress report.

I combined my hardware progress with the software work in the individual progress report. The software section covers IK, encoder calibration, the live 3D interface, camera calibration, and physical finger-following tests. I separated the working laptop-to-servo prototype from the final Pi/ESP32/PCB integration, which those tests do not verify.

My hardware work described in the report includes the power schematic, first component purchases, the initial PCB power layout, and corrections to undersized power traces in the second revision. I do not have the individual session dates confirmed, so this entry records the report preparation rather than assigning those tasks to November 13.

The report still lists the 12 V rail short as unresolved. The next hardware steps are to isolate the short with loads disconnected and then test each regulator and output branch with a current-limited supply. Software still needs independent table-position measurements and end-to-end delay measurements. I did not report those unfinished tests as passed.

**Next:** Resolve the power-board fault and collect quantitative results for the final system. Owner: Chris, coordinating with teammates on the MCU/communication interface.
