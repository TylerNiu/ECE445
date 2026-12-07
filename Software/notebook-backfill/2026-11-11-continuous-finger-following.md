# November 11, 2026 - Continuous finger following

**Chris Shan** | Reconstructed November 30 from software and motor logs.

I connected the detected index fingertip to the IK controller. Instead of centering the camera before every measurement, I used the fingertip pixel and current camera pose to estimate its position on the table. The controller updates goals while the motors are still moving.

I added a fixed camera-to-target distance setting and angle substitution for targets that cannot use the requested orientation. Candidate solutions favor less motor travel. The live arm is green and the calculated goal is red in the 3D viewer.

During testing, losing the finger or reaching an impossible target stopped the whole session too often. I changed this so the arm keeps its last safe goal, skips unreachable updates, and resumes when a confirmed reachable detection returns. STOP still ends tracking.

The original motion-range guard also tripped when a joint was braking after a target reversal. I changed the tracking guard to check measured movement, motor goal readback, and geometric safety. Temperature, load, voltage, and communication checks remain active.

I added separate movement and HOME speed controls, with a software range of 0.1-60 degrees/s. A regression run passed 185 tests; higher speeds and physical tracking accuracy still need controlled testing. The follow loop is scheduled at up to 5 Hz, not a measured guaranteed rate.

**Next:** Measure accuracy and delay, then integrate the final embedded motor-control path. Owner: Chris.
