# November 10, 2026 - Vision and first IK tests

**Chris Shan** | Reconstructed November 30 from development notes and saved test logs.

I reviewed the existing Pi gesture script and ESP32 code. The Pi could recognize gestures, but the two programs did not yet use a compatible command interface. I kept the initial motor tests separate and used the laptop with a direct USB servo driver.

I set up the Pi camera and MediaPipe detection, then worked on the arm model. The arm has a rotating base and three parallel pitch joints. I used link lengths of 149.91, 120.25, and 58.96 mm, with the shoulder about 100 mm above the table. The table below the base is the coordinate origin.

I implemented forward and inverse kinematics and tested small physical movements. The slow test repeatedly stopped with stall errors. I added live encoder feedback and manual motor controls so I could see what each motor was actually doing. Physical comparison also exposed incorrect rotation signs and HOME references.

The saved IK test log covers 9:25-9:49 p.m.; manual motor tests continued around 11:29-11:37 p.m. These were prototype tests, not verification of the final ESP32/PCB path.

**Next:** Finish matching the live model to the arm, then calibrate the camera. Owner: Chris.
