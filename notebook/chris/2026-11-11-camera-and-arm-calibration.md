# November 11, 2026 - Camera and arm calibration

**Chris Shan** | Reconstructed November 30 from calibration files and development notes.

I built a camera alignment tool with a center crosshair. I selected four table marks in one image, aimed the camera center at each mark, and recorded the corresponding arm pose/table intersection. Two coordinates were entered manually when the survey position fell outside the motor limits.

A fixed image-to-table mapping would stop working when the camera moved. I converted the fit into pixel rays in the lamp head's frame, then used live encoder positions to rotate those rays and intersect them with the table. I tested this by clicking the same physical mark after moving the camera. The result looked consistent, but I have not established an absolute accuracy figure using independent measurements.

I saved the fitted parameters so the original marks would not be needed each time. The camera used 640 x 480 images, continuous autofocus, and a 180-degree image rotation. A checkpoint was saved at about 1:22 a.m.

Later, I corrected HOME/constraint handling and investigated ID2 crossing encoder zero. The servo tried to take the wrong route, so I kept boundary-crossing moves blocked. Around 6:23 p.m., I shifted ID2's encoder reference while preserving the physical joint-angle mapping.

**Next:** Check fingertip projection against measured table points and connect it to IK. Owner: Chris.
