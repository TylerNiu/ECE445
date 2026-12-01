## Kinematics and motion-control software

Alongside the power system, I developed the software that connects a detected fingertip to the motion of the lamp. This work included modeling the arm, calibrating the motor references, calculating inverse kinematics, building a live visualization, and integrating the camera with continuous motion. The final architecture uses the Raspberry Pi for vision and high-level commands and the ESP32 for motor and lighting control. During development, I ran the kinematics and interface on my laptop and communicated directly with the servos through a USB serial driver. This allowed me to test the algorithms separately from the custom PCB and ESP32 communication circuit.

### Arm model and inverse kinematics

The mechanism has four motorized joints: a base rotation and three parallel pitch joints. I modeled the three moving segments as 149.91 mm, 120.25 mm, and 58.96 mm long, with the shoulder axis approximately 100 mm above the table. I defined the world origin on the table directly beneath the base rotation axis, with positive Z upward. The straight-up configuration is the user-facing HOME position, with all four joint angles equal to zero. The forward-kinematics calculation includes an internal 90-degree shoulder offset so that this convenient reference still corresponds to the physical geometry.

Forward kinematics converts measured joint angles into the camera position and light direction. Inverse kinematics works in the opposite direction: it finds joint configurations for a requested position and orientation. Multiple configurations can satisfy the same endpoint requirement, so selecting a solution is part of the problem [6]. For this arm, I subtract the final head segment from the desired camera position, solve the remaining two-link geometry, and calculate the wrist angle needed for the requested light direction. The implementation considers both elbow branches and base-plane branches, including folded configurations, and checks accepted solutions using forward kinematics.

For the user interface, I expressed the task as illuminating a point on the table. The inputs are the target coordinates, light elevation, camera-side azimuth, and optionally the camera-to-target distance. If the target is **T**, the selected distance is D, and the unit vector from the target toward the camera is **v**, the desired camera position is

\[
\mathbf{p}_{camera}=\mathbf{T}+D\mathbf{v}.
\]

For elevation e above the table and camera-side azimuth a,

\[
\mathbf{v}=(\cos e\cos a,\;\cos e\sin a,\;\sin e).
\]

The light travels in direction −**v**. This definition makes camera-side azimuth zero mean that the camera is on the positive-X side of the target. Defining the direction explicitly resolved a problem where the model selected a position on the opposite side of the target from the one I intended.

The arm cannot realize every combination of table point, distance, and orientation. The software first attempts the requested angles. If angle substitution is enabled, it searches for a nearby feasible direction while keeping the table target and requested distance fixed. It ranks feasible candidates primarily by total joint travel from the measured posture, followed by the largest individual joint move and camera distance from the base. This reduces unnecessary changes between IK branches, although the bounded angle search is not a proof of a globally optimal solution.

### Encoder calibration and live visualization

The mathematical model initially did not match the physical arm. Some motor directions were reversed, and the original angle reference displayed the upright arm as horizontal. I built a live 3D viewer that continuously reads actual encoder positions and draws the corresponding joints and links. Hold and Free controls let me compare individual physical joint movements with the model. Through this process, I corrected the direction signs and made all public HOME angles zero in the straight-up posture.

Another issue appeared when a joint crossed the encoder's 0/4095 boundary. A continuous physical movement could appear as a large angle jump. I separated continuous joint-angle calculations from the encoded motor command and updated the constraint handling accordingly. Physical testing also showed that accepting a wrapped angle mathematically did not guarantee that the servo would travel along the intended short path. I therefore retained a guard against unverified boundary-crossing moves and adjusted the shoulder encoder reference to place the normal workspace away from that boundary.

The interface now displays the measured arm in green and a calculated IK goal in red. I can select a point on the table, calculate and inspect the goal, and then command movement. The viewer also includes editable joint constraints, HOME realignment, fault rechecking, and shared motor-speed controls. Normal movement and HOME have separate speed settings. Both currently allow 0.1–60 degrees/s in software, with defaults of 14 and 4 degrees/s, respectively; the higher settings still need systematic physical verification.

## Camera calibration and fingertip localization

I used MediaPipe Hand Landmarker for hand detection and landmark estimation [5]. The tracking path uses the index fingertip, landmark 8, as its target. I did not use the model's relative hand-depth output as a measured distance from the camera. Instead, I designed the application around the assumption that the intended target is on the tabletop. This converts a monocular camera ray into a table position, which is sufficient for directing the lamp toward a finger touching or pointing near the surface.

I developed a four-mark alignment tool to establish the relationship between camera pixels and viewing directions. First, I capture an image containing four marks on the table and select their image locations. I then aim the camera's center crosshair at each physical mark and record the measured arm pose. Forward kinematics supplies the camera origin and center-ray intersection with the table. The tool also supports entering surveyed table coordinates manually. The four correspondences establish a reference planar mapping; homographies provide the projective relationship between points on planes [7].

A mapping tied to one camera pose cannot be applied unchanged after the arm moves. To handle this, the software converts the calibration into a reusable pixel-to-ray matrix expressed in the rigid head frame. For pixel coordinates (u, v), it obtains a direction proportional to

\[
\mathbf{d}_{head}\propto A[u,\;v,\;1]^T.
\]

It then rotates this direction into the world frame using the measured joint posture and uses the current forward-kinematics camera position as the ray origin. With world-frame camera position **p** and direction **d**, the tabletop intersection is

\[
\lambda=\frac{z_{table}-p_z}{d_z},\qquad
\mathbf{T}=\mathbf{p}+\lambda\mathbf{d}.
\]

The calculation rejects rays that do not intersect the table in front of the camera. The saved fitted parameters can be reused after restoring the same physical HOME reference, without requiring the original four marks to remain on the table. This assumes that the camera mounting, arm geometry, image size, and image rotation remain consistent.

The Pi camera path is configured for 640 × 480 images at 10 frames/s, continuous autofocus, and a 180-degree rotation to account for the mounting. Image and fingertip data reach the laptop through a local HTTP connection forwarded over SSH. I also matched image timestamps to recent encoder samples so that a frame captured while the arm was moving would use an appropriate camera pose. The projected fingertip is displayed on the same table grid as the arm.

## Continuous finger following and motion safeguards

My initial idea was to center the camera on the finger, calculate its position, and then move the lamp into an illuminating posture. I changed the design because that would alternate between aiming for a measurement and aiming the light. With the calibrated pixel-to-ray model, the finger can be localized anywhere within the camera image, so the software can update the target while the arm is moving.

The current follow loop smooths the projected table position and updates motor goals at up to five times per second. It does not wait for one movement to finish before calculating the next goal. The smoothing time constant is 0.15 s, and a 3 mm target deadband reduces repeated corrections for small fluctuations. These are controller settings, not measured tracking-accuracy results. When selecting a new detection, the system requires three distinct frames spanning at least 0.15 s.

I also revised how the system handles an unavailable target. If the finger disappears, the arm continues toward its last validated goal and stays there while tracking remains enabled. When a confirmed detection returns, target updates resume automatically. An unreachable point is skipped without disabling the next IK calculation. This distinction was important during testing: an invalid target should not prevent a later valid target from being followed.

Motor and geometry faults are handled separately from missing detections. The software checks joint limits, tabletop clearance, and distances between nonadjacent link centerlines. Before issuing a new goal, it checks a range of independent joint positions covering the current pose, previous goals, and proposed goals, because the four motors do not necessarily move together. The current geometric model uses line segments with clearance margins; it does not fully represent brackets, cables, or the dimensions of every physical component.

During tracking, a static start-to-goal interval check produced unwanted stops when a joint continued moving briefly after a target reversal. I replaced that tracking-specific check with feedback monitoring for excessive movement, unexpected changes to acknowledged goal registers, and unsafe swept or remaining motion. Temperature, load, voltage, and communication checks remain active. The current temperature and load thresholds require sustained readings for 5 s and 1.5 s, respectively. STOP controls are available in the interface and through Space or Escape. These are software safeguards, and a hold command still depends on successful motor communication.

## Software verification and remaining limitations

I verified the software in stages. First, I checked forward and inverse kinematics against one another, including both elbow branches, encoder conversion, and unreachable targets. Next, I compared manually positioned joints with the encoder-driven model to correct the references and directions. For camera calibration, I used a same-point test: I clicked a stationary physical mark before and after moving the camera and compared the calculated table coordinates. I then displayed the detected index fingertip on the table grid before enabling motor following. Finally, I tested physical finger-following behavior and revised the handling of target loss, unreachable targets, and retargeting faults.

One software regression run passed 185 automated tests. The tests include kinematics, command encoding, speed selection, mocked motor execution, tracking loss and reacquisition, and recovery from an unreachable target to a reachable one. Those tests verify software behavior; they do not establish physical tracking accuracy or certify the arm's mechanical safety. The later separate HOME-speed setting was also checked through the interface tests.

The following numbers describe the implemented configuration and verification status:

| Item | Current result or configuration |
|---|---|
| Arm geometry | Three modeled segments: 149.91, 120.25, and 58.96 mm; shoulder height approximately 100 mm |
| Camera capture | Configured for 640 × 480 at 10 frames/s |
| Follow updates | Scheduled at up to 5 Hz; actual rate depends on capture, communication, and planning |
| Target smoothing | 0.15 s time constant and 3 mm update deadband |
| Automated regression | 185 tests passed in a recorded development run |
| Physical operation | Manual IK and continuous finger following exercised on the arm |
| Absolute accuracy and latency | Controlled measurements still needed |
| Final ESP32/PCB integration | Not established by the laptop-to-servo tests |

The main remaining software work is quantitative verification and final-system integration. I need to measure table-position error against independent ruler-measured points, repeat the measurements at different arm poses, and record end-to-end tracking delay. Camera calibration currently depends on the arm model and approximates the wide-angle optics; it is not an independent measurement of all mechanical errors. Link flex, backlash, mounting offsets, and autofocus changes can affect the result. A fingertip above the table is also projected onto the table rather than measured at its true height. These limitations need to be characterized before I can report a tracking-accuracy specification.

## Software references

[5] Google AI Edge, "Hand landmarks detection guide for Python," MediaPipe documentation. https://developers.google.com/edge/mediapipe/solutions/vision/hand_landmarker/python

[6] K. Hauser, *Robotic Systems*, Chapter 6, "Inverse Kinematics." https://motion.cs.illinois.edu/RoboticSystems/InverseKinematics.html

[7] OpenCV, "Basic concepts of the homography explained with code." https://docs.opencv.org/4.x/d9/dab/tutorial_homography.html
