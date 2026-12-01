# Tests

Run the offline kinematics checks from the Software directory:

```powershell
python -m unittest discover -s tests -v
```

They cover the straight HOME pose, independent FK geometry, encoder directions,
joint limits, FK/IK consistency across sampled poses, unreachable requests, and
tabletop beam intersections. They do not open serial ports or cameras.

When implementation begins, add host-side tests for target filtering, command
encoding/parsing, limits, and watchdog state transitions. Keep camera/serial
imports outside pure control logic so these tests can run without hardware.
Record hardware procedures and results separately; syntax checks do not verify
communication or safe motion.
