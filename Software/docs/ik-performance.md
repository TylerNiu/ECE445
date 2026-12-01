# IK timing for finger following

The arm has base yaw and three pitch joints. For a table target, beam direction,
and fixed camera distance, the planner places the camera along the beam line.
It subtracts the wrist-to-camera link, solves the shoulder/elbow triangle with
the law of cosines, and computes the wrist angle from the remaining pitch. A
typical case considers up to two yaw orientations and two elbow branches per
orientation. It ranks viable encoder goals by motor travel.

Most of the computation comes after that geometry. The arm can aim only in a
vertical plane through its base. If the requested direction is unavailable, the
planner can try hundreds of alternate directions. A viable candidate still needs
joint limits, floor clearance, self-collision checks, and checks for independently
moving joints. The worst case profiled here visited 900 independent-motion boxes
across 16 transition checks. Fixed-distance following uses one camera height per
direction. The separate automatic-height mode adds a height search.

The November 30 optimization validates the fixed start pose once per angle search
and reuses segment vectors and squared lengths in collision checks. It keeps the
same search order, clearance margins, and subdivision limits.

## Measured planning time

Times are milliseconds per fixed-distance planner call, including candidate and
path checks. Tests ran offline with no camera inference or serial I/O in the timed
section. Baseline is commit `d89dfb0`. All 1,331 saved follow plans originally used
angle substitution. The laptop replay used all 1,331 inputs and the Pi replay
used 120 sampled inputs. Before/after outputs matched on both replays and the
listed synthetic cases. The offline suite passed 185 tests.

| Case | Laptop median, before → after | Pi 5 median, before → after | Pi 5 p95 after |
| --- | ---: | ---: | ---: |
| Exact direction | 4.77 → 2.06 | 4.29 → 1.67 | 1.80 |
| Angle substitution | 35.03 → 10.84 | 29.11 → 8.30 | 8.34 |
| Unreachable point | 42.45 → 7.12 | 32.67 → 5.81 | 5.86 |
| Recorded difficult path | 120.08 → 47.50 | 104.92 → 38.61 | 38.71 |
| Recorded follow replay | 11.12 → 2.77 | 9.84 → 2.26 | 4.16 |

The laptop was a Ryzen 7 5800H. The Pi was a Raspberry Pi 5 Model B running Python
3.13.5. The difficult path starts at encoder counts `[2775, 376, 1985, 2053]`,
targets `(-363.053671, -76.900586)` mm, and requests 45° elevation, −180° beam-travel
azimuth, and 250 mm distance. Use `plan_table_auto` with `independent=True` for
comparison. Observed timings are sample measurements, not worst-case guarantees.

## ESP32-S3 and update rate

The closed-form geometry is suitable for a C++ port. Espressif recommends
single-precision arithmetic for the ESP32-S3 because its FPU accelerates `float`
and `double` is software-emulated. A port needs comparison against Python near
joint and clearance boundaries. The Arduino sketch currently contains a servo
diagnostic and does not implement this planner. The ESP32-S3 was unavailable as a
programming device during this benchmark, so there is no on-target timing yet.
[Espressif speed guide](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-guides/performance/speed.html)

For a 100 ms camera frame period, a proposed ESP32-S3 budget is **10 ms typical,
50 ms for difficult requests**, with headroom for serial feedback and other tasks.
Measure the geometry, full candidate search/path checks, and bus transactions
separately using `esp_timer_get_time()`. Record p95/p99 with normal feedback traffic
before deciding whether to port the full planner. [Espressif timer API](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/system/esp_timer.html)

For the next integration step, the measured Pi 5 planner is a reasonable place
to keep IK. The ESP32-S3 can handle encoder feedback, goal execution, and watchdog
logic. The existing tracking code waits 200 ms **after** each accepted plan before
planning again. That pause already limits new targets to under 5 Hz, despite the
10 FPS camera setting. To increase update rate, schedule from the latest frame at
a fixed cadence and measure again with vision, serial traffic, and motor motion.
