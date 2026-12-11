# Week 10 - Oct 26-Nov 1, 2026

This week focused on revising the custom PCB after testing the first version and preparing the second PCB order.

## Task 1 - Problems Found on the First PCB

**Objective:** Review the assembly and test results from the first PCB and identify changes required before the next order.

We identified three main problems:

1. **Pi buck-converter assembly.** The original TPS562231 uses a 1.6 mm x 1.6 mm SOT563 package. Its small body and closely spaced pins were difficult to align during placement, and a small positioning or solder-paste error could create a short even after reflow.
2. **Motor ground-return capacity.** The shared ground-return trace in the 12 V motor section was routed too narrowly. Each STS3215 servo can draw approximately 2.7 A at stall, so four motors give a worst-case screening current of

   $$I_{stall,total}=4(2.7\text{ A})=10.8\text{ A}.$$

   This is not the expected continuous operating current, but it showed that the common return path required substantially more copper and should not be sized like an ordinary signal trace.
3. **Lack of status indicators.** The first board had no power-indicator LEDs. During bring-up, this made it difficult to determine quickly whether each power branch was active.

## Task 2 - Raspberry Pi Power-Module Revision

**Objective:** Replace the difficult-to-assemble Pi converter and set the new module for the required 5.12 V output.

My main power-design contribution in this revision was replacing the TPS562231 with the **TLVM13660RDLR**. The TLVM13660 is a 6 A integrated buck power module in a larger 5.0 mm x 5.5 mm package, making the power stage easier to assemble and providing more output-current capacity for the Raspberry Pi branch.

The TLVM13660 datasheet specifies a 1 V feedback reference and recommends a 10 kΩ lower feedback resistor. I used the feedback relation

$$V_{OUT}=1\text{ V}\left(1+\frac{R_{FBT}}{R_{FBB}}\right).$$

With $R_{FBT}=41.2\text{ kΩ}$ and $R_{FBB}=10\text{ kΩ}$,

$$V_{OUT}=1\left(1+\frac{41.2}{10}\right)=5.12\text{ V}.$$

The revised branch also used two 47 µF output capacitors and a 22 pF feedforward capacitor, following the structure of TI's 5 V application circuit.

![Revised Raspberry Pi power branch using the TLVM13660](../assets/week10/pi-tlvm13660-power-branch.png)

**Figure 1.** Revised Raspberry Pi power branch using the TLVM13660RDLR and a 41.2 kΩ/10 kΩ feedback divider for a nominal 5.12 V output.

## Task 3 - Power Indicators and Component Purchasing

**Objective:** Add a visible indication to each power branch and obtain the parts required for the second PCB assembly.

I added an LED indicator to each major power module. For example, the ESP32 branch used a green LED and a 499 Ω series resistor on the 3.3 V rail. Using an approximate LED forward voltage of 2.0 V, the indicator current is

$$I_{LED}=\frac{3.3\text{ V}-2.0\text{ V}}{499\text{ Ω}}\approx2.6\text{ mA}.$$

This current is sufficient for a visible status indication while adding only a small load to the 3.3 V supply. The indicators would allow us to check the presence of each rail before beginning detailed signal-level debugging.

![ESP32 power branch with LED indicator](../assets/week10/esp32-led-indicator-branch.png)

**Figure 2.** Revised ESP32 power branch with a 499 Ω series resistor and LED indicator on the 3.3 V output.

I also handled purchasing the components required for the new PCB revision so that the parts would be available when the second board arrived.

### Outcome

By the end of the week, the team had converted the first-board test results into a second PCB revision. My work included redesigning the Raspberry Pi power branch around the TLVM13660, calculating its feedback-divider values, adding power indicators to support debugging, and purchasing the parts for the next assembly round.

### References

1. Texas Instruments, [TLVM13660 3-V to 36-V Input, 6-A Synchronous Buck DC/DC Power Module Datasheet](https://www.ti.com/lit/ds/symlink/tlvm13660.pdf).
2. Texas Instruments, [TPS562231 4.5-V to 17-V Input, 2-A Synchronous Step-Down Converter Datasheet](https://www.ti.com/lit/ds/symlink/tps562231.pdf).
3. LITEON, [LTST-C171KGKT SMD LED Datasheet](https://optoelectronics.liteon.com/upload/download/DS22-2000-118/LTST-C171KGKT.pdf).
4. Waveshare, [ST3215 Servo Documentation](https://docs.waveshare.com/ST3215_Servo).

