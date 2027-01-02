# Mixed-Signal Guitar Synthesizer

![Powered guitar synthesizer prototype during bench testing](./assets/Subject.png)

## Overview
Usually, synths are realized with keyboard input since the keyboard is universally understood by musicians, plus the frequency response of keyboard notes is pretty straightforward so processing is relatively simple. I've always liked synth sounds and how creative you can get with them but I can't play keyboard, so this project is essentially a way for me to be able to control a synthesizer using an instrument I can already play, the guitar.  
  
I looked at analog and digital implementations of synths from the 80's up to today. The circuits of fully analog synths were very complex, mostly because of the pitch tracking stages, but they had the sounds that I wanted to replicate with my project. The modern, fully DSP synths, feature really complicated software, but the robust pitch tracking and stability made possible by a processor was attractive. The compromise I landed on was low-latency and robust tracking with an analog voice, for truly expressive and sonically interesting playing; a microcontroller would do the pitch and envelope detection and handle controls for an analog audio path, essentially taking the best of the digital and analog worlds.

Furthermore, unlike many other hardware synths, I prioritized a single-supply build so the PCB did not get unnecessarily complicated. This meant abandoning specialized VCO, VCF, and VCA ICs in favor of a custom design. This choice also made sense because VCO ICs in particular require a split-supply mostly because of the need for exponential conversion - my chosen architecture did not need an exponential conversion circuit, as that could be done in software.

---

## System Architecture & Schematics
The design combines an analog synthesis chain with microcontroller-based control. The full system covers power, preamplification, digital control, a VCO, VCF, VCA, a distortion effect, and their interconnections.

**Signal flow:** guitar input → preamp → MCU sampling and control → VCO → VCF → VCA/distortion → output. The MCU reads the guitar signal and panel controls, then provides pitch and envelope-related control signals to the analog stages.

**System block diagram:**

![System block diagram showing the audio path, controls, and MCU connections](./assets/Presentation1.png)

View the complete circuit design in the **[full schematic PDF](./assets/Guitar_Synth_Schematic.pdf)**.

### Power and voltage references
The 12 V input feeds a switching buck stage that generates 5 V, followed by a 3.3 V LDO which steps 5 V down to 3.3 V and cleans up high frequency noise for the digital section. 12 V powers the primary analog circuitry.  
  
The analog and digital sections, powered by 12 V and 3.3 V respectively, also have their own biasing schemes at mid-supply using a resistive divider and op amp buffer.

### Guitar input and preamp
The input is AC-coupled and biased around 1.65 V and goes through an anti-aliasing filter so the guitar waveform can be processed and sampled by the MCU ADC. Based around a TLV9064 quad op-amp.
  
"Preamp" is kind of a misnomer because the signal actually isn't amplified at all; it passes through with unity gain. This is because a few guitars (with passive pickups) I tried out and measured reached around 350 mVpp levels during regular playing, and 1 Vpp at loudest. This corresponds to about 432 and 1240 peak-to-peak ADC counts for a 12 bit ADC. I figured that was enough and additionally would pose no risk of clipping or damaging the ADC pin.  
  
The anti-aliasing filter is comprised of a first order high pass filter and a second order low pass filter. For the low pass filter, I selected capacitor and resistor values based on the Active Low-Pass Filter Design (SLOA049) application note, optimizing for a quality factor of 0.707 and cutoff frequency of 4 kHz. The guitar range (E standard) is about 82 Hz to 1.32 kHz. I chose 4 kHz as the cutoff to give some headroom to try different pitch detection algorithms; if I used an FFT, I'd want to reduce the amount of harmonics so the algorithm tracks the fundamental well. But if I used the time-domain YIN algorithm, I'd need multiple harmonics above the fundamental. So 4 kHz was chosen as the hardware cutoff to satisfy YIN's requirements and the Nyquist theorem, and if I needed a lower cutoff with steeper roll-off for a different pitch detection algorithm, I could implement an additional digital filter. In the end, the YIN algorithm was chosen so the hardware satisfied all requirements.

First simulated in PSpice, followed with breadboard verification.

**PSpice simulation — preamp frequency response:**

![Preamp frequency response](./assets/Simulation/Preamp_FrequencyResponse.png)

### Digital control
An STM32H7A3 handles guitar sampling and the instrument controls. ADC inputs cover the guitar signal and panel controls, including cutoff,  attack, decay, sustain, and release settings, and arpeggiator sequence/speed settings. The STM32 sends a DAC control voltage (CV) for VCO control and filtered PWM CVs for the VCF and VCA. The STM32 also, through I2C, controls a display that shows the output waveform, after all controls/effects are applied. Firmware was uploaded initially through UART, and later through STLINK.

### 1. Voltage-Controlled Oscillator (VCO)
The VCO converts the STM's control into oscillator behavior. This is done through a voltage-controlled current source circuit and a sawtooth core. The key idea is a charging current sets the capacitor's ramp slope.

$$
I = C\frac{dV}{dt}
$$

With a constant charging current, the capacitor ramps through a voltage change $\Delta V$ in $T \approx C\Delta V/I$. If the discharge/reset time is short compared with the charging time, then one period is just the ramp, and the oscillation frequency is therefore:

$$
f \approx \frac{I}{C\Delta V}
$$

  
The voltage-controlled current source is a differencing op-amp and a PMOS current source. I wanted the control voltage to directly set the charging current, so my idea was to have the control voltage applied across a resistor. The differencing op amp subtracts the CV from 12 V, and this voltage is applied to one terminal of a sensing resistor, where the other terminal is the supplied 12 V, so the sensing resistor voltage is exactly the CV, creating a controllable current independent of supply variations. The differencing op amp output goes to another op amp which feeds the gate of the PMOS and applies negative feedback from the source of the PMOS, ensuring the transistor remains in saturation while the sensing resistor voltage equals the control voltage.

The current that circuit sets goes to the sawtooth core, made up of a capacitor, comparator, and a reset circuit. The comparator is configured with hysteresis, so it has a low and high threshold; these were set to around 3 V and 9 V, so the capacitor voltage starts at 3 V, charges, hits 9 V, the reset circuit turns on and the capacitor discharges until it hits the low threshold 3 V again and the cycle continues. In the end, this produces a 6 Vpp sawtooth wave with a frequency set by the charging current set by the control voltage.

The square wave is built upon that sawtooth core, and just comes from a simple comparator with threshold at 6 V, the midpoint of the sawtooth, and some resistive division. A potentiometer with its terminals fed by the square and sawtooth waves allows you to (passively) mix the waves. Output of the potentiometer then goes to the VCF.  
  
First simulated in PSpice, followed with breadboard verification.

**PSpice simulation — sawtooth and square outputs at 82.4 Hz:**

| Sawtooth output | Square output |
| :---: | :---: |
| ![VCO sawtooth output at 82.4 Hz](./assets/Simulation/VCO_Sawtooth_82.4Hz.png) | ![VCO square output at 82.4 Hz](./assets/Simulation/VCO_Square_82.4Hz.png) |



### 2. Voltage-Controlled Filter (VCF)
The VCF uses LM13700 OTA stages with the same voltage-controlled current source circuit to shape the frequency response of the synthesized signal. It is a controllable second order low pass filter based on a common two pole LM13700 low pass configuration with a custom biasing scheme. Optimized for a total cutoff control range of 0 Hz - 17 kHz.

First simulated in PSpice, followed with breadboard verification.

**PSpice simulation — cutoff-control sweep:**

![VCF cutoff-control parametric sweep from 113 Hz to 17 kHz](./assets/Simulation/VCF_CVParametricSweep_113Hz-17kHz.png)

### 3. Voltage-Controlled Amplifier (VCA) and distortion
The VCA similarly uses the LM13700 OTA in a common configuration and a custom biasing scheme, but with no need for the current source circuit. Designed for a total amplification range from 0 to unity gain.  
  
Distortion comes from a non-inverting op amp configuration with a potentiometer in the feedback path, biased at the same mid-supply reference as all other 12 V circuitry, and with clipping diodes placed at the output. I chose two red LEDs for both the high and low clipping paths so the clipping level is around 6 +/- 3.5 = 9.5 V and 2.5 V. This allows a little headroom for the max synthesized waveform swinging from 3 V to 9 V to pass through and only get distorted when the knob is turned, same as any other smaller waveforms.

First simulated in PSpice, followed with breadboard verification.

**PSpice simulation — control-voltage sweep:**

![VCA control-voltage parametric sweep](./assets/Simulation/VCA_CVParametricSweep.png)

---

## Bench Testing and Verification
The VCO, VCF, and VCA were all prototyped on breadboard for validation before proceeding to PCB design.

For PCB bring-up, the board was assembled using solder paste and a hot plate. Power-node continuity was checked for shorts before applying power. The power section was then isolated from the rest of the board using the designed 0 Ω resistor links. With a current-limited bench supply, the regulator outputs were checked while the LDO output was disconnected from the rest of the circuit. After reconnecting the links, continuity was checked again, then the full board was powered from the current-limited supply.

https://github.com/user-attachments/assets/f8aa55f1-8b83-40d0-8628-d2c2a30a74d2

---

## PCB Layout Strategy
Designed in **Altium Designer** with a focus on low-noise analog signal integrity and clean power distribution:
* **Grounding & Power Planes:** Dedicated layer 2 as a continuous ground plane for short return paths, minimizing loop inductance and providing good EMI shielding. Layer 3 is a power plane, split between a 3.3 V section and a 12 V section such that all 3.3 V circuitry is covered by a continuous 3.3 V plane and all 12 V circuitry is covered by a continuous 12 V plane.
* **Signal Routing:** Analog audio paths are physically separated from any high speed digital signals or other high frequency switching signals and each bridge between the analog and digital domains contains a buffer.
* **Component Placement:** Components were placed based on their power requirements, return current paths, and generally how the signal propagates throughout each circuit which generally keeps trace length at a minimum. Decoupling capacitors were all placed within 70 mils of each IC, with careful attention to those around the STM32 in accordance with ST's datasheet and application notes.

### Altium Designer Views

| Layout Overview | Power Planes View |
| :---: | :---: |
| ![Altium Layout Overview](./assets/Layout_Overview.png) | ![Altium Power Planes View](./assets/Power_Planes_View.png) |

### Manufactured & Assembled PCB

![Manufactured Guitar Synth PCB](./assets/PCB.png)

---

## Measured Results

### Pitch-tracking error

![Pitch-tracking error in cents for notes E2 through E5](./assets/pitch_error.png)

### VCO frequency versus DAC value

![VCO output frequency versus DAC value](./assets/Screenshot%202026-12-05%20021149.png)

### Final-PCB oscilloscope measurements

| Sawtooth output | Square output |
| :---: | :---: |
| ![Sawtooth waveform measured on the final PCB](./assets/Picture1.png) | ![Square waveform measured on the final PCB](./assets/Picture2.png) |

---

## Hardware Demonstrations

### Demo 1: Playing around

https://github.com/user-attachments/assets/60330680-4c9d-4b88-8bcf-4b36befa4867

### Demo 2: Legato scale

https://github.com/user-attachments/assets/3ddb299d-66c2-410b-af08-3b11490c2625

### VCF Cutoff Sweep

https://github.com/user-attachments/assets/2487562f-46d5-47ba-b03e-515898f1ad7a

### Square to Sawtooth Morphing

https://github.com/user-attachments/assets/47a5328e-76af-4541-860c-982c0e306dd9

### Square-Sawtooth Mix

https://github.com/user-attachments/assets/657f17f0-ca42-4fcc-b10c-ed8e3af72526

### Arpeggiator Demo

https://github.com/user-attachments/assets/325c2a7b-aefe-41c2-864f-cf6886ff62ec