# Firmware for Guitar Synth

## OLED display

The firmware supports a 128x64 SSD1315/SSD1306-compatible I2C OLED using I2C4

## VCA envelope controls

The guitar-amplitude follower is shaped by an ADSR envelope. 

- Attack: ADC12_INP11 (PC1), 1-2000 ms
- Decay: ADC2_INP0 (PC2_C), 1-2000 ms
- Sustain level: ADC2_INP1 (PC3_C), 0-100%
- Release: ADC12_INP7 (PA7), 1-3000 ms

The ADC12_INP11 and ADC12_INP7 controls are sampled from existing ADC1 DMA ranks. ADC2 scans INP0 and INP1 for decay and sustain. The envelope is triggered by detected guitar plucks and releases when a valid guitar signal ends.

## Arpeggiator

Tap PE2 to cycle through off, sequence 1 (root/major-third/fifth/octave), sequence 2 (a rhythmic sequence), and sequence 3 (take on me melody), then back to off. The PC5 potentiometer controls the step interval, from approximately 250 ms down to 63 ms.

Tap PE3 to cycle the pitch effect through off, glide, and vibrato, then back to off. Glide takes about 120 ms between detected notes; the initial pitch after enabling glide is immediate. Vibrato is a 5 Hz LFO with a depth of ±15 cents. It modulates the requested pitch before the VCO DAC mapping, and applies to both guitar and arpeggiator notes.

## VCO tuning and calibration

Normal guitar operation is enabled by default. The detected guitar pitch (or current arpeggiator note) controls DAC2 Channel 1 using a piecewise quadratic fit to the averaged square/sawtooth sweep readings. For frequency `f` in Hz:

```text
f <= 192.925: DAC = 1606.3951 + 3.2294738*f - 0.00307293*f*f
f >  192.925: DAC = 1717.8142 + 2.1709777*f - 0.0000900055*f*f
```

The breakpoint is the midpoint of the unmeasured transition between the two sweep ranges.
