# Examples

An Arduino Due sends white noise from `DAC1` through the circuit and reads the output on `A7`. Each run uses 4,194,304 samples per signal at 200,000 samples per second. [Setup instructions](../README.md#instructions)

The gain at each frequency is `10 × log10(output power / input power)`. The input reference comes from the DAC codes. The ADC measures the output. A gain of 0 dB means equal power, and −3 dB means about half the input power.

## Low-pass filter

A 10 kΩ resistor connects `DAC1` to `A7`. A 2.2 nF capacitor connects `A7` to ground.

Low frequencies pass with little loss. The gain falls as frequency rises. The cutoff from `1 / (2πRC)` is 7.2 kHz, close to where the curve crosses −3 dB.

![Low-pass gain stays near 0 dB at low frequencies and falls above the cutoff.](low-pass/1377456897_4194304_200000_gain.png)

<details>
<summary>Power spectrum and samples</summary>

![The output power falls as frequency rises.](low-pass/1377456897_4194304_200000_power.png)

![The output voltage changes more slowly than the input voltage.](low-pass/1377456897_4194304_200000_samples.png)

</details>

## High-pass filter

A 100 nF capacitor connects `DAC1` to `A7`. A 472 µH inductor connects `A7` to ground.

The circuit reduces low frequencies. The gain peaks near 9 kHz, then falls and levels off. Many output samples sit near 0 V, which suggests clipping at the ADC's lower limit.

![High-pass gain rises from about −13 dB at low frequencies and peaks near 9 kHz.](high-pass/1377458700_4194304_200000_gain.png)

<details>
<summary>Power spectrum and samples</summary>

![The output power is lowest at low frequencies.](high-pass/1377458700_4194304_200000_power.png)

![Many output samples sit near 0 V.](high-pass/1377458700_4194304_200000_samples.png)

</details>

## Band-stop filter

`DAC1` and `A7` share a node. An inductor and a 1 µF capacitor connect that node to ground in series.

At resonance, the path to ground has low impedance and the gain dips. The notch is near 2.45 kHz. With a 1 µF capacitor, `L = 1 / ((2πf)²C)` gives about 4.2 mH.

![Band-stop gain dips near 2.45 kHz and returns to about 0 dB on both sides.](band-stop/1377459879_4194304_200000_gain.png)

<details>
<summary>Power spectrum and samples</summary>

![The output power has a narrow notch near 2.45 kHz.](band-stop/1377459879_4194304_200000_power.png)

![Input and output voltages are close for most samples.](band-stop/1377459879_4194304_200000_samples.png)

</details>

## Quartz crystal

A 32.768 kHz quartz crystal connects `DAC1` to `A7`. The narrow peak near 32.8 kHz marks the crystal resonance.

![A narrow gain peak appears near 32.8 kHz.](crystal/1377453029_4194304_200000_gain.png)

<details>
<summary>Power spectrum and samples</summary>

![The output power spectrum shows the narrow crystal peak.](crystal/1377453029_4194304_200000_power.png)

![The output voltage varies over a smaller range than the input voltage.](crystal/1377453029_4194304_200000_samples.png)

</details>
