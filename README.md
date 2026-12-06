# ADS-B Frame Decoder (MATLAB, dump1090 input format)

A MATLAB decoder for 1090 MHz ADS-B (Mode-S DF17) messages. It takes raw hex frames in the format produced by dump1090 --raw (dump1090 decodes RTL-SDR receiver samples), validates them, and extracts aircraft identity, altitude, position and velocity.

This project extends the ADS-B work I did during my internship at Bharat Electronics Limited (BEL), Ghaziabad (July-August 2026).

## Pipeline

Intended capture chain: RTL-SDR (1090 MHz) -> dump1090 (demodulation, raw hex frames) -> MATLAB decoder (this repo)

Currently the decoder runs on published reference frames; live capture is on the roadmap.

Decoder stages:
1. Parse 112-bit hex frames
2. CRC-24 validation (generator 0x1FFF409), corrupted frames are dropped
3. Filter DF17 (ADS-B extended squitter), extract ICAO address and Type Code
4. Decode by Type Code:
   - TC 1-4: aircraft identification (callsign)
   - TC 9-18: barometric altitude (Q-bit, 25 ft resolution) and CPR-encoded position
   - TC 19: ground speed, heading and vertical rate
5. Global CPR decoding from one even and one odd frame
6. Per-aircraft tracking and position plot

## Usage

Run on the built-in sample frames (no hardware needed):

    adsb_decoder

Run on your own capture (dump1090 --raw output):

    adsb_decoder('frames.txt')

Requires MATLAB (no extra toolboxes).

## Sample output

The output below is from public reference frames (from "The 1090MHz Riddle" by Junzi Sun), used to verify the decoder against known-correct values.

![Decoded positions](results/position_plot.png)
![Command window output](results/output_table.png)

NaN means that field was not present in the sample frames for that aircraft (the four frames come from three different aircraft).

Verified against reference values: callsign KLM1023, altitude 38,000 ft, position 52.2658 N / 3.9389 E, speed 159 kt, heading 182.9 deg, vertical rate -832 ft/min.

## Current limitations

- DF17 only (no DF11 / DF18 / TIS-B)
- Altitude: Q-bit encoding only (Gillham code not handled)
- Velocity: ground-speed subtypes only (airspeed subtypes not handled)
- Global CPR only (needs both an even and an odd frame; no local decoding)
- Demodulation (IQ samples to bits) is not in this repo; the decoder expects dump1090-format hex frames

## Roadmap

- [ ] Capture and decode live traffic with my own RTL-SDR setup
- [ ] MATLAB IQ demodulator (preamble detection, PPM bit slicing)
- [ ] Gillham altitude and airspeed subtypes
- [ ] Local CPR decoding for single-frame updates
- [ ] Track history and range statistics

## References

- ICAO Annex 10, Vol. IV (Surveillance Radar and Collision Avoidance Systems)
- Junzi Sun, "The 1090 Megahertz Riddle" (mode-s.org)
- dump1090 (antirez / FlightAware fork)

## Author

<Srishti Tiwari>, B.Tech ECE, JSS Academy of Technical Education, Noida
