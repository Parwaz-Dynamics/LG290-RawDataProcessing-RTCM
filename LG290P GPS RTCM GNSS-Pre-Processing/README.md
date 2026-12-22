# GPS RTCM Reader

This PlatformIO sketch runs on a Teensy 4.0 and reads RTCM 3.x data from the
Quectel LG290P. It validates RTCM frames, decodes GPS ephemeris (message 1019)
and GPS MSM7 observations (message 1077), then prints reconstructed
pseudorange, wavelength, and Doppler for valid observation cells, as well as
healthy satellites' ECEF positions and velocities once per GPS second.

The sketch decodes measurements; it does not calculate a receiver position.
The 1019 ephemeris provides satellite orbit and clock parameters, while 1077
provides pseudorange, carrier-phase, and range-rate observations. A PVT or RTK
solver can combine those inputs in a later processing stage.

## Data flow

```text
LG290P UART2 TX
    -> Teensy Serial1 at 460800 baud
    -> RTCM frame parser
    -> CRC-24Q validation
    -> message dispatch (1019 or 1077)
    -> reconstructed observables and satellite states printed on USB Serial
```

The receiver must already be configured to emit RTCM 1019 and/or 1077. The
sketch does not send receiver configuration commands.

## RTCM framing

An RTCM 3 frame consists of a 3-byte header, a payload of up to 1023 bytes, and
a 3-byte CRC-24Q. The header begins with `0xD3`; its low 10 bits contain the
payload length, and its upper 6 reserved bits must be zero.

The parser in `src/main.cpp` uses three states:

- `HUNT`: wait for the `0xD3` preamble.
- `RECEIVING`: collect the header and the number of bytes specified by its
  length field.
- `RECEIVED`: compare the transmitted CRC-24Q with a CRC computed over the
  header and payload. Dispatch only a frame whose CRC matches.

Frames with invalid reserved bits are abandoned. A CRC failure is reported and
the frame is dropped; the parser then resumes looking for a new preamble.

RTCM fields are packed most-significant bit first rather than aligned to byte
boundaries. `getbitu()` reads an unsigned field at a bit offset, and `getbits()`
sign-extends a two's-complement field. The `payloadLen` checks in the message
decoders ensure the fields they read are present.

## Message 1019: GPS ephemeris

Message 1019 contains the orbit and clock parameters needed to compute where a
GPS satellite was at a given time. The decoder skips the 12-bit message number,
then reads the 488-bit ephemeris body in standard field order.

Values are scaled into `double` fields in `Eph`. Examples include:

- `toc` and `toe`: integer values in 16-second units, converted to seconds.
- `af0`, `af1`, and `af2`: satellite clock bias and drift terms.
- `sqrtA`, `ecc`, and the orbit correction terms: parameters for the GPS orbit
  equations.
- Angular terms such as `m0`, `omega0`, and `i0`: stored in semicircles. Convert
  semicircles to radians when using them in trigonometric orbit calculations.

The decoder rejects ephemerides with an out-of-range PRN, implausible
`sqrtA`, or eccentricity above its sanity limit. Valid data is stored in
`eph[PRN]`. A record is counted as new when its IODE or TOE differs from the
stored record. The current sketch keeps this data in RAM only; it does not
persist ephemerides to nonvolatile storage.

## Message 1077: GPS MSM7 observations

MSM7 describes measurements for a GPS epoch (a particular GPS time of week).
Its header includes the reference-station ID, time of week in milliseconds,
the `multi` continuation flag, clock/smoothing metadata, and satellite and
signal masks.

The masks list satellite IDs and GPS signal IDs in ascending order. The cell
mask then identifies which satellite/signal combinations have observations;
it is read satellite-major (all signal slots for one satellite, then the
next satellite). The decoder rejects a cell-mask grid larger than 64 slots or
a payload too short for the mask and data.

MSM7 data is field-major: the message stores a field for every satellite (or
active cell) before storing the next field. For example, all satellites'
rough millisecond ranges precede all satellites' rough fractions. The decoder
accounts for the 4-bit extended satellite information field but does not use
it for GPS.

### Observation scaling

For each active cell, the decoder combines satellite-level rough measurements
with cell-level fine measurements:

```text
rough_ms      = rough_ms_integer + rough_ms_fraction * 2^-10
pseudorange_m = (rough_ms + fine_pseudorange * 2^-29) * 299792.458
phase_m       = (rough_ms + fine_phase * 2^-31) * 299792.458
phase_cycles  = phase_m / wavelength
range_rate    = rough_rate + fine_rate * 0.0001
doppler_hz    = -range_rate / wavelength
cn0_dbhz      = cnr * 0.0625
```

`299792.458` is the distance light travels in one millisecond, in metres.
Wavelength is the speed of light divided by the carrier frequency. The
frequency is selected from the signal ID's band. Positive range rate means the
satellite is receding, so the corresponding Doppler has the opposite sign.
Pseudorange and phase calculations use `double` to preserve precision at
distances of roughly 20 million metres.

The decoder currently recognizes these GPS signal IDs:

| ID | Name | Band | ID | Name | Band | ID | Name | Band |
|---:|:---:|:---:|---:|:---:|:---:|---:|:---:|:---:|
| 2 | 1C | L1 | 8 | 2C | L2 | 22 | 5I | L5 |
| 3 | 1P | L1 | 9 | 2P | L2 | 23 | 5Q | L5 |
| 4 | 1W | L1 | 10 | 2W | L2 | 24 | 5X | L5 |
| 30 | 1S | L1 | 15 | 2S | L2 |  |  |  |
| 31 | 1L | L1 | 16 | 2L | L2 |  |  |  |
| 32 | 1X | L1 | 17 | 2X | L2 |  |  |  |

Cells are skipped if a required raw measurement contains its invalid sentinel:
rough range integer `255`, rough range rate `-8192`, fine pseudorange `-2^19`,
fine phase `-2^23`, fine rate `-2^14`, or C/N0 `0`. Signal IDs without a name
and frequency mapping are also skipped; the output reports the number of
invalid and unsupported cells.

The 10-bit lock-time field is an indicator, not a linear number of
milliseconds across its full range. The half-cycle ambiguity flag is also
decoded, but neither field is currently included in the serial output.

### `multi` and epoch handling

`multi` is the MSM multiple-message indicator. A value of `1` means another
MSM message for the same epoch is expected; `0` marks the final message in
that sequence. Multiple signals can be carried in one 1077 message, so having
L1 and L2 observations does not by itself require multiple messages.

The decoder does **not** yet accumulate observation fragments into a complete
epoch. Satellite states are printed when a 1077 message marks the end of its
sequence (`multi = 0`); the calculation uses that message's GPS TOW.

## Serial output

USB serial and `Serial1` are both configured for 460800 baud. For each 1077
message, the sketch prints reconstructed values for supported valid cells:

```text
PRN SIG pseudorange[m] wavelength[m] doppler[Hz]
```

It also prints one row per stored, healthy GPS ephemeris at each completed
1077 epoch:

```text
PRN X[m] Y[m] Z[m] VX[m/s] VY[m/s] VZ[m/s]
```

Positions are ECEF coordinates at the MSM epoch; velocities are estimated by a
central difference over one second. These states are not yet corrected to each
satellite's signal transmit time and are not a receiver PVT solution.
Unsupported valid RTCM message types are ignored and counted internally.

## Build and upload

Run these commands from this project directory with PlatformIO installed:

```text
python -m platformio run
python -m platformio run -t upload
```

Connect the LG290P UART2 TX to the Teensy `Serial1` RX, and connect ground.
Ensure the UART signal levels are electrically compatible. Connect the Teensy
over USB to view decoded output at 460800 baud.

## Current scope

- Decodes GPS RTCM 1019 and 1077 only.
- Validates RTCM frame CRC-24Q before dispatch.
- Prints GPS satellite ECEF position and velocity; it does not solve PVT or
  perform RTK.
- Does not yet assemble multi-message epochs or run a separate processing task.
- Supports the GPS signal IDs listed above; other signal IDs are reported as
  unsupported and omitted from observation rows.
