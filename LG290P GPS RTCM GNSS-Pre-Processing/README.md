# GPS RTCM Reader

This PlatformIO sketch runs on a Teensy 4.0 and reads RTCM 3.x data from the
Quectel LG290P. The standalone `lib/RTCM` library accepts the serial stream one
byte at a time, validates complete frames, and decodes GPS ephemeris (message
1019) and GPS MSM7 observations (message 1077). A separate GNSS preprocessor
turns each decoded epoch into corrected satellite measurements for the PVT
solver and downstream consumers.

## Data flow

```text
LG290P UART2 TX
    -> Teensy Serial1 at 460800 baud
    -> RTCMDecoder::processByte()
    -> frame assembly, CRC-24Q validation, and 1019/1077 decoding in lib/RTCM
    -> public ephemeris and observation buffers
    -> satellite orbit/clock and observation corrections in lib/GNSS Pre-Processor
    -> corrected observation epoch
    -> epoch/observation output and PVT solution in src/main.cpp and lib/PVT Finder
```

The receiver must already be configured to emit RTCM 1019 and/or 1077. The
sketch does not send receiver configuration commands.

## GNSS preprocessing handoff

`GNSSPreProcessor::processEpoch()` accepts a decoded observation epoch and the
decoder's ephemeris table, then fills a `GNSSProcessedEpoch` with the GPS time
of week and up to 32 usable satellite observations. Each processed observation
includes the corrected pseudorange and range rate, plus satellite ECEF
position and velocity at reception time. Satellites without a healthy, current
ephemeris are omitted.

`PVTFinder::solve()` consumes the processed observations and returns an ECEF
and geodetic position, ECEF and ENU velocity, receiver clock terms, DOP values,
residual RMS, and the number of satellites used. A finder instance carries its
previous position forward as the next solve's initial estimate. The processed
epoch remains available independently for downstream consumers such as TCA.

## RTCM framing

An RTCM 3 frame consists of a 3-byte header, a payload of up to 1023 bytes, and
a 3-byte CRC-24Q. The header begins with `0xD3`; its low 10 bits contain the
payload length, and its upper 6 reserved bits must be zero.

`RTCMDecoder` in `lib/RTCM` maintains the frame state as bytes arrive:

- `HUNT`: wait for the `0xD3` preamble.
- `RECEIVING`: collect the header and the number of bytes specified by its
  length field.
- Once the complete frame is collected, compare the transmitted CRC-24Q with a
  CRC computed over the header and payload. Dispatch only a frame whose CRC
  matches.

Frames with invalid reserved bits are abandoned. A CRC failure is reported and
the frame is dropped; the parser then resumes looking for a new preamble.

RTCM fields are packed most-significant bit first rather than aligned to byte
boundaries. The library's bit readers decode fields by bit offset, and the
message decoders check payload length before reading variable-length data.
`processByte()` reports completed epochs and CRC or malformed-message errors.

## Message 1019: GPS ephemeris

Message 1019 contains the orbit and clock parameters needed to compute where a
GPS satellite was at a given time. The decoder skips the 12-bit message number,
then reads the 488-bit ephemeris body in standard field order.

Values are scaled into `double` fields in `Ephemeris`. Examples include:

- `toc` and `toe`: integer values in 16-second units, converted to seconds.
- `af0`, `af1`, and `af2`: satellite clock bias and drift terms.
- `sqrtA`, `ecc`, and the orbit correction terms: parameters for the GPS orbit
  equations.
- Angular terms such as `m0`, `omega0`, and `i0`: stored in semicircles. Convert
  semicircles to radians when using them in trigonometric orbit calculations.

The decoder rejects ephemerides with an out-of-range PRN, implausible
`sqrtA`, or eccentricity above its sanity limit. Valid data is stored in
`RTCMDecoder::ephemerides[PRN]`. A record is replaced when its IODE or TOE
differs from the stored record. The application can read this public buffer;
the library keeps it in RAM only.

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
range_rate    = rough_rate + fine_rate * 0.0001
doppler_hz    = -range_rate / wavelength
```

`299792.458` is the distance light travels in one millisecond, in metres.
Wavelength is the speed of light divided by the carrier frequency. The
frequency is selected from the signal ID's band. Positive range rate means the
satellite is receding, so the corresponding Doppler has the opposite sign.
The public `RTCMObservable` contains pseudorange, wavelength, and Doppler; the
phase, lock-time, and C/N0 fields are parsed but are not currently published.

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
or fine rate `-2^14`. Signal IDs without a recognized name and frequency
mapping are also skipped.

The 10-bit lock-time field is an indicator, not a linear number of
milliseconds across its full range. The half-cycle ambiguity flag is also
decoded, but neither field is currently included in the serial output.

### `multi` and epoch handling

`multi` is the MSM multiple-message indicator. A value of `1` means another
MSM message for the same epoch is expected; `0` marks the final message in
that sequence. Multiple signals can be carried in one 1077 message, so having
L1 and L2 observations does not by itself require multiple messages.

The decoder accumulates the L1 C/A observations (signal ID 2) across 1077
fragments. When `multi = 0`, `processByte()` returns `RTCM_EVENT_EPOCH_READY`,
and `RTCMDecoder::observations`, `observationCount`, and `observationTow` are
available to the application.

## Serial output

USB serial and `Serial1` are both configured for 460800 baud. With
`PRINT_PROCESSED_EPOCH` enabled (the default), USB serial prints each processed
epoch as a block. The first line contains GPS TOW in seconds and the number of
observations. It is followed by one line per observation, containing PRN,
corrected pseudorange, corrected pseudorange rate, and satellite ECEF position
and velocity at reception time. TOW and observation count are not repeated on
the observation lines. There is no header line; values are comma-separated in
this order:

```text
<tow>,<observation_count>
<prn>,<pseudorange_m>,<range_rate_mps>,<sat_x_m>,<sat_y_m>,<sat_z_m>,<sat_vx_mps>,<sat_vy_mps>,<sat_vz_mps>
...
```

The observation rows are printed before the PVT solver applies its elevation
mask and residual filtering, so the complete preprocessed set is available for
TCA or other downstream processing.

To measure preprocessing time, set `PROFILE_PREPROCESSOR` to `1` in
`src/main.cpp`. Profiling automatically suppresses the processed-epoch CSV so
the output is not mixed. The sketch prints `PREPROCESS_US,<microseconds>` for
each completed epoch. This measures only `GNSSPreProcessor::processEpoch()`;
it excludes RTCM reception and serial printing. Collect several epochs to
compare timings. Set `PROFILE_PREPROCESSOR` back to `0` to resume CSV output.

Set `PRINT_PVT` to `1` to also print the receiver solution:

```text
PVT TOW ... lat ... lon ... h ... vENU ... clk ... n ... PDOP ... rms ...
```

Unsupported valid RTCM message types are ignored.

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
- Calculates a GPS PVT solution from completed observation epochs.
- Provides the PVT calculation as a standalone `lib/PVT Finder` library.
- Exposes ephemeris and reconstructed observations through the RTCM library,
  then produces corrected satellite observations through the GNSS preprocessor;
  other message types are ignored.
- Supports the GPS signal IDs listed above for decoding, and uses L1 C/A
  observations for the current PVT solution.
