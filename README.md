# Quectel LG290P RTCM Tools

This repository contains firmware and Python tools for configuring a Quectel LG290P GNSS receiver, capturing and decoding its RTCM3 output, and calculating GPS position and velocity from recorded or live RTCM data. The PVT output can be used as an input to a tightly coupled INS/GNSS workflow; INS integration itself is not implemented here.

## Project contents

- [`LG290P GPS RTCM settings/`](LG290P%20GPS%20RTCM%20settings/) — PlatformIO firmware for configuring the receiver and forwarding its UART2 output. The sketch sends configuration commands, checks acknowledgements, saves the settings, then forwards the receiver output.
- [`LG290P GPS RTCM reading/`](LG290P%20GPS%20RTCM%20reading/) — PlatformIO firmware that configures the receiver, reads RTCM3 frames, checks their CRC-24Q, and prints up to 30 valid frames to the USB serial port.
- [`RTCM3_read.py`](RTCM3_read.py) — Reads RTCM from a serial port, saves the raw stream, and decodes GPS MSM7 observations and GPS ephemeris messages.
- [`RTCM2PVT.py`](RTCM2PVT.py) — Reads a live RTCM stream or replays a capture to calculate GPS PVT, velocity, clock, and DOP results.
- [`LG290P_Serial.py`](LG290P_Serial.py) — A small Tkinter serial monitor for viewing receiver output and sending text commands.
- [`Sequence of commands to enable LG290P for outputting GPS raw data.txt`](Sequence%20of%20commands%20to%20enable%20LG290P%20for%20outputting%20GPS%20raw%20data.txt) — Manual receiver-configuration command reference.
- [`Quectel_LG290P_GNSS_Protocol_Specification_V1.0.0_Preliminary_20240517.pdf`](Quectel_LG290P_GNSS_Protocol_Specification_V1.0.0_Preliminary_20240517.pdf) — Preliminary protocol specification.

## Hardware and setup

The firmware projects target a Teensy 4.0 and use its `Serial1` UART to communicate with the LG290P. Connect the receiver's UART2 to the board's UART pins with compatible logic levels and a shared ground. Connect the board to the computer over USB for firmware upload and serial output.

Both firmware projects can be built and uploaded with PlatformIO:

```text
pio run -d "LG290P GPS RTCM settings" -t upload
pio run -d "LG290P GPS RTCM reading" -t upload
```

Use the **settings** sketch to issue and verify the receiver configuration. The **reading** sketch applies its own startup configuration and reports valid RTCM frames; it is useful for checking that RTCM is reaching the board. The receiver configuration commands are specific to the current firmware and manual command reference, so check those files before changing the constellation, signals, RTCM message rates, or protocol settings.

## Python tools

Use Python 3.10 or later. Install the packages used by the capture and PVT tools:

```text
python -m pip install pyserial pyrtcm numpy
```

### Capture and decode RTCM

`RTCM3_read.py` reads UART2 at 460800 baud. Its default port is `COM12`; pass a port as the first argument to override it:

```text
python RTCM3_read.py COM12
```

Stop with Ctrl+C. Each run creates a timestamped set of files under `captures/`:

- `.rtcm` — raw RTCM bytes, suitable for later replay.
- `_obs.csv` — decoded per-satellite, per-signal observations, including pseudorange, carrier phase, Doppler, C/N0, and lock time.
- `_eph.jsonl` — decoded GPS 1019 ephemeris messages.
- `.log` — readable console output and message counts.

### Calculate GPS PVT

`RTCM2PVT.py` accepts either a serial port or an RTCM file:

```text
python RTCM2PVT.py --port COM12
python RTCM2PVT.py --file captures\20260101_120000.rtcm
```

Live mode defaults to 460800 baud. Unless `--out` is specified, the solver writes a timestamped PVT CSV under `captures/`. It processes GPS 1019 ephemerides and 1077 MSM7 observations, using L1 and (when available) an L1/L2 ionosphere-free pseudorange combination. The solution includes position, Doppler-derived velocity, receiver clock bias and drift, satellite count, DOP, and residual RMS. Live mode caches ephemerides in `eph_cache.json` so a run can use recently received ephemerides.

Optional arguments include:

```text
python RTCM2PVT.py --port COM12 --ref 33.6 73.1 540
python RTCM2PVT.py --file captures\session.rtcm --out captures\session_pvt.csv
python RTCM2PVT.py --port COM12 --no-iono-free --no-trop --mask 10 --min-cn0 25
```

`--ref` supplies a known latitude, longitude, and height (degrees, degrees, metres) and prints local east/north/up position error. Use `--help` to see all solver options.

### Serial monitor

Run `python LG290P_Serial.py` to open the GUI monitor. It connects on startup using the `PORT` and `BAUD_RATE` constants near the top of the file (currently `COM11` and 460800 baud). Change `PORT` to match your system. The monitor displays incoming text and lets you send newline-terminated commands; it is intended for text serial traffic, not binary RTCM decoding.

## Notes

- The receiver UART and the computer-facing USB serial port are separate connections. Use the firmware sketch's serial forwarding or connect the receiver UART to a USB-TTL adapter when using the Python serial tools directly.
- The PVT solver currently handles GPS RTCM 1019 and 1077 messages; it is not a general multi-constellation RTCM decoder or an RTK/INS filter.
- Captures and generated CSV/cache files are runtime outputs and are not source files.
