# LG290P GPS RTCM Settings

This PlatformIO firmware configures a Quectel LG290P GNSS receiver over a UART
and forwards the receiver's serial output to the USB serial monitor. The source
also contains an RTCM 3 frame parser and CRC-24Q checker, but that parser is not
currently connected to the main loop. As a result, the firmware presently
forwards raw bytes; it does not yet validate or print decoded RTCM frames.

## What happens and why

GNSS receivers can output several kinds of data. For RTK positioning, an
external system may need RTCM correction messages, so the receiver must first
be configured to emit the desired message types and rates. This program sends
Quectel-specific `PQTM` commands to set up the receiver, asks it to save its
configuration, and then acts as a serial bridge so the receiver's responses
and output can be observed on the USB serial connection.

The source also implements the beginnings of an RTCM 3 stream parser. UART
data arrives as a continuous stream of bytes, not necessarily one complete
message at a time. RTCM framing uses a preamble (`0xD3`), a 10-bit payload
length, the payload, and a 24-bit CRC. The parser accumulates bytes until a
full frame is present, checks its CRC-24Q, and can print the message number and
frame bytes. This check is useful for distinguishing valid RTCM frames from
corrupted or misaligned data.

## Receiver configuration

`receiverCommands` in [`src/main.cpp`](src/main.cpp) holds the commands in the
order they are sent:

1. Restore the receiver's default parameters.
2. Set constellation, signal, and protocol options using `PQTMCFG...`
   commands.
3. Configure message rates, including an `RTCM3-107X` message and
   `RTCM3-1019`.
4. Configure RTCM/PPS options.
5. Save the settings and send the final `PQTMSRR` command.

The command strings include their receiver-provided checksums. The firmware
appends `\r\n` to each command and waits for it to finish transmitting. It
then waits 10 seconds after the restore command, 2 seconds after the save
command, and 100 milliseconds after the other commands. These pauses give the
receiver time to process configuration changes before it receives the next
command.

## Code walkthrough

### Startup and serial configuration

In `setup()`, the firmware opens both `Serial` and `Serial1` at 460800 baud.
`Serial` is the USB serial connection used for monitoring; `Serial1` is the
hardware UART connected to the GNSS receiver. A 4096-byte receive buffer is
attached to `Serial1`, then `configureReceiver()` sends the command sequence.

### Serial forwarding

`loop()` reads every available byte from `Serial1` and writes it unchanged to
`Serial`. This lets a computer see receiver output, including any responses to
the configuration commands. The current loop does not send computer input
back to the receiver.

### RTCM frame parsing code

The file also contains `feed()`, `crc24q()`, and `onFrame()`:

- `feed()` searches for the `0xD3` preamble, checks the reserved bits in the
  header, and calculates the complete frame size from the 10-bit payload
  length. Once all bytes have arrived, it checks the CRC and passes valid
  frames to `onFrame()`.
- `crc24q()` computes the RTCM CRC-24Q using polynomial `0x1864CFB`.
- `onFrame()` extracts the 12-bit RTCM message number from the payload header
  and prints the message number, frame length, and frame bytes. It stops
  printing after 30 valid frames.

**Important:** `loop()` currently does not call `feed()`; it only forwards
bytes. Consequently, the parser's CRC validation and 30-frame output limit
are inactive. To use them, received bytes must be passed to `feed()` instead
of (or in addition to) being forwarded. The bridge behavior described above
is the behavior of the current code.

## Build and upload

The project is configured in [`platformio.ini`](platformio.ini) for a Teensy
4.0 with the Arduino framework. Open this directory as a PlatformIO project,
build the `teensy40` environment, and upload it to the board. Connect the
receiver's UART to the board's `Serial1` pins and ensure the receiver and board
use the same baud rate (460800). Use the USB serial monitor at 460800 baud to
observe forwarded data.

## Project layout

- `src/main.cpp` — receiver configuration, UART forwarding, and RTCM parsing
  routines.
- `platformio.ini` — Teensy 4.0 and Arduino framework configuration.
- `include/`, `lib/`, and `test/` — PlatformIO project directories; no
  project-specific headers, libraries, or tests are currently defined here.
