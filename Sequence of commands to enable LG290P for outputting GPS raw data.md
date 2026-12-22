# LG290P receiver configuration sequence

This sequence matches the `receiverCommands` array in
[`LG290P GPS RTCM settings/src/main.cpp`](./LG290P%20GPS%20RTCM%20settings/src/main.cpp).
Use that firmware as the source of truth if the configuration changes.

## Commands

The firmware sends these commands to the receiver in order, each followed by
CRLF:

1. Restore the receiver's default parameters:

   ```text
   $PQTMRESTOREPAR*13
   ```

2. Configure constellations:

   ```text
   $PQTMCFGCNST,W,1,0,0,0,0,0*2A
   ```

3. Configure signals:

   ```text
   $PQTMCFGSIGNAL,W,01,00,00,00,00,00*3E
   ```

4. Configure UART protocol input/output:

   ```text
   $PQTMCFGPROT,W,1,2,1,4*3E
   ```

5. Set the RTCM 3 `107X` message rate:

   ```text
   $PQTMCFGMSGRATE,W,1,2,RTCM3-107X,10,0*1C
   ```

6. Set the RTCM 3 `1019` message rate:

   ```text
   $PQTMCFGMSGRATE,W,1,2,RTCM3-1019,1*57
   ```

7. Configure RTCM output:

   ```text
   $PQTMCFGRTCM,W,7,0,0,00,00,1,0*33
   ```

8. Configure PPS:

   ```text
   $PQTMCFGPPS,W,1,1,100,2,1,0*70
   ```

9. Save the settings:

   ```text
   $PQTMSAVEPAR*5A
   ```

10. Send the final receiver command:

    ```text
    $PQTMSRR*4B
    ```

## Timing and firmware behavior

The settings firmware uses a 460800 baud rate for both USB serial and the
receiver UART. It waits 10 seconds after restoring defaults, 2 seconds after
saving settings, and 100 milliseconds after each other command before sending
the next one. It then forwards receiver output to the USB serial connection.

To run this sequence, build and upload the PlatformIO project in
[`LG290P GPS RTCM settings`](./LG290P%20GPS%20RTCM%20settings/). The commands
are sent automatically during firmware startup; they are not entered into the
USB serial monitor.
