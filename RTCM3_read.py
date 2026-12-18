# pip install pyserial pyrtcm
# Reads RTCM3 from the LG290P UART2 (TTL-USB cable) and writes, per run, into ./captures/:
#   <stamp>.rtcm       raw bytes (replay with pyrtcm / RTKLIB convbin)
#   <stamp>_obs.csv    one row per satellite/signal per epoch (MSM7 / 1077)
#   <stamp>_eph.jsonl  one JSON object per GPS ephemeris (1019)
#   <stamp>.log        the same readable text that is printed to the console
# Stop with Ctrl+C.

import csv
import json
import math
import os
import sys
import time

import serial
from pyrtcm import RTCMReader

PORT = "COM12"          # Linux: /dev/ttyUSB0
BAUD = 460800

C = 299792458.0        # m/s
C_MS = C / 1000.0      # metres per millisecond of light travel
BAND_HZ = {"1": 1575.42e6, "2": 1227.60e6, "5": 1176.45e6}   # GPS signals by first char of "1C", "2L", "5Q"...


def lock_time_ms(i):
    """MSM7 extended lock time indicator (DF407) -> milliseconds."""
    if i < 64:
        return i
    k = (i - 64) // 32
    v, b = 64, 64                       # value and index at the start of band 0
    for j in range(k):
        v += 32 * 2 ** (j + 1)
        b += 32
    return v + 2 ** (k + 1) * (i - b)


def ok(x):
    return x is not None and not (isinstance(x, float) and math.isnan(x))


def get(msg, name, k):
    return getattr(msg, f"{name}_{k:02d}", None)


def decode_msm7(msg):
    """Return a list of dicts, one per satellite/signal cell."""
    sat = {}
    for i in range(1, int(msg.NSat) + 1):
        sat[int(get(msg, "PRN", i))] = (get(msg, "DF397", i), get(msg, "DF398", i), get(msg, "DF399", i))
    rows = []
    for i in range(1, int(msg.NCell) + 1):
        prn = int(get(msg, "CELLPRN", i))
        sig = str(get(msg, "CELLSIG", i))
        ms_int, ms_frac, rate_rough = sat[prn]
        lam = C / BAND_HZ.get(sig[0], 1575.42e6)
        rough = ms_int + ms_frac if ok(ms_int) and ok(ms_frac) else None
        fine_pr, fine_cp = get(msg, "DF405", i), get(msg, "DF406", i)
        fine_rate = get(msg, "DF404", i)
        rows.append({
            "prn": prn,
            "sig": sig,
            "pseudorange_m": (rough + fine_pr) * C_MS if rough is not None and ok(fine_pr) else None,
            "phase_cycles": (rough + fine_cp) * C_MS / lam if rough is not None and ok(fine_cp) else None,
            "doppler_hz": -(rate_rough + fine_rate) / lam if ok(rate_rough) and ok(fine_rate) else None,
            "cn0_dbhz": get(msg, "DF408", i),
            "lock_ms": lock_time_ms(int(get(msg, "DF407", i))),
            "half_cycle": get(msg, "DF420", i),
        })
    return rows


def fmt(v, spec):
    return format(v, spec) if ok(v) else "   n/a"


def main():
    os.makedirs("captures", exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    base = os.path.join("captures", stamp)

    raw_f = open(base + ".rtcm", "wb")
    obs_f = open(base + "_obs.csv", "w", newline="")
    eph_f = open(base + "_eph.jsonl", "w")
    log_f = open(base + ".log", "w", encoding="utf-8")
    obs_w = csv.writer(obs_f)
    obs_w.writerow(["tow_ms", "prn", "sig", "pseudorange_m", "phase_cycles",
                    "doppler_hz", "cn0_dbhz", "lock_ms", "half_cycle"])

    def out(line=""):
        print(line)
        log_f.write(line + "\n")

    counts = {}
    ser = serial.Serial(PORT, BAUD, timeout=None)
    out(f"Reading {PORT} @ {BAUD}. Files: {base}.*")

    try:
        for raw, msg in RTCMReader(ser):
            if msg is None:
                continue
            raw_f.write(raw)
            mid = msg.identity
            counts[mid] = counts.get(mid, 0) + 1

            if mid == "1077":
                tow = int(msg.DF004)
                day, rem = divmod(tow // 1000, 86400)
                hms = f"{rem // 3600:02d}:{rem % 3600 // 60:02d}:{rem % 60:02d}"
                rows = decode_msm7(msg)
                out(f"\n=== 1077  TOW {tow} ms  (GPS day {day}, {hms})  "
                    f"{msg.NSat} sats, {msg.NSig} sig, {len(rows)} cells ===")
                out("PRN sig   pseudorange[m]   phase[cyc]     doppler[Hz]  C/N0   lock[s]  hc")
                for r in rows:
                    out(f"{r['prn']:>3} {r['sig']:<3} {fmt(r['pseudorange_m'], '15.3f')} "
                        f"{fmt(r['phase_cycles'], '15.3f')} {fmt(r['doppler_hz'], '12.2f')} "
                        f"{fmt(r['cn0_dbhz'], '6.2f')} {r['lock_ms'] / 1000:8.1f}  {r['half_cycle']}")
                    obs_w.writerow([tow, r["prn"], r["sig"], r["pseudorange_m"], r["phase_cycles"],
                                    r["doppler_hz"], r["cn0_dbhz"], r["lock_ms"], r["half_cycle"]])
                obs_f.flush()

            elif mid == "1019":
                fields = {k: v for k, v in vars(msg).items() if not k.startswith("_")}
                out(f"\n=== 1019  GPS ephemeris  PRN {fields.get('DF009')} ===")
                for k, v in fields.items():
                    out(f"  {k:<10} = {v}")
                eph_f.write(json.dumps(fields, default=str) + "\n")
                eph_f.flush()

            else:
                out(f"\n[{mid}] received (not decoded in detail)")

            raw_f.flush()
            log_f.flush()
    except KeyboardInterrupt:
        pass
    finally:
        out(f"\nStopped. Message counts: {counts}")
        for f in (raw_f, obs_f, eph_f, log_f):
            f.close()
        ser.close()


if __name__ == "__main__":
    if len(sys.argv) > 1:
        PORT = sys.argv[1]
    main()