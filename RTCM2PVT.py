#!/usr/bin/env python3
# pip install pyserial pyrtcm numpy
"""
Live GPS PVT from LG290P RTCM3: 1019 (ephemeris) + 1077 (MSM7 observations).

  python lg290p_pvt.py --port COM12                  # live from the TTL-USB cable
  python lg290p_pvt.py --file capture.rtcm           # replay a recorded file
  python lg290p_pvt.py --port COM12 --ref 33.6 73.1 540   # also print error vs a known point

Per epoch: ephemeris -> satellite position/velocity/clock -> least-squares position + receiver
clock (weighted, elevation mask, residual rejection, Saastamoinen troposphere) -> velocity and
clock drift from Doppler -> DOPs. Uses L1 only, or the L1/L2 iono-free pair when L2 is present.

Ephemerides are cached in eph_cache.json (live mode), because the LG290P sends 1019 only on
update / at its interval: a run started after the burst would otherwise wait for a long time.
"""
import argparse
import csv
import json
import math
import os
import time

import numpy as np
from pyrtcm import RTCMReader

C = 299792458.0
MU = 3.986005e14
OE = 7.2921151467e-5
F_REL = -4.442807633e-10
PI = math.pi
F_L1, F_L2 = 1575.42e6, 1227.60e6
LAM_L1 = C / F_L1
WGS_A, WGS_F = 6378137.0, 1 / 298.257223563
E2 = WGS_F * (2 - WGS_F)
L1_SIGS = ("1C", "1P", "1W")
L2_SIGS = ("2L", "2S", "2X", "2C", "2W", "2P")
MAX_EPH_AGE = 14400.0          # s from toe (4 h fit interval)
CACHE_FILE = "eph_cache.json"
CACHE_MAX_WALL_AGE = 4 * 3600  # s of wall-clock time (live mode only)

# pyrtcm 1019 data fields -> readable names (angles in semicircles, as RTCM sends them)
EPH_FIELDS = {
    "DF076": "week", "DF071": "iode", "DF085": "iodc", "DF081": "toc", "DF082": "af2",
    "DF083": "af1", "DF084": "af0", "DF086": "crs", "DF087": "dn", "DF088": "m0",
    "DF089": "cuc", "DF090": "e", "DF091": "cus", "DF092": "sqrta", "DF093": "toe",
    "DF094": "cic", "DF095": "omg0", "DF096": "cis", "DF097": "i0", "DF098": "crc",
    "DF099": "w", "DF100": "omgd", "DF079": "idot", "DF101": "tgd", "DF102": "health",
}


# ----------------------------------------------------------------------------- geometry
def ecef2llh(p):
    x, y, z = p
    lon = math.atan2(y, x)
    pp = math.hypot(x, y)
    lat = math.atan2(z, pp * (1 - E2))
    h = 0.0
    for _ in range(6):
        n = WGS_A / math.sqrt(1 - E2 * math.sin(lat) ** 2)
        h = pp / math.cos(lat) - n
        lat = math.atan2(z, pp * (1 - E2 * n / (n + h)))
    return lat, lon, h                       # radians, radians, metres


def llh2ecef(lat, lon, h):
    n = WGS_A / math.sqrt(1 - E2 * math.sin(lat) ** 2)
    return np.array([(n + h) * math.cos(lat) * math.cos(lon),
                     (n + h) * math.cos(lat) * math.sin(lon),
                     (n * (1 - E2) + h) * math.sin(lat)])


def enu_matrix(lat, lon):
    sl, cl, sp, cp = math.sin(lon), math.cos(lon), math.sin(lat), math.cos(lat)
    return np.array([[-sl, cl, 0], [-sp * cl, -sp * sl, cp], [cp * cl, cp * sl, sp]])


def troposphere(el, h):
    """Saastamoinen, standard atmosphere, 50 % humidity. el in rad, h in m."""
    if h < -100 or h > 10000 or el <= 0:
        return 0.0
    p = 1013.25 * (1 - 2.2557e-5 * h) ** 5.2568
    t = 15.0 - 6.5e-3 * h + 273.16
    e = 0.5 * 6.108 * math.exp((17.15 * t - 4684.0) / (t - 38.45))
    z = PI / 2 - max(el, math.radians(5))
    return 0.002277 / math.cos(z) * (p + (1255.0 / t + 0.05) * e - math.tan(z) ** 2)


# ----------------------------------------------------------------------------- satellite
def kepler(e, t):
    a = e["sqrta"] ** 2
    n = math.sqrt(MU / a ** 3) + e["dn"] * PI
    tk = (t - e["toe"] + 302400) % 604800 - 302400
    m = e["m0"] * PI + n * tk
    ea = m
    for _ in range(10):
        ea = m + e["e"] * math.sin(ea)
    nu = math.atan2(math.sqrt(1 - e["e"] ** 2) * math.sin(ea), math.cos(ea) - e["e"])
    phi = nu + e["w"] * PI
    s2, c2 = math.sin(2 * phi), math.cos(2 * phi)
    u = phi + e["cus"] * s2 + e["cuc"] * c2
    r = a * (1 - e["e"] * math.cos(ea)) + e["crs"] * s2 + e["crc"] * c2
    i = e["i0"] * PI + e["idot"] * PI * tk + e["cis"] * s2 + e["cic"] * c2
    xp, yp = r * math.cos(u), r * math.sin(u)
    om = e["omg0"] * PI + (e["omgd"] * PI - OE) * tk - OE * e["toe"]
    pos = np.array([xp * math.cos(om) - yp * math.cos(i) * math.sin(om),
                    xp * math.sin(om) + yp * math.cos(i) * math.cos(om),
                    yp * math.sin(i)])
    return pos, ea


def sv_clock(e, t, ea):
    """Satellite clock offset (s) incl. relativity, excluding TGD."""
    dt = (t - e["toc"] + 302400) % 604800 - 302400
    return e["af0"] + e["af1"] * dt + e["af2"] * dt * dt + F_REL * e["e"] * e["sqrta"] * math.sin(ea)


def sat_at_tx(e, tow, pr):
    """Satellite ECEF position, clock offset and transmit time for a pseudorange at receive time tow."""
    t = tow - pr / C
    for _ in range(3):
        pos, ea = kepler(e, t)
        dts = sv_clock(e, t, ea)
        t = tow - pr / C - dts
    pos, ea = kepler(e, t)
    return pos, sv_clock(e, t, ea), t


def sat_velocity(e, t, h=0.5):
    p1, a1 = kepler(e, t + h)
    p0, a0 = kepler(e, t - h)
    return (p1 - p0) / (2 * h), (sv_clock(e, t + h, a1) - sv_clock(e, t - h, a0)) / (2 * h)


def eph_valid(e, tow):
    tk = (tow - e["toe"] + 302400) % 604800 - 302400
    return e["health"] == 0 and abs(tk) <= MAX_EPH_AGE


# ----------------------------------------------------------------------------- observations
def ok(x):
    return x is not None and not (isinstance(x, float) and math.isnan(x))


def get(msg, name, k):
    return getattr(msg, f"{name}_{k:02d}", None)


def decode_msm7(msg):
    """{prn: {sig: (pseudorange_m, doppler_hz, cn0)}} for one 1077 message."""
    sat = {}
    for i in range(1, int(msg.NSat) + 1):
        sat[int(get(msg, "PRN", i))] = (get(msg, "DF397", i), get(msg, "DF398", i), get(msg, "DF399", i))
    obs = {}
    for i in range(1, int(msg.NCell) + 1):
        prn, sig = int(get(msg, "CELLPRN", i)), str(get(msg, "CELLSIG", i))
        ms_int, ms_frac, rate = sat[prn]
        fine_pr, fine_rate = get(msg, "DF405", i), get(msg, "DF404", i)
        if not (ok(ms_int) and ok(ms_frac) and ok(fine_pr)):
            continue
        pr = (ms_int + ms_frac + fine_pr) * C / 1000.0
        lam = C / (F_L2 if sig[0] == "2" else F_L1)
        dop = -(rate + fine_rate) / lam if ok(rate) and ok(fine_rate) else None
        obs.setdefault(prn, {})[sig] = (pr, dop, get(msg, "DF408", i))
    return obs


# ----------------------------------------------------------------------------- solvers
def lsq_position(sats, x0, use_trop=True):
    """Weighted LS for [x, y, z, c*dt]. Returns x, residuals, el, az, H, weights, rotated sat positions."""
    x = np.array(x0, float)
    for _ in range(15):
        have_pos = np.linalg.norm(x[:3]) > 1e6
        llh = ecef2llh(x[:3]) if have_pos else None
        enu = enu_matrix(llh[0], llh[1]) if have_pos else None
        rows, res, wts, els, azs, rot = [], [], [], [], [], []
        for s in sats:
            th = OE * np.linalg.norm(s["pos"] - x[:3]) / C
            ps = np.array([s["pos"][0] * math.cos(th) + s["pos"][1] * math.sin(th),
                           -s["pos"][0] * math.sin(th) + s["pos"][1] * math.cos(th),
                           s["pos"][2]])
            rho = np.linalg.norm(ps - x[:3])
            el = az = 0.0
            trop = 0.0
            w = 1.0
            if have_pos:
                d = enu @ (ps - x[:3])
                el = math.asin(d[2] / np.linalg.norm(d))
                az = math.atan2(d[0], d[1])
                trop = troposphere(el, llh[2]) if use_trop else 0.0
                w = max(math.sin(max(el, 0.0)) ** 2, 0.1)
            u = (x[:3] - ps) / rho
            rows.append([u[0], u[1], u[2], 1.0])
            res.append(s["prc"] - (rho + trop + x[3]))
            wts.append(w)
            els.append(el)
            azs.append(az)
            rot.append(ps)
        H, r, w = np.array(rows), np.array(res), np.array(wts)
        sw = np.sqrt(w)
        dx = np.linalg.lstsq(H * sw[:, None], r * sw, rcond=None)[0]
        x += dx
        if np.linalg.norm(dx[:3]) < 1e-3:
            break
    return x, r, np.array(els), np.array(azs), H, w, rot


def solve_epoch(sats, x_prev, mask_deg, resid_limit, use_trop):
    """Position solve with elevation mask and residual-based exclusion. Returns None if it fails."""
    sats = list(sats)
    x = np.array(x_prev if x_prev is not None else [0, 0, 0, 0], float)
    for _ in range(8):
        if len(sats) < 4:
            return None
        x, res, el, az, H, w, rot = lsq_position(sats, x, use_trop)
        keep = np.ones(len(sats), bool)
        low = el < math.radians(mask_deg)
        if np.linalg.norm(x[:3]) > 1e6 and low.any() and (~low).sum() >= 4:
            keep &= ~low
        elif len(sats) > 4 and np.abs(res).max() > resid_limit:
            keep[np.abs(res).argmax()] = False
        if keep.all():
            return x, res, el, az, H, w, rot, sats
        sats = [s for s, k in zip(sats, keep) if k]
    return None


def solve_velocity(sats, x, rot, w):
    """Receiver velocity (ECEF) and clock drift (m/s) from Doppler."""
    rows, y, wt = [], [], []
    for s, ps, wi in zip(sats, rot, w):
        if s["dop"] is None:
            continue
        u = (ps - x[:3]) / np.linalg.norm(ps - x[:3])
        rate = -s["dop"] * LAM_L1
        rows.append([-u[0], -u[1], -u[2], 1.0])
        y.append(rate - u @ s["vs"] + C * s["dtsdot"])
        wt.append(wi)
    if len(rows) < 4:
        return None
    sw = np.sqrt(np.array(wt))
    return np.linalg.lstsq(np.array(rows) * sw[:, None], np.array(y) * sw, rcond=None)[0]


def dops(H, lat, lon):
    _, singular_values, vh = np.linalg.svd(H, full_matrices=False)
    if (singular_values.size < H.shape[1]
            or singular_values[-1] <= singular_values[0] * max(H.shape) * np.finfo(float).eps):
        return (math.inf,) * 4

    covariance_factor = vh.T / singular_values
    enu_factor = enu_matrix(lat, lon) @ covariance_factor[:3, :]
    return (float(np.linalg.norm(covariance_factor)),
            float(np.linalg.norm(enu_factor)),
            float(np.linalg.norm(enu_factor[:2, :])),
            float(np.linalg.norm(enu_factor[2, :])))   # GDOP, PDOP, HDOP, VDOP


# ----------------------------------------------------------------------------- ephemeris store
def save_cache(eph):
    with open(CACHE_FILE, "w") as f:
        json.dump({"saved_at": time.time(), "eph": {str(k): v for k, v in eph.items()}}, f)


def load_cache():
    try:
        with open(CACHE_FILE) as f:
            d = json.load(f)
        if time.time() - d["saved_at"] > CACHE_MAX_WALL_AGE:
            return {}
        return {int(k): v for k, v in d["eph"].items()}
    except (OSError, ValueError, KeyError):
        return {}


# ----------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port")
    src.add_argument("--file")
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--out", default=None, help="PVT CSV path (default captures/<stamp>_pvt.csv)")
    ap.add_argument("--mask", type=float, default=5.0, help="elevation mask, degrees")
    ap.add_argument("--resid-limit", type=float, default=50.0, help="exclude satellites above this residual, m")
    ap.add_argument("--min-cn0", type=float, default=0.0)
    ap.add_argument("--no-iono-free", action="store_true", help="use L1 only even if L2 is present")
    ap.add_argument("--no-trop", action="store_true")
    ap.add_argument("--print-every", type=int, default=10, help="print every Nth epoch")
    ap.add_argument("--ref", nargs=3, type=float, metavar=("LAT", "LON", "H"), help="known point, deg deg m")
    a = ap.parse_args()

    os.makedirs("captures", exist_ok=True)
    out_path = a.out or os.path.join("captures", time.strftime("%Y%m%d_%H%M%S") + "_pvt.csv")
    out_f = open(out_path, "w", newline="")
    w = csv.writer(out_f)
    w.writerow(["tow_s", "lat_deg", "lon_deg", "h_m", "vE", "vN", "vU", "speed_mps", "clk_bias_ns",
                "clk_drift_ppb", "nsat", "pdop", "hdop", "res_rms_m", "used_prns"])

    live = a.port is not None
    stream = None
    if live:
        import serial
        stream = serial.Serial(a.port, a.baud)
    else:
        stream = open(a.file, "rb")

    eph = load_cache() if live else {}
    if eph:
        print(f"Loaded {len(eph)} cached ephemerides")
    ref_ecef = llh2ecef(*(math.radians(a.ref[0]), math.radians(a.ref[1]), a.ref[2])) if a.ref else None
    x_prev, n_epoch, last_wait = None, 0, 0.0
    print(f"Writing {out_path}")
    print("  TOW[s]      lat[deg]    lon[deg]     h[m]    vE     vN     vU   clk[ns] n  PDOP  rms[m]"
          + ("   eE     eN     eU" if ref_ecef is not None else ""))

    try:
        for raw, msg in RTCMReader(stream):
            if msg is None:
                continue
            if msg.identity == "1019":
                e = {k: float(getattr(msg, df)) for df, k in EPH_FIELDS.items()}
                eph[int(msg.DF009)] = e
                if live:
                    save_cache(eph)
                continue
            if msg.identity != "1077":
                continue

            tow = int(msg.DF004) / 1000.0
            sats = []
            for prn, sigs in decode_msm7(msg).items():
                e = eph.get(prn)
                l1 = next((sigs[s] for s in L1_SIGS if s in sigs), None)
                if e is None or l1 is None or not eph_valid(e, tow):
                    continue
                if l1[2] is not None and ok(l1[2]) and l1[2] < a.min_cn0:
                    continue
                l2 = next((sigs[s] for s in L2_SIGS if s in sigs), None)
                if l2 is not None and not a.no_iono_free:
                    pr = (F_L1 ** 2 * l1[0] - F_L2 ** 2 * l2[0]) / (F_L1 ** 2 - F_L2 ** 2)
                    tgd = 0.0                                   # cancels in the iono-free pair
                else:
                    pr, tgd = l1[0], e["tgd"]
                pos, dts, t_tx = sat_at_tx(e, tow, pr)
                vs, dtsdot = sat_velocity(e, t_tx)
                sats.append({"prn": prn, "pos": pos, "prc": pr + C * (dts - tgd),
                             "dop": l1[1], "vs": vs, "dtsdot": dtsdot})

            if len(sats) < 4:
                if time.time() - last_wait > 5:
                    print(f"waiting for ephemeris/observations: {len(sats)}/4 usable satellites "
                          f"({len(eph)} ephemerides held)")
                    last_wait = time.time()
                continue

            sol = solve_epoch(sats, x_prev, a.mask, a.resid_limit, not a.no_trop)
            if sol is None:
                continue
            x, res, el, az, H, wts, rot, used = sol
            x_prev = x
            lat, lon, h = ecef2llh(x[:3])
            vel = solve_velocity(used, x, rot, wts)
            enu = enu_matrix(lat, lon)
            ve, vn, vu = (enu @ vel[:3]) if vel is not None else (float("nan"),) * 3
            drift_ppb = vel[3] / C * 1e9 if vel is not None else float("nan")
            gdop, pdop, hdop, vdop = dops(H, lat, lon)
            rms = float(np.sqrt(np.mean(res ** 2)))
            w.writerow([f"{tow:.3f}", f"{math.degrees(lat):.8f}", f"{math.degrees(lon):.8f}", f"{h:.3f}",
                        f"{ve:.3f}", f"{vn:.3f}", f"{vu:.3f}", f"{math.sqrt(ve**2 + vn**2 + vu**2):.3f}",
                        f"{x[3] / C * 1e9:.1f}", f"{drift_ppb:.3f}", len(used), f"{pdop:.2f}", f"{hdop:.2f}",
                        f"{rms:.2f}", " ".join(str(s['prn']) for s in used)])
            n_epoch += 1
            if n_epoch % a.print_every == 0:
                line = (f"{tow:9.1f} {math.degrees(lat):12.7f} {math.degrees(lon):12.7f} {h:8.1f} "
                        f"{ve:6.2f} {vn:6.2f} {vu:6.2f} {x[3] / C * 1e9:9.1f} {len(used):2d} {pdop:5.2f} {rms:7.2f}")
                if ref_ecef is not None:
                    err = enu @ (x[:3] - ref_ecef)
                    line += f" {err[0]:6.1f} {err[1]:6.1f} {err[2]:6.1f}"
                print(line)
            if n_epoch % 50 == 0:
                out_f.flush()
    except KeyboardInterrupt:
        pass
    finally:
        out_f.close()
        stream.close()
        print(f"\nStopped. {n_epoch} epochs written to {out_path}")


if __name__ == "__main__":
    main()