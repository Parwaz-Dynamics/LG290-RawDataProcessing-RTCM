// LG290P RTCM3 -> GPS L1 PVT on a Teensy.
// UART2 of the module -> Serial1 @ 460800. Decodes 1019 (ephemeris) and 1077 (MSM7), then per epoch:
//   satellite clock / pseudorange / range-rate correction -> receiver position, velocity and clock.
#include <Arduino.h>
#include <math.h>
#include <stdint.h>

// ---------------------------------------------------------------- build options
#define PRINT_PVT         1   // one line per epoch with the receiver solution
#define PRINT_OBS         0   // per-satellite observables of every 1077
#define PRINT_SAT_STATES  0   // satellite ECEF states once per second

static uint8_t rxMem[4096];

// Assemble one complete RTCM frame before validating and dispatching it.
typedef enum { HUNT, RECEIVING, RECEIVED } STATUS;
STATUS status = HUNT;

uint8_t  RTCM_Msg_Buf[1029];   // 3-byte header + up to 1023 payload bytes + 3-byte CRC
uint16_t RTCM_Msg_Idx = 0;
uint16_t RTCM_Msg_Len = 0;     // total frame length in bytes, 0 = not known yet

// ---------------------------------------------------------------- CRC24Q, polynomial 0x1864CFB
static uint32_t crc24q(const uint8_t* d, uint16_t n) {
  uint32_t crc = 0;
  for (uint16_t i = 0; i < n; i++) {
    crc ^= (uint32_t)d[i] << 16;
    for (int b = 0; b < 8; b++) {
      crc <<= 1;
      if (crc & 0x1000000) crc ^= 0x1864CFB;
    }
  }
  return crc & 0xFFFFFF;
}

// ---------------------------------------------------------------- bit readers (RTCM fields are MSB first)
// pos = bit offset from the start of `buf`, len = 1..32 bits. No bounds checking.
uint32_t getbitu(const uint8_t* buf, uint32_t pos, uint8_t len) {
  uint32_t v = 0;
  for (uint8_t i = 0; i < len; i++) {
    uint32_t p = pos + i;
    v = (v << 1) | ((buf[p >> 3] >> (7 - (p & 7))) & 1u);
  }
  return v;
}

int32_t getbits(const uint8_t* buf, uint32_t pos, uint8_t len) {
  uint32_t v = getbitu(buf, pos, len);
  if (len < 32 && (v & (1UL << (len - 1)))) v |= (~0UL) << len;   // sign-extend two's-complement field
  return (int32_t)v;
}

// ---------------------------------------------------------------- ephemeris store
struct Eph {
  bool     valid;
  uint8_t  prn, iode, ura, code_l2, health, l2p, fit;
  uint16_t week, iodc;                       // week is modulo 1024
  double   idot, toc, af2, af1, af0, crs, dn, m0, cuc, ecc, cus, sqrtA,
           toe, cic, omega0, cis, i0, crc_, omega, omegadot, tgd;   // scaled orbit and clock parameters
};
Eph eph[33];                                 // index = PRN 1..32

static uint32_t nEph = 0, nObs = 0, nOther = 0, nBadEph = 0;

// ---------------------------------------------------------------- 1019: GPS ephemeris (488 bits = 61 bytes)
void decode_1019(const uint8_t* p, uint16_t payloadLen) {
  if (payloadLen < 61) return;

  uint32_t pos = 12;                         // skip the 12-bit message number
  auto U = [&](uint8_t n) { uint32_t v = getbitu(p, pos, n); pos += n; return v; };
  auto S = [&](uint8_t n) { int32_t  v = getbits(p, pos, n); pos += n; return v; };

  Eph e;
  e.prn      = U(6);                          // GPS satellite ID, 1..32
  e.week     = U(10);                         // GPS week modulo 1024
  e.ura      = U(4);                          // user range accuracy index
  e.code_l2  = U(2);
  e.idot     = ldexp((double)S(14), -43);     // semicircles/s
  e.iode     = U(8);                          // issue of data, ephemeris
  e.toc      = U(16) * 16.0;                  // clock reference time, seconds
  e.af2      = ldexp((double)S(8),  -55);     // clock drift rate, s/s^2
  e.af1      = ldexp((double)S(16), -43);     // clock drift, s/s
  e.af0      = ldexp((double)S(22), -31);     // clock bias, seconds
  e.iodc     = U(10);                         // issue of data, clock
  e.crs      = ldexp((double)S(16), -5);      // orbit correction, metres
  e.dn       = ldexp((double)S(16), -43);     // mean-motion difference, semicircles/s
  e.m0       = ldexp((double)S(32), -31);     // mean anomaly, semicircles
  e.cuc      = ldexp((double)S(16), -29);     // latitude harmonic correction, radians
  e.ecc      = ldexp((double)U(32), -33);     // eccentricity
  e.cus      = ldexp((double)S(16), -29);     // latitude harmonic correction, radians
  e.sqrtA    = ldexp((double)U(32), -19);     // square root of semi-major axis
  e.toe      = U(16) * 16.0;                  // ephemeris reference time, seconds
  e.cic      = ldexp((double)S(16), -29);     // inclination harmonic correction, radians
  e.omega0   = ldexp((double)S(32), -31);     // longitude of ascending node, semicircles
  e.cis      = ldexp((double)S(16), -29);     // inclination harmonic correction, radians
  e.i0       = ldexp((double)S(32), -31);     // inclination, semicircles
  e.crc_     = ldexp((double)S(16), -5);      // orbit correction, metres
  e.omega    = ldexp((double)S(32), -31);     // argument of perigee, semicircles
  e.omegadot = ldexp((double)S(24), -43);     // node rate, semicircles/s
  e.tgd      = ldexp((double)S(8),  -31);     // group delay, seconds
  e.health   = U(6);
  e.l2p      = U(1);                          // L2 P-code flag
  e.fit      = U(1);                          // fit interval flag
  e.valid    = true;

  // Semicircle angles are kept in RTCM units here; orbit calculations convert them to radians.
  // Sanity: reject obviously corrupt content
  if (e.prn < 1 || e.prn > 32 || e.sqrtA < 5000.0 || e.sqrtA > 5400.0 || e.ecc > 0.1) {
    nBadEph++;
    return;
  }

  Eph& s = eph[e.prn];
  if (!s.valid || s.iode != e.iode || s.toe != e.toe) {     // store only new data
    s = e;
    nEph++;
  }
}

struct Msm7Sat {
  uint8_t roughMs;                 // whole-millisecond rough range; 255 means invalid
  uint16_t roughFrac;              // rough-range fraction in 2^-10 ms units
  int16_t roughRate;               // rough range rate in m/s; -8192 means invalid
};

struct Msm7Cell {
  uint8_t satIndex, sigIndex;      // indices into the epoch's satellite and signal lists
  uint8_t lock, half;              // lock-time indicator and half-cycle ambiguity flag
  uint16_t cnr;                    // C/N0 in 0.0625 dB-Hz units; zero means invalid
  int32_t finePr, fineCp, fineRate; // signed fine pseudorange, phase, and range rate
};

struct Observables {
  double pseudorange; // metres
  double wavelength;  // metres
  double doppler;     // Hz
};

static void reconstructObservables(const Msm7Sat& sat, const Msm7Cell& cell,
                                   double frequencyHz, Observables& obs);

static const char* gpsSignalName(uint8_t signalId) {
  // RTCM GPS signal IDs are one-based bit positions in the signal mask.
  switch (signalId) {
    case 2:  return "1C";
    case 3:  return "1P";
    case 4:  return "1W";
    case 8:  return "2C";
    case 9:  return "2P";
    case 10: return "2W";
    case 15: return "2S";
    case 16: return "2L";
    case 17: return "2X";
    case 22: return "5I";
    case 23: return "5Q";
    case 24: return "5X";
    case 30: return "1S";
    case 31: return "1L";
    case 32: return "1X";
    default: return nullptr;
  }
}

static double gpsSignalFrequencyHz(uint8_t signalId) {
  // Carrier frequencies are shared by all signal codes on the same GPS band.
  switch (signalId) {
    case 2: case 3: case 4: case 30: case 31: case 32:
      return 1575.42e6;
    case 8: case 9: case 10: case 15: case 16: case 17:
      return 1227.60e6;
    case 22: case 23: case 24:
      return 1176.45e6;
    default:
      return 0.0;
  }
}

static void reject_msm7(const char* reason) {
  Serial.print("1077 rejected: ");
  Serial.println(reason);
}

#if PRINT_SAT_STATES
static void printSatelliteStates(uint32_t towMs);
#endif

// One L1 C/A observation collected for the receiver solution.
struct EpochObs { uint8_t prn; Observables obs; };
static EpochObs epochObs[32];
static uint8_t  nEpochObs = 0;
static void processEpoch(double tow, const EpochObs* in, uint8_t n);

// ---------------------------------------------------------------- 1077: GPS MSM7
void decode_msm7(const uint8_t* p, uint16_t payloadLen) {
  if (payloadLen < 22) {
    reject_msm7("truncated header");
    return;
  }

  uint32_t pos = 12;                         // begin after the 12-bit message number
  pos += 12;                                // reference station ID
  uint32_t towMs = getbitu(p, pos, 30); pos += 30; // GPS time of week, milliseconds
  uint8_t multi = getbitu(p, pos, 1); pos += 1;    // 1 means another MSM fragment follows
  pos += 3 + 7 + 2 + 2 + 1 + 3;              // IODS, reserved, clock and smoothing metadata

  // Mask bits are MSB-first: the first set bit names satellite/signal ID 1.
  uint8_t sats[64], sigs[32];
  uint8_t nsat = 0, nsig = 0;
  for (uint8_t i = 0; i < 64; i++) {
    if (getbitu(p, pos + i, 1)) sats[nsat++] = i + 1;
  }
  pos += 64;
  for (uint8_t i = 0; i < 32; i++) {
    if (getbitu(p, pos + i, 1)) sigs[nsig++] = i + 1;
  }
  pos += 32;

  uint16_t cellSlots = (uint16_t)nsat * nsig;
  if (cellSlots > 64) {
    reject_msm7("cell mask exceeds 64 cells");
    return;
  }
  if (169UL + cellSlots > (uint32_t)payloadLen * 8UL) {
    reject_msm7("truncated cell mask");
    return;
  }

  // The cell mask is satellite-major: every signal slot for a satellite is read together.
  Msm7Cell cells[64];
  uint8_t ncell = 0;
  for (uint8_t i = 0; i < nsat; i++) {
    for (uint8_t j = 0; j < nsig; j++) {
      if (getbitu(p, pos++, 1)) {
        Msm7Cell& cell = cells[ncell++];
        cell.satIndex = i;
        cell.sigIndex = j;
      }
    }
  }

  uint32_t expectedBits = 169UL + cellSlots + (uint32_t)nsat * 36UL + (uint32_t)ncell * 80UL;
  if (expectedBits > (uint32_t)payloadLen * 8UL) {
    reject_msm7("truncated data");
    return;
  }

  // MSM stores a complete field for all satellites/cells before the next field begins.
  Msm7Sat satData[64];
  for (uint8_t i = 0; i < nsat; i++) {
    satData[i].roughMs = getbitu(p, pos, 8);
    pos += 8;
  }
  pos += (uint32_t)nsat * 4UL;               // ext_info is reserved/unused for these GPS observations
  for (uint8_t i = 0; i < nsat; i++) {
    satData[i].roughFrac = getbitu(p, pos, 10);
    pos += 10;
  }
  for (uint8_t i = 0; i < nsat; i++) {
    satData[i].roughRate = getbits(p, pos, 14);
    pos += 14;
  }

  for (uint8_t i = 0; i < ncell; i++) {
    cells[i].finePr = getbits(p, pos, 20);
    pos += 20;
  }
  for (uint8_t i = 0; i < ncell; i++) {
    cells[i].fineCp = getbits(p, pos, 24);
    pos += 24;
  }
  for (uint8_t i = 0; i < ncell; i++) {
    cells[i].lock = getbitu(p, pos, 10);
    pos += 10;
  }
  for (uint8_t i = 0; i < ncell; i++) {
    cells[i].half = getbitu(p, pos, 1);
    pos += 1;
  }
  for (uint8_t i = 0; i < ncell; i++) {
    cells[i].cnr = getbitu(p, pos, 10);
    pos += 10;
  }
  for (uint8_t i = 0; i < ncell; i++) {
    cells[i].fineRate = getbits(p, pos, 15);
    pos += 15;
  }

  nObs++;                                    // count a structurally valid 1077 message
  uint8_t skippedInvalid = 0, skippedUnknownSignal = 0;
#if PRINT_OBS
  Serial.print("\n1077 observables, TOW ");
  Serial.print(towMs / 1000.0, 3);
  Serial.println(" s");
  Serial.println("PRN SIG pseudorange[m] wavelength[m] doppler[Hz]");
#endif

  for (uint8_t i = 0; i < ncell; i++) {
    const Msm7Cell& cell = cells[i];
    const Msm7Sat& sat = satData[cell.satIndex];
    if (sat.roughMs == 255 || cell.finePr == -(1L << 19) ||
        sat.roughRate == -8192 || cell.fineRate == -(1L << 14)) {
      skippedInvalid++;
      continue;
    }

    uint8_t signalId = sigs[cell.sigIndex];
    const char* signalName = gpsSignalName(signalId);
    double frequencyHz = gpsSignalFrequencyHz(signalId);
    if (!signalName || frequencyHz == 0.0) {
      skippedUnknownSignal++;
      continue;
    }

    Observables obs;
    reconstructObservables(sat, cell, frequencyHz, obs);

    // Receiver solution input: L1 C/A only for now
    if (signalId == 2 && nEpochObs < 32) {
      epochObs[nEpochObs].prn = sats[cell.satIndex];
      epochObs[nEpochObs].obs = obs;
      nEpochObs++;
    }

#if PRINT_OBS
    Serial.print(sats[cell.satIndex]); Serial.print("   ");
    Serial.print(signalName); Serial.print("   ");
    Serial.print(obs.pseudorange, 3); Serial.print("   ");
    Serial.print(obs.wavelength, 6); Serial.print("   ");
    Serial.println(obs.doppler, 3);
#endif

    // Serial.print(sats[cell.satIndex]); Serial.print("   ");
    // Serial.print(signalName); Serial.print("   ");
    // Serial.print(pseudorange, 3); Serial.print("   ");
    // Serial.print(phase / wavelength, 3); Serial.print("   ");
    // Serial.print(doppler, 2); Serial.print("   ");
    // Serial.print(cell.cnr * 0.0625, 2); Serial.print("   ");
    // Serial.print((double)msm7LockTimeMs(cell.lock) / 1000.0, 3);
    // Serial.print("   ");
    // Serial.println(cell.half);
  }

  if (!multi) {                                // epoch complete: correct observations and solve PVT
    processEpoch(towMs / 1000.0, epochObs, nEpochObs);
    nEpochObs = 0;
  }

  if (skippedInvalid || skippedUnknownSignal) {
    Serial.print("1077 skipped cells: invalid ");
    Serial.print(skippedInvalid);
    Serial.print(", unsupported GPS signal ID ");
    Serial.println(skippedUnknownSignal);
  }

#if PRINT_SAT_STATES
  static uint32_t lastPrintedSecond = UINT32_MAX;
  uint32_t towSecond = towMs / 1000;
  if (!multi && towSecond != lastPrintedSecond) {
    lastPrintedSecond = towSecond;
    printSatelliteStates(towMs);
  }
#endif
}

// ---------------------------------------------------------------- dispatch
void dispatch(const uint8_t* p, uint16_t payloadLen) {
  uint16_t msg = getbitu(p, 0, 12);
  switch (msg) {
    case 1019: decode_1019(p, payloadLen);  break;
    case 1077: decode_msm7(p, payloadLen);  break;
    // Other valid RTCM messages are intentionally ignored by this GPS decoder.
    default:   nOther++;                    break;
  }
}

// ---------------------------------------------- Satellite Position and Velocity
typedef struct {
  double x, y, z;   // ECEF coordinates in metres
  double vx, vy, vz; // ECEF velocity in metres per second
  double E;          // eccentric anomaly, rad (needed for the relativistic term)
} SatPosVel;

#define GPS_MU 3.986005e14          // Earth's universal gravitational parameter, m^3/s^2
#define GPS_OMEGA_E_DOT 7.2921151467e-5 // Earth's rotation rate, rad/s

static const double GPS_PI = 3.14159265358979323846;

static void satposvel(const Eph& e, double gpsTow, SatPosVel& spv) {
  double t_k = gpsTow - e.toe;
  if (t_k > 302400.0) t_k -= 604800.0;
  else if (t_k < -302400.0) t_k += 604800.0;

  double A = e.sqrtA * e.sqrtA;
  double n0 = sqrt(GPS_MU / (A * A * A));
  double n = n0 + e.dn * GPS_PI;
  double M = e.m0 * GPS_PI + n * t_k;

  double E_k = M;
  for (uint8_t i = 0; i < 15; i++) {
    double correction = (E_k - e.ecc * sin(E_k) - M) /
                        (1.0 - e.ecc * cos(E_k));
    E_k -= correction;
    if (fabs(correction) < 1e-13) break;
  }

  spv.E = E_k;

  double v_k = atan2(sqrt(1.0 - e.ecc * e.ecc) * sin(E_k),
                     cos(E_k) - e.ecc);
  double phi_k = v_k + e.omega * GPS_PI;
  double delta_u = e.cus * sin(2.0 * phi_k) + e.cuc * cos(2.0 * phi_k);
  double delta_r = e.crs * sin(2.0 * phi_k) + e.crc_ * cos(2.0 * phi_k);
  double delta_i = e.cis * sin(2.0 * phi_k) + e.cic * cos(2.0 * phi_k);
  double u_k = phi_k + delta_u;
  double r_k = A * (1.0 - e.ecc * cos(E_k)) + delta_r;
  double i_k = e.i0 * GPS_PI + delta_i + e.idot * GPS_PI * t_k;
  double x_k_prime = r_k * cos(u_k);
  double y_k_prime = r_k * sin(u_k);
  double omega_k = e.omega0 * GPS_PI +
                   (e.omegadot * GPS_PI - GPS_OMEGA_E_DOT) * t_k -
                   GPS_OMEGA_E_DOT * e.toe;

  spv.x = x_k_prime * cos(omega_k) - y_k_prime * cos(i_k) * sin(omega_k);
  spv.y = x_k_prime * sin(omega_k) + y_k_prime * cos(i_k) * cos(omega_k);
  spv.z = y_k_prime * sin(i_k);

  // Satellite Velocity

  // Compute the derivative of E_k with respect to time
  double E_k_dot = n / (1.0 - e.ecc * cos(E_k));

  // Compute the derivatives of v_k, phi_k, u_k, r_k, and i_k with respect to time
  double v_k_dot = (sqrt(1.0 - e.ecc * e.ecc) * E_k_dot) /
                 (1.0 - e.ecc * cos(E_k));

  double u_k_dot = v_k_dot + 2.0 * (e.cus * cos(2.0 * phi_k) - e.cuc * sin(2.0 * phi_k)) * v_k_dot;
  double r_k_dot = A * e.ecc * sin(E_k) * E_k_dot + 2.0 * (e.crs * cos(2.0 * phi_k) - e.crc_ * sin(2.0 * phi_k)) * v_k_dot;
  double i_k_dot = e.idot * GPS_PI + 2.0 * (e.cis * cos(2.0 * phi_k) - e.cic * sin(2.0 * phi_k)) * v_k_dot;

  double omega_k_dot = e.omegadot * GPS_PI - GPS_OMEGA_E_DOT;

  // Compute the derivatives of x_k_prime and y_k_prime with respect to time
  double x_k_prime_dot = r_k_dot * cos(u_k) - r_k * sin(u_k) * u_k_dot;
  double y_k_prime_dot = r_k_dot * sin(u_k) + r_k * cos(u_k) * u_k_dot;

  // Compute the derivatives of x, y, and z with respect to time
  
  spv.vx = x_k_prime_dot * cos(omega_k) - x_k_prime * sin(omega_k) * omega_k_dot - y_k_prime_dot * cos(i_k) * sin(omega_k) + y_k_prime * sin(i_k) * i_k_dot * sin(omega_k) - y_k_prime * cos(i_k) * cos(omega_k) * omega_k_dot;
  spv.vy = x_k_prime_dot * sin(omega_k) + x_k_prime * cos(omega_k) * omega_k_dot + y_k_prime_dot * cos(i_k) * cos(omega_k) - y_k_prime * sin(i_k) * i_k_dot * cos(omega_k) - y_k_prime * cos(i_k) * sin(omega_k) * omega_k_dot;
  spv.vz = y_k_prime_dot * sin(i_k) + y_k_prime * cos(i_k) * i_k_dot;
}

// ---------------------------------------------- Step 1/2: satellite clock and observation correction
static const double GPS_C = 299792458.0;
#define GPS_F_REL -4.442807633e-10      // s / sqrt(m)

static double satClockBias(const Eph& e, double t, double E_k) {
  double dt = t - e.toc;
  if (dt > 302400.0) dt -= 604800.0;
  else if (dt < -302400.0) dt += 604800.0;
  double rel = GPS_F_REL * e.ecc * e.sqrtA * sin(E_k);
  return e.af0 + e.af1 * dt + e.af2 * dt * dt + rel;
}

static double satClockDrift(const Eph& e, double t, double E_k) {
  double dt = t - e.toc;
  if (dt > 302400.0) dt -= 604800.0;
  else if (dt < -302400.0) dt += 604800.0;
  double A = e.sqrtA * e.sqrtA;
  double n = sqrt(GPS_MU / (A * A * A)) + e.dn * GPS_PI;
  double E_dot = n / (1.0 - e.ecc * cos(E_k));
  return e.af1 + 2.0 * e.af2 * dt + GPS_F_REL * e.ecc * e.sqrtA * cos(E_k) * E_dot;
}

static void satAtTransmit(const Eph& e, double tow, double pr, SatPosVel& spv, double& dts) {
  double t_tx = tow - pr / GPS_C;
  dts = 0.0;
  for (uint8_t i = 0; i < 3; i++) {
    satposvel(e, t_tx, spv);
    dts = satClockBias(e, t_tx, spv.E);
    t_tx = tow - pr / GPS_C - dts;
  }
  satposvel(e, t_tx, spv);
  dts = satClockBias(e, t_tx, spv.E);
}

static bool ephUsable(const Eph& e, double tow) {
  if (!e.valid || e.health != 0) return false;
  double tk = tow - e.toe;
  if (tk > 302400.0) tk -= 604800.0;
  else if (tk < -302400.0) tk += 604800.0;
  return fabs(tk) <= 14400.0;
}

struct CorrObs {
  uint8_t prn;
  double  pr;                 // corrected pseudorange [m]
  double  rate;               // corrected range rate [m/s]
  double  x, y, z;            // satellite position, ECEF at reception time [m]
  double  vx, vy, vz;         // satellite velocity, same frame [m/s]
};

static bool correctObservation(uint8_t prn, double tow, const Observables& obs, CorrObs& out) {
  const Eph& e = eph[prn];
  if (!ephUsable(e, tow)) return false;

  SatPosVel s;
  double dts;
  satAtTransmit(e, tow, obs.pseudorange, s, dts);

  double t_tx = tow - obs.pseudorange / GPS_C - dts;
  double dtsDot = satClockDrift(e, t_tx, s.E);

  out.prn  = prn;
  out.pr   = obs.pseudorange + GPS_C * (dts - e.tgd);
  out.rate = -obs.wavelength * obs.doppler + GPS_C * dtsDot;

  double th = GPS_OMEGA_E_DOT * (tow - t_tx);
  double cs = cos(th), sn = sin(th);
  out.x  =  s.x  * cs + s.y  * sn;   out.y  = -s.x  * sn + s.y  * cs;   out.z  = s.z;
  out.vx =  s.vx * cs + s.vy * sn;   out.vy = -s.vx * sn + s.vy * cs;   out.vz = s.vz;
  return true;
}

// ---------------------------------------------- Reconstruction of pseudorange, wavelength, and Doppler
static void reconstructObservables(const Msm7Sat& sat, const Msm7Cell& cell,
                                   double frequencyHz, Observables& obs) {
  const double speedOfLight = 299792458.0;
  const double metresPerMs = 299792.458;     // light-travel distance in one millisecond

  double roughMs = sat.roughMs + ldexp((double)sat.roughFrac, -10);
  obs.pseudorange = (roughMs + ldexp((double)cell.finePr, -29)) * metresPerMs;
  obs.wavelength = speedOfLight / frequencyHz;
  double rangeRate = sat.roughRate + cell.fineRate * 1e-4;
  obs.doppler = -rangeRate / obs.wavelength; // positive range rate is receding, hence negative Doppler
}

#if PRINT_SAT_STATES
static void printSatelliteStates(uint32_t towMs) {
  double gpsTow = towMs / 1000.0;
  uint8_t printed = 0;

  Serial.print("\nGPS TOW ");
  Serial.print(gpsTow, 3);
  Serial.println(" s - satellite ECEF state");
  Serial.println("PRN     X[m]       Y[m]       Z[m]      VX[m/s]    VY[m/s]    VZ[m/s]");

  for (uint8_t prn = 1; prn <= 32; prn++) {
    const Eph& e = eph[prn];
    if (!e.valid || e.health != 0) continue;

    SatPosVel state;
    satposvel(e, gpsTow, state);
    Serial.print(prn);
    Serial.print("  ");
    Serial.print(state.x, 3); Serial.print("  ");
    Serial.print(state.y, 3); Serial.print("  ");
    Serial.print(state.z, 3); Serial.print("  ");
    Serial.print(state.vx, 3); Serial.print("  ");
    Serial.print(state.vy, 3); Serial.print("  ");
    Serial.println(state.vz, 3);
    printed++;
  }

  if (printed == 0) {
    Serial.println("No healthy GPS ephemerides available yet.");
  }
}
#endif

// ---------------------------------------------- Step 3: receiver position, velocity and clock
#define PVT_MASK_DEG    5.0     // elevation mask
#define PVT_RESID_LIMIT 50.0    // exclude a satellite whose residual exceeds this, m

struct PVT {
  double x, y, z, clkBias;        // ECEF position [m], receiver clock bias c*dt [m]
  double vx, vy, vz, clkDrift;    // ECEF velocity [m/s], clock drift c*ddt [m/s]
  double lat, lon, h;             // rad, rad, m (WGS-84)
  double ve, vn, vu;              // ENU velocity [m/s]
  double gdop, pdop, hdop, vdop;
  double rms;                     // post-fit pseudorange residual RMS [m]
  uint8_t nsat;
};

struct PvtSat { CorrObs o; double el, az, res, w; };

static void ecef2llh(double x, double y, double z, double& lat, double& lon, double& h) {
  const double a = 6378137.0, f = 1.0 / 298.257223563, e2 = f * (2.0 - f);
  lon = atan2(y, x);
  double p = sqrt(x * x + y * y);
  lat = atan2(z, p * (1.0 - e2));
  h = 0.0;
  for (uint8_t i = 0; i < 6; i++) {
    double N = a / sqrt(1.0 - e2 * sin(lat) * sin(lat));
    h = p / cos(lat) - N;
    lat = atan2(z, p * (1.0 - e2 * N / (N + h)));
  }
}

static void enuMatrix(double lat, double lon, double R[3][3]) {
  double sl = sin(lon), cl = cos(lon), sp = sin(lat), cp = cos(lat);
  R[0][0] = -sl;      R[0][1] = cl;       R[0][2] = 0.0;
  R[1][0] = -sp * cl; R[1][1] = -sp * sl; R[1][2] = cp;
  R[2][0] = cp * cl;  R[2][1] = cp * sl;  R[2][2] = sp;
}

// Saastamoinen troposphere, standard atmosphere, 50 % humidity. el in rad, h in m.
static double tropoDelay(double el, double h) {
  if (h < -100.0 || h > 10000.0 || el <= 0.0) return 0.0;
  double p = 1013.25 * pow(1.0 - 2.2557e-5 * h, 5.2568);
  double t = 15.0 - 6.5e-3 * h + 273.16;
  double e = 0.5 * 6.108 * exp((17.15 * t - 4684.0) / (t - 38.45));
  double z = GPS_PI / 2.0 - fmax(el, 5.0 * GPS_PI / 180.0);
  return 0.002277 / cos(z) * (p + (1255.0 / t + 0.05) * e - tan(z) * tan(z));
}

// 4x4 inverse by Gauss-Jordan with partial pivoting. Returns false if singular.
static bool invert4(const double A[4][4], double Inv[4][4]) {
  double M[4][8];
  for (uint8_t i = 0; i < 4; i++)
    for (uint8_t j = 0; j < 4; j++) { M[i][j] = A[i][j]; M[i][j + 4] = (i == j) ? 1.0 : 0.0; }
  for (uint8_t c = 0; c < 4; c++) {
    uint8_t piv = c;
    for (uint8_t r = c + 1; r < 4; r++) if (fabs(M[r][c]) > fabs(M[piv][c])) piv = r;
    if (fabs(M[piv][c]) < 1e-12) return false;
    if (piv != c) for (uint8_t j = 0; j < 8; j++) { double t = M[c][j]; M[c][j] = M[piv][j]; M[piv][j] = t; }
    double d = M[c][c];
    for (uint8_t j = 0; j < 8; j++) M[c][j] /= d;
    for (uint8_t r = 0; r < 4; r++) {
      if (r == c) continue;
      double f = M[r][c];
      for (uint8_t j = 0; j < 8; j++) M[r][j] -= f * M[c][j];
    }
  }
  for (uint8_t i = 0; i < 4; i++) for (uint8_t j = 0; j < 4; j++) Inv[i][j] = M[i][j + 4];
  return true;
}

// Weighted Gauss-Newton for [x y z c*dt]. Fills el, az, res, w of every satellite.
static bool lsqPosition(PvtSat* s, uint8_t n, double x[4]) {
  for (uint8_t it = 0; it < 15; it++) {
    bool have = (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]) > 1e12;
    double lat = 0, lon = 0, h = 0, R[3][3];
    if (have) { ecef2llh(x[0], x[1], x[2], lat, lon, h); enuMatrix(lat, lon, R); }

    double N[4][4] = {{0}}, g[4] = {0};
    for (uint8_t i = 0; i < n; i++) {
      double dx = s[i].o.x - x[0], dy = s[i].o.y - x[1], dz = s[i].o.z - x[2];
      double rho = sqrt(dx * dx + dy * dy + dz * dz);
      double trop = 0.0;
      s[i].el = 0.0; s[i].az = 0.0; s[i].w = 1.0;
      if (have) {
        double e = R[0][0] * dx + R[0][1] * dy + R[0][2] * dz;
        double nn = R[1][0] * dx + R[1][1] * dy + R[1][2] * dz;
        double u = R[2][0] * dx + R[2][1] * dy + R[2][2] * dz;
        s[i].el = asin(u / rho);
        s[i].az = atan2(e, nn);
        trop = tropoDelay(s[i].el, h);
        double se = sin(fmax(s[i].el, 0.0));
        s[i].w = fmax(se * se, 0.1);
      }
      s[i].res = s[i].o.pr - (rho + trop + x[3]);
      double hrow[4] = {-dx / rho, -dy / rho, -dz / rho, 1.0};
      for (uint8_t a = 0; a < 4; a++) {
        g[a] += s[i].w * hrow[a] * s[i].res;
        for (uint8_t b = 0; b < 4; b++) N[a][b] += s[i].w * hrow[a] * hrow[b];
      }
    }
    double Ninv[4][4];
    if (!invert4(N, Ninv)) return false;
    double d[4];
    for (uint8_t a = 0; a < 4; a++) { d[a] = 0; for (uint8_t b = 0; b < 4; b++) d[a] += Ninv[a][b] * g[b]; }
    for (uint8_t a = 0; a < 4; a++) x[a] += d[a];
    if (sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) < 1e-3) break;
  }
  return true;
}

// Receiver velocity and clock drift from the corrected range rates.
static bool lsqVelocity(const PvtSat* s, uint8_t n, const double x[4], double v[4]) {
  double N[4][4] = {{0}}, g[4] = {0};
  for (uint8_t i = 0; i < n; i++) {
    double dx = s[i].o.x - x[0], dy = s[i].o.y - x[1], dz = s[i].o.z - x[2];
    double rho = sqrt(dx * dx + dy * dy + dz * dz);
    double ux = dx / rho, uy = dy / rho, uz = dz / rho;                 // receiver -> satellite
    double y = s[i].o.rate - (ux * s[i].o.vx + uy * s[i].o.vy + uz * s[i].o.vz);
    double hrow[4] = {-ux, -uy, -uz, 1.0};
    for (uint8_t a = 0; a < 4; a++) {
      g[a] += s[i].w * hrow[a] * y;
      for (uint8_t b = 0; b < 4; b++) N[a][b] += s[i].w * hrow[a] * hrow[b];
    }
  }
  double Ninv[4][4];
  if (!invert4(N, Ninv)) return false;
  for (uint8_t a = 0; a < 4; a++) { v[a] = 0; for (uint8_t b = 0; b < 4; b++) v[a] += Ninv[a][b] * g[b]; }
  return true;
}

static void removeSat(PvtSat* s, uint8_t& n, uint8_t idx) {
  for (uint8_t i = idx; i + 1 < n; i++) s[i] = s[i + 1];
  n--;
}

// Position solve with elevation mask and residual-based exclusion, then velocity and DOPs.
static bool solvePVT(PvtSat* s, uint8_t& n, const double xPrev[4], bool havePrev, PVT& out) {
  double x[4] = {0, 0, 0, 0};
  if (havePrev) for (uint8_t i = 0; i < 4; i++) x[i] = xPrev[i];

  const double maskRad = PVT_MASK_DEG * GPS_PI / 180.0;
  for (uint8_t pass = 0; pass < 8; pass++) {
    if (n < 4) return false;
    if (!lsqPosition(s, n, x)) return false;

    bool have = (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]) > 1e12;
    uint8_t nLow = 0;
    for (uint8_t i = 0; i < n; i++) if (s[i].el < maskRad) nLow++;

    if (have && nLow > 0 && (n - nLow) >= 4) {
      for (int8_t i = n - 1; i >= 0; i--) if (s[i].el < maskRad) removeSat(s, n, i);
      continue;
    }
    if (n > 4) {
      uint8_t worst = 0;
      for (uint8_t i = 1; i < n; i++) if (fabs(s[i].res) > fabs(s[worst].res)) worst = i;
      if (fabs(s[worst].res) > PVT_RESID_LIMIT) { removeSat(s, n, worst); continue; }
    }
    break;
  }

  out.x = x[0]; out.y = x[1]; out.z = x[2]; out.clkBias = x[3];
  ecef2llh(x[0], x[1], x[2], out.lat, out.lon, out.h);

  double v[4] = {0, 0, 0, 0};
  bool vOk = lsqVelocity(s, n, x, v);
  double R[3][3];
  enuMatrix(out.lat, out.lon, R);
  out.vx = v[0]; out.vy = v[1]; out.vz = v[2]; out.clkDrift = v[3];
  out.ve = R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2];
  out.vn = R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2];
  out.vu = R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2];
  if (!vOk) out.ve = out.vn = out.vu = NAN;

  // DOP from the unweighted geometry
  double Nu[4][4] = {{0}}, Q[4][4];
  double sumsq = 0.0;
  for (uint8_t i = 0; i < n; i++) {
    double dx = s[i].o.x - x[0], dy = s[i].o.y - x[1], dz = s[i].o.z - x[2];
    double rho = sqrt(dx * dx + dy * dy + dz * dz);
    double hrow[4] = {-dx / rho, -dy / rho, -dz / rho, 1.0};
    for (uint8_t a = 0; a < 4; a++) for (uint8_t b = 0; b < 4; b++) Nu[a][b] += hrow[a] * hrow[b];
    sumsq += s[i].res * s[i].res;
  }
  out.rms = sqrt(sumsq / n);
  out.nsat = n;
  if (invert4(Nu, Q)) {
    double Qe[3][3];                                    // Q position block rotated to ENU
    for (uint8_t a = 0; a < 3; a++)
      for (uint8_t b = 0; b < 3; b++) {
        Qe[a][b] = 0;
        for (uint8_t k = 0; k < 3; k++) for (uint8_t l = 0; l < 3; l++) Qe[a][b] += R[a][k] * Q[k][l] * R[b][l];
      }
    out.gdop = sqrt(Q[0][0] + Q[1][1] + Q[2][2] + Q[3][3]);
    out.pdop = sqrt(Qe[0][0] + Qe[1][1] + Qe[2][2]);
    out.hdop = sqrt(Qe[0][0] + Qe[1][1]);
    out.vdop = sqrt(Qe[2][2]);
  } else {
    out.gdop = out.pdop = out.hdop = out.vdop = NAN;
  }
  return true;
}

// Called by decode_msm7 once a whole epoch has been collected.
static void processEpoch(double tow, const EpochObs* in, uint8_t n) {
  static double xPrev[4];
  static bool havePrev = false;

  PvtSat s[32];
  uint8_t m = 0;
  for (uint8_t i = 0; i < n && m < 32; i++) {
    CorrObs co;
    if (correctObservation(in[i].prn, tow, in[i].obs, co)) s[m++].o = co;
  }
  if (m < 4) {
    static uint32_t lastWarn = 0;
    if (millis() - lastWarn > 5000) {             // e.g. still waiting for ephemerides
      lastWarn = millis();
      Serial.print("PVT: only "); Serial.print(m); Serial.println(" usable satellites (waiting for ephemeris?)");
    }
    return;
  }

  PVT p;
  if (!solvePVT(s, m, xPrev, havePrev, p)) {
    Serial.println("PVT: solution failed");
    havePrev = false;
    return;
  }
  xPrev[0] = p.x; xPrev[1] = p.y; xPrev[2] = p.z; xPrev[3] = p.clkBias;
  havePrev = true;

#if PRINT_PVT
  Serial.print("PVT TOW "); Serial.print(tow, 3);
  Serial.print("  lat "); Serial.print(p.lat * 180.0 / GPS_PI, 7);
  Serial.print("  lon "); Serial.print(p.lon * 180.0 / GPS_PI, 7);
  Serial.print("  h "); Serial.print(p.h, 2);
  Serial.print("  vENU "); Serial.print(p.ve, 3); Serial.print(" "); Serial.print(p.vn, 3);
  Serial.print(" "); Serial.print(p.vu, 3);
  Serial.print("  clk[ns] "); Serial.print(p.clkBias / GPS_C * 1e9, 1);
  Serial.print("  n "); Serial.print(p.nsat);
  Serial.print("  PDOP "); Serial.print(p.pdop, 2);
  Serial.print("  rms "); Serial.println(p.rms, 2);
#endif
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  Serial.begin(460800);
  Serial1.begin(460800);
  Serial1.addMemoryForRead(rxMem, sizeof(rxMem));
  while (!Serial && millis() < 3000) {}
}

void loop() {
  // Read only until one complete frame is available, then validate it below.
  while (Serial1.available() > 0 && status != RECEIVED) {
    uint8_t b = Serial1.read();

    if (status == HUNT) {
      // RTCM3 frames begin with the preamble byte 0xD3.
      if (b == 0xD3) {
        RTCM_Msg_Buf[0] = b;
        RTCM_Msg_Idx = 1;
        RTCM_Msg_Len = 0;
        status = RECEIVING;
      }
    }
    else if (status == RECEIVING) {
      RTCM_Msg_Buf[RTCM_Msg_Idx++] = b;

      if (RTCM_Msg_Idx == 3) {
        // The six reserved header bits must be zero; the remaining ten bits give payload length.
        if (RTCM_Msg_Buf[1] & 0xFC) {
          status = HUNT;                                   // reserved bits must be 0
        } else {
          RTCM_Msg_Len = 3 + (((RTCM_Msg_Buf[1] & 0x03) << 8) | RTCM_Msg_Buf[2]) + 3;
        }
      }
      else if (RTCM_Msg_Len && RTCM_Msg_Idx == RTCM_Msg_Len) {
        // Frame length includes the 3-byte header and trailing 3-byte CRC.
        status = RECEIVED;
      }
    }
  }

  if (status == RECEIVED) {
    // CRC covers header and payload, but not the three received CRC bytes.
    uint32_t crcCalc = crc24q(RTCM_Msg_Buf, RTCM_Msg_Len - 3);
    uint32_t crcRx   = ((uint32_t)RTCM_Msg_Buf[RTCM_Msg_Len - 3] << 16) |
                       ((uint32_t)RTCM_Msg_Buf[RTCM_Msg_Len - 2] << 8)  |
                        RTCM_Msg_Buf[RTCM_Msg_Len - 1];

    if (crcCalc == crcRx) dispatch(RTCM_Msg_Buf + 3, RTCM_Msg_Len - 6); // decoder sees payload only
    else Serial.println("CRC error");

    // This simple framer drops a bad frame and resumes looking for the next preamble.
    status = HUNT;
  }
}