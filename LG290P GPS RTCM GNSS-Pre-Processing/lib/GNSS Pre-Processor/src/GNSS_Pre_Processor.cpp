#include "GNSS_Pre_Processor.h"

#include <math.h>

namespace {

const double GPS_MU = 3.986005e14;
const double GPS_OMEGA_E_DOT = 7.2921151467e-5;
const double GPS_C = 299792458.0;
const double GPS_PI = 3.14159265358979323846;
const double GPS_F_REL = -4.442807633e-10;

struct SatelliteState {
  double x, y, z;
  double vx, vy, vz;
  double eccentricAnomaly;
};

double normalizeWeekTime(double time) {
  if (time > 302400.0) return time - 604800.0;
  if (time < -302400.0) return time + 604800.0;
  return time;
}

void calculateOrbitState(const Ephemeris& e,
                         double gpsTow,
                         SatelliteState& state) {
  double t_k = normalizeWeekTime(gpsTow - e.toe);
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
  state.eccentricAnomaly = E_k;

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

  state.x = x_k_prime * cos(omega_k) -
            y_k_prime * cos(i_k) * sin(omega_k);
  state.y = x_k_prime * sin(omega_k) +
            y_k_prime * cos(i_k) * cos(omega_k);
  state.z = y_k_prime * sin(i_k);

  double E_k_dot = n / (1.0 - e.ecc * cos(E_k));
  double v_k_dot = sqrt(1.0 - e.ecc * e.ecc) * E_k_dot /
                   (1.0 - e.ecc * cos(E_k));
  double u_k_dot = v_k_dot +
      2.0 * (e.cus * cos(2.0 * phi_k) - e.cuc * sin(2.0 * phi_k)) * v_k_dot;
  double r_k_dot = A * e.ecc * sin(E_k) * E_k_dot +
      2.0 * (e.crs * cos(2.0 * phi_k) - e.crc_ * sin(2.0 * phi_k)) * v_k_dot;
  double i_k_dot = e.idot * GPS_PI +
      2.0 * (e.cis * cos(2.0 * phi_k) - e.cic * sin(2.0 * phi_k)) * v_k_dot;
  double omega_k_dot = e.omegadot * GPS_PI - GPS_OMEGA_E_DOT;

  double x_k_prime_dot = r_k_dot * cos(u_k) -
                         r_k * sin(u_k) * u_k_dot;
  double y_k_prime_dot = r_k_dot * sin(u_k) +
                         r_k * cos(u_k) * u_k_dot;

  state.vx = x_k_prime_dot * cos(omega_k) -
      x_k_prime * sin(omega_k) * omega_k_dot -
      y_k_prime_dot * cos(i_k) * sin(omega_k) +
      y_k_prime * sin(i_k) * i_k_dot * sin(omega_k) -
      y_k_prime * cos(i_k) * cos(omega_k) * omega_k_dot;
  state.vy = x_k_prime_dot * sin(omega_k) +
      x_k_prime * cos(omega_k) * omega_k_dot +
      y_k_prime_dot * cos(i_k) * cos(omega_k) -
      y_k_prime * sin(i_k) * i_k_dot * cos(omega_k) -
      y_k_prime * cos(i_k) * sin(omega_k) * omega_k_dot;
  state.vz = y_k_prime_dot * sin(i_k) +
             y_k_prime * cos(i_k) * i_k_dot;
}

double satelliteClockBias(const Ephemeris& e,
                          double time,
                          double eccentricAnomaly) {
  double dt = normalizeWeekTime(time - e.toc);
  double relativistic =
      GPS_F_REL * e.ecc * e.sqrtA * sin(eccentricAnomaly);
  return e.af0 + e.af1 * dt + e.af2 * dt * dt + relativistic;
}

double satelliteClockDrift(const Ephemeris& e,
                           double time,
                           double eccentricAnomaly) {
  double dt = normalizeWeekTime(time - e.toc);
  double A = e.sqrtA * e.sqrtA;
  double n = sqrt(GPS_MU / (A * A * A)) + e.dn * GPS_PI;
  double E_dot = n / (1.0 - e.ecc * cos(eccentricAnomaly));
  return e.af1 + 2.0 * e.af2 * dt +
         GPS_F_REL * e.ecc * e.sqrtA * cos(eccentricAnomaly) * E_dot;
}

void satelliteAtTransmitTime(const Ephemeris& e,
                             double gpsTow,
                             double pseudorange,
                             SatelliteState& state,
                             double& clockBias) {
  double transmitTow = gpsTow - pseudorange / GPS_C;
  clockBias = 0.0;
  for (uint8_t i = 0; i < 3; i++) {
    calculateOrbitState(e, transmitTow, state);
    clockBias = satelliteClockBias(e, transmitTow, state.eccentricAnomaly);
    transmitTow = gpsTow - pseudorange / GPS_C - clockBias;
  }
  calculateOrbitState(e, transmitTow, state);
  clockBias = satelliteClockBias(e, transmitTow, state.eccentricAnomaly);
}

bool ephemerisUsable(const Ephemeris& e, double gpsTow) {
  if (!e.valid || e.health != 0) return false;
  return fabs(normalizeWeekTime(gpsTow - e.toe)) <= 14400.0;
}

bool correctObservation(const Ephemeris& e,
                        double gpsTow,
                        const RTCMObservable& observation,
                        uint8_t prn,
                        GNSSProcessedObservation& output) {
  if (!ephemerisUsable(e, gpsTow)) return false;

  SatelliteState state;
  double clockBias;
  satelliteAtTransmitTime(e, gpsTow, observation.pseudorange, state, clockBias);

  double transmitTow =
      gpsTow - observation.pseudorange / GPS_C - clockBias;
  double clockDrift = satelliteClockDrift(
      e, transmitTow, state.eccentricAnomaly);

  output.prn = prn;
  output.pseudorange =
      observation.pseudorange + GPS_C * (clockBias - e.tgd);
  output.rangeRate =
      -observation.wavelength * observation.doppler + GPS_C * clockDrift;

  double earthRotation = GPS_OMEGA_E_DOT * (gpsTow - transmitTow);
  double cosine = cos(earthRotation);
  double sine = sin(earthRotation);
  output.x = state.x * cosine + state.y * sine;
  output.y = -state.x * sine + state.y * cosine;
  output.z = state.z;
  output.vx = state.vx * cosine + state.vy * sine;
  output.vy = -state.vx * sine + state.vy * cosine;
  output.vz = state.vz;
  return true;
}

}  // namespace

void GNSSPreProcessor::processEpoch(
    const Ephemeris* ephemerides,
    double gpsTow,
    const RTCMObservation* observations,
    uint8_t observationCount,
    GNSSProcessedEpoch& output) const {
  output.gpsTow = gpsTow;
  output.observationCount = 0;
  for (uint8_t i = 0;
       i < observationCount &&
       output.observationCount < GNSS_MAX_PROCESSED_OBSERVATIONS;
       i++) {
    uint8_t prn = observations[i].prn;
    if (prn < 1 || prn > 32) continue;
    if (correctObservation(ephemerides[prn], gpsTow,
                           observations[i].observable, prn,
                           output.observations[output.observationCount])) {
      output.observationCount++;
    }
  }
}

bool GNSSPreProcessor::calculateSatelliteState(
    const Ephemeris& ephemeris,
    double gpsTow,
    GNSSSatelliteState& output) const {
  if (!ephemeris.valid || ephemeris.health != 0) return false;
  SatelliteState state;
  calculateOrbitState(ephemeris, gpsTow, state);
  output.x = state.x;
  output.y = state.y;
  output.z = state.z;
  output.vx = state.vx;
  output.vy = state.vy;
  output.vz = state.vz;
  return true;
}
