#include "PVT_Finder.h"

#include <math.h>

namespace {

const double GPS_PI = 3.14159265358979323846;
const double PVT_MASK_DEG = 5.0;
const double PVT_RESID_LIMIT = 50.0;

struct PvtSat {
  GNSSProcessedObservation observation;
  double elevation, azimuth, residual, weight;
};

void ecef2llh(double x, double y, double z,
              double& lat, double& lon, double& h) {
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

void enuMatrix(double lat, double lon, double R[3][3]) {
  double sl = sin(lon), cl = cos(lon), sp = sin(lat), cp = cos(lat);
  R[0][0] = -sl;      R[0][1] = cl;       R[0][2] = 0.0;
  R[1][0] = -sp * cl; R[1][1] = -sp * sl; R[1][2] = cp;
  R[2][0] = cp * cl;  R[2][1] = cp * sl;  R[2][2] = sp;
}

double tropoDelay(double el, double h) {
  if (h < -100.0 || h > 10000.0 || el <= 0.0) return 0.0;
  double p = 1013.25 * pow(1.0 - 2.2557e-5 * h, 5.2568);
  double t = 15.0 - 6.5e-3 * h + 273.16;
  double e = 0.5 * 6.108 * exp((17.15 * t - 4684.0) / (t - 38.45));
  double z = GPS_PI / 2.0 - fmax(el, 5.0 * GPS_PI / 180.0);
  return 0.002277 / cos(z) * (p + (1255.0 / t + 0.05) * e - tan(z) * tan(z));
}

bool invert4(const double A[4][4], double Inv[4][4]) {
  double M[4][8];
  for (uint8_t i = 0; i < 4; i++)
    for (uint8_t j = 0; j < 4; j++) {
      M[i][j] = A[i][j];
      M[i][j + 4] = (i == j) ? 1.0 : 0.0;
    }
  for (uint8_t c = 0; c < 4; c++) {
    uint8_t piv = c;
    for (uint8_t r = c + 1; r < 4; r++)
      if (fabs(M[r][c]) > fabs(M[piv][c])) piv = r;
    if (fabs(M[piv][c]) < 1e-12) return false;
    if (piv != c)
      for (uint8_t j = 0; j < 8; j++) {
        double t = M[c][j]; M[c][j] = M[piv][j]; M[piv][j] = t;
      }
    double d = M[c][c];
    for (uint8_t j = 0; j < 8; j++) M[c][j] /= d;
    for (uint8_t r = 0; r < 4; r++) {
      if (r == c) continue;
      double f = M[r][c];
      for (uint8_t j = 0; j < 8; j++) M[r][j] -= f * M[c][j];
    }
  }
  for (uint8_t i = 0; i < 4; i++)
    for (uint8_t j = 0; j < 4; j++) Inv[i][j] = M[i][j + 4];
  return true;
}

bool lsqPosition(PvtSat* satellites, uint8_t count, double x[4]) {
  for (uint8_t it = 0; it < 15; it++) {
    bool have = (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]) > 1e12;
    double lat = 0, lon = 0, h = 0, R[3][3];
    if (have) {
      ecef2llh(x[0], x[1], x[2], lat, lon, h);
      enuMatrix(lat, lon, R);
    }

    double N[4][4] = {{0}}, g[4] = {0};
    for (uint8_t i = 0; i < count; i++) {
      double dx = satellites[i].observation.x - x[0];
      double dy = satellites[i].observation.y - x[1];
      double dz = satellites[i].observation.z - x[2];
      double rho = sqrt(dx * dx + dy * dy + dz * dz);
      double trop = 0.0;
      satellites[i].elevation = 0.0;
      satellites[i].azimuth = 0.0;
      satellites[i].weight = 1.0;
      if (have) {
        double e = R[0][0] * dx + R[0][1] * dy + R[0][2] * dz;
        double nn = R[1][0] * dx + R[1][1] * dy + R[1][2] * dz;
        double u = R[2][0] * dx + R[2][1] * dy + R[2][2] * dz;
        satellites[i].elevation = asin(u / rho);
        satellites[i].azimuth = atan2(e, nn);
        trop = tropoDelay(satellites[i].elevation, h);
        double se = sin(fmax(satellites[i].elevation, 0.0));
        satellites[i].weight = fmax(se * se, 0.1);
      }
      satellites[i].residual =
          satellites[i].observation.pseudorange - (rho + trop + x[3]);
      double hrow[4] = {-dx / rho, -dy / rho, -dz / rho, 1.0};
      for (uint8_t a = 0; a < 4; a++) {
        g[a] += satellites[i].weight * hrow[a] * satellites[i].residual;
        for (uint8_t b = 0; b < 4; b++)
          N[a][b] += satellites[i].weight * hrow[a] * hrow[b];
      }
    }
    double Ninv[4][4];
    if (!invert4(N, Ninv)) return false;
    double d[4];
    for (uint8_t a = 0; a < 4; a++) {
      d[a] = 0;
      for (uint8_t b = 0; b < 4; b++) d[a] += Ninv[a][b] * g[b];
    }
    for (uint8_t a = 0; a < 4; a++) x[a] += d[a];
    if (sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) < 1e-3) break;
  }
  return true;
}

bool lsqVelocity(const PvtSat* satellites, uint8_t count,
                 const double x[4], double v[4]) {
  double N[4][4] = {{0}}, g[4] = {0};
  for (uint8_t i = 0; i < count; i++) {
    double dx = satellites[i].observation.x - x[0];
    double dy = satellites[i].observation.y - x[1];
    double dz = satellites[i].observation.z - x[2];
    double rho = sqrt(dx * dx + dy * dy + dz * dz);
    double ux = dx / rho, uy = dy / rho, uz = dz / rho;
    double y = satellites[i].observation.rangeRate -
        (ux * satellites[i].observation.vx +
         uy * satellites[i].observation.vy +
         uz * satellites[i].observation.vz);
    double hrow[4] = {-ux, -uy, -uz, 1.0};
    for (uint8_t a = 0; a < 4; a++) {
      g[a] += satellites[i].weight * hrow[a] * y;
      for (uint8_t b = 0; b < 4; b++)
        N[a][b] += satellites[i].weight * hrow[a] * hrow[b];
    }
  }
  double Ninv[4][4];
  if (!invert4(N, Ninv)) return false;
  for (uint8_t a = 0; a < 4; a++) {
    v[a] = 0;
    for (uint8_t b = 0; b < 4; b++) v[a] += Ninv[a][b] * g[b];
  }
  return true;
}

void removeSat(PvtSat* satellites, uint8_t& count, uint8_t index) {
  for (uint8_t i = index; i + 1 < count; i++) satellites[i] = satellites[i + 1];
  count--;
}

bool solvePVT(PvtSat* satellites, uint8_t& count,
              const double previous[4], bool havePrevious, PVTResult& out) {
  double x[4] = {0, 0, 0, 0};
  if (havePrevious)
    for (uint8_t i = 0; i < 4; i++) x[i] = previous[i];

  const double maskRad = PVT_MASK_DEG * GPS_PI / 180.0;
  for (uint8_t pass = 0; pass < 8; pass++) {
    if (count < 4 || !lsqPosition(satellites, count, x)) return false;

    bool have = (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]) > 1e12;
    uint8_t nLow = 0;
    for (uint8_t i = 0; i < count; i++)
      if (satellites[i].elevation < maskRad) nLow++;

    if (have && nLow > 0 && (count - nLow) >= 4) {
      for (int8_t i = count - 1; i >= 0; i--)
        if (satellites[i].elevation < maskRad) removeSat(satellites, count, i);
      continue;
    }
    if (count > 4) {
      uint8_t worst = 0;
      for (uint8_t i = 1; i < count; i++)
        if (fabs(satellites[i].residual) > fabs(satellites[worst].residual))
          worst = i;
      if (fabs(satellites[worst].residual) > PVT_RESID_LIMIT) {
        removeSat(satellites, count, worst);
        continue;
      }
    }
    break;
  }

  out.x = x[0]; out.y = x[1]; out.z = x[2]; out.clkBias = x[3];
  ecef2llh(x[0], x[1], x[2], out.lat, out.lon, out.h);

  double v[4] = {0, 0, 0, 0};
  bool vOk = lsqVelocity(satellites, count, x, v);
  double R[3][3];
  enuMatrix(out.lat, out.lon, R);
  out.vx = v[0]; out.vy = v[1]; out.vz = v[2]; out.clkDrift = v[3];
  out.ve = R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2];
  out.vn = R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2];
  out.vu = R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2];
  if (!vOk) out.ve = out.vn = out.vu = NAN;

  double Nu[4][4] = {{0}}, Q[4][4];
  double sumsq = 0.0;
  for (uint8_t i = 0; i < count; i++) {
    double dx = satellites[i].observation.x - x[0];
    double dy = satellites[i].observation.y - x[1];
    double dz = satellites[i].observation.z - x[2];
    double rho = sqrt(dx * dx + dy * dy + dz * dz);
    double hrow[4] = {-dx / rho, -dy / rho, -dz / rho, 1.0};
    for (uint8_t a = 0; a < 4; a++)
      for (uint8_t b = 0; b < 4; b++) Nu[a][b] += hrow[a] * hrow[b];
    sumsq += satellites[i].residual * satellites[i].residual;
  }
  out.rms = sqrt(sumsq / count);
  out.nsat = count;
  if (invert4(Nu, Q)) {
    double Qe[3][3];
    for (uint8_t a = 0; a < 3; a++)
      for (uint8_t b = 0; b < 3; b++) {
        Qe[a][b] = 0;
        for (uint8_t k = 0; k < 3; k++)
          for (uint8_t l = 0; l < 3; l++)
            Qe[a][b] += R[a][k] * Q[k][l] * R[b][l];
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

}  // namespace

bool PVTFinder::solve(const GNSSProcessedObservation* observations,
                      uint8_t observationCount,
                      PVTResult& output) {
  if (!observations || observationCount < 4 ||
      observationCount > GNSS_MAX_PROCESSED_OBSERVATIONS) {
    return false;
  }

  PvtSat satellites[GNSS_MAX_PROCESSED_OBSERVATIONS];
  for (uint8_t i = 0; i < observationCount; i++)
    satellites[i].observation = observations[i];

  uint8_t count = observationCount;
  if (!solvePVT(satellites, count, previousPosition_,
                havePreviousPosition_, output)) {
    havePreviousPosition_ = false;
    return false;
  }

  previousPosition_[0] = output.x;
  previousPosition_[1] = output.y;
  previousPosition_[2] = output.z;
  previousPosition_[3] = output.clkBias;
  havePreviousPosition_ = true;
  return true;
}
