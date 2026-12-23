#ifndef PVT_FINDER_H
#define PVT_FINDER_H

#include <stdint.h>
#include <GNSS_Pre_Processor.h>

struct PVTResult {
  double x, y, z, clkBias;        // ECEF position [m], receiver clock bias c*dt [m]
  double vx, vy, vz, clkDrift;    // ECEF velocity [m/s], clock drift c*ddt [m/s]
  double lat, lon, h;             // rad, rad, m (WGS-84)
  double ve, vn, vu;              // ENU velocity [m/s]
  double gdop, pdop, hdop, vdop;
  double rms;                     // post-fit pseudorange residual RMS [m]
  uint8_t nsat;
};

class PVTFinder {
public:
  bool solve(const GNSSProcessedObservation* observations,
             uint8_t observationCount,
             PVTResult& output);

private:
  double previousPosition_[4] = {0.0, 0.0, 0.0, 0.0};
  bool havePreviousPosition_ = false;
};

#endif
