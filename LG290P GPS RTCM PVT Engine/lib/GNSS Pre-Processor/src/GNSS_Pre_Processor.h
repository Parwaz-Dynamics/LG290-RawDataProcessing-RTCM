#ifndef GNSS_PRE_PROCESSOR_H
#define GNSS_PRE_PROCESSOR_H

#include <stdint.h>
#include <RTCM.h>

static const uint8_t GNSS_MAX_PROCESSED_OBSERVATIONS = 32;

struct GNSSSatelliteState {
  double x, y, z;       // ECEF position at the requested GPS time [m]
  double vx, vy, vz;    // ECEF velocity [m/s]
};

struct GNSSProcessedObservation {
  uint8_t prn;
  double pseudorange;   // satellite-clock and group-delay corrected [m]
  double rangeRate;     // satellite-clock corrected [m/s]
  double x, y, z;       // satellite ECEF position at reception time [m]
  double vx, vy, vz;    // satellite ECEF velocity at reception time [m/s]
};

struct GNSSProcessedEpoch {
  double gpsTow;
  uint8_t observationCount;
  GNSSProcessedObservation observations[GNSS_MAX_PROCESSED_OBSERVATIONS];
};

class GNSSPreProcessor {
public:
  void processEpoch(const Ephemeris* ephemerides,
                    double gpsTow,
                    const RTCMObservation* observations,
                    uint8_t observationCount,
                    GNSSProcessedEpoch& output) const;

  bool calculateSatelliteState(const Ephemeris& ephemeris,
                               double gpsTow,
                               GNSSSatelliteState& output) const;
};

#endif
