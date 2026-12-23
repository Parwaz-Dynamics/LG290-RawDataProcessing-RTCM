// LG290P RTCM3 -> GPS L1 PVT on a Teensy.
// UART2 of the module -> Serial1 @ 460800. Decodes 1019 (ephemeris) and 1077 (MSM7), then per epoch:
//   satellite clock / pseudorange / range-rate correction -> receiver position, velocity and clock.
#include <Arduino.h>
#include <math.h>
#include <stdint.h>
#include <RTCM.h>
#include <GNSS_Pre_Processor.h>
#include <PVT_Finder.h>

// ---------------------------------------------------------------- build options
#define PRINT_PVT         0   // one line per epoch with the receiver solution
#define PRINT_PROCESSED_EPOCH 1 // corrected measurements and satellite states as CSV

static uint8_t rxMem[4096];
static RTCMDecoder rtcm;
static GNSSPreProcessor gnssPreProcessor;
static PVTFinder pvtFinder;
static const double GPS_C = 299792458.0;
static const double GPS_PI = 3.14159265358979323846;

#if PRINT_PROCESSED_EPOCH
static void printProcessedEpoch(const GNSSProcessedEpoch& epoch) {
  Serial.print(epoch.gpsTow, 3); Serial.print(",");
  Serial.println(epoch.observationCount);

  for (uint8_t i = 0; i < epoch.observationCount; i++) {
    const GNSSProcessedObservation& observation = epoch.observations[i];
    Serial.print(observation.prn); Serial.print(",");
    Serial.print(observation.pseudorange, 3); Serial.print(",");
    Serial.print(observation.rangeRate, 4); Serial.print(",");
    Serial.print(observation.x, 3); Serial.print(",");
    Serial.print(observation.y, 3); Serial.print(",");
    Serial.print(observation.z, 3); Serial.print(",");
    Serial.print(observation.vx, 4); Serial.print(",");
    Serial.print(observation.vy, 4); Serial.print(",");
    Serial.println(observation.vz, 4);
  }
}
#endif

// Called when the RTCM library completes an observation epoch.
static void processEpoch(double tow, const RTCMObservation* in, uint8_t n) {
  GNSSProcessedEpoch processedEpoch;
  gnssPreProcessor.processEpoch(rtcm.ephemerides, tow, in, n, processedEpoch);
#if PRINT_PROCESSED_EPOCH
  printProcessedEpoch(processedEpoch);
#endif
  uint8_t m = processedEpoch.observationCount;
  if (m < 4) {
    static uint32_t lastWarn = 0;
    if (millis() - lastWarn > 5000) {             // e.g. still waiting for ephemerides
      lastWarn = millis();
      Serial.print("PVT: only "); Serial.print(m); Serial.println(" usable satellites (waiting for ephemeris?)");
    }
    return;
  }

  PVTResult p;
  if (!pvtFinder.solve(processedEpoch.observations, m, p)) {
    Serial.println("PVT: solution failed");
    return;
  }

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
  while (Serial1.available() > 0) {
    RTCMEvent event = rtcm.processByte((uint8_t)Serial1.read());
    if (event == RTCM_EVENT_EPOCH_READY) {
      processEpoch(rtcm.observationTow, rtcm.observations, rtcm.observationCount);
    } else if (event == RTCM_EVENT_CRC_ERROR) {
      Serial.println(rtcm.errorMessage());
    } else if (event == RTCM_EVENT_MALFORMED) {
      Serial.print("1077 rejected: ");
      Serial.println(rtcm.errorMessage());
    }
  }
}
