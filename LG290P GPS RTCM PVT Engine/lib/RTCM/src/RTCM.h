#ifndef RTCM_H
#define RTCM_H

#include <stdint.h>

struct Ephemeris {
  bool valid;
  uint8_t prn, iode, ura, code_l2, health, l2p, fit;
  uint16_t week, iodc;
  double idot, toc, af2, af1, af0, crs, dn, m0, cuc, ecc, cus, sqrtA,
         toe, cic, omega0, cis, i0, crc_, omega, omegadot, tgd;
};

struct RTCMObservable {
  double pseudorange;
  double wavelength;
  double doppler;
};

struct RTCMObservation {
  uint8_t prn;
  RTCMObservable observable;
};

enum RTCMEvent {
  RTCM_EVENT_NONE,
  RTCM_EVENT_EPOCH_READY,
  RTCM_EVENT_CRC_ERROR,
  RTCM_EVENT_MALFORMED
};

class RTCMDecoder {
public:
  RTCMDecoder();

  RTCMEvent processByte(uint8_t byte);
  const char* errorMessage() const;

  Ephemeris ephemerides[33];
  RTCMObservation observations[32];
  uint8_t observationCount;
  double observationTow;

private:
  enum FrameStatus {
    HUNT,
    RECEIVING
  };

  uint8_t frameBuffer[1029];
  uint16_t frameIndex;
  uint16_t frameLength;
  FrameStatus frameStatus;
  bool epochActive;
  const char* lastError;

  RTCMEvent dispatch(const uint8_t* payload, uint16_t payloadLength);
  void decode1019(const uint8_t* payload, uint16_t payloadLength);
  RTCMEvent decode1077(const uint8_t* payload, uint16_t payloadLength);
};

#endif
