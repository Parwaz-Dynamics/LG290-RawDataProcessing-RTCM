#include "RTCM.h"

#include <math.h>
#include <string.h>

namespace {

uint32_t crc24q(const uint8_t* data, uint16_t length) {
  uint32_t crc = 0;
  for (uint16_t i = 0; i < length; i++) {
    crc ^= (uint32_t)data[i] << 16;
    for (uint8_t bit = 0; bit < 8; bit++) {
      crc <<= 1;
      if (crc & 0x1000000) crc ^= 0x1864CFB;
    }
  }
  return crc & 0xFFFFFF;
}

uint32_t getbitu(const uint8_t* buffer, uint32_t position, uint8_t length) {
  uint32_t value = 0;
  for (uint8_t i = 0; i < length; i++) {
    uint32_t bitPosition = position + i;
    value = (value << 1) |
            ((buffer[bitPosition >> 3] >> (7 - (bitPosition & 7))) & 1u);
  }
  return value;
}

int32_t getbits(const uint8_t* buffer, uint32_t position, uint8_t length) {
  uint32_t value = getbitu(buffer, position, length);
  if (length < 32 && (value & (1UL << (length - 1)))) {
    value |= (~0UL) << length;
  }
  return (int32_t)value;
}

struct Msm7Satellite {
  uint8_t roughMilliseconds;
  uint16_t roughFraction;
  int16_t roughRate;
};

struct Msm7Cell {
  uint8_t satelliteIndex, signalIndex;
  uint8_t lock, half;
  uint16_t cnr;
  int32_t finePseudorange, finePhase, fineRate;
};

const char* gpsSignalName(uint8_t signalId) {
  switch (signalId) {
    case 2: return "1C";
    case 3: return "1P";
    case 4: return "1W";
    case 8: return "2C";
    case 9: return "2P";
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
    default: return 0;
  }
}

double gpsSignalFrequencyHz(uint8_t signalId) {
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

RTCMObservable reconstructObservables(const Msm7Satellite& satellite,
                                      const Msm7Cell& cell,
                                      double frequencyHz) {
  const double speedOfLight = 299792458.0;
  const double metresPerMillisecond = 299792.458;
  RTCMObservable observable;
  double roughMilliseconds = satellite.roughMilliseconds +
      ldexp((double)satellite.roughFraction, -10);
  observable.pseudorange =
      (roughMilliseconds + ldexp((double)cell.finePseudorange, -29)) *
      metresPerMillisecond;
  observable.wavelength = speedOfLight / frequencyHz;
  double rangeRate = satellite.roughRate + cell.fineRate * 1e-4;
  observable.doppler = -rangeRate / observable.wavelength;
  return observable;
}

} // namespace

RTCMDecoder::RTCMDecoder()
    : observationCount(0),
      observationTow(0.0),
      frameIndex(0),
      frameLength(0),
      frameStatus(HUNT),
      epochActive(false),
      lastError(0) {
  memset(ephemerides, 0, sizeof(ephemerides));
  memset(observations, 0, sizeof(observations));
  memset(frameBuffer, 0, sizeof(frameBuffer));
}

const char* RTCMDecoder::errorMessage() const {
  return lastError;
}

RTCMEvent RTCMDecoder::processByte(uint8_t byte) {
  lastError = 0;

  if (frameStatus == HUNT) {
    if (byte == 0xD3) {
      frameBuffer[0] = byte;
      frameIndex = 1;
      frameLength = 0;
      frameStatus = RECEIVING;
    }
    return RTCM_EVENT_NONE;
  }

  if (frameIndex >= sizeof(frameBuffer)) {
    frameStatus = HUNT;
    frameIndex = 0;
    frameLength = 0;
    lastError = "frame exceeds buffer capacity";
    return RTCM_EVENT_MALFORMED;
  }
  frameBuffer[frameIndex++] = byte;

  if (frameIndex == 3) {
    if (frameBuffer[1] & 0xFC) {
      frameStatus = HUNT;
      frameIndex = 0;
      return RTCM_EVENT_NONE;
    }
    frameLength = 3 +
        (((frameBuffer[1] & 0x03) << 8) | frameBuffer[2]) + 3;
    return RTCM_EVENT_NONE;
  }

  if (!frameLength || frameIndex != frameLength) {
    return RTCM_EVENT_NONE;
  }

  frameStatus = HUNT;
  frameIndex = 0;
  uint32_t calculatedCrc = crc24q(frameBuffer, frameLength - 3);
  uint32_t receivedCrc =
      ((uint32_t)frameBuffer[frameLength - 3] << 16) |
      ((uint32_t)frameBuffer[frameLength - 2] << 8) |
      frameBuffer[frameLength - 1];
  if (calculatedCrc != receivedCrc) {
    lastError = "CRC error";
    return RTCM_EVENT_CRC_ERROR;
  }

  return dispatch(frameBuffer + 3, frameLength - 6);
}

RTCMEvent RTCMDecoder::dispatch(const uint8_t* payload,
                                uint16_t payloadLength) {
  if (payloadLength < 2) return RTCM_EVENT_NONE;
  uint16_t messageNumber = getbitu(payload, 0, 12);
  switch (messageNumber) {
    case 1019:
      decode1019(payload, payloadLength);
      break;
    case 1077:
      return decode1077(payload, payloadLength);
    default:
      break;
  }
  return RTCM_EVENT_NONE;
}

void RTCMDecoder::decode1019(const uint8_t* payload,
                             uint16_t payloadLength) {
  if (payloadLength < 61) return;

  uint32_t position = 12;
  auto readUnsigned = [&](uint8_t length) {
    uint32_t value = getbitu(payload, position, length);
    position += length;
    return value;
  };
  auto readSigned = [&](uint8_t length) {
    int32_t value = getbits(payload, position, length);
    position += length;
    return value;
  };

  Ephemeris ephemeris;
  ephemeris.prn = readUnsigned(6);
  ephemeris.week = readUnsigned(10);
  ephemeris.ura = readUnsigned(4);
  ephemeris.code_l2 = readUnsigned(2);
  ephemeris.idot = ldexp((double)readSigned(14), -43);
  ephemeris.iode = readUnsigned(8);
  ephemeris.toc = readUnsigned(16) * 16.0;
  ephemeris.af2 = ldexp((double)readSigned(8), -55);
  ephemeris.af1 = ldexp((double)readSigned(16), -43);
  ephemeris.af0 = ldexp((double)readSigned(22), -31);
  ephemeris.iodc = readUnsigned(10);
  ephemeris.crs = ldexp((double)readSigned(16), -5);
  ephemeris.dn = ldexp((double)readSigned(16), -43);
  ephemeris.m0 = ldexp((double)readSigned(32), -31);
  ephemeris.cuc = ldexp((double)readSigned(16), -29);
  ephemeris.ecc = ldexp((double)readUnsigned(32), -33);
  ephemeris.cus = ldexp((double)readSigned(16), -29);
  ephemeris.sqrtA = ldexp((double)readUnsigned(32), -19);
  ephemeris.toe = readUnsigned(16) * 16.0;
  ephemeris.cic = ldexp((double)readSigned(16), -29);
  ephemeris.omega0 = ldexp((double)readSigned(32), -31);
  ephemeris.cis = ldexp((double)readSigned(16), -29);
  ephemeris.i0 = ldexp((double)readSigned(32), -31);
  ephemeris.crc_ = ldexp((double)readSigned(16), -5);
  ephemeris.omega = ldexp((double)readSigned(32), -31);
  ephemeris.omegadot = ldexp((double)readSigned(24), -43);
  ephemeris.tgd = ldexp((double)readSigned(8), -31);
  ephemeris.health = readUnsigned(6);
  ephemeris.l2p = readUnsigned(1);
  ephemeris.fit = readUnsigned(1);
  ephemeris.valid = true;

  if (ephemeris.prn < 1 || ephemeris.prn > 32 ||
      ephemeris.sqrtA < 5000.0 || ephemeris.sqrtA > 5400.0 ||
      ephemeris.ecc > 0.1) {
    return;
  }

  Ephemeris& stored = ephemerides[ephemeris.prn];
  if (!stored.valid || stored.iode != ephemeris.iode ||
      stored.toe != ephemeris.toe) {
    stored = ephemeris;
  }
}

RTCMEvent RTCMDecoder::decode1077(const uint8_t* payload,
                                  uint16_t payloadLength) {
  if (payloadLength < 22) {
    lastError = "truncated header";
    return RTCM_EVENT_MALFORMED;
  }

  uint32_t position = 12 + 12;
  uint32_t towMilliseconds = getbitu(payload, position, 30);
  position += 30;
  uint8_t multipleMessage = getbitu(payload, position++, 1);
  position += 3 + 7 + 2 + 2 + 1 + 3;

  uint8_t satellites[64], signals[32];
  uint8_t satelliteCount = 0, signalCount = 0;
  for (uint8_t i = 0; i < 64; i++) {
    if (getbitu(payload, position + i, 1)) satellites[satelliteCount++] = i + 1;
  }
  position += 64;
  for (uint8_t i = 0; i < 32; i++) {
    if (getbitu(payload, position + i, 1)) signals[signalCount++] = i + 1;
  }
  position += 32;

  uint16_t cellSlots = (uint16_t)satelliteCount * signalCount;
  if (cellSlots > 64) {
    lastError = "cell mask exceeds 64 cells";
    return RTCM_EVENT_MALFORMED;
  }
  if (169UL + cellSlots > (uint32_t)payloadLength * 8UL) {
    lastError = "truncated cell mask";
    return RTCM_EVENT_MALFORMED;
  }

  Msm7Cell cells[64];
  uint8_t cellCount = 0;
  for (uint8_t i = 0; i < satelliteCount; i++) {
    for (uint8_t j = 0; j < signalCount; j++) {
      if (getbitu(payload, position++, 1)) {
        Msm7Cell& cell = cells[cellCount++];
        cell.satelliteIndex = i;
        cell.signalIndex = j;
      }
    }
  }

  uint32_t expectedBits = 169UL + cellSlots +
      (uint32_t)satelliteCount * 36UL + (uint32_t)cellCount * 80UL;
  if (expectedBits > (uint32_t)payloadLength * 8UL) {
    lastError = "truncated data";
    return RTCM_EVENT_MALFORMED;
  }

  Msm7Satellite satelliteData[64];
  for (uint8_t i = 0; i < satelliteCount; i++) {
    satelliteData[i].roughMilliseconds = getbitu(payload, position, 8);
    position += 8;
  }
  position += (uint32_t)satelliteCount * 4UL;
  for (uint8_t i = 0; i < satelliteCount; i++) {
    satelliteData[i].roughFraction = getbitu(payload, position, 10);
    position += 10;
  }
  for (uint8_t i = 0; i < satelliteCount; i++) {
    satelliteData[i].roughRate = getbits(payload, position, 14);
    position += 14;
  }

  for (uint8_t i = 0; i < cellCount; i++) {
    cells[i].finePseudorange = getbits(payload, position, 20);
    position += 20;
  }
  for (uint8_t i = 0; i < cellCount; i++) {
    cells[i].finePhase = getbits(payload, position, 24);
    position += 24;
  }
  for (uint8_t i = 0; i < cellCount; i++) {
    cells[i].lock = getbitu(payload, position, 10);
    position += 10;
  }
  for (uint8_t i = 0; i < cellCount; i++) {
    cells[i].half = getbitu(payload, position++, 1);
  }
  for (uint8_t i = 0; i < cellCount; i++) {
    cells[i].cnr = getbitu(payload, position, 10);
    position += 10;
  }
  for (uint8_t i = 0; i < cellCount; i++) {
    cells[i].fineRate = getbits(payload, position, 15);
    position += 15;
  }

  if (!epochActive) {
    observationCount = 0;
    epochActive = true;
  }
  observationTow = towMilliseconds / 1000.0;
  for (uint8_t i = 0; i < cellCount; i++) {
    const Msm7Cell& cell = cells[i];
    const Msm7Satellite& satellite = satelliteData[cell.satelliteIndex];
    if (satellite.roughMilliseconds == 255 ||
        cell.finePseudorange == -(1L << 19) ||
        satellite.roughRate == -8192 || cell.fineRate == -(1L << 14)) {
      continue;
    }

    uint8_t signalId = signals[cell.signalIndex];
    if (!gpsSignalName(signalId)) continue;
    double frequencyHz = gpsSignalFrequencyHz(signalId);
    if (frequencyHz == 0.0) continue;

    RTCMObservable observable =
        reconstructObservables(satellite, cell, frequencyHz);
    if (signalId == 2 && observationCount < 32) {
      observations[observationCount].prn = satellites[cell.satelliteIndex];
      observations[observationCount].observable = observable;
      observationCount++;
    }
  }

  if (multipleMessage) return RTCM_EVENT_NONE;
  epochActive = false;
  return RTCM_EVENT_EPOCH_READY;
}
