#include <Arduino.h>
#include <stdint.h>

static uint8_t rxMem[4096];

typedef enum { HUNT, RECEIVING, RECEIVED } STATUS;
STATUS status = HUNT;

uint8_t  RTCM_Msg_Buf[1029];   // 3 header + max 1023 payload + 3 CRC
uint16_t RTCM_Msg_Idx = 0;
uint16_t RTCM_Msg_Len = 0;     // total frame length in bytes, 0 = not known yet

// ---------------------------------------------------------------- CRC24Q (bitwise, simple first)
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

// ---------------------------------------------------------------- bit readers (MSB first)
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
  if (len < 32 && (v & (1UL << (len - 1)))) v |= (~0UL) << len;   // sign extend
  return (int32_t)v;
}

// ---------------------------------------------------------------- self test (runs once at boot)
void selfTest() {
  const uint8_t a[] = {0xFF, 0xF0};
  const uint8_t p[] = {0x43, 0x21, 0x22, 0x84, 0x9A, 0x53, 0x60};  // start of an MSM payload from your first capture
  Serial.println("--- bit reader self test ---");
  Serial.println(getbitu(a, 0, 12));    // expect 4095
  Serial.println(getbits(a, 0, 12));    // expect -1
  Serial.println(getbits(a, 0, 8));     // expect -1
  Serial.println(getbitu(p, 0, 12));    // expect 1074 (message number)
  Serial.println(getbitu(p, 12, 12));   // expect 290  (station ID)
  Serial.println(getbitu(p, 24, 30));   // expect 556176600 (epoch time, ms)
  Serial.println("----------------------------");
}

// ---------------------------------------------------------------- ephemeris store
struct Eph {
  bool     valid;
  uint8_t  prn, iode, ura, code_l2, health, l2p, fit;
  uint16_t week, iodc;                       // week is modulo 1024
  double   idot, toc, af2, af1, af0, crs, dn, m0, cuc, ecc, cus, sqrtA,
           toe, cic, omega0, cis, i0, crc_, omega, omegadot, tgd;   // angles in semicircles
};
Eph eph[33];                                 // index = PRN 1..32

static uint32_t nEph = 0, nObs = 0, nOther = 0, nBadEph = 0;

// ---------------------------------------------------------------- 1019: GPS ephemeris (488 bits)
void decode_1019(const uint8_t* p, uint16_t payloadLen) {
  if (payloadLen < 61) return;               // 488 bits = 61 bytes

  uint32_t pos = 12;                         // skip message number
  auto U = [&](uint8_t n) { uint32_t v = getbitu(p, pos, n); pos += n; return v; };
  auto S = [&](uint8_t n) { int32_t  v = getbits(p, pos, n); pos += n; return v; };

  Eph e;
  e.prn      = U(6);
  e.week     = U(10);
  e.ura      = U(4);
  e.code_l2  = U(2);
  e.idot     = ldexp((double)S(14), -43);
  e.iode     = U(8);
  e.toc      = U(16) * 16.0;
  e.af2      = ldexp((double)S(8),  -55);
  e.af1      = ldexp((double)S(16), -43);
  e.af0      = ldexp((double)S(22), -31);
  e.iodc     = U(10);
  e.crs      = ldexp((double)S(16), -5);
  e.dn       = ldexp((double)S(16), -43);
  e.m0       = ldexp((double)S(32), -31);
  e.cuc      = ldexp((double)S(16), -29);
  e.ecc      = ldexp((double)U(32), -33);
  e.cus      = ldexp((double)S(16), -29);
  e.sqrtA    = ldexp((double)U(32), -19);
  e.toe      = U(16) * 16.0;
  e.cic      = ldexp((double)S(16), -29);
  e.omega0   = ldexp((double)S(32), -31);
  e.cis      = ldexp((double)S(16), -29);
  e.i0       = ldexp((double)S(32), -31);
  e.crc_     = ldexp((double)S(16), -5);
  e.omega    = ldexp((double)S(32), -31);
  e.omegadot = ldexp((double)S(24), -43);
  e.tgd      = ldexp((double)S(8),  -31);
  e.health   = U(6);
  e.l2p      = U(1);
  e.fit      = U(1);
  e.valid    = true;

  // Sanity: reject obviously corrupt content
  if (e.prn < 1 || e.prn > 32 || e.sqrtA < 5000.0 || e.sqrtA > 5400.0 || e.ecc > 0.1) {
    nBadEph++;
    return;
  }

  Eph& s = eph[e.prn];
  if (!s.valid || s.iode != e.iode || s.toe != e.toe) {     // store only new data
    s = e;
    nEph++;
    Serial.print("EPH PRN ");   Serial.print(e.prn);
    Serial.print("  IODE ");    Serial.print(e.iode);
    Serial.print("  toe ");     Serial.print(e.toe, 0);
    Serial.print("  health ");  Serial.print(e.health);
    Serial.print("  sqrtA ");   Serial.print(e.sqrtA, 4);
    Serial.print("  ecc ");     Serial.println(e.ecc, 8);
  }
}

// ---------------------------------------------------------------- 1077: GPS MSM7 (next step)
void decode_msm7(const uint8_t* p, uint16_t payloadLen) {
  nObs++;
  if (nObs % 1 == 0) {                      // placeholder: header only, 1 line per second at 10 Hz
    Serial.print("1077  station "); Serial.print(getbitu(p, 12, 12));
    Serial.print("  TOW ms ");      Serial.println(getbitu(p, 24, 30));
  }
}

// ---------------------------------------------------------------- dispatch
void dispatch(const uint8_t* p, uint16_t payloadLen) {
  uint16_t msg = getbitu(p, 0, 12);
  switch (msg) {
    case 1019: decode_1019(p, payloadLen);  break;
    case 1077: decode_msm7(p, payloadLen);  break;
    default:   nOther++;                    break;
  }
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  Serial.begin(460800);
  Serial1.begin(460800);
  Serial1.addMemoryForRead(rxMem, sizeof(rxMem));
  while (!Serial && millis() < 3000) {}
  selfTest();
}

void loop() {
  while (Serial1.available() > 0 && status != RECEIVED) {
    uint8_t b = Serial1.read();

    if (status == HUNT) {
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
        if (RTCM_Msg_Buf[1] & 0xFC) {
          status = HUNT;                                   // reserved bits must be 0
        } else {
          RTCM_Msg_Len = 3 + (((RTCM_Msg_Buf[1] & 0x03) << 8) | RTCM_Msg_Buf[2]) + 3;
        }
      }
      else if (RTCM_Msg_Len && RTCM_Msg_Idx == RTCM_Msg_Len) {
        status = RECEIVED;
      }
    }
  }

  if (status == RECEIVED) {
    uint32_t crcCalc = crc24q(RTCM_Msg_Buf, RTCM_Msg_Len - 3);
    uint32_t crcRx   = ((uint32_t)RTCM_Msg_Buf[RTCM_Msg_Len - 3] << 16) |
                       ((uint32_t)RTCM_Msg_Buf[RTCM_Msg_Len - 2] << 8)  |
                        RTCM_Msg_Buf[RTCM_Msg_Len - 1];

    if (crcCalc == crcRx) dispatch(RTCM_Msg_Buf + 3, RTCM_Msg_Len - 6);
    else Serial.println("CRC error");

    status = HUNT;
  }
}