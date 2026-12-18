#include <Arduino.h>

static uint8_t rxMem[4096];

static uint32_t crc24q(const uint8_t* d, size_t n) {
  uint32_t crc = 0;
  for (size_t i = 0; i < n; i++) {
    crc ^= (uint32_t)d[i] << 16;
    for (int b = 0; b < 8; b++) {
      crc <<= 1;
      if (crc & 0x1000000) crc ^= 0x1864CFB;
    }
  }
  return crc & 0xFFFFFF;
}

static uint8_t frame[3 + 1023 + 3];
static size_t  idx = 0, need = 0;
static int     printed = 0;
static const int MAX_FRAMES = 30;

static void onFrame(const uint8_t* f, size_t len) {
  if (printed >= MAX_FRAMES) return;
  uint16_t msg = (f[3] << 4) | (f[4] >> 4);
  Serial.printf("msg=%u len=%u : ", msg, (unsigned)len);
  for (size_t i = 0; i < len; i++) Serial.printf("%02X", f[i]);
  Serial.println();
  if (++printed == MAX_FRAMES) Serial.println("--- done ---");
}

static void feed(uint8_t b) {
  if (idx == 0) { if (b == 0xD3) frame[idx++] = b; return; }
  frame[idx++] = b;
  if (idx == 3) {
    if (frame[1] & 0xFC) { idx = 0; return; }
    need = 3 + (((frame[1] & 0x03) << 8) | frame[2]) + 3;
  } else if (idx > 3 && idx == need) {
    uint32_t calc = crc24q(frame, need - 3);
    uint32_t got  = (frame[need - 3] << 16) | (frame[need - 2] << 8) | frame[need - 1];
    if (calc == got) onFrame(frame, need);
    idx = 0;
  }
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(460800);
  Serial1.addMemoryForRead(rxMem, sizeof(rxMem));
}

void loop() {
  while (Serial1.available()) feed(Serial1.read());
}