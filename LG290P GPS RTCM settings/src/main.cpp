#include <Arduino.h>

// Wait for `ack` on Serial1. Other bytes (NMEA etc.) are ignored, not echoed.
bool waitFor(const char* ack, uint32_t timeoutMs = 3000) {
  const size_t len = strlen(ack);
  size_t matched = 0;
  const uint32_t t0 = millis();
  while (matched < len) {
    if (millis() - t0 > timeoutMs) return false;
    if (Serial1.available()) {
      const char c = static_cast<char>(Serial1.read());
      matched = c == ack[matched] ? matched + 1 : (c == ack[0] ? 1 : 0);
    }
  }
  return true;
}

// Print the rest of the reply line (the values for read commands).
void echoLine() {
  const uint32_t t0 = millis();
  while (millis() - t0 < 500) {
    if (Serial1.available()) {
      const char c = static_cast<char>(Serial1.read());
      Serial.write(c);
      if (c == '\n') return;
    }
  }
}

// Send a command, require its ack, print the reply. Halts on failure.
void run(const char* cmd, const char* ack) {
  while (Serial1.available()) Serial1.read();     // drop stale data
  Serial.printf("\n> %s\n< ", cmd);
  Serial1.print(cmd);
  Serial1.print("\r\n");
  if (!waitFor(ack)) {
    Serial.println("NO ACK, stopping");
    while (true) { while (Serial1.available()) Serial.write(Serial1.read()); }
  }
  Serial.print(ack);
  echoLine();
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(460800);
  while (!Serial && millis() < 3000) {}
  delay(1000);

  // 1) Restore, then give the module time to restart
  run("$PQTMRESTOREPAR*13", "$PQTMRESTOREPAR,OK");
  Serial.println("Waiting for restart...");
  delay(10000);

  // 2-3) Constellations
  run("$PQTMCFGCNST,W,1,0,0,0,0,0*2A", "$PQTMCFGCNST,OK");
  run("$PQTMCFGCNST,R*2E",             "$PQTMCFGCNST,OK");

  // 4-5) Signals
  run("$PQTMCFGSIGNAL,W,03,00,00,00,00,00*3C", "$PQTMCFGSIGNAL,OK");
  run("$PQTMCFGSIGNAL,R*3A",                   "$PQTMCFGSIGNAL,OK");

  // 6) UART2 baud
  run("$PQTMCFGUART,W,2,460800,8,0,1,0*02", "$PQTMCFGUART,OK");

  // --- MSM7 Configuration (critical order) ---
  // 7a) Enable MSM messages with WILDCARDS. Explicit names (1077) are rejected.
  //     This step will reset MSM_Type to 4 internally — that's expected.
  run("$PQTMCFGMSGRATE,W,1,2,RTCM3-107X,1,0*2C", "$PQTMCFGMSGRATE,OK");
  //     (Add 108X, 109X, 111X, 112X here too if you need MSM7 for all constellations.)

  // 7b) Re-apply PQTMCFGRTCM with MSM_Type=7 to FORCE MSM7 back on.
  //     Syntax must be exactly "-90" (integer), not "-90.0".
  //     This must come AFTER the wildcard commands.
  run("$PQTMCFGRTCM,W,7,0,-90,07,06,1,0*26", "$PQTMCFGRTCM,OK");

  // 8-9) Other RTCM messages (ephemeris, etc.)
  run("$PQTMCFGMSGRATE,W,1,2,RTCM3-1019,1*57", "$PQTMCFGMSGRATE,OK");

  // 10) PPS
  run("$PQTMCFGPPS,W,1,1,100,2,1,0*70", "$PQTMCFGPPS,OK");

  // 11) Protocols LAST: UART2 stops replying after this, so no ack is expected
  Serial.println("\n> $PQTMCFGPROT,W,1,2,1,4*3E (no ack expected)");
  Serial1.print("$PQTMCFGPROT,W,1,2,1,4*3E\r\n");
  delay(500);

  // 12) Save (blind, wait for the flash write)
  Serial.println("> $PQTMSAVEPAR*5A (no ack expected)");
  Serial1.print("$PQTMSAVEPAR*5A\r\n");
  delay(2000);

  Serial.println("\nDone. Forwarding UART2 output (binary RTCM expected).");
}

void loop() {
  while (Serial1.available()) Serial.write(Serial1.read());
}