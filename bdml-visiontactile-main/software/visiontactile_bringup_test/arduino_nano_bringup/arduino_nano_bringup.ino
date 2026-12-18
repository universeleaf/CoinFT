/*
 * visiontactile_bringup — Arduino Nano bring-up firmware
 * ---------------------------------------------------------------------------
 * Purpose: prove the Nano -> UART -> USB-serial bridge -> USB2514B hub -> USB-C
 *          path on the visiontactile integration shield. Pairs with the
 *          host-side test in ../host_bringup_test.py.
 *
 * Behavior (line-agnostic, byte-level so it doubles as a throughput test):
 *   - On boot, prints one identity banner line (see BANNER below).
 *   - Byte 0x05 (ENQ)  -> reprints the identity banner. Used by the host to
 *                         positively identify WHICH COM port is the Arduino
 *                         (the other FTDI port is the CoinFT bridge).
 *   - Any other byte   -> echoed back verbatim (round-trip / loopback test).
 *   - LED_BUILTIN blinks as a ~2 Hz heartbeat so the dev sees life on the
 *     bench even with no host attached, and flickers on serial activity.
 *
 * The banner is machine-parseable: it starts with the sentinel "#ID ".
 *   #ID <FW_NAME> <FW_VERSION> <BAUD>
 *
 * Flash target: Arduino Nano (ATmega328, 16 MHz). BAUD must match the host.
 */

#define FW_NAME     "VT-NANO-BRINGUP"
#define FW_VERSION  "1.0.0"
#define BAUD        115200      // must match ARDUINO_BAUD in host_bringup_test.py
#define ENQ         0x05        // host -> device: "identify yourself"
#define LED_PIN     LED_BUILTIN

static unsigned long lastHeartbeat = 0;
static bool ledState = false;

void printBanner() {
  Serial.print(F("#ID "));
  Serial.print(F(FW_NAME));
  Serial.print(' ');
  Serial.print(F(FW_VERSION));
  Serial.print(' ');
  Serial.println(BAUD);
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(BAUD);
  // Give the USB-serial bridge / host a moment, then announce ourselves.
  delay(50);
  printBanner();
}

void loop() {
  // 1. Handle host bytes: identify on ENQ, otherwise echo verbatim.
  while (Serial.available() > 0) {
    int b = Serial.read();
    if (b == ENQ) {
      printBanner();
    } else {
      Serial.write((uint8_t)b);   // echo -> round-trip test
    }
    // Flicker LED on activity.
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState);
  }

  // 2. Heartbeat blink (~2 Hz) so the board shows life with no host attached.
  unsigned long now = millis();
  if (now - lastHeartbeat >= 250) {
    lastHeartbeat = now;
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState);
  }
}
