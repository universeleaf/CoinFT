/*
 * visiontactile_bringup — Arduino Nano bring-up + NeoPixel firmware
 * ---------------------------------------------------------------------------
 * Runs on the Nano plugged into the visiontactile integration shield
 * (hardware/B01_visiontactile_integration). Pairs with ../host_bringup_test.py.
 *
 * SIGNAL PATH THIS PROVES
 *   host ==USB-C==> USB2514B hub (U2) ==DN2==> FT234XD (U3) ==UART==> Nano D0/D1
 *   and back. Commands arrive on the Nano's hardware UART; there is no other
 *   link, so every reply is evidence the whole chain works.
 *
 * NEOPIXEL WIRING (shield test pads, see B01 PCB)
 *   TP16 = D6  -> ring DIN      (RING_PIN below)
 *   TP15 = +5V -> ring VCC      (5 V comes straight off USB-C VBUS)
 *   TP17 = GND -> ring GND
 *   TP22 = A7  -> spare, ANALOG-IN ONLY on a Nano (readable via STAT, cannot
 *                 drive pixels).
 *   D6 is a real 5 V push-pull output from the ATmega328, so it meets the
 *   WS2812's VIH (0.7*5V = 3.5 V) with no level shifter. Keep the DIN wire
 *   short; add a 330-470R series resistor at the ring end if it is not.
 *
 * POWER WARNING
 *   The whole board is USB bus-powered through one USB-C cable. A 16-LED ring
 *   at full white is ~960 mA, well over the 500 mA a normal port grants, and it
 *   shares that budget with the hub, both bridges, the camera and the Nano.
 *   So this firmware enforces a current budget (BUDGET command, default 400 mA)
 *   by scaling brightness down before every show(). Do not disable it unless
 *   the ring has its own supply.
 *
 * PROTOCOL  (115200 8N1, request/response, one '\n'-terminated line each way)
 *   Every reply is exactly one line starting with "OK", "ERR" or "#ID".
 *   The host must wait for that line before sending the next command --
 *   NeoPixel show() disables interrupts for ~30 us per LED, and bytes arriving
 *   in that window are lost. Request/response pacing makes that impossible.
 *
 *   ID?           -> #ID <name> <ver> <baud> PIN<d> N<count>   (also on 0x05/ENQ)
 *   PING          -> OK PONG <millis>
 *   STAT          -> OK STAT n=.. b=.. budget=.. est=.. mode=.. up=.. a7=..
 *   HELP          -> OK HELP <command list>
 *   ECHO <n>      -> OK ECHO <n>, then <n> bytes echoed verbatim, then
 *                    OK ECHOEND <n>   (round-trip / throughput test)
 *   N <count>     -> OK N <count>           set pixel count (1..MAX_PIXELS)
 *   B <0-255>     -> OK B <v>               master brightness
 *   BUDGET <mA>   -> OK BUDGET <mA>         current cap, 0 = off (dangerous)
 *   P <i> <r> <g> <b>            -> OK P    stage one pixel
 *   A <r> <g> <b>                -> OK A    stage all pixels
 *   R <start> <cnt> <r> <g> <b>  -> OK R    stage a range
 *   SHOW          -> OK SHOW <est_mA>       latch staged pixels to the ring
 *   CLR           -> OK CLR                 blank and latch
 *   M <mode> [speed_ms] [r g b]  -> OK M <mode>
 *                    modes: off solid rainbow chase comet blink breathe
 *   FRAME <n>     -> host then sends n*3 RGB bytes + 1 XOR checksum byte;
 *                    firmware replies OK FRAME <n> <est_mA> (or ERR CRC).
 *                    Fast path for streaming animations from the host.
 *   SELFTEST      -> OK SELFTEST <ms>       R/G/B/white sweep, blocking ~2 s
 *
 * Requires: Adafruit NeoPixel library (Library Manager -> "Adafruit NeoPixel").
 * Flash target: Arduino Nano (ATmega328P, 16 MHz).
 *
 * NOTE ON FLASHING: the shield does NOT connect DTR/RTS to the Nano's RESET
 * (U3's CBUS0 and RTS pins are unconnected), so you CANNOT upload sketches
 * through the board's USB-C. Flash over the Nano's own USB connector. The
 * upside: opening the shield's COM port does not reset the Nano, which is why
 * the host identifies it with ID?/ENQ rather than by waiting for a boot banner.
 */

#include <Adafruit_NeoPixel.h>

// --- identity / link -------------------------------------------------------
#define FW_NAME     "VT-NANO-BRINGUP"
#define FW_VERSION  "2.0.0"
#define BAUD        115200      // must match ARDUINO_BAUD in host_bringup_test.py
#define ENQ         0x05        // host -> device: "identify yourself"
#define LED_PIN     LED_BUILTIN // D13, broken out on J1-1

// --- ring ------------------------------------------------------------------
#define RING_PIN        6       // TP16 on the shield
#define AUX_PIN         A7      // TP22, analog input only
#define MAX_PIXELS      64
#define DEFAULT_PIXELS  16      // change to match your ring (12/16/24 are common)
#define DEFAULT_BRIGHT  40      // out of 255; deliberately dim for bus power
#define DEFAULT_BUDGET  400     // mA cap for the ring alone

// Per-channel current at full scale, and per-pixel quiescent draw. Datasheet
// figures for WS2812B; used only for the budget estimate, not precision work.
#define MA_PER_CHANNEL  20UL
#define MA_QUIESCENT    1UL

#define LINE_MAX        72

enum Mode { MODE_OFF, MODE_SOLID, MODE_RAINBOW, MODE_CHASE, MODE_COMET,
            MODE_BLINK, MODE_BREATHE };

static const char *MODE_NAMES[] = { "off", "solid", "rainbow", "chase", "comet",
                                    "blink", "breathe" };

Adafruit_NeoPixel strip(MAX_PIXELS, RING_PIN, NEO_GRB + NEO_KHZ800);

// Our own raw (unscaled) framebuffer. Adafruit_NeoPixel applies brightness
// destructively inside setPixelColor(), so re-scaling from its buffer would
// compound rounding error every frame. We keep the truth here and re-render.
static uint8_t  buf[MAX_PIXELS][3];
static uint8_t  numPixels  = DEFAULT_PIXELS;
static uint8_t  brightness = DEFAULT_BRIGHT;
static uint16_t budgetMa   = DEFAULT_BUDGET;
static uint16_t lastEstMa  = 0;

static Mode     mode       = MODE_SOLID;
static uint16_t modeSpeed  = 40;          // ms between animation steps
static uint8_t  modeRgb[3] = { 0, 0, 255 };
static unsigned long lastStep = 0;
static uint16_t modePhase  = 0;

static char     line[LINE_MAX];
static uint8_t  lineLen = 0;
static unsigned long lastHeartbeat = 0;
static bool     ledState = false;

// ---------------------------------------------------------------------------
// Rendering + power budget
// ---------------------------------------------------------------------------

/* Estimated ring draw in mA for the staged frame at a given brightness. */
static uint16_t estimateMa(uint8_t bright) {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < numPixels; i++)
    sum += (uint32_t)buf[i][0] + buf[i][1] + buf[i][2];
  // sum is 0..765*n; scale by brightness then by per-channel full-scale current.
  uint32_t ma = (sum * bright * MA_PER_CHANNEL) / (255UL * 255UL);
  return (uint16_t)(ma + (uint32_t)numPixels * MA_QUIESCENT);
}

/* Push the staged frame to the ring, scaling brightness to stay under budget. */
static void render() {
  uint8_t eff = brightness;
  if (budgetMa > 0) {
    uint16_t est = estimateMa(eff);
    if (est > budgetMa) {
      // Quiescent draw is not brightness-dependent, so solve on the lit part
      // only. Integer math, biased low, which is the safe direction.
      uint16_t quiescent = numPixels * MA_QUIESCENT;
      uint16_t lit = (est > quiescent) ? (est - quiescent) : 1;
      uint16_t headroom = (budgetMa > quiescent) ? (budgetMa - quiescent) : 0;
      eff = (uint8_t)(((uint32_t)eff * headroom) / lit);
    }
  }
  lastEstMa = estimateMa(eff);

  strip.setBrightness(eff);
  for (uint8_t i = 0; i < numPixels; i++)
    strip.setPixelColor(i, buf[i][0], buf[i][1], buf[i][2]);
  for (uint8_t i = numPixels; i < MAX_PIXELS; i++)
    strip.setPixelColor(i, 0, 0, 0);   // pixels beyond the configured count
  strip.show();
}

static void stageAll(uint8_t r, uint8_t g, uint8_t b) {
  for (uint8_t i = 0; i < numPixels; i++) {
    buf[i][0] = r; buf[i][1] = g; buf[i][2] = b;
  }
}

// ---------------------------------------------------------------------------
// Replies
// ---------------------------------------------------------------------------
static void printBanner() {
  Serial.print(F("#ID "));
  Serial.print(F(FW_NAME));      Serial.print(' ');
  Serial.print(F(FW_VERSION));   Serial.print(' ');
  Serial.print(BAUD);            Serial.print(F(" PIN"));
  Serial.print(RING_PIN);        Serial.print(F(" N"));
  Serial.println(numPixels);
}

static void err(const __FlashStringHelper *msg) {
  Serial.print(F("ERR "));
  Serial.println(msg);
}

// ---------------------------------------------------------------------------
// Argument helpers: strtok over the command line, with range checking.
// ---------------------------------------------------------------------------
static bool nextInt(long *out, long lo, long hi) {
  char *tok = strtok(NULL, " \t");
  if (!tok) return false;
  char *end;
  long v = strtol(tok, &end, 10);
  if (end == tok || *end != '\0') return false;
  if (v < lo || v > hi) return false;
  *out = v;
  return true;
}

static bool nextRgb(uint8_t *rgb) {
  long r, g, b;
  if (!nextInt(&r, 0, 255) || !nextInt(&g, 0, 255) || !nextInt(&b, 0, 255))
    return false;
  rgb[0] = (uint8_t)r; rgb[1] = (uint8_t)g; rgb[2] = (uint8_t)b;
  return true;
}

/* Blocking read of exactly n bytes with a deadline. Returns bytes read. */
static uint16_t readExact(uint8_t *dst, uint16_t n, unsigned long timeoutMs) {
  uint16_t got = 0;
  unsigned long deadline = millis() + timeoutMs;
  while (got < n && (long)(millis() - deadline) < 0) {
    int c = Serial.read();
    if (c >= 0) dst[got++] = (uint8_t)c;
  }
  return got;
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

/* ECHO <n>: echo the next n bytes verbatim. Byte-level, so it measures the
   real round-trip throughput of the UART -> FT234XD -> hub -> host path. */
static void cmdEcho(long n) {
  Serial.print(F("OK ECHO ")); Serial.println(n);
  unsigned long deadline = millis() + 5000UL;
  long left = n;
  while (left > 0 && (long)(millis() - deadline) < 0) {
    int c = Serial.read();
    if (c >= 0) { Serial.write((uint8_t)c); left--; }
  }
  Serial.print(F("OK ECHOEND ")); Serial.println(n - left);
}

/* FRAME <n>: n*3 RGB bytes followed by one XOR checksum byte. */
static void cmdFrame(long n) {
  static uint8_t rx[MAX_PIXELS * 3 + 1];
  uint16_t want = (uint16_t)n * 3 + 1;
  uint16_t got = readExact(rx, want, 2000);
  if (got != want) {
    Serial.print(F("ERR FRAME short ")); Serial.println(got);
    return;
  }
  uint8_t xorsum = 0;
  for (uint16_t i = 0; i < want - 1; i++) xorsum ^= rx[i];
  if (xorsum != rx[want - 1]) {
    err(F("CRC"));
    return;
  }
  for (uint16_t i = 0; i < (uint16_t)n; i++) {
    buf[i][0] = rx[i * 3]; buf[i][1] = rx[i * 3 + 1]; buf[i][2] = rx[i * 3 + 2];
  }
  mode = MODE_SOLID;         // a streamed frame wins over any animation
  render();
  Serial.print(F("OK FRAME ")); Serial.print(n);
  Serial.print(' ');          Serial.println(lastEstMa);
}

/* Blocking visual sweep so a human at the bench can see the ring is alive. */
static void cmdSelfTest() {
  unsigned long t0 = millis();
  const uint8_t colors[4][3] = {
    { 255, 0, 0 }, { 0, 255, 0 }, { 0, 0, 255 }, { 255, 255, 255 }
  };
  for (uint8_t c = 0; c < 4; c++) {
    for (uint8_t i = 0; i < numPixels; i++) {
      stageAll(0, 0, 0);
      buf[i][0] = colors[c][0]; buf[i][1] = colors[c][1]; buf[i][2] = colors[c][2];
      render();
      delay(300 / numPixels + 5);
    }
  }
  stageAll(0, 0, 0);
  render();
  mode = MODE_OFF;
  Serial.print(F("OK SELFTEST ")); Serial.println(millis() - t0);
}

static void cmdStat() {
  Serial.print(F("OK STAT n="));      Serial.print(numPixels);
  Serial.print(F(" b="));             Serial.print(brightness);
  Serial.print(F(" budget="));        Serial.print(budgetMa);
  Serial.print(F(" est="));           Serial.print(lastEstMa);
  Serial.print(F(" mode="));          Serial.print(MODE_NAMES[mode]);
  Serial.print(F(" speed="));         Serial.print(modeSpeed);
  Serial.print(F(" up="));            Serial.print(millis());
  Serial.print(F(" a7="));            Serial.println(analogRead(AUX_PIN));
}

static void cmdMode() {
  char *name = strtok(NULL, " \t");
  if (!name) { err(F("M needs a mode")); return; }
  int found = -1;
  for (uint8_t i = 0; i < sizeof(MODE_NAMES) / sizeof(MODE_NAMES[0]); i++)
    if (strcasecmp(name, MODE_NAMES[i]) == 0) { found = i; break; }
  if (found < 0) { err(F("unknown mode")); return; }

  long speed;
  if (nextInt(&speed, 1, 10000)) modeSpeed = (uint16_t)speed;
  nextRgb(modeRgb);            // optional; keeps previous colour if absent

  mode = (Mode)found;
  modePhase = 0;
  lastStep = 0;                // step immediately
  if (mode == MODE_OFF)   { stageAll(0, 0, 0); render(); }
  if (mode == MODE_SOLID) { stageAll(modeRgb[0], modeRgb[1], modeRgb[2]); render(); }
  Serial.print(F("OK M ")); Serial.println(MODE_NAMES[mode]);
}

static void handleLine() {
  char *cmd = strtok(line, " \t");
  if (!cmd) return;                       // blank line: stay quiet

  long a, b, c, d, e;

  if (!strcasecmp(cmd, "ID?") || !strcasecmp(cmd, "ID")) {
    printBanner();

  } else if (!strcasecmp(cmd, "PING")) {
    Serial.print(F("OK PONG ")); Serial.println(millis());

  } else if (!strcasecmp(cmd, "STAT")) {
    cmdStat();

  } else if (!strcasecmp(cmd, "HELP")) {
    Serial.println(F("OK HELP ID? PING STAT ECHO N B BUDGET P A R SHOW CLR M FRAME SELFTEST"));

  } else if (!strcasecmp(cmd, "ECHO")) {
    if (!nextInt(&a, 0, 32767)) { err(F("ECHO <n>")); return; }
    cmdEcho(a);

  } else if (!strcasecmp(cmd, "N")) {
    if (!nextInt(&a, 1, MAX_PIXELS)) { err(F("N <1..64>")); return; }
    numPixels = (uint8_t)a;
    render();
    Serial.print(F("OK N ")); Serial.println(numPixels);

  } else if (!strcasecmp(cmd, "B")) {
    if (!nextInt(&a, 0, 255)) { err(F("B <0..255>")); return; }
    brightness = (uint8_t)a;
    render();
    Serial.print(F("OK B ")); Serial.println(brightness);

  } else if (!strcasecmp(cmd, "BUDGET")) {
    if (!nextInt(&a, 0, 5000)) { err(F("BUDGET <mA>")); return; }
    budgetMa = (uint16_t)a;
    render();
    Serial.print(F("OK BUDGET ")); Serial.println(budgetMa);

  } else if (!strcasecmp(cmd, "P")) {
    uint8_t rgb[3];
    if (!nextInt(&a, 0, numPixels - 1) || !nextRgb(rgb)) {
      err(F("P <i> <r> <g> <b>")); return;
    }
    buf[a][0] = rgb[0]; buf[a][1] = rgb[1]; buf[a][2] = rgb[2];
    mode = MODE_SOLID;
    Serial.println(F("OK P"));

  } else if (!strcasecmp(cmd, "A")) {
    uint8_t rgb[3];
    if (!nextRgb(rgb)) { err(F("A <r> <g> <b>")); return; }
    stageAll(rgb[0], rgb[1], rgb[2]);
    memcpy(modeRgb, rgb, 3);
    mode = MODE_SOLID;
    Serial.println(F("OK A"));

  } else if (!strcasecmp(cmd, "R")) {
    uint8_t rgb[3];
    if (!nextInt(&a, 0, numPixels - 1) || !nextInt(&b, 1, numPixels) || !nextRgb(rgb)) {
      err(F("R <start> <cnt> <r> <g> <b>")); return;
    }
    for (long i = a; i < a + b && i < numPixels; i++) {
      buf[i][0] = rgb[0]; buf[i][1] = rgb[1]; buf[i][2] = rgb[2];
    }
    mode = MODE_SOLID;
    Serial.println(F("OK R"));

  } else if (!strcasecmp(cmd, "SHOW")) {
    render();
    Serial.print(F("OK SHOW ")); Serial.println(lastEstMa);

  } else if (!strcasecmp(cmd, "CLR")) {
    stageAll(0, 0, 0);
    mode = MODE_OFF;
    render();
    Serial.println(F("OK CLR"));

  } else if (!strcasecmp(cmd, "M")) {
    cmdMode();

  } else if (!strcasecmp(cmd, "FRAME")) {
    if (!nextInt(&a, 1, numPixels)) { err(F("FRAME <1..n>")); return; }
    cmdFrame(a);

  } else if (!strcasecmp(cmd, "SELFTEST")) {
    cmdSelfTest();

  } else {
    err(F("unknown command (try HELP)"));
  }

  (void)c; (void)d; (void)e;
}

// ---------------------------------------------------------------------------
// Animations — stepped from loop(), never blocking.
// ---------------------------------------------------------------------------
static void animate() {
  if (mode == MODE_OFF || mode == MODE_SOLID) return;

  unsigned long now = millis();
  if (lastStep != 0 && (now - lastStep) < modeSpeed) return;
  lastStep = now;

  switch (mode) {
    case MODE_RAINBOW:
      for (uint8_t i = 0; i < numPixels; i++) {
        uint16_t hue = modePhase + (uint32_t)i * 65536UL / numPixels;
        uint32_t col = Adafruit_NeoPixel::ColorHSV(hue, 255, 255);
        buf[i][0] = (col >> 16) & 0xFF;
        buf[i][1] = (col >> 8) & 0xFF;
        buf[i][2] = col & 0xFF;
      }
      modePhase += 1024;
      break;

    case MODE_CHASE:
      stageAll(0, 0, 0);
      buf[modePhase % numPixels][0] = modeRgb[0];
      buf[modePhase % numPixels][1] = modeRgb[1];
      buf[modePhase % numPixels][2] = modeRgb[2];
      modePhase++;
      break;

    case MODE_COMET: {
      for (uint8_t i = 0; i < numPixels; i++)       // fade the tail
        for (uint8_t k = 0; k < 3; k++)
          buf[i][k] = (uint8_t)((uint16_t)buf[i][k] * 3 / 4);
      uint8_t head = modePhase % numPixels;
      buf[head][0] = modeRgb[0]; buf[head][1] = modeRgb[1]; buf[head][2] = modeRgb[2];
      modePhase++;
      break;
    }

    case MODE_BLINK:
      if (modePhase & 1) stageAll(0, 0, 0);
      else               stageAll(modeRgb[0], modeRgb[1], modeRgb[2]);
      modePhase++;
      break;

    case MODE_BREATHE: {
      // Triangle wave 0..255..0 over 64 steps.
      uint8_t p = modePhase & 63;
      uint8_t lvl = (p < 32) ? (p * 8) : ((63 - p) * 8);
      for (uint8_t i = 0; i < numPixels; i++)
        for (uint8_t k = 0; k < 3; k++)
          buf[i][k] = (uint8_t)((uint16_t)modeRgb[k] * lvl / 255);
      modePhase++;
      break;
    }

    default: break;
  }
  render();
}

// ---------------------------------------------------------------------------
void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(BAUD);
  strip.begin();
  strip.setBrightness(brightness);
  stageAll(0, 0, 0);
  render();                 // ring dark and quiescent at power-on
  delay(50);
  printBanner();            // harmless if nobody is listening
}

void loop() {
  // 1. Collect one command line at a time.
  while (Serial.available() > 0) {
    int ch = Serial.read();
    if (ch == ENQ) {                       // raw identify byte, no newline
      printBanner();
      continue;
    }
    if (ch == '\r') continue;
    if (ch == '\n') {
      line[lineLen] = '\0';
      handleLine();
      lineLen = 0;
      continue;
    }
    if (lineLen < LINE_MAX - 1) {
      line[lineLen++] = (char)ch;
    } else {                               // overlong line: drop it, tell host
      lineLen = 0;
      err(F("line too long"));
    }
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState);
  }

  // 2. Step any running animation -- but never while the host is mid-command.
  //    show() masks interrupts for ~30 us per LED, and bytes that land in that
  //    window are dropped, so we always drain the UART first.
  if (Serial.available() == 0) animate();

  // 3. Heartbeat (~2 Hz) so the board shows life with no host attached.
  unsigned long now = millis();
  if (now - lastHeartbeat >= 250) {
    lastHeartbeat = now;
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState);
  }
}
