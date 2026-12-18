/*
 * software-simple — Arduino Nano firmware for the visiontactile shield
 * ---------------------------------------------------------------------------
 * Receives simple text commands over UART and drives a NeoPixel ring.
 * Pairs with visiontactile.py in this folder.
 *
 * WIRING (shield test pads — see hardware/B01_visiontactile_integration)
 *   TP16 = D6  -> ring DIN
 *   TP15 = +5V -> ring VCC
 *   TP17 = GND -> ring GND
 * D6 is a 5 V push-pull output, so no level shifter is needed. Keep the DIN
 * wire short, or put 330-470R in series at the ring end.
 *
 * PATH THIS RUNS OVER
 *   host --USB-C--> USB2514B hub --> FT234XD bridge --UART--> Nano D0/D1
 * There is no other link to the Nano on this board.
 *
 * PROTOCOL  (115200 8N1)
 *   One '\n'-terminated command in, exactly one reply line out. Wait for the
 *   reply before sending the next command: show() disables interrupts for
 *   ~30 us per LED, and bytes that arrive during that window are lost.
 *
 *     ID?              -> #ID VT-SIMPLE 1.0 N16     (which COM port am I?)
 *     A <r> <g> <b>    -> OK                        all pixels
 *     P <i> <r> <g> <b>-> OK                        one pixel
 *     B <0-255>        -> OK                        brightness (clamped)
 *     CLR              -> OK                        all off
 *     anything else    -> ERR
 *
 * POWER
 *   The ring runs off USB-C VBUS, shared with the hub, both USB-UART bridges,
 *   the camera and the Nano. 16 LEDs at full white is ~960 mA against a 500 mA
 *   port budget, and a brownout drops every COM port on the board at once.
 *   MAX_BRIGHTNESS caps that. Raise it only if the ring has its own supply.
 *
 * FLASHING
 *   Upload over the Nano's OWN USB connector. The shield leaves the bridge's
 *   CBUS0/RTS pins unconnected, so nothing can toggle the Nano's RESET and the
 *   bootloader cannot be reached through the board's USB-C.
 *
 * Requires: Adafruit NeoPixel library (Library Manager -> "Adafruit NeoPixel").
 * Board: Arduino Nano (ATmega328P).
 */

#include <Adafruit_NeoPixel.h>

#define NUM_PIXELS      16    // set this to your ring size
#define RING_PIN        6     // TP16
#define BAUD            115200
#define MAX_BRIGHTNESS  64    // bus-power cap, see note above
#define LINE_MAX        48

Adafruit_NeoPixel strip(NUM_PIXELS, RING_PIN, NEO_GRB + NEO_KHZ800);

static char line[LINE_MAX];
static uint8_t lineLen = 0;
static unsigned long lastBlink = 0;
static bool ledOn = false;

/* Parse the next whitespace-separated integer from strtok, range-checked. */
static bool nextInt(long *out, long lo, long hi) {
  char *tok = strtok(NULL, " \t");
  if (!tok) return false;
  char *end;
  long v = strtol(tok, &end, 10);
  if (end == tok || *end != '\0' || v < lo || v > hi) return false;
  *out = v;
  return true;
}

static void handleLine() {
  char *cmd = strtok(line, " \t");
  if (!cmd) return;                       // blank line: say nothing
  long i, r, g, b;

  if (!strcasecmp(cmd, "ID?")) {
    Serial.print(F("#ID VT-SIMPLE 1.0 N"));
    Serial.println(NUM_PIXELS);

  } else if (!strcasecmp(cmd, "A")) {
    if (!nextInt(&r, 0, 255) || !nextInt(&g, 0, 255) || !nextInt(&b, 0, 255)) {
      Serial.println(F("ERR A <r> <g> <b>"));
      return;
    }
    for (uint8_t p = 0; p < NUM_PIXELS; p++) strip.setPixelColor(p, r, g, b);
    strip.show();
    Serial.println(F("OK"));

  } else if (!strcasecmp(cmd, "P")) {
    if (!nextInt(&i, 0, NUM_PIXELS - 1) || !nextInt(&r, 0, 255) ||
        !nextInt(&g, 0, 255) || !nextInt(&b, 0, 255)) {
      Serial.println(F("ERR P <i> <r> <g> <b>"));
      return;
    }
    strip.setPixelColor(i, r, g, b);
    strip.show();
    Serial.println(F("OK"));

  } else if (!strcasecmp(cmd, "B")) {
    if (!nextInt(&r, 0, 255)) {
      Serial.println(F("ERR B <0-255>"));
      return;
    }
    if (r > MAX_BRIGHTNESS) r = MAX_BRIGHTNESS;
    strip.setBrightness(r);
    strip.show();
    Serial.println(F("OK"));

  } else if (!strcasecmp(cmd, "CLR")) {
    strip.clear();
    strip.show();
    Serial.println(F("OK"));

  } else {
    Serial.println(F("ERR unknown command"));
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(BAUD);
  strip.begin();
  strip.setBrightness(MAX_BRIGHTNESS / 2);
  strip.clear();
  strip.show();                           // ring dark at power-on
}

void loop() {
  // 1. Read one command line at a time.
  while (Serial.available() > 0) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      line[lineLen] = '\0';
      handleLine();
      lineLen = 0;
    } else if (lineLen < LINE_MAX - 1) {
      line[lineLen++] = ch;
    } else {                              // overlong line: drop it
      lineLen = 0;
      Serial.println(F("ERR line too long"));
    }
  }

  // 2. Heartbeat, so the board shows life with no host attached.
  unsigned long now = millis();
  if (now - lastBlink >= 500) {
    lastBlink = now;
    ledOn = !ledOn;
    digitalWrite(LED_BUILTIN, ledOn);
  }
}
