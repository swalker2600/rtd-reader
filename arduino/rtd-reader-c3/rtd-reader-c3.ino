// Two-channel PT100 thermometer: ESP32-C3 (LuatOS CORE-ESP32-C3), two MAX31865
// modules, ST7789 320x240 display, running from an 18650.
//
// Arduino IDE: board "ESP32C3 Dev Module", Flash Mode "DIO" (this board needs
// it). Leave "USB CDC On Boot" disabled: its USB port is a CH343 serial chip.
//
// Power: a START button switches the supply on for a few seconds, and this
// sketch keeps it on by holding PIN_POWER_HOLD high. It lets go when the
// battery is empty, when the second button is held down, or after a while
// without input if that's turned on in the menu.
//
// Press the knob for the menu: a graph, the reference resistor of each sensor,
// the display's brightness and timeout, auto power off, and WiFi on or off.
// The settings are kept in flash.
//
// Copy secrets.h.example to secrets.h and fill in your network.
//
// Updates over WiFi: define OTA_PASSWORD in secrets.h and upload once over USB,
// then pick the "rtd-reader" network port in the Arduino IDE.
//
// HTTP endpoints, laid out like the thermistor-reader's, with two channels:
//   /                web page, refreshes every second
//   /api/temps       JSON, with the battery voltage
//                    (slope_c_per_min: least-squares slope over the last 60 s)
//   /api/temp?ch=0   plain text temperature in C (ch 0 or 1), "nan" if there's
//                    no reading
//   /api/history     JSON, the last HISTORY_POINTS readings (for the graph)
//   /log             recent log lines
//   /chart.umd.js    Chart.js, served from flash (chart_js.h)

#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <string.h>  // memcpy
#include <stdint.h>
#include <stddef.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Adafruit_MAX31865.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <stdarg.h>
#include "big_font.h"  // large smooth font for the display
#include "chart_js.h"  // gzipped Chart.js, served at /chart.umd.js
#include "health.h"
#include "secrets.h"

// non-standard libraries / my libraries
#include <qEncoder.h>

// Network
const char *HOSTNAME = "rtd-reader";  // also http://rtd-reader.local

// Static IP. Set USE_STATIC_IP to 0 for DHCP.
#define USE_STATIC_IP 1
IPAddress STATIC_IP(192, 168, 8, 57);
IPAddress STATIC_GATEWAY(192, 168, 8, 1);
IPAddress STATIC_SUBNET(255, 255, 255, 0);
IPAddress STATIC_DNS(192, 168, 8, 1);

// Temperature history for the web page graph: 600 points at 5 s is 50 minutes.
constexpr uint16_t HISTORY_POINTS = 600;
constexpr uint16_t HISTORY_INTERVAL_S = 5;

// Pins. GPIO 11 powers the flash, and 20 and 21 go to the USB serial chip:
// don't use them. 12 is spare (it also lights one of the board's LEDs).

// The display and both MAX31865s share one SPI bus
static constexpr int PIN_SCLK = 4;
static constexpr int PIN_MISO = 5;  // MAX31865 "SDO"
static constexpr int PIN_MOSI = 6;  // MAX31865 "SDI", ST7789 "SDA"

// GPIO 2, 8 and 9 have to be high at power-up, so they're used for chip
// selects. 8 and 9 already have 10k pull-ups on the board. 2 needs one to
// 3.3 V, unless the display board has its own.
static constexpr int PIN_TFT_CS = 2;
static constexpr int PIN_RTD1_CS = 9;
static constexpr int PIN_RTD2_CS = 8;

static constexpr int PIN_TFT_DC = 19;
static constexpr int PIN_TFT_RST = -1;  // wired to the board's EN (reset) pin

// Encoder and buttons
static constexpr int PIN_ENC_A = 3;
static constexpr int PIN_ENC_B = 7;
static constexpr int PIN_ENC_BUTTON = 10;
static constexpr int PIN_CONT_BUTTON = 18;

// Battery and power
static constexpr int PIN_BATTERY = 0;     // wiper of the 2:1 trim pot
static constexpr int PIN_POWER_HOLD = 1;  // high = stay on

constexpr float BATTERY_DIVIDER = 2.0f;
constexpr float BATTERY_WARN_V = 3.2f;
constexpr float BATTERY_WARN_CLEAR_V = 3.3f;  // so the warning doesn't flicker
constexpr float BATTERY_OFF_V = 3.0f;
constexpr uint32_t BATTERY_OFF_MS = 10000;    // has to stay low this long
constexpr float BATTERY_NONE_V = 2.0f;        // below this there's no battery (USB power)
constexpr uint32_t POWER_BUTTON_MS = 2000;    // hold the second button to switch off
constexpr uint32_t LAST_RUN_MIN_S = 300;      // a shorter run doesn't replace the saved one

// Backlight. IO13 also lights one of the board's own LEDs. It goes off when
// the encoder and buttons haven't been touched for a while; touching them
// turns it back on. The brightness and the time are set from the menu, their
// defaults are in settings[].
static constexpr int PIN_BACKLIGHT = 13;
constexpr uint32_t BACKLIGHT_HZ = 5000;  // too fast to see it flicker
constexpr uint8_t BACKLIGHT_BITS = 12;   // fine enough for the lowest steps
constexpr uint8_t BACKLIGHT_IDLE = 0;    // percent, 0 = off, or e.g. 10 for dim

constexpr uint32_t AUTO_OFF_COUNTDOWN_MS = 30000;  // warning before switching off

// Sensors. rref is the reference resistor on the module, ohms. They're marked
// 430, but can be calibrated: put the probe in an ice bath, then set rref to
// 430 * 100 / (the ohms shown). It can also be changed from the menu; that
// value is kept until the one here is changed.
struct RtdChannel {
  const char *name;
  float nominal;  // ohms at 0 C
  float rref;
  const float rrefDefault;  // the value from the sketch
  Adafruit_MAX31865 chip;

  float raw = 0;                      // smoothed reading, raw code
  bool valid = false;                 // raw holds a good reading
  uint32_t readMs = 0;                // millis() of the last good reading
  uint32_t tryMs = 0;                 // millis() of the last attempt
  const char *status = "Starting";    // shown when valid is false
  const char *code = "nodata";        // status in the API: ok, open, short,
                                      // fault, adc_error or nodata
  const int csPin;
  uint8_t testStep = 0;               // for the sensor test, 0 = not running
  bool tested = false;
  uint32_t testMs = 0;                // millis() of the last sensor test

  RtdChannel(const char *n, float r0, float ref, int cs) : name(n), nominal(r0), rref(ref), rrefDefault(ref), chip(cs), csPin(cs) {}

  uint16_t rawMin() const { return RTD_OHMS_MIN / rref * 32768; }
  uint16_t rawMax() const { return RTD_OHMS_MAX / rref * 32768; }
  float ohms() const { return raw / 32768.0f * rref; }
  float celsius();

  // Past these the MAX31865 reports a fault, e.g. for a broken wire. They're
  // just outside a PT100's range (18.5 ohms at -200 C, 390.5 ohms at 850 C).
  static constexpr float RTD_OHMS_MIN = 15.0f;
  static constexpr float RTD_OHMS_MAX = 395.0f;
};

RtdChannel rtds[] = {
  // Each module calibrated together with its probe in an ice bath, 2026-12-28.
  // With 430 they read 99.916 and 99.597 ohms.
  { "Sensor 1", 100.0f, 430.36f, PIN_RTD1_CS },
  { "Sensor 2", 100.0f, 431.74f, PIN_RTD2_CS },
};
constexpr uint8_t RTD_COUNT = sizeof(rtds) / sizeof(rtds[0]);

constexpr bool RTD_FILTER_50HZ = false; // true where the mains is 50 Hz

constexpr uint32_t RTD_READ_MS = 25;      // a new conversion is ready every ~17-20 ms
constexpr uint32_t RTD_SHOW_MS = 250;
constexpr uint32_t RTD_RETRY_MS = 500;    // wait after a fault before reading again
constexpr uint32_t RTD_MISSING_MS = 5000; // wait before restarting a module that doesn't answer
constexpr float RTD_SMOOTHING = 0.05f;     // 1 = none, smaller = smoother and slower

// Sensor test, for finding wiring problems: writes what each MAX31865 measures
// to /log, in 3-wire mode and then in 4-wire mode, which doesn't use the
// module's 24/3 jumper. Runs once after power-up, then every RTD_TEST_MS while
// the sensor has a fault. Set to true to use it.
constexpr bool RTD_TEST = false;
constexpr uint32_t RTD_TEST_MS = 60000;
constexpr uint32_t RTD_TEST_SETTLE_MS = 120;  // after changing the mode

// RGB565 colors
static constexpr uint16_t BLACK = 0x0000;
static constexpr uint16_t WHITE = 0xFFFF;
static constexpr uint16_t RED   = 0xF800;
static constexpr uint16_t LGREY = 0xA514;
static constexpr uint16_t GREY  = 0x8410;
static constexpr uint16_t DGREY = 0x4208;

// One for each sensor, for its temperature and its line in the graph. The same
// as on the web page.
constexpr uint16_t SENSOR_COLORS[RTD_COUNT] = { 0x3C1E, 0xF4E1 };

constexpr uint32_t TFT_SPI_HZ = 27000000;
Adafruit_ST7789 tft(&SPI, PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);

qEncoder encoder;

WebServer server(80);

Preferences prefs;  // settings changed from the menu

// What's on the display. Everything but the main screen is opened with the knob.
enum Page : uint8_t { PAGE_MAIN, PAGE_MENU, PAGE_REF, PAGE_SETTING, PAGE_GRAPH };
Page page = PAGE_MAIN;

// Settings that are picked from a list in the menu. The value itself is saved,
// not its place in the list, so the lists can be changed.
struct Setting {
  const char *label;  // up to 13 characters, the battery voltage is next to it
  const char *note;  // shown under the value
  const char *key;   // in the flash
  const uint16_t *choices;
  uint8_t count;
  uint16_t standard;  // the default
  void (*format)(uint16_t value, char *text, size_t size);
  uint16_t value;
};

constexpr int SCREEN_W = 320;
constexpr int SCREEN_H = 240;

// The threshold registers hold the raw code shifted left by one.
bool rtdResponding(RtdChannel &r) {
  return r.chip.getLowerThreshold() == (uint16_t)(r.rawMin() << 1) &&
         r.chip.getUpperThreshold() == (uint16_t)(r.rawMax() << 1);
}

// Set up the MAX31865 for continuous 3-wire conversions.
void rtdStart(RtdChannel &r) {
  r.chip.begin(MAX31865_3WIRE);
  r.chip.enable50Hz(RTD_FILTER_50HZ);
  r.chip.setThresholds(r.rawMin() << 1, r.rawMax() << 1);
  r.chip.enableBias(true);
  delay(10);  // let the bias voltage settle
  r.chip.autoConvert(true);
  delay(70);  // first conversion
  r.chip.clearFault();
}

// logMsg() prints a line to Serial and keeps it in a ring buffer served at
// /log. Each line starts with the uptime in seconds.
char logBuf[4096];
size_t logHead = 0;
bool logWrapped = false;

void logMsg(const char *fmt, ...) {
  char line[200];
  const uint32_t ms = millis();
  const int n = snprintf(line, sizeof(line), "%lu.%03lu ", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000));
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line + n, sizeof(line) - n - 1, fmt, ap);  // leaves room for the newline
  va_end(ap);
  strcat(line, "\n");

  Serial.print(line);
  for (const char *p = line; *p; p++) {
    logBuf[logHead++] = *p;
    if (logHead == sizeof(logBuf)) {
      logHead = 0;
      logWrapped = true;
    }
  }
}

void rtdFail(RtdChannel &r, const char *code, const char *status) {
  if (status != r.status) logMsg("%s: %s", r.name, status);
  r.valid = false;
  r.code = code;
  r.status = status;
}

void rtdFault(RtdChannel &r, uint8_t fault) {
  if (fault & MAX31865_FAULT_OVUV) rtdFail(r, "fault", "Input voltage fault");
  else if (fault & MAX31865_FAULT_HIGHTHRESH) rtdFail(r, "open", "Sensor open / not wired");
  else if (fault & MAX31865_FAULT_LOWTHRESH) rtdFail(r, "short", "Sensor shorted");
  else rtdFail(r, "fault", "Sensor wiring fault");
}

// One step of the MAX31865 is 0.034 C, but the smoothed reading falls between
// two steps. The library only converts whole steps, so convert the step below
// and the step above, and go part of the way from one to the other.
float RtdChannel::celsius() {
  const float stepBelow = floorf(raw);
  const float fraction = raw - stepBelow;
  const float below = chip.calculateTemperature(stepBelow, nominal, rref);
  const float above = chip.calculateTemperature(stepBelow + 1, nominal, rref);
  return below + fraction * (above - below);
}

// The library can only read a value by starting a measurement and waiting for
// it, and keeps its register functions private. These read the chip directly.
void rtdRead(RtdChannel &r, uint8_t reg, uint8_t *data, uint8_t count) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  digitalWrite(r.csPin, LOW);
  SPI.transfer(reg);
  for (uint8_t i = 0; i < count; i++) data[i] = SPI.transfer(0);
  digitalWrite(r.csPin, HIGH);
  SPI.endTransaction();
}

uint8_t rtdConfig(RtdChannel &r) {
  uint8_t config;
  rtdRead(r, MAX31865_CONFIG_REG, &config, 1);
  return config;
}

// The latest value. The chip measures continuously, so there's nothing to wait for.
uint16_t rtdRaw(RtdChannel &r) {
  uint8_t data[2];  // both bytes in one go, so they belong to the same measurement
  rtdRead(r, MAX31865_RTDMSB_REG, data, 2);
  return (data[0] << 8 | data[1]) >> 1;  // without the fault bit
}

// The config should be 0xD0 in 3-wire mode and 0xC0 in 4-wire mode.
void rtdTestLog(RtdChannel &r, int wires, uint16_t raw, uint8_t fault) {
  logMsg("%s test, %d-wire: config 0x%02X raw %u = %.2f ohms, fault 0x%02X", r.name, wires,
         rtdConfig(r), raw, raw / 32768.0f * r.rref, fault);
}

// Starts a sensor test if it's time for one. raw and fault were just read in
// 3-wire mode.
bool rtdTestStart(RtdChannel &r, uint32_t now, uint16_t raw, uint8_t fault) {
  if (!RTD_TEST || (r.tested && (!fault || now - r.testMs < RTD_TEST_MS))) return false;
  rtdTestLog(r, 3, raw, fault);
  r.chip.setWires(MAX31865_4WIRE);
  r.chip.clearFault();
  r.tested = true;
  r.testMs = now;
  r.testStep = 1;
  return true;
}

// The rest of the test. Normal readings wait until it's done.
void rtdTestContinue(RtdChannel &r, uint32_t now) {
  if (now - r.testMs < r.testStep * RTD_TEST_SETTLE_MS) return;
  if (r.testStep == 1) {
    const uint16_t raw = rtdRaw(r);
    rtdTestLog(r, 4, raw, r.chip.readFault(MAX31865_FAULT_NONE));
    r.chip.setWires(MAX31865_3WIRE);
    r.chip.enableBias(true);
    r.chip.autoConvert(true);
    r.testStep = 2;  // let 3-wire mode settle again
  } else {
    r.chip.clearFault();
    r.testStep = 0;
    r.tryMs = now;
  }
}

// Take a reading when one is due. Doesn't block, except to restart a
// MAX31865 that has stopped answering.
void rtdUpdate(RtdChannel &r, uint32_t now) {
  if (r.testStep) {
    rtdTestContinue(r, now);
    return;
  }

  const bool missing = strcmp(r.code, "adc_error") == 0;
  if (now - r.tryMs < (r.valid ? RTD_READ_MS : missing ? RTD_MISSING_MS : RTD_RETRY_MS)) return;
  r.tryMs = now;

  // also catches a module that lost power and came back with its defaults
  if (!rtdResponding(r)) {
    rtdStart(r);
    if (!rtdResponding(r)) {
      rtdFail(r, "adc_error", "MAX31865 not responding");
      return;
    }
  }

  const uint16_t raw = rtdRaw(r);
  const uint8_t fault = r.chip.readFault(MAX31865_FAULT_NONE);  // just read the flags
  if (fault) rtdFault(r, fault);
  if (rtdTestStart(r, now, raw, fault)) return;
  if (fault) {
    r.chip.clearFault();  // so the next read shows whether it's still there
    return;
  }

  r.raw = r.valid ? r.raw + RTD_SMOOTHING * (raw - r.raw) : raw;
  if (!r.valid) logMsg("%s: reading ok", r.name);
  r.valid = true;
  r.readMs = now;
  r.code = "ok";
  r.status = "ok";
}

const BigGlyph *bigGlyph(uint8_t code) {
  for (const BigGlyph &g : BIG_GLYPHS) {
    if (g.code == code) return &g;
  }
  return nullptr;
}

// Draw text in the large smooth font, on the right or the left of a black box
// that is width pixels wide, so it overwrites what was there without flicker.
// big_font.h has only the characters that are used here.
void showBig(int x, int y, int width, uint16_t color, const char *text, bool right = false) {
  // The color, from black to full
  uint16_t shades[16];
  for (uint8_t i = 0; i < 16; i++) {
    shades[i] = ((color >> 11) * i / 15) << 11 | ((color >> 5 & 0x3F) * i / 15) << 5 | (color & 0x1F) * i / 15;
  }
  int start = 0;
  if (right) {
    start = width;
    for (const char *c = text; *c; c++) {
      const BigGlyph *g = bigGlyph(*c);
      if (g) start -= g->advance;
    }
  }

  static uint16_t line[SCREEN_W];
  width = min(width, SCREEN_W);
  tft.startWrite();
  tft.setAddrWindow(x, y, width, BIG_HEIGHT);
  for (int row = 0; row < BIG_HEIGHT; row++) {
    memset(line, 0, sizeof(line));
    int pen = start;
    for (const char *c = text; *c; c++) {
      const BigGlyph *g = bigGlyph(*c);
      if (!g) continue;
      if (row >= g->top && row < g->top + g->height) {
        const uint8_t *pixels = BIG_PIXELS + g->start + (row - g->top) * ((g->width + 1) / 2);
        for (int i = 0; i < g->width; i++) {
          const int at = pen + g->left + i;
          if (at >= 0 && at < width) line[at] = shades[i % 2 ? pixels[i / 2] & 15 : pixels[i / 2] >> 4];
        }
      }
      pen += g->advance;
    }
    tft.writePixels(line, width);
  }
  tft.endWrite();
}

// Text is drawn with a background color and a fixed width, so each update
// overwrites the last one without flicker.
constexpr int ROW_TOP = 34;
constexpr int ROW_HEIGHT = 88;

void rtdShow(uint32_t now) {
  static uint32_t lastShow = 0;
  if (page != PAGE_MAIN || now - lastShow < RTD_SHOW_MS) return;
  lastShow = now;

  for (uint8_t i = 0; i < RTD_COUNT; i++) {
    RtdChannel &r = rtds[i];
    const int y = ROW_TOP + i * ROW_HEIGHT;
    char value[12];
    char detail[40];
    if (r.valid) {
      snprintf(value, sizeof(value), "%.2f\xB0" "C", r.celsius());
      snprintf(detail, sizeof(detail), "%-10.10s%11.2f ohms", r.name, r.ohms());
    } else {
      snprintf(value, sizeof(value), "--.--\xB0" "C");
      snprintf(detail, sizeof(detail), "%u: %-23.23s", i + 1, r.status);
    }

    tft.setTextSize(2);
    tft.setTextColor(r.valid ? LGREY : RED, BLACK);
    tft.setCursor(4, y);
    tft.print(detail);

    showBig(4, y + 22, SCREEN_W - 8, r.valid ? SENSOR_COLORS[i] : GREY, value, true);
  }
}

// The bottom line of the display: network address, or update progress.
bool screenOff = false;    // showing the power-off message
bool countdown = false;    // showing the auto power off countdown
bool footerDirty = false;  // the screen was cleared, so draw it again

void showFooter(const char *text) {
  if (screenOff || countdown || page != PAGE_MAIN) return;
  static char shown[27] = "";
  char line[27];
  snprintf(line, sizeof(line), "%-26s", text);
  if (footerDirty) shown[0] = 0;
  footerDirty = false;
  if (strcmp(line, shown) == 0) return;
  strcpy(shown, line);
  tft.setTextSize(2);
  tft.setTextColor(LGREY, BLACK);
  tft.setCursor(4, 215);
  tft.print(line);
}

// ---------------------------------------------------------------- slope

// Rate of change, a least-squares line through the last SLOPE_WINDOW_S seconds.
// Fed once a second.
constexpr uint16_t SLOPE_WINDOW_S = 60;
constexpr uint8_t SLOPE_SLOTS = 64;
uint32_t slopeMs[SLOPE_SLOTS];
float slopeVal[RTD_COUNT][SLOPE_SLOTS];  // NAN = no reading
uint8_t slopeHead = 0, slopeCount = 0;

void serviceSlope(uint32_t now) {
  static uint32_t lastMs = 0;
  if (now - lastMs < 1000) return;
  lastMs = now;
  slopeMs[slopeHead] = now;
  for (uint8_t i = 0; i < RTD_COUNT; i++) slopeVal[i][slopeHead] = rtds[i].valid ? rtds[i].celsius() : NAN;
  slopeHead = (slopeHead + 1) % SLOPE_SLOTS;
  if (slopeCount < SLOPE_SLOTS) slopeCount++;
}

// C per minute, NAN until the readings in the window cover at least 20 s.
float slopePerMin(uint8_t ch) {
  const uint32_t now = millis();
  float x[SLOPE_SLOTS], y[SLOPE_SLOTS];
  float mx = 0, my = 0, yRef = NAN;
  uint8_t n = 0;
  for (uint8_t k = 0; k < slopeCount; k++) {
    const uint8_t j = (slopeHead + SLOPE_SLOTS - 1 - k) % SLOPE_SLOTS;  // newest first
    const uint32_t age = now - slopeMs[j];
    if (age > SLOPE_WINDOW_S * 1000UL) break;
    if (isnan(slopeVal[ch][j])) continue;
    if (isnan(yRef)) yRef = slopeVal[ch][j];
    x[n] = -(float)age / 1000.0f;
    y[n] = slopeVal[ch][j] - yRef;  // small numbers, for float precision
    mx += x[n];
    my += y[n];
    n++;
  }
  if (n < 5 || x[0] - x[n - 1] < 20) return NAN;
  mx /= n;
  my /= n;
  float sxx = 0, sxy = 0;
  for (uint8_t k = 0; k < n; k++) {
    sxx += (x[k] - mx) * (x[k] - mx);
    sxy += (x[k] - mx) * (y[k] - my);
  }
  return sxy / sxx * 60.0f;
}

// ---------------------------------------------------------------- reference resistors

// Use another reference value. The fault thresholds depend on it, and the
// slope would see the change as a jump in temperature.
void refSet(uint8_t ch, float ohms) {
  RtdChannel &r = rtds[ch];
  r.rref = ohms;
  r.chip.setThresholds(r.rawMin() << 1, r.rawMax() << 1);
  for (float &v : slopeVal[ch]) v = NAN;
}

constexpr int32_t REF_MIN = 40000;  // hundredths of an ohm
constexpr int32_t REF_MAX = 46000;

int32_t refHundredths(float ohms) { return lroundf(ohms * 100); }

// Saved as one number, so it can't be half written: the sketch's value in the
// high 32 bits and the adjusted one in the low 32 bits.
const char *refKey(uint8_t ch) {
  static char key[8];
  snprintf(key, sizeof(key), "ref%u", ch);
  return key;
}

// Only writes to the flash if the saved value changes.
bool refSave(uint8_t ch, int32_t value) {
  const char *key = refKey(ch);
  const int32_t fromSketch = refHundredths(rtds[ch].rrefDefault);
  if (value == fromSketch) return !prefs.isKey(key) || prefs.remove(key);
  const uint64_t packed = (uint64_t)fromSketch << 32 | (uint32_t)value;
  return prefs.getULong64(key, 0) == packed || prefs.putULong64(key, packed) == sizeof(packed);
}

// At startup, before the MAX31865s are set up.
void refLoad() {
  for (uint8_t i = 0; i < RTD_COUNT; i++) {
    RtdChannel &r = rtds[i];
    const char *key = refKey(i);
    const char *source = "from the sketch";
    if (prefs.isKey(key)) {
      const uint64_t packed = prefs.getULong64(key, 0);
      const int32_t value = (int32_t)(uint32_t)packed;
      if ((int32_t)(packed >> 32) == refHundredths(r.rrefDefault) && value >= REF_MIN && value <= REF_MAX) {
        r.rref = value / 100.0f;
        source = "saved from the menu";
      } else {
        prefs.remove(key);
        source = "from the sketch, it changed so the saved one was dropped";
      }
    }
    logMsg("%s: reference %.2f ohms (%s)", r.name, r.rref, source);
  }
}

// ---------------------------------------------------------------- history

int16_t tempHistory[RTD_COUNT][HISTORY_POINTS];  // hundredths of a degree
constexpr int16_t HIST_NONE = INT16_MIN;
uint16_t histHead = 0;  // next slot to write
uint16_t histCount = 0;
uint32_t histTotal = 0;  // points since power-up, so the graph knows when to redraw

void serviceHistory(uint32_t now) {
  static uint32_t lastMs = 0;
  if (now - lastMs < HISTORY_INTERVAL_S * 1000UL) return;
  lastMs = now;
  for (uint8_t i = 0; i < RTD_COUNT; i++) {
    int16_t point = HIST_NONE;
    if (rtds[i].valid) {
      const float v = rtds[i].celsius() * 100.0f;
      if (v > -32000 && v < 32000) point = lroundf(v);  // has to fit in 16 bits
    }
    tempHistory[i][histHead] = point;
  }
  histHead = (histHead + 1) % HISTORY_POINTS;
  if (histCount < HISTORY_POINTS) histCount++;
  histTotal++;
}

// ---------------------------------------------------------------- settings

void percentText(uint16_t value, char *text, size_t size) { snprintf(text, size, "%u%%", value); }

void secondsText(uint16_t value, char *text, size_t size) {
  if (value == 0) snprintf(text, size, "never");
  else if (value < 60) snprintf(text, size, "%u s", value);
  else snprintf(text, size, "%u min", value / 60);
}

void minutesText(uint16_t value, char *text, size_t size) {
  if (value == 0) snprintf(text, size, "never");
  else if (value < 60) snprintf(text, size, "%u min", value);
  else snprintf(text, size, "%u h", value / 60);
}

constexpr uint16_t BRIGHTNESS_PERCENT[] = { 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80, 85, 90, 95, 100 };
constexpr uint16_t SCREEN_OFF_S[] = { 30, 60, 120, 300, 600, 1800, 0 };  // 0 = never
constexpr uint16_t AUTO_OFF_MIN[] = { 0, 15, 30, 60, 120, 240, 480 };    // 0 = never

enum : uint8_t { SET_BRIGHTNESS, SET_SCREEN_OFF, SET_AUTO_OFF, SETTING_COUNT };
Setting settings[SETTING_COUNT] = {
  { "Brightness", "", "bright", BRIGHTNESS_PERCENT, sizeof(BRIGHTNESS_PERCENT) / 2, 100, percentText, 100 },
  { "Screen off", "after the last input", "screenoff", SCREEN_OFF_S, sizeof(SCREEN_OFF_S) / 2, 120, secondsText, 120 },
  { "Auto off", "after the last input", "autooff", AUTO_OFF_MIN, sizeof(AUTO_OFF_MIN) / 2, 0, minutesText, 0 },
};

// Its place in the list, or -1 if it isn't there
int settingFind(const Setting &s, uint16_t value) {
  for (int i = 0; i < s.count; i++) {
    if (s.choices[i] == value) return i;
  }
  return -1;
}

// Only writes to the flash if the saved value changes. The default isn't saved.
bool settingSave(const Setting &s) {
  if (s.value == s.standard) return !prefs.isKey(s.key) || prefs.remove(s.key);
  if (prefs.isKey(s.key) && prefs.getUShort(s.key, s.standard) == s.value) return true;
  return prefs.putUShort(s.key, s.value) == sizeof(s.value);
}

// Anything that isn't in the list is ignored.
void settingsLoad() {
  for (Setting &s : settings) {
    if (!prefs.isKey(s.key)) continue;
    const uint16_t saved = prefs.getUShort(s.key, s.standard);
    if (settingFind(s, saved) >= 0) s.value = saved;
    else logMsg("%s: ignored the saved value, %u", s.label, saved);
  }
}

// ---------------------------------------------------------------- backlight

uint32_t lastTouchMs = 0;  // last time the encoder or a button was used

uint32_t wokeMs = 0;       // last time the backlight came back on
bool backlightOn = false;
uint32_t idleSinceMs = 0;  // the auto power off counts from here

// Equal steps in percent look like equal steps in brightness (CIE lightness).
// Never 0 unless percent is, so the lowest step can still be seen.
uint32_t backlightDuty(uint16_t percent) {
  if (percent == 0) return 0;
  const float light = percent > 8 ? powf((percent + 16) / 116.0f, 3) : percent / 903.3f;
  return max(1L, lroundf(light * ((1 << BACKLIGHT_BITS) - 1)));
}

void backlightUpdate() {
  static int32_t shown = -1;
  const int32_t duty = backlightDuty(backlightOn ? settings[SET_BRIGHTNESS].value : BACKLIGHT_IDLE);
  if (duty == shown) return;
  shown = duty;
  ledcWrite(PIN_BACKLIGHT, duty);
}

void backlightWake() {
  if (!backlightOn) wokeMs = millis();
  lastTouchMs = millis();
  backlightOn = true;
  backlightUpdate();
}

void countdownEnd();

void serviceBacklight() {
  static int32_t lastTicks = 0;
  const int32_t ticks = encoder.ticks();
  const uint32_t timeoutMs = settings[SET_SCREEN_OFF].value * 1000UL;
  if (ticks != lastTicks || encoder.isButtonAHeld() || encoder.isButtonBHeld()) {
    lastTicks = ticks;
    backlightWake();
    idleSinceMs = lastTouchMs;
    countdownEnd();
  } else if (timeoutMs && !countdown && millis() - lastTouchMs >= timeoutMs) {
    backlightOn = false;
  }
  backlightUpdate();
}

// ---------------------------------------------------------------- battery and power

float batteryV = 0;  // smoothed, 0 until the first reading
bool batteryLow = false;
bool holdReleased = false;     // the power hold has been let go
uint32_t holdReleasedMs = 0;

bool batteryPresent() { return batteryV > BATTERY_NONE_V; }

// How long the last run took. Saved in the flash when switching off, and shown
// on the web page after the next start.
struct LastRun {
  uint32_t seconds;  // 0 = nothing saved
  float startV;      // battery, 0 = none
  float endV;
  char reason[16];
};
LastRun lastRun = {};
float startV = 0;  // the battery at the start of this run

void lastRunLoad() {
  LastRun saved;
  if (prefs.getBytesLength("lastRun") != sizeof(saved)) return;
  if (prefs.getBytes("lastRun", &saved, sizeof(saved)) != sizeof(saved)) return;
  saved.reason[sizeof(saved.reason) - 1] = 0;
  lastRun = saved;
  logMsg("Last run: %lu h %lu min, %.2f to %.2f V, %s", (unsigned long)(saved.seconds / 3600),
         (unsigned long)(saved.seconds / 60 % 60), saved.startV, saved.endV, saved.reason);
}

void lastRunSave(const char *reason) {
  const uint32_t seconds = millis() / 1000;
  if (seconds < LAST_RUN_MIN_S) return;
  LastRun run = {};
  run.seconds = seconds;
  run.startV = startV;
  run.endV = batteryPresent() ? batteryV : 0;
  strlcpy(run.reason, reason, sizeof(run.reason));
  if (prefs.putBytes("lastRun", &run, sizeof(run)) != sizeof(run)) logMsg("The run time couldn't be saved");
}

void drawScreen();
void pageClose();

// Let go of the power. The supply runs on for a few seconds, then switches off.
// message is for the display, reason for the saved run.
void powerOff(const char *message, const char *reason) {
  if (holdReleased) return;
  logMsg("Switching off: %s", reason);
  lastRunSave(reason);
  digitalWrite(PIN_POWER_HOLD, LOW);
  holdReleased = true;
  holdReleasedMs = millis();
  screenOff = true;
  countdown = false;
  pageClose();  // drops a reference value that wasn't saved
  backlightWake();  // so the message can be seen

  tft.fillScreen(BLACK);
  tft.setTextSize(3);
  tft.setTextColor(WHITE, BLACK);
  tft.setCursor(4, 90);
  tft.print(message);
  tft.setTextSize(2);
  tft.setTextColor(LGREY, BLACK);
  tft.setCursor(4, 130);
  tft.print("Switching off...");
}

// Still running long after letting go means USB is powering the board. Carry
// on, but leave the hold low so it switches off when USB is unplugged.
void serviceHold(uint32_t now) {
  if (!screenOff || now - holdReleasedMs < 15000) return;
  screenOff = false;
  footerDirty = true;
  logMsg("Still powered, probably by USB");
  drawScreen();
}

void batteryShow() {
  if (countdown || page == PAGE_GRAPH) return;  // the graph has its own
  char text[24];
  if (!batteryPresent()) strcpy(text, "USB");
  else snprintf(text, sizeof(text), "%s%.2f V", batteryLow ? "LOW " : "", batteryV);
  char line[14];
  snprintf(line, sizeof(line), "%13.13s", text);
  tft.setTextSize(2);
  tft.setTextColor(batteryLow ? RED : LGREY, BLACK);
  tft.setCursor(SCREEN_W - 4 - 13 * 12, 8);
  tft.print(line);
}

void serviceBattery(uint32_t now) {
  static uint32_t lastMs = 0;
  static uint32_t okMs = 0;  // last time the battery wasn't empty
  if (lastMs && now - lastMs < 500) return;

  uint32_t mv = 0;
  for (uint8_t i = 0; i < 16; i++) mv += analogReadMilliVolts(PIN_BATTERY);
  const float v = mv / 16.0f / 1000.0f * BATTERY_DIVIDER;
  // follow a big step (battery plugged in or out) at once, smooth the rest
  batteryV = (!lastMs || fabsf(v - batteryV) > 0.5f) ? v : batteryV + 0.2f * (v - batteryV);
  lastMs = now ? now : 1;
  if (!startV && now >= 10000 && batteryPresent()) startV = batteryV;  // settled by then

  const bool wasLow = batteryLow;
  if (!batteryPresent()) batteryLow = false;
  else if (batteryV < BATTERY_WARN_V) batteryLow = true;
  else if (batteryV > BATTERY_WARN_CLEAR_V) batteryLow = false;
  if (batteryLow && !wasLow) logMsg("Battery low: %.2f V", batteryV);

  if (!batteryPresent() || batteryV >= BATTERY_OFF_V) okMs = now;
  else if (now - okMs >= BATTERY_OFF_MS) powerOff("Battery empty", "battery empty");

  if (!screenOff) batteryShow();
}

// Hold the second button down to switch off.
void servicePowerButton(uint32_t now) {
  static uint32_t upMs = 0;
  if (!encoder.isButtonBHeld()) upMs = now;
  else if (now - upMs >= POWER_BUTTON_MS) powerOff("Goodbye", "button");
}

// Switch off after a while without input, if that's set in the menu. The
// display counts down first, and any input stops it.
//
// Without a battery it's running from USB and can't switch off. If it has a
// battery and USB as well, it tries once: after that the power hold is off,
// and it stops when USB is unplugged.
void serviceAutoOff() {
  static uint32_t startMs = 0;
  static uint32_t shownS = 0;
  const uint32_t ms = millis();
  const uint32_t limitMs = settings[SET_AUTO_OFF].value * 60000UL;
  if (!limitMs || !batteryPresent() || holdReleased) {
    idleSinceMs = ms;  // the time starts when it can switch off
    countdownEnd();
    return;
  }

  if (!countdown) {
    if (ms - idleSinceMs < limitMs - AUTO_OFF_COUNTDOWN_MS) return;
    logMsg("No input, switching off in %u s", (unsigned)(AUTO_OFF_COUNTDOWN_MS / 1000));
    countdown = true;
    startMs = ms;
    shownS = 0;
    backlightWake();
    tft.fillScreen(BLACK);
    tft.setTextSize(3);
    tft.setTextColor(WHITE, BLACK);
    tft.setCursor(4, 40);
    tft.print("Switching off in");
    tft.setTextSize(2);
    tft.setTextColor(LGREY, BLACK);
    tft.setCursor(4, 190);
    tft.print("Turn or press to stay on");
  }

  const uint32_t passedMs = ms - startMs;
  if (passedMs >= AUTO_OFF_COUNTDOWN_MS) {
    powerOff("Auto power off", "auto off");
    return;
  }
  const uint32_t leftS = (AUTO_OFF_COUNTDOWN_MS - passedMs + 999) / 1000;
  if (leftS == shownS) return;
  shownS = leftS;
  char text[12];
  snprintf(text, sizeof(text), "%u", (unsigned)leftS);
  showBig(120, 100, 80, WHITE, text, true);
}

// ---------------------------------------------------------------- web

// Chart.js is served by the device itself, so the graph works without internet.
const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>RTD reader</title>
<script src="/chart.umd.js"></script>
<style>
body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:0;padding:16px}
h1{font-size:1.2em;margin:0 0 12px}
.cards{display:flex;flex-wrap:wrap;gap:12px}
.c{background:#222;border-radius:8px;padding:12px;border-left:4px solid;flex:1 1 220px;max-width:320px}
.n{color:#9ab;font-size:.9em}.t{font-size:2.6em;font-weight:600;margin-top:4px}
.r{color:#999;font-size:.8em}.sl{color:#cbd5e1;font-size:.95em;margin:2px 0}
#b{color:#999;font-size:.9em;margin-bottom:12px}#b.low{color:#e66;font-weight:600}
.bad .t{color:#e66;font-size:1.4em}
.chart{background:#222;border-radius:8px;padding:10px;margin-top:12px;height:360px}
#s,#l{color:#999;font-size:.8em;margin-top:12px}#l{margin-top:4px}
</style></head><body>
<h1>RTD reader</h1>
<div id="b">&nbsp;</div>
<div class="cards" id="cards"></div>
<div class="chart"><canvas id="chart"></canvas></div><div id="s"></div><div id="l"></div>
<script>
const $=id=>document.getElementById(id),colors=['#3b82f6','#f59e0b'];
let chart=null,interval=5,lastAdd=0,maxPoints=600;
function fmtSlope(v){return (v>0?'+':v<0?'\u2212':'')+Math.abs(v).toFixed(3)+' \u00b0C/min';}
function label(t){return new Date(t).toLocaleTimeString([],{hour:'2-digit',minute:'2-digit',second:'2-digit'});}
function makeCards(ch){
 ch.forEach((c,i)=>{
  const e=document.createElement('div');e.id='card'+i;e.className='c';e.style.borderLeftColor=colors[i];
  e.innerHTML='<div class="n"></div><div class="t">--</div><div class="sl">&nbsp;</div><div class="r">&nbsp;</div>';
  $('cards').appendChild(e);
 });
}
function showCard(c,i){
 const e=$('card'+i),ok=c.status==='ok',set=(q,t)=>{e.querySelector(q).textContent=t;};
 e.className=ok?'c':'c bad';
 set('.n',c.name);
 set('.t',ok?c.temp_c.toFixed(2)+' \u00b0C':c.message);
 set('.sl',ok?(c.slope_c_per_min!=null?fmtSlope(c.slope_c_per_min):'slope --'):'\u00a0');
 set('.r',ok?c.ohms.toFixed(2)+' \u03a9 \u00b7 raw '+c.raw:'\u00a0');
}
function makeChart(ch){
 chart=new Chart($('chart'),{type:'line',
  data:{labels:[],datasets:ch.map((c,i)=>({label:c.name,data:[],borderColor:colors[i],backgroundColor:colors[i],
   borderWidth:2,pointRadius:0,tension:0.2,spanGaps:false}))},
  options:{responsive:true,maintainAspectRatio:false,animation:false,interaction:{mode:'index',intersect:false},
   plugins:{legend:{labels:{color:'#ccc',boxHeight:2}},tooltip:{callbacks:{label:c=>c.dataset.label+': '+(c.parsed.y==null?'-':c.parsed.y.toFixed(2)+' \u00b0C')}}},
   scales:{x:{ticks:{color:'#999',maxTicksLimit:8,maxRotation:0}},y:{ticks:{color:'#999'},title:{display:true,text:'\u00b0C',color:'#999'}}}}});
}
function addPoint(t,vals){
 const d=chart.data;d.labels.push(label(t));d.datasets.forEach((s,i)=>s.data.push(vals[i]));
 if(d.labels.length>maxPoints){d.labels.shift();d.datasets.forEach(s=>s.data.shift());}
}
async function loadHistory(ch){
 makeChart(ch);
 try{
  const h=await (await fetch('/api/history',{cache:'no-store'})).json();
  interval=h.interval_s;maxPoints=h.max_points;
  const n=h.ch[0].length,now=Date.now();
  for(let k=0;k<n;k++)addPoint(now-(n-1-k)*interval*1000,h.ch.map(a=>a[k]));
  chart.update();
 }catch(e){}
 lastAdd=Date.now();
}
async function tick(){
 try{
  const d=await (await fetch('/api/temps',{cache:'no-store'})).json(),ch=d.channels,b=d.battery;
  if(!$('card0'))makeCards(ch);
  ch.forEach(showCard);
  $('b').className=b.status==='low'?'low':'';
  $('b').textContent=b.volts==null?'USB power':'Battery '+b.volts.toFixed(2)+' V'+(b.status==='low'?', charge it soon':'');
  const h=d.health;
  $('s').textContent=`uptime ${h.uptime_s} s \u00b7 RSSI ${h.rssi} dBm \u00b7 RAM free ${(h.heap_free/1024).toFixed(0)} KB (min ${(h.heap_min/1024).toFixed(0)}) \u00b7 last start: ${h.reset_reason}`;
  const l=d.last_run;
  $('l').textContent=l?`last run: ${Math.floor(l.uptime_s/3600)} h ${Math.floor(l.uptime_s/60)%60} min`+(l.start_v&&l.end_v?`, ${l.start_v.toFixed(2)} to ${l.end_v.toFixed(2)} V`:'')+`, ${l.reason}`:'';
  if(!chart&&typeof Chart!=='undefined')await loadHistory(ch);
  if(chart&&Date.now()-lastAdd>=interval*1000){
   lastAdd=Date.now();addPoint(lastAdd,ch.map(c=>c.status==='ok'?c.temp_c:null));chart.update();
  }
 }catch(e){$('s').textContent='connection lost';}
}
tick();setInterval(tick,1000);
</script></body></html>)rawliteral";

void addCommonHeaders() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", "no-store");
}

void handleRoot() {
  addCommonHeaders();
  server.send_P(200, "text/html", INDEX_HTML);
}

// A number for the JSON replies, or null when there's no reading.
String jsonNumber(float value, int digits) {
  return isnan(value) ? String("null") : String(value, digits);
}

void handleTemps() {
  const uint32_t now = millis();
  String s;
  s.reserve(1250);
  s += "{\"device\":\"";
  s += HOSTNAME;
  s += "\",\"uptime_s\":";
  s += now / 1000;
  s += ",\"rssi\":";
  s += WiFi.RSSI();
  s += ",\"health\":";
  s += healthJson();
  s += ",\"battery\":{\"volts\":";
  s += jsonNumber(batteryPresent() ? batteryV : NAN, 2);
  s += ",\"status\":\"";
  s += !batteryPresent() ? "none" : batteryLow ? "low" : "ok";
  s += "\"},\"last_run\":";
  if (!lastRun.seconds) {
    s += "null";
  } else {
    s += "{\"uptime_s\":";
    s += lastRun.seconds;
    s += ",\"start_v\":";
    s += jsonNumber(lastRun.startV ? lastRun.startV : NAN, 2);
    s += ",\"end_v\":";
    s += jsonNumber(lastRun.endV ? lastRun.endV : NAN, 2);
    s += ",\"reason\":\"";
    s += lastRun.reason;
    s += "\"}";
  }
  s += ",\"channels\":[";
  for (uint8_t i = 0; i < RTD_COUNT; i++) {
    RtdChannel &r = rtds[i];
    if (i) s += ',';
    s += "{\"ch\":";
    s += i;
    s += ",\"name\":\"";
    s += r.name;
    s += "\",\"temp_c\":";
    s += jsonNumber(r.valid ? r.celsius() : NAN, 3);
    s += ",\"ohms\":";
    s += jsonNumber(r.valid ? r.ohms() : NAN, 3);
    s += ",\"rref\":";
    s += String(r.rref, 2);
    s += ",\"raw\":";
    s += r.valid ? String(lroundf(r.raw)) : String("null");
    s += ",\"status\":\"";
    s += r.code;
    s += "\",\"message\":\"";
    s += r.status;
    s += "\",\"age_ms\":";
    s += r.readMs ? String(now - r.readMs) : String("null");
    s += ",\"slope_c_per_min\":";
    s += jsonNumber(r.valid ? slopePerMin(i) : NAN, 4);
    s += '}';
  }
  s += "]}";
  addCommonHeaders();
  server.send(200, "application/json", s);
}

void handleTemp() {
  addCommonHeaders();
  int ch = 0;
  if (server.hasArg("ch")) {
    const String arg = server.arg("ch");
    ch = arg == "0" ? 0 : arg == "1" ? 1 : -1;
  }
  if (ch < 0 || ch >= RTD_COUNT) {
    server.send(400, "text/plain", "ch must be 0 or 1\n");
    return;
  }
  server.send(200, "text/plain", rtds[ch].valid ? String(rtds[ch].celsius(), 3) : String("nan"));
}

// {"interval_s":5,"max_points":600,"ch":[[oldest..newest],[oldest..newest]]}
void handleHistory() {
  String s;
  s.reserve(80 + RTD_COUNT * histCount * 8);
  s += "{\"interval_s\":";
  s += HISTORY_INTERVAL_S;
  s += ",\"max_points\":";
  s += HISTORY_POINTS;
  s += ",\"ch\":[";
  const uint16_t start = (histHead + HISTORY_POINTS - histCount) % HISTORY_POINTS;
  for (uint8_t i = 0; i < RTD_COUNT; i++) {
    s += i ? ",[" : "[";
    for (uint16_t k = 0; k < histCount; k++) {
      const int16_t v = tempHistory[i][(start + k) % HISTORY_POINTS];
      if (k) s += ',';
      s += v == HIST_NONE ? String("null") : String(v / 100.0f, 2);
    }
    s += ']';
  }
  s += "]}";
  addCommonHeaders();
  server.send(200, "application/json", s);
}

void handleChartJs() {
  server.sendHeader("Cache-Control", "max-age=86400");
  server.sendHeader("Content-Encoding", "gzip");
  server.send_P(200, "application/javascript", (PGM_P)chart_js_gz, chart_js_gz_len);
}

// The log ring buffer, oldest line first
void handleLog() {
  String s;
  s.reserve(sizeof(logBuf));
  if (logWrapped) {
    s.concat(logBuf + logHead, sizeof(logBuf) - logHead);
    s.remove(0, s.indexOf('\n') + 1);  // the oldest line is cut off
  }
  s.concat(logBuf, logHead);
  addCommonHeaders();
  server.send(200, "text/plain", s);
}

// ---------------------------------------------------------------- updates over WiFi

// Off unless secrets.h defines OTA_PASSWORD: without a password anyone on the
// network could replace the firmware. The update runs inside
// ArduinoOTA.handle(), so there are no readings until it's done. If it fails,
// the old firmware keeps running.
#if defined(OTA_PASSWORD)
void otaBegin() {
  static_assert(sizeof(OTA_PASSWORD) > 1, "OTA_PASSWORD in secrets.h is empty");
  ArduinoOTA.setPort(3232);
  ArduinoOTA.setHostname(HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() {
    pageClose();  // the progress is shown on the main screen
    countdownEnd();
    logMsg("Update started");
    showFooter("Updating...");
  });
  ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
    feedLoopWDT();  // loop() is stopped until the update is done
    const unsigned pct = total ? done * 100ULL / total : 0;
    char text[27];
    snprintf(text, sizeof(text), "Updating... %u%%", pct / 10 * 10);
    showFooter(text);  // only draws when the text changes, every 10 %
  });
  ArduinoOTA.onEnd([]() {
    logMsg("Update done, restarting");
    showFooter("Update done, restarting");
  });
  ArduinoOTA.onError([](ota_error_t e) {
    idleSinceMs = millis();  // the auto power off starts again
    if (e == OTA_AUTH_ERROR) logMsg("Update failed (wrong password)");
    else logMsg("Update failed (error %u)", (unsigned)e);
  });
  ArduinoOTA.begin();  // uses the mDNS started in serviceWifi()
  logMsg("Updates over WiFi are on");
}
#endif

// ---------------------------------------------------------------- WiFi

bool wifiOn = true;  // changed from the menu
bool wifiConnected = false;
bool wifiServices = false;  // web server and updates are running
uint32_t lastWifiBeginMs = 0;

void wifiBegin() {
#if USE_STATIC_IP
  if (!WiFi.config(STATIC_IP, STATIC_GATEWAY, STATIC_SUBNET, STATIC_DNS)) logMsg("WiFi: static IP not accepted");
#endif
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWifiBeginMs = millis();
}

void wifiStart() {
  WiFi.persistent(false);
  WiFi.setHostname(HOSTNAME);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  wifiBegin();
}

// Stops everything that uses the network, then the radio.
void wifiStop() {
  if (wifiServices) {
    server.stop();
#if defined(OTA_PASSWORD)
    ArduinoOTA.end();  // also stops mDNS
#else
    MDNS.end();
#endif
  }
  wifiServices = false;
  wifiConnected = false;
  WiFi.setAutoReconnect(false);
  WiFi.disconnect();
  if (!WiFi.mode(WIFI_OFF)) logMsg("WiFi: the radio didn't switch off");
}

void networkSetup() {
  server.on("/", handleRoot);
  server.on("/api/temps", handleTemps);
  server.on("/api/temp", handleTemp);
  server.on("/api/history", handleHistory);
  server.on("/log", handleLog);
  server.on("/chart.umd.js", handleChartJs);
  server.onNotFound([]() { server.send(404, "text/plain", "not found\n"); });

  wifiOn = prefs.getBool("wifi", true);
  if (wifiOn) wifiStart();
  else logMsg("WiFi is off, turn it on from the menu");
}

void serviceWifi(uint32_t now) {
  static uint32_t lastCheckMs = 0;

  if (wifiServices) {
    server.handleClient();
#if defined(OTA_PASSWORD)
    ArduinoOTA.handle();
#endif
  }

  if (now - lastCheckMs < 500) return;
  lastCheckMs = now;
  if (!wifiOn) {
    showFooter("WiFi off");
    return;
  }
  const bool connected = WiFi.status() == WL_CONNECTED;
  if (connected && !wifiConnected) {
    logMsg("WiFi connected: %s  RSSI %d dBm", WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
    if (!wifiServices) {
      wifiServices = true;
      server.begin();
      if (!MDNS.begin(HOSTNAME)) logMsg("mDNS failed to start");
#if defined(OTA_PASSWORD)
      otaBegin();
#else
      logMsg("Updates over WiFi are off: no OTA_PASSWORD in secrets.h");
#endif
      MDNS.addService("http", "tcp", 80);
    }
  } else if (!connected && wifiConnected) {
    logMsg("WiFi lost, reconnecting");
  }
  wifiConnected = connected;

  if (connected) showFooter(("http://" + WiFi.localIP().toString()).c_str());
  else showFooter("WiFi connecting...");

  // The core retries on its own; start over if that hasn't worked within 30 s.
  if (!connected && millis() - lastWifiBeginMs > 30000) {
    logMsg("WiFi: restarting connection");
    WiFi.disconnect();
    wifiBegin();
  }
}

// The parts of the screen that don't change
void drawScreen() {
  tft.fillScreen(BLACK);
  tft.setTextSize(2);
  tft.setTextColor(LGREY, BLACK);
  tft.setCursor(4, 8);
  tft.print("RTD reader");
}

// ---------------------------------------------------------------- menu

constexpr uint32_t MENU_TIMEOUT_MS = 60000;  // back to the main screen; not for the graph
constexpr uint32_t KNOB_HOLD_MS = 1000;      // hold the knob to go back to the main screen
constexpr int KNOB_DIRECTION = 1;            // -1 if the knob works backwards
constexpr int KNOB_TICKS = 4;                // per click

// One line of size 2 text is 26 characters. Text is padded to its full width,
// so it overwrites what was there without flicker.
void showText(int x, int y, uint8_t size, uint16_t color, int width, const char *text, uint16_t background = BLACK) {
  char line[27];
  snprintf(line, sizeof(line), "%-*.*s", width, width, text);
  tft.setTextSize(size);
  tft.setTextColor(color, background);
  tft.setCursor(x, y);
  tft.print(line);
}

// The menu. To add an option, add a line to MENU. value fills in the text on
// the right (or nullptr), select runs when the knob is pressed.
struct MenuItem {
  const char *label;
  void (*value)(uint8_t arg, char *text, size_t size);
  void (*select)(uint8_t arg);
  uint8_t arg;  // passed to both, e.g. the sensor
};

void refText(uint8_t ch, char *text, size_t size) { snprintf(text, size, "%.2f", rtds[ch].rref); }

void wifiText(uint8_t, char *text, size_t size) {
  snprintf(text, size, "%s", !wifiOn ? "off" : wifiConnected ? "on" : "connecting");
}

void graphOpen(uint8_t);
void refOpen(uint8_t ch);
void settingText(uint8_t i, char *text, size_t size) { settings[i].format(settings[i].value, text, size); }
void settingOpen(uint8_t i);
void wifiToggle(uint8_t);
void menuExit(uint8_t) { pageClose(); }

const MenuItem MENU[] = {
  { "Graph", nullptr, graphOpen, 0 },
  { "Sensor 1 ref", refText, refOpen, 0 },
  { "Sensor 2 ref", refText, refOpen, 1 },
  { "Brightness", settingText, settingOpen, SET_BRIGHTNESS },
  { "Screen off", settingText, settingOpen, SET_SCREEN_OFF },
  { "Auto off", settingText, settingOpen, SET_AUTO_OFF },
  { "WiFi", wifiText, wifiToggle, 0 },
  { "Exit", nullptr, menuExit, 0 },
};
constexpr int MENU_COUNT = sizeof(MENU) / sizeof(MENU[0]);
constexpr int MENU_ROWS = 8;  // that fit on the display, the rest scrolls

int menuCursor = 0;
int menuTop = 0;                 // first item shown
char menuShown[MENU_ROWS][28];   // what's on the display, so only changes are drawn
const char *menuNote = "";

void menuDraw() {
  if (menuCursor < menuTop) menuTop = menuCursor;
  if (menuCursor >= menuTop + MENU_ROWS) menuTop = menuCursor - MENU_ROWS + 1;
  for (int row = 0; row < MENU_ROWS && menuTop + row < MENU_COUNT; row++) {
    const MenuItem &item = MENU[menuTop + row];
    const bool selected = menuTop + row == menuCursor;
    char value[11] = "";
    if (item.value) item.value(item.arg, value, sizeof(value));
    char line[28];  // the first character only says whether it's selected
    snprintf(line, sizeof(line), "%c %-14.14s%10.10s ", selected ? '>' : ' ', item.label, value);
    if (strcmp(line, menuShown[row]) == 0) continue;
    strcpy(menuShown[row], line);
    showText(4, 34 + row * 22, 2, selected ? BLACK : WHITE, 26, line + 1, selected ? WHITE : BLACK);
  }
}

void menuOpen() {
  page = PAGE_MENU;
  tft.fillScreen(BLACK);
  memset(menuShown, 0, sizeof(menuShown));
  showText(4, 8, 2, LGREY, 13, "Menu");
  showText(4, 215, 2, *menuNote ? RED : GREY, 26, *menuNote ? menuNote : "Turn, press. Hold = exit");
  menuNote = "";
  batteryShow();
  menuDraw();
}

void wifiToggle(uint8_t) {
  wifiOn = !wifiOn;
  logMsg("WiFi turned %s from the menu", wifiOn ? "on" : "off");
  if (prefs.putBool("wifi", wifiOn) == 0) logMsg("The WiFi setting couldn't be saved");
  if (wifiOn) wifiStart();
  else wifiStop();
}

// Reference adjustment. The new value is used right away, but only kept if the
// knob is pressed.
uint8_t refCh = 0;
int32_t refEdit = 0;    // hundredths of an ohm
float refBefore = 0;    // to go back to
bool refDirty = false;  // draw now instead of at the next refresh

void refOpen(uint8_t ch) {
  page = PAGE_REF;
  refCh = ch;
  refBefore = rtds[ch].rref;
  refEdit = refHundredths(refBefore);
  refDirty = true;
  tft.fillScreen(BLACK);
  showText(4, 8, 2, LGREY, 13, MENU[menuCursor].label);
  batteryShow();
  showText(248, 68, 2, LGREY, 4, "ohms");
  char text[27];
  snprintf(text, sizeof(text), "In the sketch: %.2f", rtds[ch].rrefDefault);
  showText(4, 88, 2, GREY, 26, text);
  showText(224, 134, 2, GREY, 4, "diff");
  showText(4, 193, 2, GREY, 26, "Press = save, hold = undo");
  showText(4, 215, 2, GREY, 26, "K0 = value in the sketch");
}

void refChange(int32_t value) {
  value = constrain(value, REF_MIN, REF_MAX);
  if (value == refEdit) return;
  refEdit = value;
  refSet(refCh, value / 100.0f);
  refDirty = true;
}

void refTurn(int steps, uint32_t msPerStep) {
  const int size = msPerStep < 40 ? 50 : msPerStep < 90 ? 10 : 1;  // faster when spun
  refChange(refEdit + steps * size);
}

void refAccept() {
  RtdChannel &r = rtds[refCh];
  if (refSave(refCh, refEdit)) {
    logMsg("%s: reference saved, %.2f ohms", r.name, r.rref);
  } else {
    logMsg("%s: reference %.2f ohms couldn't be saved", r.name, r.rref);
    menuNote = "Not saved! Try again";
  }
  menuOpen();
}

void refTemp(int y, uint8_t ch) {
  RtdChannel &r = rtds[ch];
  char text[27];
  if (r.valid) snprintf(text, sizeof(text), "%u %.3f C", ch + 1, r.celsius());
  else snprintf(text, sizeof(text), "%u --.---", ch + 1);
  showText(4, y, 3, r.valid ? SENSOR_COLORS[ch] : GREY, 12, text);
}

void refDraw(uint32_t now) {
  static uint32_t lastMs = 0;
  if (!refDirty && now - lastMs < RTD_SHOW_MS) return;
  lastMs = now;
  RtdChannel &r = rtds[refCh];
  char text[27];
  if (refDirty) {
    snprintf(text, sizeof(text), "%.2f", r.rref);
    showBig(4, 36, 240, WHITE, text);
    refDirty = false;
  }
  if (r.valid) snprintf(text, sizeof(text), "%.3f ohms", r.ohms());
  else snprintf(text, sizeof(text), "%s", r.status);
  showText(4, 108, 2, r.valid ? LGREY : RED, 26, text);

  // Both temperatures, so one sensor can be matched to the other
  const uint8_t otherCh = (refCh + 1) % RTD_COUNT;
  RtdChannel &other = rtds[otherCh];
  refTemp(130, refCh);
  refTemp(158, otherCh);
  if (r.valid && other.valid) snprintf(text, sizeof(text), "%+.3f", r.celsius() - other.celsius());
  else strcpy(text, "--");
  showText(224, 162, 2, WHITE, 8, text);
}

// ---------------------------------------------------------------- settings page

// Like the reference adjustment: used right away, kept if the knob is pressed.
uint8_t setIndex = 0;
uint16_t setBefore = 0;  // to go back to

void settingDraw() {
  char text[11];
  settingText(setIndex, text, sizeof(text));
  showBig(4, 70, SCREEN_W - 8, WHITE, text);
}

void settingOpen(uint8_t i) {
  const Setting &s = settings[i];
  page = PAGE_SETTING;
  setIndex = i;
  setBefore = s.value;
  tft.fillScreen(BLACK);
  showText(4, 8, 2, LGREY, 14, s.label);
  batteryShow();
  settingDraw();
  showText(4, 134, 2, GREY, 26, s.note);
  showText(4, 193, 2, GREY, 26, "Press = save, hold = undo");
  char standard[11];
  s.format(s.standard, standard, sizeof(standard));
  char text[27];
  snprintf(text, sizeof(text), "K0 = default (%s)", standard);
  showText(4, 215, 2, GREY, 26, text);
}

void settingChange(uint16_t value) {
  if (value == settings[setIndex].value) return;
  settings[setIndex].value = value;
  settingDraw();
  backlightUpdate();
}

void settingTurn(int steps) {
  const Setting &s = settings[setIndex];
  settingChange(s.choices[constrain(settingFind(s, s.value) + steps, 0, s.count - 1)]);
}

void settingAccept() {
  const Setting &s = settings[setIndex];
  char text[11];
  settingText(setIndex, text, sizeof(text));
  if (settingSave(s)) {
    logMsg("%s: %s", s.label, text);
  } else {
    logMsg("%s: %s couldn't be saved", s.label, text);
    menuNote = "Not saved! Try again";
  }
  menuOpen();
}

// ---------------------------------------------------------------- graph

// Drawn from the same history as the web page. Each column is put together in
// memory and sent once, so there's no flicker.
constexpr int GRAPH_X = 64;
constexpr int GRAPH_Y = 32;  // the top label starts 8 higher, just below the header
constexpr int GRAPH_W = SCREEN_W - GRAPH_X;
constexpr int GRAPH_H = 168;
constexpr uint8_t GRAPH_MINUTES[] = { 5, 10, 25, 50 };  // turn the knob to change
constexpr int GRAPH_SPANS = sizeof(GRAPH_MINUTES);
static_assert(GRAPH_MINUTES[GRAPH_SPANS - 1] * 60 <= HISTORY_POINTS * HISTORY_INTERVAL_S, "longer than the history");

int graphSpan = 1;
bool graphDirty = false;  // draw all of it, not only the new points
int32_t graphLow = 0, graphStep = 0, graphHigh = 0;  // the scale, hundredths of a degree

// The point from this many intervals ago, 0 is the newest
int16_t historyPoint(uint8_t ch, int age) {
  if (age >= histCount) return HIST_NONE;
  return tempHistory[ch][(histHead + HISTORY_POINTS - 1 - age) % HISTORY_POINTS];
}

int graphRow(int32_t value) { return (graphHigh - value) * (GRAPH_H - 1) / (graphHigh - graphLow); }

void graphOpen(uint8_t) {
  page = PAGE_GRAPH;
  graphDirty = true;
  tft.fillScreen(BLACK);
}

// Picks round numbers for the scale. Returns false if there's nothing to show.
bool graphScale(int points) {
  int32_t low = INT32_MAX, high = INT32_MIN;
  for (uint8_t i = 0; i < RTD_COUNT; i++) {
    for (int age = 0; age <= points; age++) {
      const int16_t v = historyPoint(i, age);
      if (v == HIST_NONE) continue;
      low = min(low, (int32_t)v);
      high = max(high, (int32_t)v);
    }
  }
  if (low > high) {
    graphStep = 0;  // draws the scale once there is something
    return false;
  }
  if (high - low < 100) {  // at least 1 C, or the graph is only noise
    low = (low + high) / 2 - 50;
    high = low + 100;
  }
  int32_t step = 20;
  for (const int32_t s : { 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000 }) {
    step = s;
    if (s * 5 >= high - low) break;
  }
  const int32_t newLow = (int32_t)floorf((float)low / step) * step;
  const int32_t newHigh = (int32_t)ceilf((float)high / step) * step;
  if (newLow != graphLow || newHigh != graphHigh || step != graphStep) graphDirty = true;
  graphLow = newLow;
  graphHigh = newHigh;
  graphStep = step;
  return true;
}

void graphLabels() {
  tft.fillRect(0, GRAPH_Y - 8, GRAPH_X, GRAPH_H + 16, BLACK);
  for (int32_t v = graphLow; v <= graphHigh; v += graphStep) {
    char text[12];
    snprintf(text, sizeof(text), "%.*f", graphStep < 100 ? 1 : 0, v / 100.0f);
    const int length = strlen(text);
    const int size = length <= 5 ? 2 : 1;
    showText(GRAPH_X - 3 - length * 6 * size, GRAPH_Y + graphRow(v) - 4 * size, size, LGREY, length, text);
  }
}

void graphTimes() {
  const int minutes = GRAPH_MINUTES[graphSpan];
  char text[12];
  snprintf(text, sizeof(text), "-%d min", minutes);
  showText(GRAPH_X, 208, 2, LGREY, 8, text);
  showText(SCREEN_W - 3 * 12, 208, 2, LGREY, 3, "now");
  showText(GRAPH_X, 230, 1, GREY, 26, "Turn = time, press = exit");
}

void graphPlot() {
  const int points = GRAPH_MINUTES[graphSpan] * 60 / HISTORY_INTERVAL_S;
  const bool any = graphScale(points);
  if (graphDirty) {
    if (any) graphLabels();
    graphTimes();
    graphDirty = false;
  }

  // The rows each sensor's line covers in each column, none if first > last
  static int16_t first[RTD_COUNT][GRAPH_W], last[RTD_COUNT][GRAPH_W];
  for (uint8_t i = 0; i < RTD_COUNT; i++) {
    for (int x = 0; x < GRAPH_W; x++) {
      first[i][x] = GRAPH_H;
      last[i][x] = -1;
    }
    int x1 = 0, y1 = -1;  // the point before (newer), y1 < 0 if there wasn't a reading
    for (int age = 0; any && age <= points; age++) {
      const int16_t v = historyPoint(i, age);
      if (v == HIST_NONE) {
        y1 = -1;  // leaves a gap
        continue;
      }
      const int x = GRAPH_W - 1 - age * (GRAPH_W - 1) / points;
      const int y = graphRow(v);
      if (y1 < 0) {
        x1 = x;
        y1 = y;
      }
      for (int c = x; c <= x1; c++) {
        // from halfway to the last column to halfway to the next one
        const int width = 2 * (x1 - x);
        const int a = width ? y + (y1 - y) * max(2 * (c - x) - 1, 0) / width : y;
        const int b = width ? y + (y1 - y) * min(2 * (c - x) + 1, width) / width : y1;
        first[i][c] = min((int)first[i][c], min(a, b));
        last[i][c] = max((int)last[i][c], max(a, b));
      }
      x1 = x;
      y1 = y;
    }
  }

  uint16_t column[GRAPH_H];
  tft.startWrite();
  for (int x = 0; x < GRAPH_W; x++) {
    const bool timeLine = x % ((GRAPH_W - 1) / 5) == 0;
    for (uint16_t &pixel : column) pixel = timeLine ? DGREY : BLACK;
    if (any) {
      for (int32_t v = graphLow; v <= graphHigh; v += graphStep) column[graphRow(v)] = DGREY;
    }
    for (int y = 0; any && y < GRAPH_H; y++) {
      // lines are 2 pixels thick; where they overlap the colors alternate
      const bool on0 = y >= first[0][x] && y <= last[0][x] + 1;
      const bool on1 = y >= first[1][x] && y <= last[1][x] + 1;
      if (on0 || on1) column[y] = SENSOR_COLORS[on0 && on1 ? (x / 8) % 2 : on1];
    }
    tft.setAddrWindow(GRAPH_X + x, GRAPH_Y, 1, GRAPH_H);
    tft.writePixels(column, GRAPH_H);
  }
  tft.endWrite();
  if (!any) showText(GRAPH_X + 40, GRAPH_Y + 78, 2, LGREY, 11, "No readings");
}

// Current temperatures and battery along the top
void graphHeader() {
  char text[16];
  for (uint8_t i = 0; i < RTD_COUNT; i++) {
    if (rtds[i].valid) snprintf(text, sizeof(text), "%u %.2f", i + 1, rtds[i].celsius());
    else snprintf(text, sizeof(text), "%u --.--", i + 1);
    showText(4 + i * 10 * 12, 4, 2, SENSOR_COLORS[i], 9, text);
  }
  if (batteryPresent()) snprintf(text, sizeof(text), "%.2fV", batteryV);
  else strcpy(text, "  USB");
  showText(SCREEN_W - 4 - 5 * 12, 4, 2, batteryLow ? RED : LGREY, 5, text);
}

void graphDraw(uint32_t now) {
  static uint32_t lastMs = 0;
  static uint32_t drawn = 0;  // histTotal at the last redraw
  if (graphDirty || histTotal != drawn) {
    drawn = histTotal;
    graphPlot();
  }
  if (now - lastMs < RTD_SHOW_MS) return;
  lastMs = now;
  graphHeader();
}

// ---------------------------------------------------------------- knob and pages

// Back to the main screen. A value that wasn't saved is dropped.
void pageClose() {
  if (page == PAGE_MAIN) return;
  if (page == PAGE_REF && rtds[refCh].rref != refBefore) refSet(refCh, refBefore);
  if (page == PAGE_SETTING) {
    settings[setIndex].value = setBefore;
    backlightUpdate();
  }
  page = PAGE_MAIN;
  footerDirty = true;
  if (!screenOff) {
    drawScreen();
    batteryShow();
  }
}

// Stops the auto power off countdown, and shows what was on the display.
void countdownEnd() {
  if (!countdown) return;
  countdown = false;
  wokeMs = millis();  // the input that stopped it does nothing else
  logMsg("Staying on");
  if (page == PAGE_GRAPH) {
    graphOpen(0);
    return;
  }
  // The other pages close long before the countdown.
  pageClose();
  drawScreen();
  footerDirty = true;
  batteryShow();
}

void knobTurned(int steps, uint32_t msPerStep) {
  if (page == PAGE_MENU) {
    menuCursor = ((menuCursor + steps) % MENU_COUNT + MENU_COUNT) % MENU_COUNT;  // goes around
  } else if (page == PAGE_REF) {
    refTurn(steps, msPerStep);
  } else if (page == PAGE_SETTING) {
    settingTurn(steps);
  } else if (page == PAGE_GRAPH) {
    const int span = constrain(graphSpan + steps, 0, GRAPH_SPANS - 1);
    if (span != graphSpan) graphDirty = true;
    graphSpan = span;
  }
}

void knobPressed() {
  if (page == PAGE_MAIN) {
    menuCursor = 0;
    menuOpen();
  } else if (page == PAGE_MENU) {
    MENU[menuCursor].select(MENU[menuCursor].arg);
  } else if (page == PAGE_REF) {
    refAccept();
  } else if (page == PAGE_SETTING) {
    settingAccept();
  } else {
    pageClose();
  }
}

// Runs before serviceBacklight(), so it can tell that the backlight was off.
void serviceKnob() {
  static int32_t usedTicks = 0, lastTicks = 0;
  static uint32_t lastMoveMs = 0, lastStepMs = 0;
  static uint32_t knobDownMs = 0, k0DownMs = 0;
  static bool knobArmed = false, k0Armed = false;  // this press counts
  const uint32_t ms = millis();

  // While the backlight is off, and just after it came on, the knob and
  // buttons only wake it. In a countdown they only stop it.
  const bool ignore = screenOff || countdown || !backlightOn || ms - wokeMs < 300;

  const int32_t ticks = encoder.ticks();
  if (ticks != lastTicks) {
    lastTicks = ticks;
    lastMoveMs = ms;
  }
  const int steps = (ticks - usedTicks) / KNOB_TICKS;
  if (ignore) {
    usedTicks = ticks;
  } else if (steps) {
    usedTicks += steps * KNOB_TICKS;
    const uint32_t msPerStep = (ms - lastStepMs) / abs(steps);
    lastStepMs = ms;
    knobTurned(steps * KNOB_DIRECTION, msPerStep);
  } else if (ms - lastMoveMs > 500) {
    usedTicks = ticks;  // at rest, so it's on a click
  }

  // The knob acts when it's let go, so holding it can mean something else.
  if (encoder.takeButtonAPressed()) {
    knobDownMs = ms;
    knobArmed = !ignore;
  }
  if (encoder.takeButtonAReleased()) {
    if (knobArmed) knobPressed();
    knobArmed = false;
  } else if (knobArmed && ms - knobDownMs >= KNOB_HOLD_MS) {
    knobArmed = false;
    pageClose();
  }

  // A short press of K0 (holding it is for switching off)
  if (encoder.takeButtonBPressed()) {
    k0DownMs = ms;
    k0Armed = !ignore;
  }
  if (encoder.takeButtonBReleased()) {
    if (k0Armed && ms - k0DownMs < 1000) {
      if (page == PAGE_REF) refChange(refHundredths(rtds[refCh].rrefDefault));
      else if (page == PAGE_SETTING) settingChange(settings[setIndex].standard);
    }
    k0Armed = false;
  }
}

void servicePage(uint32_t now) {
  if (screenOff || countdown) return;
  if ((page == PAGE_MENU || page == PAGE_REF || page == PAGE_SETTING) && millis() - lastTouchMs >= MENU_TIMEOUT_MS) pageClose();

  if (page == PAGE_MAIN) rtdShow(now);
  else if (page == PAGE_MENU) menuDraw();
  else if (page == PAGE_REF) refDraw(now);
  else if (page == PAGE_GRAPH) graphDraw(now);
}

void setup() {
  // First of all: the START button only gives us a few seconds.
  pinMode(PIN_POWER_HOLD, OUTPUT);
  digitalWrite(PIN_POWER_HOLD, HIGH);

  // Nothing on the shared bus may be selected while another chip is set up.
  for (int pin : { PIN_TFT_CS, PIN_RTD1_CS, PIN_RTD2_CS }) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
  }
  ledcAttach(PIN_BACKLIGHT, BACKLIGHT_HZ, BACKLIGHT_BITS);  // off until the screen is drawn
  ledcWrite(PIN_BACKLIGHT, 0);

  Serial.begin(115200);
  logMsg("RTD reader starting, reset reason: %s", healthResetReason().c_str());

  if (!prefs.begin("rtd-reader")) logMsg("Saved settings can't be used");
  settingsLoad();  // before the backlight goes on
  lastRunLoad();

  encoder.begin(PIN_ENC_A, PIN_ENC_B, PIN_ENC_BUTTON,PIN_CONT_BUTTON);

  // Must come before tft.init(), which would start the bus on the default pins.
  SPI.begin(PIN_SCLK, PIN_MISO, PIN_MOSI);
  tft.init(240, 320);  // the panel's own (portrait) size
  tft.setSPISpeed(TFT_SPI_HZ);
  tft.setRotation(1);  // 320x240
  drawScreen();
  backlightWake();

  refLoad();
  for (RtdChannel &r : rtds) rtdStart(r);

  networkSetup();

  // Restart if loop() gets stuck, or the battery could never switch off.
  enableLoopWDT();
}

void loop() {
  const uint32_t now = millis();

  for (RtdChannel &r : rtds) rtdUpdate(r, now);
  serviceSlope(now);
  serviceHistory(now);
  serviceBattery(now);
  servicePowerButton(now);
  serviceHold(now);
  serviceWifi(now);

  encoder.update();
  serviceKnob();
  serviceBacklight();
  serviceAutoOff();
  servicePage(now);
}
