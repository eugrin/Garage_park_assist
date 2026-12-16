// Garage Parking Assistant v3
// Arduino Nano V3 (ATmega328P, CH340G, 5 V)
//
// Wiring (matches the connection diagram):
//   HC-SR04  VCC->5V  TRIG->D9  ECHO->D10  GND->GND
//   WS2812B 8x8 matrix  DIN->D6 (through 330 ohm)  +5V/GND from the dedicated charger
//   Calibration button  D2 -> GND (internal pull-up)
//   All grounds common.
//
// What's new in v3:
//   - Matrix is re-sent every 500 ms, so a corrupted frame can't stay on screen
//   - Watchdog restarts the board if the loop ever hangs (see USE_WATCHDOG below)
//   - Standby is "sticky": once asleep, only a real 3" change wakes the display, and
//     the display can never stay lit for more than MAX_AWAKE_MS without a re-check
//   - Distance deadband + wider hysteresis + wider STOP window = steady solid red
//   - Lost echoes while stopped hold solid red instead of flashing
//   - Bar graph for the approach, symbols for STOP / TOO CLOSE / calibration
//   - Existing EEPROM calibration is kept (layout unchanged)

#include <Adafruit_NeoPixel.h>
#include <EEPROM.h>
#include <avr/wdt.h>
#include <avr/pgmspace.h>

// ---------- Build options ----------
#define DEBUG          1   // Serial output at 115200 baud
#define STARTUP_TEST   1   // sweep rows (blue) then columns (green) at power-up to check orientation

// Watchdog: restarts the board if the sketch hangs.
//   Works automatically with the Optiboot bootloader (IDE: Tools > Processor > "ATmega328P").
//   With the OLD bootloader ("ATmega328P (Old Bootloader)") a watchdog reset can bootloop
//   until you power-cycle. Test with WDT_SELFTEST before relying on it.
#define USE_WATCHDOG   1
#define WDT_SELFTEST   0   // 1 = deliberately hang 20 s after boot to test the watchdog

// ---------- Matrix orientation ----------
// At power-up the matrix sweeps blue rows, then green columns. As you look at it:
//   blue should sweep top -> bottom    (if bottom -> top, set FLIP_Y to 1)
//   green should sweep left -> right   (if right -> left, set FLIP_X to 1)
//   If a sweep runs sideways instead, toggle SWAP_XY.
//   If a sweep jumps around, toggle MATRIX_ZIGZAG.
// Once these are right, the bar graph grows upward from the bottom.
#define MATRIX_ZIGZAG  1   // 1 = serpentine wiring (rows alternate direction); 0 = all rows run the same way
#define FLIP_X         1   // mirror left <-> right
#define FLIP_Y         0   // mirror top <-> bottom
#define SWAP_XY        1   // matrix is mounted rotated 90 degrees

// ---------- Hardware ----------
#define LED_PIN     6
#define LED_COUNT   64
#define BRIGHTNESS  76
#define TRIG        9
#define ECHO        10
#define SET_BUTTON  2

// ---------- Parking configuration (inches) ----------
// Zones, measured as distance remaining to the stop point you calibrated:
//   > 37"        solid green (full)
//   10" - 37"    solid amber bar, one row per 5"
//   2" - 10"     flashing amber bar (last two rows)
//   +2" to -5"   solid red octagon  (7" wide)
//   past -5"     flashing red X
const float STOP_AHEAD     = 2.0;    // solid red starts this far BEFORE the stop point
const float STOP_PAST      = 5.0;    // solid red continues this far PAST it, then the flashing X
const float HYSTERESIS     = 1.0;    // extra margin before leaving a zone (prevents flicker at edges)
const float DEADBAND       = 0.4;    // displayed distance only changes if the reading moves more than this
const float BAR_INCHES_PER_ROW = 5.0;                                  // travel per bar row
const float YELLOW_RANGE   = STOP_AHEAD + 7 * BAR_INCHES_PER_ROW;      // 37": amber bar inside this
const float FLASH_RANGE    = 10.0;   // flashing amber inside this distance
const float ACTIVE_MARGIN  = 60.0;   // display wakes this far beyond the stop point
const float MOVE_THRESHOLD = 1.0;    // movement that restarts the sleep timer
const float WAKE_THRESHOLD = 3.0;    // movement needed to wake from standby
const unsigned long SLEEP_TIME   = 15000UL;   // no movement for 15 s => standby
const unsigned long MAX_AWAKE_MS = 120000UL;  // never stay lit longer than 2 min without re-arming
const unsigned long REFRESH_MS   = 500;       // re-send the frame to the matrix this often
const unsigned int  RED_FLASH_MS = 150;

// ---------- Sensor configuration ----------
const float SPEED_OF_SOUND_CM_PER_US = 0.0343;   // ~20 C (heated garage)
const float SENSOR_MIN_IN = 0.8;
const float SENSOR_MAX_IN = 120.0;               // = max calibration (60) + ACTIVE_MARGIN (60)
const unsigned long ECHO_TIMEOUT_US = 18000UL;   // ~120 inches
const unsigned long PING_PERIOD_MS  = 65;
const byte MAX_MISSES = 5;                       // consecutive lost echoes before "sensor lost"

// ---------- Calibration configuration ----------
const uint16_t CAL_SIGNATURE    = 0x5041;
const float CAL_MIN_IN          = 6.0;
const float CAL_MAX_IN          = 60.0;
const unsigned long CAL_HOLD_MS = 2000;
const byte  CAL_SAMPLES         = 10;
const byte  CAL_MIN_VALID       = 8;
const float CAL_MAX_SPREAD      = 1.0;           // max - min across the samples

#if USE_WATCHDOG
  #define KICK() wdt_reset()
#else
  #define KICK()
#endif

Adafruit_NeoPixel matrix(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

const uint32_t RED    = Adafruit_NeoPixel::Color(255, 0, 0);
const uint32_t YELLOW = Adafruit_NeoPixel::Color(255, 100, 0);
const uint32_t GREEN  = Adafruit_NeoPixel::Color(0, 255, 0);
const uint32_t BLUE   = Adafruit_NeoPixel::Color(0, 0, 255);

// ---------- Symbols (8 rows, bit 7 = leftmost pixel) ----------
const uint8_t BMP_OCTAGON[8] PROGMEM = { 0x3C, 0x7E, 0xFF, 0xFF, 0xFF, 0xFF, 0x7E, 0x3C };
const uint8_t BMP_CROSS[8]   PROGMEM = { 0x81, 0x42, 0x24, 0x18, 0x18, 0x24, 0x42, 0x81 };
const uint8_t BMP_CAL[8]     PROGMEM = { 0x3C, 0x66, 0xC0, 0xC0, 0xC0, 0xC0, 0x66, 0x3C };  // "C"
const uint8_t BMP_CHECK[8]   PROGMEM = { 0x00, 0x01, 0x03, 0x86, 0xCC, 0x78, 0x30, 0x00 };

// Shapes. A bar of n rows (1..8) is SH_BAR_BASE + n.
enum { SH_BLANK = 0, SH_OCTAGON, SH_CROSS, SH_CAL, SH_CHECK, SH_BAR_BASE = 16, SH_SPLIT_BASE = 32 };

// Zones, ordered by increasing distance remaining
enum { Z_TOO_CLOSE, Z_STOP, Z_VERY_SLOW, Z_SLOW, Z_GO, Z_STANDBY };

const float ZONE_LO[5] = { -1000.0, -STOP_PAST, STOP_AHEAD,  FLASH_RANGE,  YELLOW_RANGE };
const float ZONE_HI[5] = { -STOP_PAST, STOP_AHEAD, FLASH_RANGE, YELLOW_RANGE, 1000.0 };

#if DEBUG
const char* const ZONE_NAMES[6] =
  { "TOO CLOSE", "STOP", "VERY SLOW", "SLOW DOWN", "GO", "STANDBY" };
#endif

// ---------- Calibration storage (layout unchanged) ----------
struct Calibration {
  uint16_t signature;
  float distance;
};
Calibration calibration;
bool calibrated = false;

// ---------- Distance filtering ----------
float readings[3];
byte sampleCount = 0;
byte sampleIndex = 0;
byte missCount = 0;
float distance = 1000.0;      // deadband-filtered median (held through brief dropouts)
bool distanceValid = false;   // false at startup and after a sustained sensor loss
unsigned long lastPing = 0;

// ---------- Movement / standby ----------
float movementReference = -1;
unsigned long lastMovement = 0;
bool sleeping = false;
float sleepReference = 0;
unsigned long awakeSince = 0;

// ---------- Button ----------
bool buttonDown = false;
bool buttonHandled = false;
unsigned long buttonStart = 0;

// ---------- Display state ----------
byte zone = Z_STANDBY;
uint32_t previousKey = 0xFFFFFFFF;
unsigned long lastShow = 0;
unsigned long lastFlash = 0;
bool yellowOn = true;
unsigned long lastDebug = 0;

// ================= Matrix helpers =================

// Logical (x, y), origin top-left, -> index in the LED chain
uint16_t pixelIndex(byte x, byte y) {
#if FLIP_X
  x = 7 - x;
#endif
#if FLIP_Y
  y = 7 - y;
#endif
#if SWAP_XY
  byte t = x; x = y; y = t;
#endif
#if MATRIX_ZIGZAG
  if (y & 1) x = 7 - x;
#endif
  return (uint16_t)y * 8 + x;
}

void drawBitmap(const uint8_t* bmp, uint32_t color) {
  for (byte y = 0; y < 8; y++) {
    byte bits = pgm_read_byte(&bmp[y]);
    for (byte x = 0; x < 8; x++) {
      matrix.setPixelColor(pixelIndex(x, y), (bits & (0x80 >> x)) ? color : 0);
    }
  }
}
void drawSplitBar(byte redRows) {
  for (byte y = 0; y < 8; y++) {
    byte rowFromBottom = 7 - y;
    uint32_t color = (rowFromBottom < redRows) ? RED : YELLOW;
    for (byte x = 0; x < 8; x++)
      matrix.setPixelColor(pixelIndex(x, y), color);
  }
}
// Bar fills from the bottom row upward
void drawBar(byte rows, uint32_t color) {
  for (byte y = 0; y < 8; y++) {
    for (byte x = 0; x < 8; x++) {
      matrix.setPixelColor(pixelIndex(x, y), (y >= 8 - rows) ? color : 0);
    }
  }
}

// Draw a shape. The frame is re-sent every REFRESH_MS even when nothing changed,
// so a glitched frame on the matrix can never persist.
void showShape(byte shape, uint32_t color) {
  uint32_t key = ((uint32_t)shape << 24) | (color & 0xFFFFFFUL);
  unsigned long now = millis();

  if (key != previousKey) {
    switch (shape) {
      case SH_BLANK:   matrix.clear(); break;
      case SH_OCTAGON: drawBitmap(BMP_OCTAGON, color); break;
      case SH_CROSS:   drawBitmap(BMP_CROSS, color); break;
      case SH_CAL:     drawBitmap(BMP_CAL, color); break;
      case SH_CHECK:   drawBitmap(BMP_CHECK, color); break;
      //default:         drawBar(shape - SH_BAR_BASE, color); break;
      default:
         if (shape >= SH_SPLIT_BASE) 
            drawSplitBar(shape - SH_SPLIT_BASE);
         else drawBar(shape - SH_BAR_BASE, color);
         break;
    }
    matrix.show();
    previousKey = key;
    lastShow = now;
  } else if (now - lastShow >= REFRESH_MS) {
    matrix.show();
    lastShow = now;
  }
}

void waitMs(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    KICK();
  }
}

void blinkShape(byte shape, uint32_t color, byte times) {
  for (byte i = 0; i < times; i++) {
    showShape(shape, color);
    waitMs(250);
    showShape(SH_BLANK, 0);
    waitMs(250);
  }
}

#if STARTUP_TEST
void startupTest() {
  for (byte y = 0; y < 8; y++) {          // rows, top to bottom
    matrix.clear();
    for (byte x = 0; x < 8; x++) matrix.setPixelColor(pixelIndex(x, y), BLUE);
    matrix.show();
    delay(90);
  }
  for (byte x = 0; x < 8; x++) {          // columns, left to right
    matrix.clear();
    for (byte y = 0; y < 8; y++) matrix.setPixelColor(pixelIndex(x, y), GREEN);
    matrix.show();
    delay(90);
  }
  matrix.clear();
  matrix.show();
}
#endif

// ================= Sensor =================

// Measure distance in inches; -1 on no echo or out of range
float readDistance() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  unsigned long duration = pulseIn(ECHO, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) {
    return -1;
  }

  float inches = duration * SPEED_OF_SOUND_CM_PER_US / 2.0 / 2.54;
  if (inches < SENSOR_MIN_IN || inches > SENSOR_MAX_IN) {
    return -1;
  }
  return inches;
}

// Median of three measurements
float medianDistance() {
  float a = readings[0];
  float b = readings[1];
  float c = readings[2];
  return a + b + c - min(a, min(b, c)) - max(a, max(b, c));
}

// One ping: update filter, miss counter, movement and standby tracking
void takeSample(unsigned long now) {
  float raw = readDistance();

  if (raw < 0) {
    if (missCount < MAX_MISSES) missCount++;
    if (missCount >= MAX_MISSES) {   // sustained loss
      sampleCount = 0;
      distanceValid = false;
    }
    return;                          // brief dropout: keep last distance
  }
  missCount = 0;

  readings[sampleIndex] = raw;
  sampleIndex = (sampleIndex + 1) % 3;
  if (sampleCount < 3) sampleCount++;
  if (sampleCount < 3) return;

  // Deadband: only move the held distance when the reading really changes
  float med = medianDistance();
  if (!distanceValid || fabs(med - distance) > DEADBAND) {
    distance = med;
  }
  distanceValid = true;

  if (sleeping) {
    // Sticky standby: only a real change wakes the display
    if (fabs(distance - sleepReference) >= WAKE_THRESHOLD) {
      sleeping = false;
      movementReference = distance;
      lastMovement = now;
      awakeSince = now;
    }
    return;
  }

  if (movementReference < 0 ||
      fabs(distance - movementReference) >= MOVE_THRESHOLD) {
    movementReference = distance;
    lastMovement = now;
  }

  if (now - lastMovement >= SLEEP_TIME || now - awakeSince >= MAX_AWAKE_MS) {
    sleeping = true;
    sleepReference = distance;
  }
}

// ================= Calibration =================

// Average several readings at the current position and store as the stop point
void calibrateNow() {
  float sum = 0, minV = 1000.0, maxV = -1.0;
  byte n = 0;

  for (byte i = 0; i < CAL_SAMPLES; i++) {
    float d = readDistance();
    if (d >= 0) {
      sum += d;
      n++;
      minV = min(minV, d);
      maxV = max(maxV, d);
    }
    waitMs(PING_PERIOD_MS);
  }

  float avg = n > 0 ? sum / n : -1;
  bool ok = n >= CAL_MIN_VALID &&
            (maxV - minV) <= CAL_MAX_SPREAD &&
            avg >= CAL_MIN_IN && avg <= CAL_MAX_IN;

  if (!ok) {
#if DEBUG
    Serial.println("Calibration failed: unstable or out-of-range readings");
#endif
    blinkShape(SH_CROSS, RED, 2);   // error feedback
    return;
  }

  calibration.signature = CAL_SIGNATURE;
  calibration.distance = avg;
  EEPROM.put(0, calibration);
  calibrated = true;

#if DEBUG
  Serial.print("Calibration saved: ");
  Serial.print(avg, 2);
  Serial.println(" inches");
#endif

  showShape(SH_CHECK, GREEN);       // success feedback
  waitMs(1500);
  showShape(SH_BLANK, 0);

  zone = Z_STANDBY;
  sleeping = false;
  movementReference = -1;
  lastMovement = millis();
  awakeSince = millis();
}

// Hold the button for two seconds to calibrate
void handleButton(unsigned long now) {
  if (digitalRead(SET_BUTTON) == LOW) {
    if (!buttonDown) {
      buttonDown = true;
      buttonStart = now;
    }
    if (!buttonHandled && now - buttonStart >= CAL_HOLD_MS) {
      buttonHandled = true;
      calibrateNow();
    }
  } else {
    buttonDown = false;
    buttonHandled = false;
  }
}

// ================= Display logic =================

// Pick a zone; stay in the previous zone while within the hysteresis band
byte classify(float remaining, byte previous) {
  if (previous <= Z_GO) {
    if (remaining >= ZONE_LO[previous] - HYSTERESIS &&
        remaining <= ZONE_HI[previous] + HYSTERESIS) {
      return previous;
    }
  }
  if (remaining < -STOP_PAST)    return Z_TOO_CLOSE;
  if (remaining <= STOP_AHEAD)   return Z_STOP;
  if (remaining <= FLASH_RANGE)  return Z_VERY_SLOW;
  if (remaining <= YELLOW_RANGE) return Z_SLOW;
  return Z_GO;
}

// Rows lit in the approach bar: 8 at YELLOW_RANGE and beyond, one fewer every
// BAR_INCHES_PER_ROW, down to a single row just before the red zone starts
byte barRows(float remaining) {
  int n = (int)((remaining - STOP_AHEAD) / BAR_INCHES_PER_ROW) + 1;
  if (n < 1) n = 1;
  if (n > 8) n = 8;
  return (byte)n;
}

void updateDisplay(unsigned long now) {
  // Sensor lost (or still warming up)
  if (!distanceValid) {
    if (calibrated && !sleeping && now - lastMovement < SLEEP_TIME) {
      if (zone == Z_STOP) {            // lost echo while stopped: stay solid red
        showShape(SH_OCTAGON, RED);
        return;
      }
      if (zone == Z_TOO_CLOSE) {       // probably inside the sensor's minimum range
        bool on = (now / RED_FLASH_MS) % 2;
        showShape(on ? SH_CROSS : SH_BLANK, on ? RED : 0);
        return;
      }
    }
    showShape(SH_BLANK, 0);
    return;
  }

  // Calibration required
  if (!calibrated) {
    showShape(SH_CAL, BLUE);
    return;
  }

  float remaining = distance - calibration.distance;

  // Standby: asleep, or far from the stop point
  if (sleeping || distance > calibration.distance + ACTIVE_MARGIN) {
    zone = Z_STANDBY;
    showShape(SH_BLANK, 0);
    return;
  }

  byte previousZone = zone;
  zone = classify(remaining, previousZone);
  byte rows = barRows(remaining);
  byte redRows = 8 - rows;

  switch (zone) {
    case Z_TOO_CLOSE: {   // rapidly flashing red X
      bool on = (now / RED_FLASH_MS) % 2;
      showShape(on ? SH_CROSS : SH_BLANK, on ? RED : 0);
      break;
    }

    case Z_STOP:          // solid red octagon
      showShape(SH_OCTAGON, RED);
      break;

    case Z_VERY_SLOW: {   // amber bar flashing faster as the car gets closer
      float r = remaining > 0 ? remaining : 0;
      unsigned long interval = 100 + (unsigned long)(r * 65.0);

      if (previousZone != Z_VERY_SLOW) {   // start with amber ON
        lastFlash = now;
        yellowOn = true;
      }
      if (now - lastFlash >= interval) {
        lastFlash = now;
        yellowOn = !yellowOn;
      }
      //showShape(yellowOn ? SH_BAR_BASE + rows : SH_BLANK, yellowOn ? YELLOW : 0);
      showShape(yellowOn ? SH_SPLIT_BASE + redRows : SH_BLANK, 0);
      break;
    }

    case Z_SLOW:          // solid amber bar
      //showShape(SH_BAR_BASE + rows, YELLOW);
      showShape(SH_SPLIT_BASE + redRows, 0);
      break;

    default:              // Z_GO: full green
      showShape(SH_BAR_BASE + 8, GREEN);
      break;
  }
}

void debugPrint(unsigned long now) {
#if DEBUG
  if (now - lastDebug < 250) return;
  lastDebug = now;

  Serial.print("Distance: ");
  Serial.print(distance, 2);
  Serial.print(distanceValid ? "" : " (lost)");
  if (calibrated) {
    Serial.print(" | Remaining: ");
    Serial.print(distance - calibration.distance, 2);
  }
  Serial.print(" | Status: ");
  Serial.println(calibrated ? ZONE_NAMES[zone] : "NEEDS CALIBRATION");
#endif
}

// ================= Arduino entry points =================

void setup() {
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  pinMode(SET_BUTTON, INPUT_PULLUP);

#if DEBUG
  Serial.begin(115200);
#endif

  matrix.begin();
  matrix.setBrightness(BRIGHTNESS);
  matrix.clear();
  matrix.show();

#if STARTUP_TEST
  startupTest();
#endif

  // Load saved calibration
  EEPROM.get(0, calibration);
  calibrated =
    calibration.signature == CAL_SIGNATURE &&
    calibration.distance >= CAL_MIN_IN &&
    calibration.distance <= CAL_MAX_IN;

  lastMovement = millis();
  awakeSince = millis();

#if DEBUG
  if (calibrated) {
    Serial.print("Saved stopping distance: ");
    Serial.print(calibration.distance, 2);
    Serial.println(" inches");
  } else {
    Serial.println("Calibration required");
  }
#endif

#if USE_WATCHDOG
  wdt_enable(WDTO_4S);
#endif
}

void loop() {
  KICK();

#if WDT_SELFTEST
  if (millis() > 20000UL) {
    for (;;) { }      // deliberate hang: the watchdog should restart the board
  }
#endif

  unsigned long now = millis();
  if (now - lastPing >= PING_PERIOD_MS) {
    lastPing = now;
    takeSample(now);
  }

  handleButton(millis());
  updateDisplay(millis());
  debugPrint(millis());
}
