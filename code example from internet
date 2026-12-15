/*

  The harder the muscle works, the longer the output stays LOW in each cycle.
  This sketch measures the fraction of time each pin is LOW over 20 ms
  and uses it as the effort for that channel.

  Pins
    D4  LEFT channel      D5  RIGHT channel     D6  UP channel
    D7  DOWN channel      D8  CLICK channel
    D9  push button that turns mouse control on or off (to GND)
    D10 push button that starts calibration (to GND)
    D13 status LED (on means mouse control is on, fast blinking means a channel fault)

  Serial Monitor at 115200 baud
    type c  to calibrate
    type p  to switch the Serial Plotter output on or off
*/

#include <Mouse.h>
#include <EEPROM.h>

// Channel pins and names
const uint8_t NCH = 5;
const uint8_t chanPin[NCH] = {4, 5, 6, 7, 8};
const char* const chanName[NCH] = {"LEFT", "RIGHT", "UP", "DOWN", "CLICK"};
enum { LEFT_CH = 0, RIGHT_CH = 1, UP_CH = 2, DOWN_CH = 3, CLICK_CH = 4 };

const uint8_t ENABLE_PIN = 9;
const uint8_t CAL_PIN = 10;
const uint8_t LED_PIN = 13;

// Settings you can tune
const unsigned long WINDOW_MS = 20;   // length of one measuring window
const float ON_LEVEL = 0.30;          // effort needed to switch a channel on (0 is rest, 1 is strong)
const float OFF_LEVEL = 0.20;         // effort below which the channel switches off again
const float SMOOTH = 0.35;            // weight of the newest window in the running average
const int MIN_SPEED = 1;              // cursor pixels per window at a light contraction
const int MAX_SPEED = 12;             // cursor pixels per window at a strong contraction
const uint8_t FAULT_WINDOWS = 3;      // a pin that does not change for 3 windows (60 ms) is a fault
const unsigned long CLICK_FREEZE_MS = 200;  // cursor is held still just after a click starts
const bool START_ENABLED = true;      // mouse control is on after power up

// Calibration data kept in EEPROM so it survives power off
const uint16_t CAL_MAGIC = 0xE3A5;
struct CalData {
  uint16_t magic;
  float rest[NCH];   // duty at rest
  float maxv[NCH];   // duty at a comfortable strong contraction
};
CalData cal;

// Working values
float duty[NCH];          // fraction of the window that the pin was LOW
bool stuck[NCH];          // true if the pin did not change at all in the window
uint8_t stuckCount[NCH];
float level[NCH];         // smoothed effort from 0 to 1
bool active[NCH];
bool faulty[NCH];

bool enabled = START_ENABLED;
bool clickHeld = false;
unsigned long freezeUntil = 0;
bool plotMode = false;
uint8_t printCounter = 0;

// Button state for simple debouncing
uint8_t enLast = HIGH, calLast = HIGH;
unsigned long enChange = 0, calChange = 0;
bool enStable = HIGH, calStable = HIGH;


// Measure every channel for one window
void measureWindow() {
  uint16_t lowCount[NCH] = {0, 0, 0, 0, 0};
  uint16_t changes[NCH] = {0, 0, 0, 0, 0};
  uint8_t last[NCH];
  for (uint8_t c = 0; c < NCH; c++) last[c] = digitalRead(chanPin[c]);

  uint16_t samples = 0;
  unsigned long start = micros();
  while (micros() - start < WINDOW_MS * 1000UL) {
    for (uint8_t c = 0; c < NCH; c++) {
      uint8_t v = digitalRead(chanPin[c]);
      if (v == LOW) lowCount[c]++;
      if (v != last[c]) {
        changes[c]++;
        last[c] = v;
      }
    }
    samples++;
  }

  for (uint8_t c = 0; c < NCH; c++) {
    duty[c] = (float)lowCount[c] / samples;
    stuck[c] = (changes[c] == 0);
  }
}


// Turn a raw duty into an effort from 0 (rest) to 1 (strong)
float normalise(uint8_t c, float d) {
  float span = cal.maxv[c] - cal.rest[c];
  if (span < 0.02) span = 0.02;
  float n = (d - cal.rest[c]) / span;
  if (n < 0) n = 0;
  if (n > 1) n = 1;
  return n;
}


// Blink the LED a number of times, used during calibration prompts
void blinkTimes(uint8_t times) {
  for (uint8_t i = 0; i < times; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(200);
    digitalWrite(LED_PIN, LOW);
    delay(200);
  }
}


void loadDefaults() {
  cal.magic = CAL_MAGIC;
  for (uint8_t c = 0; c < NCH; c++) {
    cal.rest[c] = 0.05;
    cal.maxv[c] = 0.60;
  }
}


void calibrate() {
  // Make sure nothing is pressed while calibrating
  if (clickHeld) {
    Mouse.release(MOUSE_LEFT);
    clickHeld = false;
  }

  Serial.println(F("Calibration started. Relax all muscles for 3 seconds."));
  blinkTimes(3);
  float sum[NCH] = {0, 0, 0, 0, 0};
  const uint16_t windows = 3000 / WINDOW_MS;
  for (uint16_t w = 0; w < windows; w++) {
    measureWindow();
    for (uint8_t c = 0; c < NCH; c++) sum[c] += duty[c];
    digitalWrite(LED_PIN, (w / 10) % 2);
  }
  for (uint8_t c = 0; c < NCH; c++) cal.rest[c] = sum[c] / windows;

  for (uint8_t c = 0; c < NCH; c++) {
    Serial.print(F("Get ready to squeeze for "));
    Serial.print(chanName[c]);
    Serial.println(F(". The LED blinks the channel number, then squeeze firmly for 3 seconds."));
    delay(1000);
    blinkTimes(c + 1);
    delay(500);
    digitalWrite(LED_PIN, HIGH);

    float smooth = cal.rest[c];
    float peak = cal.rest[c];
    for (uint16_t w = 0; w < windows; w++) {
      measureWindow();
      smooth = SMOOTH * duty[c] + (1 - SMOOTH) * smooth;
      if (smooth > peak) peak = smooth;
    }
    digitalWrite(LED_PIN, LOW);

    // Use 80 percent of the peak so a comfortable contraction reaches full effort
    cal.maxv[c] = cal.rest[c] + 0.8 * (peak - cal.rest[c]);
    if (cal.maxv[c] - cal.rest[c] < 0.05) {
      Serial.print(F("Warning, very small signal on "));
      Serial.print(chanName[c]);
      Serial.println(F(". Check the electrodes and the wiring of this channel."));
      cal.maxv[c] = cal.rest[c] + 0.05;
    }
    Serial.print(chanName[c]);
    Serial.print(F(" rest "));
    Serial.print(cal.rest[c], 3);
    Serial.print(F(" strong "));
    Serial.println(cal.maxv[c], 3);
    delay(1000);
  }

  cal.magic = CAL_MAGIC;
  EEPROM.put(0, cal);
  for (uint8_t c = 0; c < NCH; c++) {
    level[c] = 0;
    active[c] = false;
  }
  Serial.println(F("Calibration saved."));
}


// Returns true once each time a button is pressed
bool buttonPressed(uint8_t pin, uint8_t &lastRead, unsigned long &lastChange, bool &stable) {
  uint8_t r = digitalRead(pin);
  if (r != lastRead) {
    lastRead = r;
    lastChange = millis();
  }
  if (millis() - lastChange > 30 && r != stable) {
    stable = r;
    if (stable == LOW) return true;
  }
  return false;
}


void setEnabled(bool on) {
  enabled = on;
  if (!enabled && clickHeld) {
    Mouse.release(MOUSE_LEFT);
    clickHeld = false;
  }
  Serial.println(enabled ? F("Mouse control ON") : F("Mouse control OFF"));
}


void setup() {
  for (uint8_t c = 0; c < NCH; c++) {
    // The PC817 outputs already have 4.7k pull up resistors, the internal ones do no harm
    pinMode(chanPin[c], INPUT_PULLUP);
    level[c] = 0;
    active[c] = false;
    faulty[c] = false;
    stuckCount[c] = 0;
  }
  pinMode(ENABLE_PIN, INPUT_PULLUP);
  pinMode(CAL_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);

  Serial.begin(115200);
  // A short pause after power up makes it easy to upload new code
  delay(2000);

  EEPROM.get(0, cal);
  if (cal.magic != CAL_MAGIC) {
    loadDefaults();
    Serial.println(F("No calibration found, using default values. Press the calibrate button or type c."));
  } else {
    Serial.println(F("Calibration loaded."));
  }

  Mouse.begin();
}


void loop() {
  measureWindow();

  // Buttons and serial commands
  if (buttonPressed(ENABLE_PIN, enLast, enChange, enStable)) setEnabled(!enabled);
  if (buttonPressed(CAL_PIN, calLast, calChange, calStable)) calibrate();
  if (Serial.available()) {
    char ch = Serial.read();
    if (ch == 'c' || ch == 'C') calibrate();
    if (ch == 'p' || ch == 'P') plotMode = !plotMode;
  }

  // Effort, faults and on or off decision for each channel
  bool anyFault = false;
  for (uint8_t c = 0; c < NCH; c++) {
    float n = normalise(c, duty[c]);
    level[c] = SMOOTH * n + (1 - SMOOTH) * level[c];

    // With the live zero design a working channel always toggles.
    // A pin stuck HIGH or LOW means no power, a loose wire or a broken channel.
    if (stuck[c]) {
      if (stuckCount[c] < 255) stuckCount[c]++;
    } else {
      stuckCount[c] = 0;
    }
    faulty[c] = (stuckCount[c] >= FAULT_WINDOWS);
    if (faulty[c]) anyFault = true;

    if (faulty[c]) {
      active[c] = false;
    } else if (!active[c] && level[c] > ON_LEVEL) {
      active[c] = true;
    } else if (active[c] && level[c] < OFF_LEVEL) {
      active[c] = false;
    }
  }

  // Status LED
  if (anyFault) {
    digitalWrite(LED_PIN, (millis() / 100) % 2);
  } else {
    digitalWrite(LED_PIN, enabled ? HIGH : LOW);
  }

  if (enabled) {
    unsigned long now = millis();

    // Left click, held for as long as the CLICK muscle is active so dragging works
    if (active[CLICK_CH] && !clickHeld) {
      Mouse.press(MOUSE_LEFT);
      clickHeld = true;
      freezeUntil = now + CLICK_FREEZE_MS;
    } else if (!active[CLICK_CH] && clickHeld) {
      Mouse.release(MOUSE_LEFT);
      clickHeld = false;
    }

    // Cursor movement, only the strongest direction moves the cursor
    // so that crosstalk between nearby muscles does not cause diagonal drift
    int best = -1;
    float bestLevel = 0;
    for (uint8_t c = LEFT_CH; c <= DOWN_CH; c++) {
      if (active[c] && level[c] > bestLevel) {
        bestLevel = level[c];
        best = c;
      }
    }

    if (best >= 0 && now >= freezeUntil) {
      // Speed rises with effort, squared so small movements are easy to control
      float k = (bestLevel - ON_LEVEL) / (1.0 - ON_LEVEL);
      if (k < 0) k = 0;
      if (k > 1) k = 1;
      int speed = MIN_SPEED + (int)((MAX_SPEED - MIN_SPEED) * k * k + 0.5);

      int dx = 0, dy = 0;
      if (best == LEFT_CH)  dx = -speed;
      if (best == RIGHT_CH) dx = speed;
      if (best == UP_CH)    dy = -speed;   // screen y grows downwards
      if (best == DOWN_CH)  dy = speed;
      Mouse.move(dx, dy, 0);
    }
  }

  // Output for testing, about 10 times a second
  if (++printCounter >= 5) {
    printCounter = 0;
    if (plotMode) {
      // Serial Plotter view of the five efforts
      for (uint8_t c = 0; c < NCH; c++) {
        Serial.print(chanName[c]);
        Serial.print(':');
        Serial.print(level[c], 2);
        Serial.print(c < NCH - 1 ? ',' : '\n');
      }
    } else {
      for (uint8_t c = 0; c < NCH; c++) {
        if (faulty[c]) {
          Serial.print(F("FAULT "));
          Serial.print(chanName[c]);
          Serial.print(F(" pin stuck "));
          Serial.println(digitalRead(chanPin[c]) ? F("HIGH") : F("LOW"));
        }
      }
    }
  }
}
