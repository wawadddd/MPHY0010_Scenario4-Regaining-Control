/*
  EMG mouse for the Arduino Leonardo, analogue version

  Each EMG channel ends with the U5 stage. Its OUTPUT is a smooth voltage
  between 0 and 5 V that rises as the muscle works harder.
  Each OUTPUT goes into one analogue pin of the Leonardo.
  The sketch averages each pin over 20 ms, scales it using the calibration
  and turns it into cursor movement and clicks.

  Wiring
    A0  OUTPUT of the LEFT channel
    A1  OUTPUT of the RIGHT channel
    A2  OUTPUT of the UP channel
    A3  OUTPUT of the DOWN channel
    A4  OUTPUT of the CLICK channel
    GND joined to the circuit GND (use a USB isolator when electrodes are on a person)
    D9  push button to GND that turns mouse control on or off
    D10 push button to GND that starts calibration
    D13 status LED, on means mouse control is on, fast blinking means a channel fault

  Serial Monitor at 115200 baud
    type c  to calibrate
    type p  to change the Serial Plotter output (off, then effort, then volts)
*/

#include <Mouse.h>
#include <EEPROM.h>

// Channel pins and names
const uint8_t NCH = 5;
const uint8_t chanPin[NCH] = {A0, A1, A2, A3, A4};
const char* const chanName[NCH] = {"LEFT", "RIGHT", "UP", "DOWN", "CLICK"};
enum { LEFT_CH = 0, RIGHT_CH = 1, UP_CH = 2, DOWN_CH = 3, CLICK_CH = 4 };

const uint8_t ENABLE_PIN = 9;
const uint8_t CAL_PIN = 10;
const uint8_t LED_PIN = 13;

// Settings you can tune
const unsigned long WINDOW_MS = 20;   // length of one measuring window
const float ON_LEVEL = 0.30;          // effort needed to switch a channel on (0 is rest, 1 is strong)
const float OFF_LEVEL = 0.20;         // effort below which the channel switches off again
const float SMOOTH = 0.4;             // weight of the newest window in the running average
const int MIN_SPEED = 1;              // cursor pixels per window at a light contraction
const int MAX_SPEED = 12;             // cursor pixels per window at a strong contraction
const float ADC_TOP = 1000;           // readings above this are at the 5 V limit set by D5
const uint16_t FAULT_WINDOWS = 150;   // 150 windows of 20 ms, so 3 seconds stuck at the limit is a fault
const unsigned long CLICK_FREEZE_MS = 200;  // cursor is held still just after a click starts
const bool START_ENABLED = true;      // mouse control is on after power up
const float VOLTS_PER_COUNT = 5.0 / 1023.0;

// Calibration data kept in EEPROM so it survives power off.
// The magic number is different from the pulse version of this sketch,
// so calibration saved by that version is ignored.
const uint16_t CAL_MAGIC = 0xE3A6;
struct CalData {
  uint16_t magic;
  float rest[NCH];   // reading at rest, in ADC steps (0 to 1023)
  float maxv[NCH];   // reading at a comfortable strong contraction, in ADC steps
};
CalData cal;

// Working values
float reading[NCH];       // average reading over the window, in ADC steps
float level[NCH];         // smoothed effort from 0 to 1
bool active[NCH];
bool faulty[NCH];
uint16_t topCount[NCH];   // how many windows in a row the reading has been at the limit

bool enabled = START_ENABLED;
bool clickHeld = false;
unsigned long freezeUntil = 0;
uint8_t plotMode = 0;     // 0 off, 1 effort, 2 volts
uint8_t printCounter = 0;

// Button state for simple debouncing
uint8_t enLast = HIGH, calLast = HIGH;
unsigned long enChange = 0, calChange = 0;
uint8_t enStable = HIGH, calStable = HIGH;


// Read every channel many times over one window and keep the average
void measureWindow() {
  uint32_t sum[NCH] = {0, 0, 0, 0, 0};
  uint16_t rounds = 0;
  unsigned long start = millis();
  while (millis() - start < WINDOW_MS) {
    for (uint8_t c = 0; c < NCH; c++) sum[c] += analogRead(chanPin[c]);
    rounds++;
  }
  for (uint8_t c = 0; c < NCH; c++) reading[c] = (float)sum[c] / rounds;
}


// Turn a reading into an effort from 0 (rest) to 1 (strong)
float normalise(uint8_t c, float r) {
  float span = cal.maxv[c] - cal.rest[c];
  if (span < 5) span = 5;
  float n = (r - cal.rest[c]) / span;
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
    cal.rest[c] = 20;    // about 0.1 V
    cal.maxv[c] = 400;   // about 2 V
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
    for (uint8_t c = 0; c < NCH; c++) sum[c] += reading[c];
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
      smooth = SMOOTH * reading[c] + (1 - SMOOTH) * smooth;
      if (smooth > peak) peak = smooth;
    }
    digitalWrite(LED_PIN, LOW);

    // Use 80 percent of the peak so a comfortable contraction reaches full effort
    cal.maxv[c] = cal.rest[c] + 0.8 * (peak - cal.rest[c]);

    if (cal.maxv[c] - cal.rest[c] < 20) {
      Serial.print(F("Warning, very small signal on "));
      Serial.print(chanName[c]);
      Serial.println(F(". Check the electrodes, or raise R12 to give this channel more gain."));
      cal.maxv[c] = cal.rest[c] + 20;
    }
    if (peak > ADC_TOP) {
      Serial.print(F("Warning, "));
      Serial.print(chanName[c]);
      Serial.println(F(" reached the 5 V limit. Lower R12 to give this channel less gain."));
    }

    Serial.print(chanName[c]);
    Serial.print(F(" rest "));
    Serial.print(cal.rest[c] * VOLTS_PER_COUNT, 2);
    Serial.print(F(" V, strong "));
    Serial.print(cal.maxv[c] * VOLTS_PER_COUNT, 2);
    Serial.println(F(" V"));
    delay(1000);
  }

  cal.magic = CAL_MAGIC;
  EEPROM.put(0, cal);
  for (uint8_t c = 0; c < NCH; c++) {
    level[c] = 0;
    active[c] = false;
    topCount[c] = 0;
  }
  Serial.println(F("Calibration saved."));
}


// Returns true once each time a button is pressed
bool buttonPressed(uint8_t pin, uint8_t &lastRead, unsigned long &lastChange, uint8_t &stable) {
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
    pinMode(chanPin[c], INPUT);
    level[c] = 0;
    active[c] = false;
    faulty[c] = false;
    topCount[c] = 0;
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
    if (ch == 'p' || ch == 'P') plotMode = (plotMode + 1) % 3;
  }

  // Effort, faults and on or off decision for each channel
  bool anyFault = false;
  for (uint8_t c = 0; c < NCH; c++) {
    float n = normalise(c, reading[c]);
    level[c] = SMOOTH * n + (1 - SMOOTH) * level[c];

    // A reading stuck at the 5 V limit for 3 seconds usually means an electrode
    // has come off and the channel is full of mains hum. The channel is ignored
    // until the reading comes back down.
    if (reading[c] > ADC_TOP) {
      if (topCount[c] < 65535) topCount[c]++;
    } else {
      topCount[c] = 0;
    }
    bool nowFaulty = (topCount[c] >= FAULT_WINDOWS);
    if (nowFaulty && !faulty[c]) {
      Serial.print(F("FAULT "));
      Serial.print(chanName[c]);
      Serial.println(F(" is stuck at 5 V. Check its electrodes."));
    }
    if (!nowFaulty && faulty[c]) {
      Serial.print(chanName[c]);
      Serial.println(F(" is working again."));
    }
    faulty[c] = nowFaulty;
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

  // Serial Plotter output for testing, about 10 times a second.
  // The plotter needs each value written as name:value.
  if (++printCounter >= 5) {
    printCounter = 0;
    if (plotMode != 0) {
      for (uint8_t c = 0; c < NCH; c++) {
        Serial.print(chanName[c]);
        Serial.print(':');
        if (plotMode == 1) Serial.print(level[c], 2);
        else Serial.print(reading[c] * VOLTS_PER_COUNT, 2);
        Serial.print(c < NCH - 1 ? ',' : '\n');
      }
    }
  }
}
