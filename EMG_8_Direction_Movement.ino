/*
  Arduino Leonardo | EMG cursor movement only | based on code_v1 (72b499d)
  A0 left, A1 right, A2 up, A3 down. Use conditioned analogue signals.
  A1 + A2 moves up-right. No click channel, buttons, EEPROM or serial.
  Adjust REST and STRONG for each channel using your measured ADC values.
*/

#include <Mouse.h>
#include <math.h>

enum { LEFT_CH, RIGHT_CH, UP_CH, DOWN_CH, NCH };
const uint8_t chanPin[NCH] = {A0, A1, A2, A3};
const int REST[NCH]   = { 20,  20,  20,  20};  // L, R, U, D
const int STRONG[NCH] = {400, 400, 400, 400};
const int MIN_SPEED = 1, MAX_SPEED = 12;
const float ON_LEVEL = 0.30f, OFF_LEVEL = 0.20f, SMOOTH = 0.4f;
const unsigned long WINDOW_MS = 20;
float level[NCH] = {};
bool active[NCH] = {};

// Compute directional movement on both axes in ONE mouse report.
// Reference: catalinatan/emg-mouse-control, emg_cursor_system.ino, lines 88-109.
// Keep code_v1's quadratic speed curve and allow equal opponents to cancel.
int channelSpeed(uint8_t c) {
  if (!active[c]) return 0;
  float k = (level[c] - ON_LEVEL) / (1.0f - ON_LEVEL);
  k = constrain(k, 0.0f, 1.0f);
  return MIN_SPEED + (int)((MAX_SPEED - MIN_SPEED) * k * k + 0.5f);
}

void moveCursor() {
  int dx = channelSpeed(RIGHT_CH) - channelSpeed(LEFT_CH);
  int dy = channelSpeed(DOWN_CH)  - channelSpeed(UP_CH);  // screen Y grows down
  if (dx == 0 && dy == 0) return;

  // Cap the combined step, keeping even a weak second axis nonzero.
  int lengthSq = dx * dx + dy * dy;
  if (lengthSq > MAX_SPEED * MAX_SPEED) {
    float scale = MAX_SPEED / sqrtf((float)lengthSq);
    if (abs(dx) > 1) dx = (int)(dx * scale);
    if (abs(dy) > 1) dy = (int)(dy * scale);
  }
  Mouse.move(dx, dy, 0);
}

void setup() {
  Mouse.begin();
}

void loop() {
  uint32_t sum[NCH] = {};
  uint16_t rounds = 0;
  unsigned long start = millis();
  do {
    for (uint8_t c = 0; c < NCH; ++c) sum[c] += analogRead(chanPin[c]);
    ++rounds;
  } while (millis() - start < WINDOW_MS);

  for (uint8_t c = 0; c < NCH; ++c) {
    float reading = (float)sum[c] / rounds;
    int span = STRONG[c] - REST[c];
    if (span <= 0) {
      active[c] = false;
      level[c] = 0;
      continue;
    }
    float effort = (reading - REST[c]) / span;
    level[c] += SMOOTH * (constrain(effort, 0.0f, 1.0f) - level[c]);
    if (level[c] > ON_LEVEL) active[c] = true;
    else if (level[c] < OFF_LEVEL) active[c] = false;
  }
  moveCursor();
}
