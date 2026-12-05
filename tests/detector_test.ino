// Detector test: reads all 16 detectors, one at a time, and prints a table.
// Pins and gains are copied from ../../config.h. Keep them in sync.
// Wi-Fi stays off, so ADC2 pins read normally.
#include <Arduino.h>

const int DET_PIN[16] = {9, 10, 13, 11, 12, 14, 8, 7, 2, 17, 18, 16, 3, 5, 6, 4};
const double GAIN[16] = {1.02, 0.93, 1.02, 0.91, 0.93, 1.00, 1.17, 0.96, 1.00, 0.98, 0.90, 0.96, 0.99, 1.09, 1.07, 1.09};

const int N = 500;              // 500 samples at 5 kHz = 100 ms per detector
const uint32_t PERIOD_US = 200;
const int NTONE = 4;
const float TONE_HZ[NTONE] = {500, 800, 1340, 1110};  // beacon 1, 2, 3, quiet

int biggest_swing[16];  // largest peak-to-peak since the last reset

void readDetector(int d) {
  float coeff[NTONE], s1[NTONE] = {0}, s2[NTONE] = {0};
  for (int b = 0; b < NTONE; b++) coeff[b] = 2 * cosf(2 * PI * TONE_HZ[b] * PERIOD_US * 1e-6f);

  int lo = 4095, hi = 0;
  long sum = 0;
  analogRead(DET_PIN[d]);  // throw away the first reading
  uint32_t next = micros();
  for (int i = 0; i < N; i++) {
    while ((int32_t)(micros() - next) < 0) {}
    next += PERIOD_US;
    int x = analogRead(DET_PIN[d]);
    lo = min(lo, x);
    hi = max(hi, x);
    sum += x;
    for (int b = 0; b < NTONE; b++) {
      float s0 = x + coeff[b] * s1[b] - s2[b];
      s2[b] = s1[b];
      s1[b] = s0;
    }
  }
  biggest_swing[d] = max(biggest_swing[d], hi - lo);

  Serial.printf("d%-2d  gpio%-2d ADC%d  %5ld %5d %5d %6d %6d ", d, DET_PIN[d], DET_PIN[d] <= 10 ? 1 : 2, sum / N, lo, hi,
                hi - lo, biggest_swing[d]);
  for (int b = 0; b < NTONE; b++) {
    float p = s1[b] * s1[b] + s2[b] * s2[b] - coeff[b] * s1[b] * s2[b];
    Serial.printf(" %7.1f", 2 * sqrtf(fmaxf(0, p)) / N / GAIN[d]);
  }
  if (hi <= 5) Serial.print("  STUCK LOW");
  else if (lo >= 4090) Serial.print("  STUCK HIGH");
  else if (hi == lo) Serial.print("  FLAT");
  else if (lo == 0 || hi == 4095) Serial.print("  clipping");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
}

void loop() {
  while (Serial.available())
    if (Serial.read() == 'r') memset(biggest_swing, 0, sizeof biggest_swing);

  Serial.println("\ndet  pin    adc    mean   min   max  swing   best    500Hz   800Hz  1340Hz  1110Hz   (r = reset best)");
  for (int d = 0; d < 16; d++) readDetector(d);
  delay(1000);
}
