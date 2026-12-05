// Wireless test: (1) OTA flashing, (2) telemetry over Wi-Fi, (3) how often ADC2 reads fail.
// Measures ADC2 with the radio off first, then keeps measuring with Wi-Fi on.
// Join Wi-Fi "payload-test", then:  nc 192.168.4.1 23
// Motors are held off.
#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"

#define WIFI_SSID "payload-test"
#define WIFI_PASS "change-me-123"  // 8+ characters. The repo is public: don't commit a real one.

const int MOTOR_PINS[6] = {21, 39, 41, 40, 38, 42};

// same ADC2 channels and timing as sensing.cpp
const int NUM_ADC2 = 7;
const int ADC2_GPIO[NUM_ADC2] = {11, 12, 13, 14, 16, 17, 18};
const adc_channel_t ADC2_CH[NUM_ADC2] = {ADC_CHANNEL_0, ADC_CHANNEL_1, ADC_CHANNEL_2, ADC_CHANNEL_3,
                                         ADC_CHANNEL_5, ADC_CHANNEL_6, ADC_CHANNEL_7};
const int64_t ROUND_US = 1000000 / 2740;
const int ROUNDS = 274;  // one 100 ms window

adc_oneshot_unit_handle_t adc2;
WiFiServer server(23);
WiFiClient client;
char baseline[200];

struct Stats {
  uint32_t reads, fails[NUM_ADC2], streak, worst_streak, late;
  int64_t worst_round_us;
};

void window(Stats &s) {
  int64_t due = esp_timer_get_time();
  for (int r = 0; r < ROUNDS; r++, due += ROUND_US) {
    while (esp_timer_get_time() < due) {}
    int64_t t0 = esp_timer_get_time();
    if (t0 - due > 50) s.late++;
    bool bad = false;
    for (int k = 0; k < NUM_ADC2; k++) {
      int x;
      s.reads++;
      if (adc_oneshot_read(adc2, ADC2_CH[k], &x) != ESP_OK) {
        s.fails[k]++;
        bad = true;
      }
    }
    s.worst_round_us = max(s.worst_round_us, esp_timer_get_time() - t0);
    s.streak = bad ? s.streak + 1 : 0;
    s.worst_streak = max(s.worst_streak, s.streak);
  }
}

void format(char *out, size_t n, const char *label, const Stats &s) {
  uint32_t total = 0;
  for (int k = 0; k < NUM_ADC2; k++) total += s.fails[k];
  int len = snprintf(out, n, "%s fail %lu/%lu (%.2f%%) streak %lu late %lu worst_round %ld us | per gpio", label,
                     (unsigned long)total, (unsigned long)s.reads, 100.0 * total / s.reads,
                     (unsigned long)s.worst_streak, (unsigned long)s.late, (long)s.worst_round_us);
  for (int k = 0; k < NUM_ADC2 && len < (int)n; k++)
    len += snprintf(out + len, n - len, " %d:%lu", ADC2_GPIO[k], (unsigned long)s.fails[k]);
}

void report(const char *line) {
  Serial.println(line);
  if (client.connected()) client.println(line);
}

void setup() {
  for (int i = 0; i < 6; i++) {
    pinMode(MOTOR_PINS[i], OUTPUT);
    digitalWrite(MOTOR_PINS[i], LOW);
  }
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);

  adc_oneshot_unit_init_cfg_t unit_cfg = {};
  unit_cfg.unit_id = ADC_UNIT_2;
  ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc2));
  adc_oneshot_chan_cfg_t chan_cfg = {};
  chan_cfg.atten = ADC_ATTEN_DB_12;
  chan_cfg.bitwidth = ADC_BITWIDTH_12;
  for (int k = 0; k < NUM_ADC2; k++) ESP_ERROR_CHECK(adc_oneshot_config_channel(adc2, ADC2_CH[k], &chan_cfg));

  delay(3000);
  Stats s = {};
  for (int i = 0; i < 50; i++) window(s);
  format(baseline, sizeof baseline, "RADIO OFF", s);
  Serial.println(baseline);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);
  ArduinoOTA.setHostname(WIFI_SSID);
  ArduinoOTA.setPassword(WIFI_PASS);
  ArduinoOTA.begin();
  server.begin();
}

void loop() {
  static Stats s = {};
  static int windows = 0;
  ArduinoOTA.handle();
  if (!client.connected()) {
    client = server.accept();
    if (client) client.println(baseline);
  }
  window(s);
  if (++windows == 10) {  // about once a second
    char line[200], label[32];
    snprintf(label, sizeof label, "WIFI ON (%d joined)", WiFi.softAPgetStationNum());
    format(line, sizeof line, label, s);
    report(line);
    s = {};
    windows = 0;
  }
  delay(1);
}
