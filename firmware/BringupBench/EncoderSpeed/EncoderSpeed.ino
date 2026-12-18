#include <Arduino.h>
#include <driver/pulse_cnt.h>
#include <esp_timer.h>
#include <inttypes.h>

constexpr int kPinA = 8;
constexpr int kPinB = 9;
constexpr int kPulsesPerTurn = 1000;  // YT06-OP-1000B: pulses per turn on one phase.
constexpr int kCountsPerTurn = kPulsesPerTurn * 4;
constexpr int kCounterLimit = 30000;
constexpr int64_t kSampleIntervalUs = 100000;

pcnt_unit_handle_t counter = nullptr;
uint32_t lastCount = 0;
int64_t totalCount = 0;
int64_t startTimeUs = 0;
int64_t lastSampleUs = 0;

void setup() {
  Serial.begin(115200);

  pcnt_unit_config_t unitConfig{};
  unitConfig.low_limit = -kCounterLimit;
  unitConfig.high_limit = kCounterLimit;
  unitConfig.flags.accum_count = true;
  ESP_ERROR_CHECK(pcnt_new_unit(&unitConfig, &counter));

  pcnt_glitch_filter_config_t filterConfig{};
  filterConfig.max_glitch_ns = 1000;
  ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(counter, &filterConfig));

  pcnt_chan_config_t configA{};
  configA.edge_gpio_num = kPinA;
  configA.level_gpio_num = kPinB;
  pcnt_channel_handle_t channelA = nullptr;
  ESP_ERROR_CHECK(pcnt_new_channel(counter, &configA, &channelA));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(
      channelA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(
      channelA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

  pcnt_chan_config_t configB{};
  configB.edge_gpio_num = kPinB;
  configB.level_gpio_num = kPinA;
  pcnt_channel_handle_t channelB = nullptr;
  ESP_ERROR_CHECK(pcnt_new_channel(counter, &configB, &channelB));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(
      channelB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(
      channelB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(counter, -kCounterLimit));
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(counter, kCounterLimit));
  ESP_ERROR_CHECK(pcnt_unit_enable(counter));
  ESP_ERROR_CHECK(pcnt_unit_clear_count(counter));
  ESP_ERROR_CHECK(pcnt_unit_start(counter));
  startTimeUs = esp_timer_get_time();
  lastSampleUs = startTimeUs;

  Serial.println("time_ms,interval_us,delta_count,total_count,rpm");
}

void loop() {
  if (esp_timer_get_time() - lastSampleUs < kSampleIntervalUs) {
    delay(1);
    return;
  }

  int count = 0;
  ESP_ERROR_CHECK(pcnt_unit_get_count(counter, &count));
  const int64_t nowUs = esp_timer_get_time();
  const int64_t intervalUs = nowUs - lastSampleUs;
  const uint32_t countBits = static_cast<uint32_t>(count);
  const uint32_t deltaBits = countBits - lastCount;

  // Interpret the low 32 bits as a signed delta across counter wraparound.
  int64_t deltaCount = deltaBits;
  if (deltaCount > INT32_MAX) {
    deltaCount -= INT64_C(4294967296);
  }
  totalCount += deltaCount;
  lastCount = countBits;
  lastSampleUs = nowUs;

  const double rpm = (60.0 * 1000000.0 * deltaCount) / (kCountsPerTurn * static_cast<double>(intervalUs));
  Serial.printf("%" PRId64 ",%" PRId64 ",%" PRId64 ",%" PRId64 ",%.2f\n",
                (nowUs - startTimeUs) / 1000, intervalUs, deltaCount, totalCount, rpm);
}
