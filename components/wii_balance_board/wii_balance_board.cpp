// SPDX-License-Identifier: AGPL-3.0-only

#include "esphome/core/log.h"
#include "wii_balance_board.h"

#include "esphome/core/application.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <nvs_flash.h>
#include <nvs.h>
#include "utils.h"

namespace esphome {
namespace wii_balance_board {

static const char *TAG = "wii_balance_board.component";
static const char *NVS_NAMESPACE = "wii_bb";
static constexpr size_t MEASURE_SAMPLES = Sample::WINDOW_SIZE;
static constexpr uint32_t SETTLE_SAMPLES = 32;
static constexpr float STEP_ON_MIN_KG = 5.0f;
static constexpr float SIDE_MIN_KG = 3.0f;
static constexpr float SIDE_MIN_FRACTION = 0.10f;
// A standing person sways and their heartbeat moves the load, so single reports stray several
// hundred grams while the average holds still. The average decides; the peak limit only
// catches real movement.
static constexpr float DRIFT_TOLERANCE_KG = 0.10f;
static constexpr float PEAK_TOLERANCE_KG = 0.75f;

uint8_t interpret_battery_level(uint8_t batteryLevel) {
  if (batteryLevel >= 0x8d) {
    return 100;
  } else if (batteryLevel >= 0x7d) {
    return 75;
  } else if (batteryLevel >= 0x78) {
    return 50;
  } else if (batteryLevel >= 0x6A) {
    return 25;
  } else {
    return 0;
  }
}

WiiBalanceBoard::WiiBalanceBoard() : wii(&bluetooth) {}

bool WiiBalanceBoard::load_offset_(uint64_t bdaddr, float *offset) {
  char nvs_key[24];
  snprintf(nvs_key, sizeof(nvs_key), "of%012llX", static_cast<unsigned long long>(bdaddr));
  nvs_handle_t handle;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
  if (err != ESP_OK) {
    ESP_LOGD(TAG, "NVS open for offset failed: %s", esp_err_to_name(err));
    return false;
  }
  size_t size = sizeof(float);
  err = nvs_get_blob(handle, nvs_key, offset, &size);
  nvs_close(handle);
  if (err != ESP_OK || size != sizeof(float)) {
    ESP_LOGD(TAG, "No persisted offset for %012llX: %s", static_cast<unsigned long long>(bdaddr),
             esp_err_to_name(err));
    return false;
  }
  ESP_LOGD(TAG, "Loaded persisted offset for %012llX: %.2f kg", static_cast<unsigned long long>(bdaddr),
           static_cast<double>(*offset));
  return true;
}

void WiiBalanceBoard::save_offset_(uint64_t bdaddr, float offset) {
  nvs_handle_t handle;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "NVS open failed: %s", esp_err_to_name(err));
    return;
  }
  char nvs_key[24];
  snprintf(nvs_key, sizeof(nvs_key), "of%012llX", static_cast<unsigned long long>(bdaddr));
  err = nvs_set_blob(handle, nvs_key, &offset, sizeof(float));
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "NVS set blob failed: %s", esp_err_to_name(err));
  }
  err = nvs_commit(handle);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "NVS commit failed: %s", esp_err_to_name(err));
  }
  nvs_close(handle);
}

bool WiiBalanceBoard::remove_offset_(uint64_t bdaddr) {
  char nvs_key[24];
  snprintf(nvs_key, sizeof(nvs_key), "of%012llX", static_cast<unsigned long long>(bdaddr));
  nvs_handle_t handle;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "NVS open failed: %s", esp_err_to_name(err));
    return false;
  }
  err = nvs_erase_key(handle, nvs_key);
  nvs_commit(handle);
  nvs_close(handle);
  if (err != ESP_OK) {
    ESP_LOGD(TAG, "No stored offset %s to remove", nvs_key);
    return false;
  }
  return true;
}

// Keys are collected before erasing: nvs_entry_next is not safe to use while
// entries are being removed from the open handle.
int WiiBalanceBoard::remove_all_offsets_() {
  nvs_handle_t handle;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "NVS open failed: %s", esp_err_to_name(err));
    return 0;
  }
  std::vector<std::string> keys;
  nvs_iterator_t iter = nullptr;
  if (nvs_entry_find_in_handle(handle, NVS_TYPE_ANY, &iter) == ESP_OK) {
    do {
      nvs_entry_info_t info;
      if (nvs_entry_info(iter, &info) != ESP_OK) {
        continue;
      }
      if (strncmp(info.key, "of", 2) == 0) {
        keys.emplace_back(info.key);
      }
    } while (nvs_entry_next(&iter) == ESP_OK);
    nvs_release_iterator(iter);
  }
  int removed = 0;
  for (const std::string &key : keys) {
    if (nvs_erase_key(handle, key.c_str()) == ESP_OK) {
      removed++;
    }
  }
  nvs_commit(handle);
  nvs_close(handle);
  return removed;
}

void WiiBalanceBoard::set_offset(const std::string &value) {
  if (active_bdaddr_ == 0) {
    ESP_LOGW(TAG, "No board has connected yet, so there is no board to save the offset for");
    return;
  }
  std::string normalized = value;
  std::replace(normalized.begin(), normalized.end(), ',', '.');
  char *end = nullptr;
  float offset = strtof(normalized.c_str(), &end);
  if (end == normalized.c_str() || *end != '\0') {
    ESP_LOGE(TAG, "Invalid offset value: %s", value.c_str());
    return;
  }
  active_offset_ = offset;
  save_offset_(active_bdaddr_, offset);
  ESP_LOGI(TAG, "Offset for %012llX set to %.2f kg", static_cast<unsigned long long>(active_bdaddr_),
           static_cast<double>(offset));
}

void WiiBalanceBoard::set_ready_(bool ready) {
  if (ready_to_step_on_ != nullptr) {
    ready_to_step_on_->publish_state(ready);
  }
  // The on-board LED is lit only while it is safe to step on.
  if (led_pin_ >= 0) {
    const bool lit = ready != led_inverted_;
    digitalWrite(led_pin_, lit ? HIGH : LOW);
  }
}

// Drop the link now instead of leaving the session up until the weighing timeout.
void WiiBalanceBoard::disconnect_active_board_() {
  if (!active_board_ || active_handle_ == 0) {
    return;
  }
  ESP_LOGI(TAG, "Disconnecting the board");
  wii.disconnect(active_handle_);
}

void WiiBalanceBoard::remove_link_key() {
  if (active_bdaddr_ == 0) {
    ESP_LOGW(TAG, "No board has connected, so there is no link key to remove");
    return;
  }
  if (wii.remove_link_key(active_bdaddr_)) {
    ESP_LOGI(TAG, "Removed the last connected board's link key");
  } else {
    ESP_LOGW(TAG, "The last connected board had no stored link key to remove");
  }
  remove_offset_(active_bdaddr_);
  active_offset_ = 0.0f;
  disconnect_active_board_();
}

void WiiBalanceBoard::remove_all_link_keys() {
  ESP_LOGI(TAG, "Removed every stored link key (%d). Every board will have to pair again.",
           wii.remove_all_link_keys());
  remove_all_offsets_();
  active_offset_ = 0.0f;
  disconnect_active_board_();
}

void WiiBalanceBoard::board_connected(uint16_t handle, uint64_t bdaddr) {
  ESP_LOGI(TAG, "Connected board %012llX", static_cast<unsigned long long>(bdaddr));

  if (sampleMap.count(handle) > 0) {
    ESP_LOGE(TAG, "Same handle connected twice, ignoring connection.");
    return;
  }

  // Drop a stale disconnect task for a previous connection on this handle.
  queue.cancel(handle);

  active_handle_ = handle;
  active_bdaddr_ = bdaddr;
  active_board_ = true;
  board_zeroed_ = false;
  if (!load_offset_(bdaddr, &active_offset_)) {
    active_offset_ = 0.0f;
  }
  // Fire trigger so YAML automation can publish the offset to the text sensor.
  offset_loaded_trigger_.trigger(active_offset_);
  set_ready_(false);
  sampleMap.try_emplace(handle);
  ESP_LOGI(TAG, "Zeroing the board");

  // Schedule timeout disconnect; guarded by session generation so a task from
  // a dead session cannot fire on a new connection reusing the same handle.
  uint32_t generation = ++sessionGeneration;
  active_generation_ = generation;
  schedule_disconnect_(handle, generation, 15000);
}

void WiiBalanceBoard::schedule_disconnect_(uint16_t handle, uint32_t generation, uint32_t delay_ms) {
  queue.add(handle, millis() + delay_ms, [this, generation](int scheduled_handle) {
    uint16_t handle = static_cast<uint16_t>(scheduled_handle);
    if (generation != sessionGeneration) {
      ESP_LOGD(TAG, "Ignoring stale scheduled disconnect");
      return;
    }
    auto sample = sampleMap.find(handle);
    if (sample == sampleMap.end() || !sample->second.measurement_published) {
      ESP_LOGI(TAG, "Timeout reached. Disconnecting board.");
      if (sample != sampleMap.end() && std::isfinite(sample->second.best_drift)) {
        ESP_LOGI(TAG, "No stable measurement: steadiest window drifted %.2f kg (limit %.2f) with peaks of %.2f kg (limit %.2f)",
                 static_cast<double>(sample->second.best_drift), static_cast<double>(DRIFT_TOLERANCE_KG),
                 static_cast<double>(sample->second.best_peak), static_cast<double>(PEAK_TOLERANCE_KG));
      }
    }
    wii.disconnect(handle);
  });
}

void WiiBalanceBoard::board_tared(uint16_t handle, bool ok) {
  if (!ok) {
    ESP_LOGE(TAG, "The board could not be zeroed.");
	disconnect_active_board_();
    return;
  }
  if (!active_board_ || handle != active_handle_) {
    return;
  }
  board_zeroed_ = true;
  set_ready_(true);
  ESP_LOGI(TAG, "Ready to weigh");
  
  // Reset the timeout
  queue.cancel(handle);
  schedule_disconnect_(handle, active_generation_, 15000);
}

void WiiBalanceBoard::board_disconnected(uint16_t handle) {
  ESP_LOGD(TAG, "Board connection ended");
  // Cancel any pending scheduled disconnect for this handle so it cannot
  // fire on a future connection that reuses the same handle number.
  queue.cancel(handle);
  if (active_board_ && active_handle_ == handle) {
    active_board_ = false;
    board_zeroed_ = false;
    set_ready_(false);
  }
  sampleMap.erase(handle);
}

void WiiBalanceBoard::board_sample(uint16_t handle, uint8_t battery, uint8_t reference_temp, uint8_t temperature,
                                   float topRightLoad, float bottomRightLoad, float topLeftLoad, float bottomLeftLoad) {
  auto sampleIt = sampleMap.find(handle);
  if (sampleIt == sampleMap.end()) {
    ESP_LOGD(TAG, "Ignoring measurement for inactive handle=%u", handle);
    return;
  }
  Sample &sample = sampleIt->second;

  // Ignore zero data
  if (reference_temp == 0 || !isnan(sample.measurement)) {
    return;
  }

  // No measurement until the board has been zeroed.
  if (!board_zeroed_) {
    return;
  }

  sample.referenceTemperature = reference_temp;
  sample.temperature = temperature;

  // The board reports its battery and temperatures continuously, so publish them the
  // moment they are usable rather than making the user wait for a weight. They are sent
  // once per connection because neither value changes appreciably during a weighing.
  if (!sample.telemetry_published) {
    sample.telemetry_published = true;
    if (reference_temperature_sensor_ != nullptr)
      reference_temperature_sensor_->publish_state(reference_temp);
    if (temperature_sensor_ != nullptr)
      temperature_sensor_->publish_state(temperature);
    if (battery_level_ != nullptr)
      battery_level_->publish_state(battery);
  }

  // Per-sensor loads are already converted against factory calibration and
  // zero-subtracted during conversion (see BalanceBoard::onData). A person
  // steps on one foot first, so the load ramps and shifts for a second or
  // two: only start the fixed measurement window once both sides carry load
  // steadily (manual section 4.5). A one-foot plateau never starts it.
  const float leftKg = (topLeftLoad + bottomLeftLoad) / 1000.0f;
  const float rightKg = (topRightLoad + bottomRightLoad) / 1000.0f;
  const float totalKg = leftKg + rightKg;
  const float sideMinimum = std::max(SIDE_MIN_KG, SIDE_MIN_FRACTION * totalKg);
  const bool bothFeetOn = totalKg >= STEP_ON_MIN_KG && leftKg >= sideMinimum && rightKg >= sideMinimum;

  switch (sample.stage) {
    case Sample::Stage::WAITING_FOR_STEP:
      if (bothFeetOn) {
        sample.stage = Sample::Stage::SETTLING;
        sample.settle_samples = 1;
        if (!queue.reschedule(handle, millis() + 15000)) {
          schedule_disconnect_(handle, active_generation_, 15000);
        }
      }
      return;
    case Sample::Stage::SETTLING:
      if (!bothFeetOn) {
        sample.stage = Sample::Stage::WAITING_FOR_STEP;
        sample.settle_samples = 0;
        return;
      }
      if (++sample.settle_samples >= SETTLE_SAMPLES) {
        sample.stage = Sample::Stage::MEASURING;
        sample.window_count = 0;
        sample.measure_start_ms = millis();
      }
      return;
    case Sample::Stage::MEASURING:
      break;
  }

  if (!bothFeetOn) {
    sample.stage = Sample::Stage::WAITING_FOR_STEP;
    sample.settle_samples = 0;
    sample.window_count = 0;
    return;
  }

  const size_t slot = sample.window_count % MEASURE_SAMPLES;
  sample.window[slot][0] = topRightLoad / 1000.0f;
  sample.window[slot][1] = bottomRightLoad / 1000.0f;
  sample.window[slot][2] = topLeftLoad / 1000.0f;
  sample.window[slot][3] = bottomLeftLoad / 1000.0f;
  sample.window_temperature[slot] = temperature;
  if (++sample.window_count < MEASURE_SAMPLES) {
    return;
  }

  float sensorMean[4]{};
  float mean = 0.0f;
  float olderHalf = 0.0f;
  const size_t oldest = sample.window_count % MEASURE_SAMPLES;
  float minimum = INFINITY;
  float maximum = -INFINITY;
  float temperatureSum = 0.0f;
  uint32_t temperatureCount = 0;
  for (size_t i = 0; i < MEASURE_SAMPLES; ++i) {
    float total = 0.0f;
    for (size_t sensor = 0; sensor < 4; ++sensor) {
      total += sample.window[i][sensor];
      sensorMean[sensor] += sample.window[i][sensor] / static_cast<float>(MEASURE_SAMPLES);
    }
    mean += total;
    if ((i + MEASURE_SAMPLES - oldest) % MEASURE_SAMPLES < MEASURE_SAMPLES / 2) {
      olderHalf += total;
    }
    minimum = std::min(minimum, total);
    maximum = std::max(maximum, total);
    const uint8_t reading = sample.window_temperature[i];
    if (reading != 127 && reading != 128) {
      temperatureSum += static_cast<float>(reading);
      temperatureCount++;
    }
  }
  // Difference between the averages of the newer and the older half of the window.
  const float drift = std::fabs(mean - 2.0f * olderHalf) / static_cast<float>(MEASURE_SAMPLES / 2);
  mean /= static_cast<float>(MEASURE_SAMPLES);

  // The window slides by one report, so a brief wobble only delays the result until it has
  // left the window.
  const float peak = std::max(mean - minimum, maximum - mean);
  if (drift < sample.best_drift) {
    sample.best_drift = drift;
    sample.best_peak = peak;
  }
  if (drift > DRIFT_TOLERANCE_KG || peak > PEAK_TOLERANCE_KG) {
    return;
  }
  ESP_LOGD(TAG, "Stable window after %u reports in %lu ms, drift %.2f kg, peaks within %.2f kg",
           static_cast<unsigned>(sample.window_count),
           static_cast<unsigned long>(millis() - sample.measure_start_ms), static_cast<double>(drift),
           static_cast<double>(peak));

  // Manual section 3.7: correction is applied to the averaged total, against
  // the factory reference temperature.
  const float averageTemp = temperatureCount > 0
                                ? temperatureSum / static_cast<float>(temperatureCount)
                                : static_cast<float>(sample.temperature);
  const float corrected =
      0.99908137f * mean * (1.0f - 0.0007f * (averageTemp - static_cast<float>(sample.referenceTemperature)));
  sample.measurement = corrected + active_offset_;
  if (weight_ != nullptr)
    weight_->publish_state(sample.measurement);
  sample.measurement_published = true;
  set_ready_(false);
  ESP_LOGI(TAG, "Weight measured: %.2f kg (TR %.2f BR %.2f TL %.2f BL %.2f)", sample.measurement,
           static_cast<double>(sensorMean[0]),
           static_cast<double>(sensorMean[1]),
           static_cast<double>(sensorMean[2]),
           static_cast<double>(sensorMean[3]));
  ESP_LOGI(TAG, "Disconnecting the board");
  if (!queue.reschedule(handle, millis() + 100)) {
    ESP_LOGW(TAG, "Disconnect timer missing after measurement, scheduling fallback");
    schedule_disconnect_(handle, active_generation_, 100);
  }
  measurement_trigger_.trigger(sample.measurement);
}

void WiiBalanceBoard::setup() {
  if (!bluetooth.started()) {
    ESP_LOGE(TAG, "Bluetooth failed to initialize, disabling component");
    this->mark_failed();
    return;
  }
  if (led_pin_ >= 0) {
    pinMode(led_pin_, OUTPUT);
  }
  set_ready_(false);
  bluetooth.onReady([](auto) { ESP_LOGI(TAG, "Bluetooth initialized"); });

  wii.onEvent([this](const detail::WiiEvent &event) {
    std::visit(overloaded{
                   [this](const detail::ScanStarted &) { syncing_->publish_state(true); },
                   [this](const detail::ScanStopped &) { syncing_->publish_state(false); },
                    [this](const detail::BalanceBoardConnected &board) {
                      syncing_->publish_state(false);
                      sync(false);
                      this->board_connected(board.handle, board.bdaddr);
                    },
                   [this](const detail::BalanceBoardDisconnected &board) { this->board_disconnected(board.handle); },
                   [this](const detail::BalanceBoardTared &tared) { this->board_tared(tared.handle, tared.ok); },
                   [this](const detail::BalanceBoardData &data) {
                     this->board_sample(data.handle, interpret_battery_level(data.batteryLevel),
                                        data.referenceTemperature, data.temperature, data.tr, data.br, data.tl,
                                        data.bl);
                   },
               },
               event);
  });
}

void WiiBalanceBoard::loop() {
  wii.step();
  queue.process(millis());
}

void WiiBalanceBoard::sync(bool enable) {
  if (enable) {
    ESP_LOGI(TAG, "Sync scan started");
  } else {
    ESP_LOGD(TAG, "Stopping sync scan");
  }
  wii.sync(enable);
}

void WiiBalanceBoard::dump_config() { ESP_LOGCONFIG(TAG, "Wii Balance Board"); }

void WiiBalanceBoard::set_temperature_sensor(sensor::Sensor *temperature_sensor) {
  temperature_sensor_ = temperature_sensor;
}
void WiiBalanceBoard::set_reference_temperature_sensor(sensor::Sensor *reference_temperature_sensor) {
  reference_temperature_sensor_ = reference_temperature_sensor;
}
void WiiBalanceBoard::set_battery_level(sensor::Sensor *battery_level) { battery_level_ = battery_level; }
void WiiBalanceBoard::set_weight(sensor::Sensor *weight) { weight_ = weight; }
void WiiBalanceBoard::set_led_pin(int led_pin) { this->led_pin_ = led_pin; }
void WiiBalanceBoard::set_led_inverted(bool inverted) { this->led_inverted_ = inverted; }
void WiiBalanceBoard::set_syncing(binary_sensor::BinarySensor *syncing) { this->syncing_ = syncing; }
void WiiBalanceBoard::set_ready_to_step_on(binary_sensor::BinarySensor *ready) { this->ready_to_step_on_ = ready; }

}  // namespace wii_balance_board
}  // namespace esphome
