#include "AnomalyDetector.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <cmath>
#include <numeric>

static const char* TAG = "AnomalyDetector";

// Singleton instance provider
AnomalyDetector& AnomalyDetector::instance() {
    static AnomalyDetector singleton_instance;
    return singleton_instance;
}

AnomalyDetector::AnomalyDetector() :
    _enabled(true),
    _alert_status(AnomalyStatus::OK),
    _sample_buffer_index(0),
    _buffer_is_full(false),
    _high_stddev_start_time(0),
    _ema_wear(0.0f)
{
    _current_samples.fill(0.0f);
}

void AnomalyDetector::begin() {
    // NVS is assumed to be initialized in main.cpp already.
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error opening NVS handle: %s", esp_err_to_name(err));
        return;
    }

    uint8_t enabled_val = 1; // Default to ON
    err = nvs_get_u8(nvs_handle, NVS_KEY_ENABLED, &enabled_val);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "AI monitor setting not found in NVS, defaulting to ON.");
        setEnabled(true); // This will write the default value to NVS
    } else if (err == ESP_OK) {
        _enabled = (enabled_val == 1);
        ESP_LOGI(TAG, "AI monitor restored from NVS: %s", _enabled ? "ON" : "OFF");
    } else {
        ESP_LOGE(TAG, "Error reading NVS key '%s': %s", NVS_KEY_ENABLED, esp_err_to_name(err));
    }

    nvs_close(nvs_handle);
}

void AnomalyDetector::setEnabled(bool enabled) {
    _enabled = enabled;

    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error opening NVS handle for writing: %s", esp_err_to_name(err));
        return;
    }

    err = nvs_set_u8(nvs_handle, NVS_KEY_ENABLED, enabled ? 1 : 0);
    if (err == ESP_OK) {
        err = nvs_commit(nvs_handle);
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write AI monitor setting to NVS: %s", err);
    } else {
        ESP_LOGI(TAG, "Set AI monitor to %s and saved to NVS.", enabled ? "ON" : "OFF");
    }

    nvs_close(nvs_handle);
}

bool AnomalyDetector::isEnabled() const {
    return _enabled.load();
}

void AnomalyDetector::feedData(float current_mA, float temp_c) {
    if (!_enabled.load()) {
        return; // Kill switch: exit immediately if disabled
    }

    // --- Feed Instability Detector Buffer ---
    _current_samples[_sample_buffer_index] = current_mA;
    _sample_buffer_index = (_sample_buffer_index + 1) % INSTABILITY_BUFFER_SIZE;
    if (!_buffer_is_full && _sample_buffer_index == 0) {
        _buffer_is_full = true;
    }

    // --- Feed Wear Detector EMA ---
    if (_ema_wear == 0.0f) { // Initialize EMA with the first sample
        _ema_wear = current_mA;
    } else {
        _ema_wear = (WEAR_EMA_ALPHA * current_mA) + (1.0f - WEAR_EMA_ALPHA) * _ema_wear;
    }

    // --- Check for immediate wear anomaly (current spike vs. slow average) ---
    if (current_mA > (_ema_wear * WEAR_THRESHOLD_FACTOR)) {
        if (_alert_status.load() != AnomalyStatus::WARNING_WEAR) {
            ESP_LOGW(TAG, "ANOMALIA: Pico de corriente (Desgaste). EMA: %.2f, Actual: %.2f", _ema_wear, current_mA);
            _alert_status = AnomalyStatus::WARNING_WEAR;
        }
    } else {
        // If the current spike is gone, clear the WEAR warning
        if (_alert_status.load() == AnomalyStatus::WARNING_WEAR) {
            _alert_status = AnomalyStatus::OK;
        }
    }
}

void AnomalyDetector::process() {
    if (!_enabled.load() || !_buffer_is_full) {
        return;
    }

    // --- Process Instability (Heavy Calculation) ---
    float sum = std::accumulate(_current_samples.begin(), _current_samples.end(), 0.0f);
    float mean = sum / INSTABILITY_BUFFER_SIZE;
    float sq_sum = std::inner_product(_current_samples.begin(), _current_samples.end(), _current_samples.begin(), 0.0f);
    float std_dev = std::sqrt(sq_sum / INSTABILITY_BUFFER_SIZE - mean * mean);

    if (std_dev > STDDEV_THRESHOLD_mA) {
        if (_high_stddev_start_time == 0) {
            _high_stddev_start_time = esp_timer_get_time(); // Start timer on first detection
        } else if ((esp_timer_get_time() - _high_stddev_start_time) > 2000000) { // 2 seconds
            if (_alert_status.load() != AnomalyStatus::WARNING_UNSTABLE) {
                ESP_LOGW(TAG, "ANOMALIA: Válvula inestable! StdDev: %.2f mA por > 2s", std_dev);
                _alert_status = AnomalyStatus::WARNING_UNSTABLE;
            }
        }
    } else {
        _high_stddev_start_time = 0; // Reset timer
        if (_alert_status.load() == AnomalyStatus::WARNING_UNSTABLE) {
            _alert_status = AnomalyStatus::OK; // Clear alert
        }
    }
}

AnomalyStatus AnomalyDetector::getAlertStatus() const {
    return _alert_status.load();
}