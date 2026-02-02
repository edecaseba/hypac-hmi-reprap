#pragma once

#include <cstdint>
#include <array>
#include <atomic>

// Defines the type of anomaly detected.
enum class AnomalyStatus {
    OK,
    WARNING_UNSTABLE, // High-frequency fluctuation in current
    WARNING_WEAR      // High current spike relative to slow average
};

class AnomalyDetector {
public:
    // Singleton access method
    static AnomalyDetector& instance();

    // Initializes the detector, loading settings from NVS.
    void begin();

    // Enables or disables the anomaly detection and persists the setting.
    void setEnabled(bool enabled);
    bool isEnabled() const;

    // Feeds new sensor data to the detector. Designed to be lightweight.
    void feedData(float current_mA, float temp_c);

    // Performs heavy calculations. Should be called from a periodic, low-priority task.
    void process();

    // Returns the current detected anomaly status for the UI to display.
    AnomalyStatus getAlertStatus() const;

private:
    // Private constructor for Singleton pattern
    AnomalyDetector();

    // Delete copy and assignment operators to prevent copies
    AnomalyDetector(const AnomalyDetector&) = delete;
    void operator=(const AnomalyDetector&) = delete;

    // --- Configuration & State ---
    std::atomic<bool> _enabled;
    std::atomic<AnomalyStatus> _alert_status;
    static constexpr const char* NVS_NAMESPACE = "pred_maint";
    static constexpr const char* NVS_KEY_ENABLED = "ai_config";

    // --- Instability Detection (Standard Deviation) ---
    static constexpr int INSTABILITY_BUFFER_SIZE = 30;
    std::array<float, INSTABILITY_BUFFER_SIZE> _current_samples;
    int _sample_buffer_index;
    bool _buffer_is_full;
    int64_t _high_stddev_start_time; // For the "> 2 seconds" requirement
    static constexpr float STDDEV_THRESHOLD_mA = 50.0f;

    // --- Wear Detection (Exponential Moving Average) ---
    float _ema_wear;
    static constexpr float WEAR_EMA_ALPHA = 0.01f;
    static constexpr float WEAR_THRESHOLD_FACTOR = 1.25f;
};