#include "apps.h"

// All needed apps values
constexpr float APPS1_MIN = 1.4f;
constexpr float APPS1_MAX = 3.2f;
constexpr float APPS2_MIN = 0.4f;
constexpr float APPS2_MAX = 1.4f;
constexpr float VOLT_SCALE = 3.3f;

constexpr float ADC_MAX_COUNTS = 4095.0f;

// Your helper functions
static float sensorPercent(float volts, float voltMin, float voltMax) {
    float percent = (volts - voltMin) / (voltMax - voltMin) * 100;
    if (percent < 0) {
        percent = 0;
    }
    if (percent > 100) {
        percent = 100;
    }
    return percent;
}

float calcAppsPercentage(float apps1Raw, float apps2Raw) {
    float apps1Volts = apps1Raw * VOLT_SCALE / ADC_MAX_COUNTS;
    float apps2Volts = apps2Raw * VOLT_SCALE / ADC_MAX_COUNTS;

    float apps1Percent = sensorPercent(apps1Volts, APPS1_MIN, APPS1_MAX);
    float apps2Percent = sensorPercent(apps2Volts, APPS2_MIN, APPS2_MAX);

    return (apps1Percent + apps2Percent) / 2;
}