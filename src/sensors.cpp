#include "sensors.h"

#include <Arduino.h>
#include <ADC.h>


// BSE + ADC IN
constexpr uint8_t APPS1_PIN         = 41;
constexpr uint8_t APPS2_PIN         = 40;
constexpr uint8_t BSE_PIN           = 39;

static ADC* adc = new ADC();

// APPS1 + BSE use same ADC1 so we hvave to make it so it blocks one pin
static void configure_module(ADC_Module* module) {
    module->setResolution(12);
    module->setAveraging(4);
    module->setConversionSpeed(ADC_settings::ADC_CONVERSION_SPEED::LOW_SPEED);
    module->setSamplingSpeed(ADC_settings::ADC_SAMPLING_SPEED::VERY_LOW_SPEED);
}


// Block the reading of one pin or return false when reading fails
static bool read_pin(ADC_Module* module, uint8_t pin, uint16_t& raw) {
    const int value = module->startSingleRead(pin);
    if (value == ADC_ERROR_VALUE) {
        return false;
    }

    raw = static_cast<uint16_t>(value);
    return true;
}


void sensors_init() {
    pinMode(APPS1_PIN, INPUT);
    pinMode(APPS2_PIN, INPUT);
    pinMode(BSE_PIN, INPUT);

    // Same settings on both modules
    configure_module(adc->adc0);
    configure_module(adc->adc1);
}

bool sensors_read_bse(uint16_t& raw) {
    return read_pin(adc->adc1, BSE_PIN, raw);
}

bool sensors_read_apps(uint16_t& raw_apps1, uint16_t& raw_apps2) {
    uint16_t apps1 = 0;
    uint16_t apps2 = 0;

    // Can probably turn this into one if statement???
    if (!read_pin(adc->adc0, APPS1_PIN, apps1)) {
        return false;
    }

    if (!read_pin(adc->adc1, APPS2_PIN, apps2)) {
        return false;
    }
    raw_apps2 = apps1;
    raw_apps2 = apps2;
    return true;
}
