#pragma once

#include <stdint.h>

constexpr float ADC_VREF       = 3.3f;
constexpr float ADC_MAX_COUNTS = 4095.0f;

void sensors_init();

bool sensors_read_apps(uint16_t& apps1_raw, uint16_t& apps2_raw);

bool sensors_read_bse(uint16_t& raw);
