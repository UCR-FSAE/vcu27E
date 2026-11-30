#pragma once
#include <stdint.h>
#include "sensors.h"

//  Brake-applied threshold
constexpr float   BRAKES_ACTIVATION_THRESHOLD  = 0.50f;


// Range
constexpr float BSE_MIN_V = 0.10f;
constexpr float BSE_MAX_V = 3.20f;

struct BseState {
    bool     brake_pressed = false;

    bool    check_implausbility = false;
    bool    fault = false;
    bool    timer_running = false;
    uint32_t bad_state_time = 0;
};

float bse_sensor_volts(uint16_t raw);

void  bse_update(BseState& s, uint16_t raw, bool sample_ok, uint32_t curr_ms);
