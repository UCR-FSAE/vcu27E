#include "bse.h"

float bse_sensor_volts(uint16_t raw) {
    return (raw * (ADC_VREF / ADC_MAX_COUNTS));
}

void bse_update(BseState& s, uint16_t raw, bool bse_ok, uint32_t now_ms) {
    // If the bse doesnt read anything then return
    if (!bse_ok) {
        s.brake_pressed = false;
        return;
    }
    // Check if the reading is good and if its above the activation threshold
    else if (bse_ok && bse_sensor_volts(raw) > BRAKES_ACTIVATION_THRESHOLD){
        s.brake_pressed = true;
    }


    // Implasubility range check
    if (!bse_ok || bse_sensor_volts(raw) < BSE_MIN_V || bse_sensor_volts(raw) > BSE_MAX_V) {
        s.check_implausbility = true;
    }
    
    // Create the timer if we are checking implausbility
    if (s.check_implausbility) {
        // start the timer if it isn't already going
        if (!s.timer_running) {
            // set the timer to run because we are startin from right now
            s.timer_running = true;
            s.bad_state_time = now_ms;
        }
        // Check if the timer has already exceeded 100ms, if it has then latch it
        if ((now_ms - s.bad_state_time) > 100) {
            s.fault = true;
        }
        // reset the clock
        else {
            s.timer_running = false;
        }
    }
}
