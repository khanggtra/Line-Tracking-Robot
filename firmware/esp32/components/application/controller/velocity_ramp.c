#include "velocity_ramp.h"
#include "esp_timer.h"

#include <math.h>
#include <stdint.h>

static float ramp_velocity_mps;
static float target_velocity_mps;
static int64_t last_update_us;

static void UpdateRamp(int64_t now_us)
{
    if (now_us > last_update_us) {
        const float elapsed_s = (float)(now_us - last_update_us) / 1000000.0f;
        if (ramp_velocity_mps < target_velocity_mps) {
            ramp_velocity_mps = fminf(target_velocity_mps,
                ramp_velocity_mps + VELOCITY_RAMP_ACCELERATION_MPS2 * elapsed_s);
        } else if (ramp_velocity_mps > target_velocity_mps) {
            ramp_velocity_mps = fmaxf(target_velocity_mps,
                ramp_velocity_mps - VELOCITY_RAMP_DECELERATION_MPS2 * elapsed_s);
        }
    }
    last_update_us = now_us;
}

void VelocityRamp_Reset(void)
{
    ramp_velocity_mps = 0.0f;
    target_velocity_mps = 0.0f;
    last_update_us = esp_timer_get_time();
}

void VelocityRamp_SetTarget(float velocity_mps)
{
    // Account for time under the previous target before changing it. Repeated
    // calls with the same target must preserve the current ramp velocity.
    UpdateRamp(esp_timer_get_time());
    if (!isfinite(velocity_mps) || velocity_mps < 0.0f) {
        VelocityRamp_Reset();
        return;
    }
    target_velocity_mps = velocity_mps;
}

float VelocityRamp_GetVelocity(void)
{
    UpdateRamp(esp_timer_get_time());
    return ramp_velocity_mps;
}
