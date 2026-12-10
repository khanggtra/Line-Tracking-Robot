#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "velocity_ramp.h"

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #condition); exit(1); \
} } while (0)

static int64_t now_us = 1000000;
int64_t esp_timer_get_time(void) { return now_us; }

static int64_t Duration(float delta_velocity, float rate)
{
    return (int64_t)llround((double)delta_velocity / rate * 1000000.0);
}

static void Velocity(float expected)
{
    CHECK(fabsf(VelocityRamp_GetVelocity() - expected) < 0.00001f);
}

int main(void)
{
    VelocityRamp_Reset();
    VelocityRamp_SetTarget(1.0f);
    Velocity(0.0f);
    const int64_t ramp_start_us = now_us;
    for (int i = 1; i <= 40; i++) {
        now_us = ramp_start_us + Duration(0.025f * i, VELOCITY_RAMP_ACCELERATION_MPS2);
        VelocityRamp_SetTarget(1.0f);
        Velocity(0.025f * i);
    }

    VelocityRamp_SetTarget(0.4f);
    Velocity(1.0f);
    now_us += Duration(0.25f, VELOCITY_RAMP_DECELERATION_MPS2);
    Velocity(0.75f);
    VelocityRamp_SetTarget(0.4f);
    Velocity(0.75f);
    now_us += Duration(0.35f, VELOCITY_RAMP_DECELERATION_MPS2);
    Velocity(0.4f);
    now_us += 1000000;
    Velocity(0.4f);

    VelocityRamp_SetTarget(0.0f);
    Velocity(0.4f);
    now_us += Duration(0.2f, VELOCITY_RAMP_DECELERATION_MPS2);
    Velocity(0.2f);
    now_us += Duration(0.2f, VELOCITY_RAMP_DECELERATION_MPS2);
    Velocity(0.0f);
    now_us += 1000000;
    Velocity(0.0f);

    // Changing direction mid-ramp starts from the current reference.
    VelocityRamp_SetTarget(1.0f);
    now_us += Duration(1.0f, VELOCITY_RAMP_ACCELERATION_MPS2);
    Velocity(1.0f);
    VelocityRamp_SetTarget(0.4f);
    now_us += Duration(0.25f, VELOCITY_RAMP_DECELERATION_MPS2);
    Velocity(0.75f);
    VelocityRamp_SetTarget(0.9f);
    Velocity(0.75f);
    now_us += Duration(0.15f, VELOCITY_RAMP_ACCELERATION_MPS2);
    Velocity(0.9f);
    VelocityRamp_SetTarget(0.0f);
    now_us += Duration(0.25f, VELOCITY_RAMP_DECELERATION_MPS2);
    Velocity(0.65f);

    // Explicit stop and invalid targets bypass normal deceleration.
    VelocityRamp_Reset();
    Velocity(0.0f);
    now_us += 1000000;
    Velocity(0.0f);
    const float invalid_targets[] = {NAN, INFINITY, -0.1f};
    for (unsigned int i = 0; i < sizeof(invalid_targets) / sizeof(invalid_targets[0]); i++) {
        VelocityRamp_SetTarget(1.0f);
        now_us += Duration(1.0f, VELOCITY_RAMP_ACCELERATION_MPS2);
        Velocity(1.0f);
        VelocityRamp_SetTarget(invalid_targets[i]);
        Velocity(0.0f);
        now_us += 1000000;
        Velocity(0.0f);
    }
    puts("PASS: acceleration/deceleration, repeated targets, mid-ramp changes, zero target and immediate reset");
    return 0;
}
