#ifndef VELOCITY_RAMP_H
#define VELOCITY_RAMP_H

#define VELOCITY_RAMP_ACCELERATION_MPS2 0.75f
#define VELOCITY_RAMP_DECELERATION_MPS2 0.75f

// Clear both the ramp velocity and its target to zero.
void VelocityRamp_Reset(void);
// Ramp toward the target using separate acceleration and deceleration limits.
// Zero ramps down normally; non-finite or negative targets reset immediately.
void VelocityRamp_SetTarget(float target_velocity_mps);
// Advance the ramp using elapsed monotonic time and return velocity in m/s.
float VelocityRamp_GetVelocity(void);

#endif /* VELOCITY_RAMP_H */
