#ifndef VELOCITY_RAMP_H
#define VELOCITY_RAMP_H

#define VELOCITY_RAMP_ACCELERATION_MPS2 1.25f

// Clear both the ramp velocity and its target to zero.
void VelocityRamp_Reset(void);
// Ramp increases from the current velocity; decreases take effect immediately.
// Non-finite or negative targets stop the ramp at zero.
void VelocityRamp_SetTarget(float target_velocity_mps);
// Advance the ramp using elapsed monotonic time and return velocity in m/s.
float VelocityRamp_GetVelocity(void);

#endif /* VELOCITY_RAMP_H */
