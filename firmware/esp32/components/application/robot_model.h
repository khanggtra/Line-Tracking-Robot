#ifndef ROBOT_MODEL_H
#define ROBOT_MODEL_H

#define ROBOT_WHEEL_DIAMETER_MM 65.0f
#define ROBOT_MOTOR_TO_WHEEL_RATIO ((44.0f / 27.0f) * 2.5f)

static inline float Robot_MotorRpmToMps(float motor_rpm)
{
    const float circumference_m = 3.14159265358979323846f * ROBOT_WHEEL_DIAMETER_MM / 1000.0f;
    return motor_rpm * circumference_m / (60.0f * ROBOT_MOTOR_TO_WHEEL_RATIO);
}

static inline float Robot_MpsToMotorRpm(float velocity_mps)
{
    const float circumference_m = 3.14159265358979323846f * ROBOT_WHEEL_DIAMETER_MM / 1000.0f;
    return velocity_mps * 60.0f * ROBOT_MOTOR_TO_WHEEL_RATIO / circumference_m;
}

#endif /* ROBOT_MODEL_H */
