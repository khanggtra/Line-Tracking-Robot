#ifndef OPERATE_CONFIG_H
#define OPERATE_CONFIG_H

// Load confirmation and ADC calibration.
#define LOAD_PRESENT_ADC_THRESHOLD 800U
#define LOAD_2KG_ADC_THRESHOLD     2430
#define LOAD_CONFIRM_TIME_US      3000000LL

// Speed-profile durations, measured from entry into the corresponding phase.
#define LOAD_DEFAULT_SPEED_TIME_US    2300000LL
#define DEST_AFTER_LOAD_SPEED_TIME_US 6000000LL
#define DEST_DEFAULT_SPEED_TIME_US    1500000LL

#define VELOCITY_DEFAULT    0.8f
#define VELOCITY_AFTER_LOAD 0.6f
#define VELOCITY_LOW        0.5f

// Ground-plane arrival offset in mm; camera turn angles are degrees.
#define OFFSET_STOP      50.0f
#define DEFAULT_TURN_DEG 0
// LEAVING_LOAD uses consecutive frames; TURNING requires continuous clear time.
#define INTERSECTION_CLEAR_FRAMES 5U
#define TURN_CLEAR_TIME_US        3000000LL

#endif /* OPERATE_CONFIG_H */
