#include "sampling_manager.h"
#include "masterunit_interface.h"
#include "scheduler.h"
#include "timebase_driver.h"
#include <string.h>


static volatile SamplingManager_t sample = {0}; // Global variable to store the sampling manager data
void Sampling_Init(void) {
    // Initialize the sampling manager
    SpeedEstimator_Init(); // Initialize the speed estimation module
}

void Sampling_sendStatus(void){
    static FeedbackData_t Fb_data;
    static bool button_was_pressed = false;
    if (MasterUnit_takeStateUpdated()) {
        Fb_data.Fb_button_pressed = 0U;
    }
    GPIO_PinState state = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
    const bool button_pressed = state == GPIO_PIN_RESET;
    if (button_pressed && !button_was_pressed) {
        Fb_data.Fb_button_pressed = 1U;
    }
    button_was_pressed = button_pressed;
    SpeedEstimator_getSpeed(&Fb_data.Fb_speed_meassured_rpm);
    SpeedEstimator_getDisplacement(&Fb_data.Fb_displacement_meassured_mm);
    MasterUnit_setFeedback(Fb_data);
    MasterUnit_Ready2Com();
}


static void getSpeed(void);
static void getReference(void);

void Sampling_getSample(SamplingManager_t *sample_out){
    getSpeed();
    getReference();
    *sample_out = sample;
}

static void getSpeed(void){
    // Get the actual speed from speed estimation module
    static int16_t speed_estimator;
    SpeedEstimator_getSpeed(&speed_estimator); // Get the current speed in rpm

    // Store the actual velocity in the sampling manager
    sample.speed_rpm = speed_estimator; // Store the actual velocity in the sampling manager
}
static void getReference(void) {
    static CommandData_t command_data;
    MasterUnit_getCommand(&command_data);
    sample.reference_speed_rpm = command_data.Cmd_speed_reference_rpm;
    sample.reference_steering_angle_ddegrees = command_data.Cmd_angle_reference_ddeg;
}

