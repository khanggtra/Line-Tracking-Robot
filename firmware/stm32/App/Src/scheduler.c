#include "scheduler.h"
#include "masterunit_interface.h"
#include "stm32f103xb.h"
#include "timebase_driver.h"
#include "encoder_driver.h"

#include "sampling_manager.h"
#include "speed_estimator.h"
#include "controller.h"
#include "output_manager.h"

#include <stdint.h>
#include <stdio.h>

void Scheduler_Init(void) {
    // Initialize the scheduler
    Timebase_Init();
    Sampling_Init(); //Initialize the sampling manager module
    MasterUnit_Init();
    Controller_Init(); //Initialize the controller module
    Output_Init(); // Initialize the output manager
}


enum Task_t {
    SPEED_ESTIMATING = 0,
    VELOCITY_SAMPLING,
    CONTROL_CALCULATING,
    OUTPUT_PROCESSING,
    MAJOR_CYCLE_COUNT,

    NUM_OF_TASK
};

volatile uint32_t scheduler_task_elapsed_ticks[NUM_OF_TASK] = {0U};

void Scheduler_runCycle(void) {
    static uint32_t isFirstcycle = 1;
    // Run the scheduler
    static uint32_t last_tick_count = 0; // Variable to store the last tick count
    static uint32_t current_tick_count = 0; // Variable to store the current tick count
    static uint32_t elapse_tick_count = 0; // Variable to store the difference between the current tick count and the last tick count
    static uint32_t lateness = 0; //Variable to store the miss tick every major interval
    static enum Task_t task = 0;
    //get the initial last_tick_count
    if(isFirstcycle){
        last_tick_count = Timebase_GetTickCount();
        isFirstcycle = 0;
    }

    current_tick_count = Timebase_GetTickCount(); // Get the current tick count
    elapse_tick_count = current_tick_count - last_tick_count;   
    if (elapse_tick_count >= SCHEDULER_MAJOR_CYCLE_TICK) {
        uint32_t completed_cycles = elapse_tick_count / SCHEDULER_MAJOR_CYCLE_TICK;
        scheduler_task_elapsed_ticks[MAJOR_CYCLE_COUNT] += completed_cycles;
        elapse_tick_count = lateness;
        last_tick_count = current_tick_count - lateness; // Update the last tick count
        task = 0;
    }
    else lateness = 0;
    // Execute tasks based on their scheduling

    // Speed sampling Task
    if ((elapse_tick_count >= SCHEDULER_TASK_SPEED_ESTIMATOR_OFFSET_TICK)
        &&(task == SPEED_ESTIMATING)) {
        scheduler_task_elapsed_ticks[SPEED_ESTIMATING] = elapse_tick_count;
        // Call the speed estimation function
        SpeedEstimator_updateSpeednDisplacement();
        task++;
    }

    // Comunicate Task: get reference and send feedback
    if ((elapse_tick_count >= SCHEDULER_TASK_VELOCITY_OFFSET_TICK)
        &&(task == VELOCITY_SAMPLING)) {
        scheduler_task_elapsed_ticks[VELOCITY_SAMPLING] = elapse_tick_count;
        // Call the velocity sampling function
        Sampling_sendStatus();
        task++;
    }

    //Process the control task
    if ((elapse_tick_count >= SCHEDULER_TASK_CONTROLLER_RUN_OFFSET_TICK)
        &&(task == CONTROL_CALCULATING)) {
        scheduler_task_elapsed_ticks[CONTROL_CALCULATING] = elapse_tick_count;
        //Call the controller processing function
        Controller_update();
        task++;
    }

    // Output Running Task
    if ((elapse_tick_count >= SCHEDULER_TASK_OUTPUT_RUNNING_OFFSET_TICK)
        &&(task == OUTPUT_PROCESSING)) {
        scheduler_task_elapsed_ticks[OUTPUT_PROCESSING] = elapse_tick_count;
        // Call the output running function
        Output_runOutput();
        task++;
    }
}