
#include "scheduler.h"

#include "sampling_manager.h"
#include "controller.h"
#include "output.h"

#include <stdint.h>

#define SCHEDULER_MAJOR_CYCLE_MS          100
#define SCHEDULER_MAJOR_CYCLE_TICK pdMS_TO_TICKS(SCHEDULER_MAJOR_CYCLE_MS)

#define SCHEDULER_SAMPLING_OFFSET_MS          0
#define SCHEDULER_SAMPLING_OFFSET_TICK pdMS_TO_TICKS(SCHEDULER_SAMPLING_OFFSET_MS)

#define SCHEDULER_CONTROL_OFFSET_MS       2
#define SCHEDULER_CONTROL_OFFSET_TICK pdMS_TO_TICKS(SCHEDULER_CONTROL_OFFSET_MS)

#define SCHEDULER_OUTPUT_OFFSET_MS    4
#define SCHEDULER_OUTPUT_OFFSET_TICK pdMS_TO_TICKS(SCHEDULER_OUTPUT_OFFSET_MS)

typedef enum {
    SAMPLING = 0,
    CONTROL,
    OUTPUT,

    NUM_OF_TASK
} SchedulerTask_t;


void Scheduler_Init(void)
{
    Sampling_Init();
    Controller_Init();
    Output_Init();
}


//Wait until the next scheduled offset. lastWakeTime is advanced by period ticks.
static void Scheduler_WaitOffset(TickType_t *lastWakeTime, TickType_t period);


void Scheduler_runCycle()
{
    static TickType_t cycleWakeTime = 0;
    static bool firstCycle = true;
    const TickType_t majorCycle = SCHEDULER_MAJOR_CYCLE_TICK;


    if(firstCycle){
        //get the start ticks at the begin of current cycle
        cycleWakeTime = xTaskGetTickCount();
        firstCycle = false;
    }

    TickType_t scheduledWakeTime = cycleWakeTime;
    TickType_t previousOffset = 0;
    
    Scheduler_WaitOffset(&scheduledWakeTime, SCHEDULER_SAMPLING_OFFSET_TICK - previousOffset);

    previousOffset = SCHEDULER_SAMPLING_OFFSET_TICK;
    //Get sample
    Sampling_updateSample();
    //Free CPU until next task time
    Scheduler_WaitOffset(&scheduledWakeTime, SCHEDULER_CONTROL_OFFSET_TICK - previousOffset);

    previousOffset = SCHEDULER_CONTROL_OFFSET_TICK;
    //Calculate control signal
    Controller_update();

    Scheduler_WaitOffset(&scheduledWakeTime, SCHEDULER_OUTPUT_OFFSET_TICK - previousOffset);

    previousOffset = SCHEDULER_OUTPUT_OFFSET_TICK;
    //Export control signal and send robot status
    Output_runOutput();


    //Free CPU until the end of the major cycle.
    Scheduler_WaitOffset(&scheduledWakeTime, majorCycle - previousOffset);
    
    // Update the start time for the next cycle.
    cycleWakeTime = scheduledWakeTime;
}

static void Scheduler_WaitOffset(TickType_t *lastWakeTime, TickType_t period){
    if (period > 0) {
        //Free CPU until for period time
        vTaskDelayUntil(lastWakeTime, period);
    }
}