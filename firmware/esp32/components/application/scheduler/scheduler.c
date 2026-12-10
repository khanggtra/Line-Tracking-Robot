
#include "scheduler.h"

#include "sampling_manager.h"
#include "output.h"
#include "operate.h"

#include <stdint.h>

#define SCHEDULER_MAJOR_CYCLE_MS          20
#define SCHEDULER_MAJOR_CYCLE_TICK pdMS_TO_TICKS(SCHEDULER_MAJOR_CYCLE_MS)

#define SCHEDULER_SAMPLING_OFFSET_MS          0
#define SCHEDULER_SAMPLING_OFFSET_TICK pdMS_TO_TICKS(SCHEDULER_SAMPLING_OFFSET_MS)

#define SCHEDULER_OPERATE_OFFSET_MS       2
#define SCHEDULER_OPERATE_OFFSET_TICK pdMS_TO_TICKS(SCHEDULER_OPERATE_OFFSET_MS)

#define SCHEDULER_OUTPUT_OFFSET_MS    3
#define SCHEDULER_OUTPUT_OFFSET_TICK pdMS_TO_TICKS(SCHEDULER_OUTPUT_OFFSET_MS)

typedef enum {
    SAMPLING = 0,
    OPERATING,
    OUTPUT,

    NUM_OF_TASK
} SchedulerTask_t;

static TaskHandle_t schedulerTaskHandle = NULL;
static void Scheduler_Task(void *pvParameters);

void Scheduler_Init(void)
{
    Sampling_Init();
    Operate_Init();
    Output_Init();
}

//Wait until the next scheduled offset. lastWakeTime is advanced by period ticks.
static void Scheduler_WaitOffset(TickType_t *lastWakeTime, TickType_t period);

void Scheduler_runCycle(void)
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
    Sampling_updateSample(Operate_GetRoutePhase() != ROUTE_TO_DEST);
    //Free CPU until next task time
    Scheduler_WaitOffset(&scheduledWakeTime, SCHEDULER_OPERATE_OFFSET_TICK - previousOffset);

    previousOffset = SCHEDULER_OPERATE_OFFSET_TICK;
    //Select output references for the current state.
    Operate_Run();

    Scheduler_WaitOffset(&scheduledWakeTime, SCHEDULER_OUTPUT_OFFSET_TICK - previousOffset);

    //Transmit the selected references to STM32 once per cycle.
    Output_runOutput();

    // Skip elapsed cycles and wait for the next future release on the same grid.
    // Unsigned tick subtraction also handles the tick counter wrapping around.
    const TickType_t elapsedTicks = xTaskGetTickCount() - cycleWakeTime;
    cycleWakeTime += (elapsedTicks / majorCycle) * majorCycle;
    Scheduler_WaitOffset(&cycleWakeTime, majorCycle);
}

static void Scheduler_Task(void *pvParameters)
{
    (void)pvParameters;

    while (1)
    {
        Scheduler_runCycle();
    }
}

esp_err_t Scheduler_Start(void)
{
    if (schedulerTaskHandle != NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    BaseType_t result = xTaskCreate(
        Scheduler_Task,
        "Scheduler_Task",
        4096,
        NULL,
        10,
        &schedulerTaskHandle
    );

    return result == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

static void Scheduler_WaitOffset(TickType_t *lastWakeTime, TickType_t period){
    if (period > 0) {
        //Free CPU until for period time
        vTaskDelayUntil(lastWakeTime, period);
    }
}
