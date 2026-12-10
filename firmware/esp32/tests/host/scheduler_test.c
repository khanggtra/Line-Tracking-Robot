#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "scheduler.h"
#include "sampling_manager.h"
#include "operate.h"
#include "output.h"

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #condition); exit(1); \
} } while (0)

typedef struct {
    const char *name;
    TickType_t initial_tick;
    uint32_t first_sampling_ms;
    uint32_t later_sampling_ms;
    uint32_t first_operate_ms;
    uint32_t first_output_ms;
    uint32_t first_wake_lateness_ms;
    uint32_t expected_end_ms[4];
} Scenario_t;

static const Scenario_t scenarios[] = {
    {"normal", 1000, 1, 1, 0, 0, 0, {20, 40, 60, 80}},
    {"sampling_overrun", 1000, 100, 1, 0, 0, 0, {120, 140, 160, 180}},
    {"exact_boundary", 1000, 20, 1, 0, 0, 0, {40, 60, 80, 100}},
    {"one_tick_overrun", 1000, 21, 1, 0, 0, 0, {40, 60, 80, 100}},
    {"repeated_overrun", 1000, 100, 100, 0, 0, 0, {120, 240, 360, 480}},
    {"operate_overrun", 1000, 1, 1, 100, 0, 0, {120, 140, 160, 180}},
    {"output_overrun", 1000, 1, 1, 0, 100, 0, {120, 140, 160, 180}},
    {"tick_wrap", UINT32_MAX - 9U, 1, 1, 0, 0, 0, {20, 40, 60, 80}},
    {"overrun_tick_wrap", UINT32_MAX - 9U, 100, 1, 0, 0, 0,
        {120, 140, 160, 180}},
    {"late_wake", 1000, 1, 1, 0, 0, 100, {120, 140, 160, 180}},
};

static const Scenario_t *scenario;
static uint64_t clock_ms;
static unsigned int cycle;
static unsigned int stage;
static bool late_wake_injected;
static uint64_t sampling_start_ms, operate_start_ms, output_start_ms;

TickType_t xTaskGetTickCount(void)
{
    return (TickType_t)clock_ms;
}

void vTaskDelayUntil(TickType_t *last_wake_time, TickType_t period)
{
    CHECK(period > 0);
    const TickType_t now = xTaskGetTickCount();
    const TickType_t target = *last_wake_time + period;
    // Match FreeRTOS deadline comparisons, including tick counter wraparound.
    const bool should_delay = now < *last_wake_time
        ? target < *last_wake_time && target > now
        : target < *last_wake_time || target > now;
    *last_wake_time = target;
    if (should_delay) {
        clock_ms += (TickType_t)(target - now);
        if (!late_wake_injected && scenario->first_wake_lateness_ms > 0 &&
            clock_ms - scenario->initial_tick == 20) {
            clock_ms += scenario->first_wake_lateness_ms;
            late_wake_injected = true;
        }
    }
}

BaseType_t xTaskCreate(TaskFunction_t task, const char *name, uint32_t stack_size,
                      void *parameters, UBaseType_t priority, TaskHandle_t *handle)
{
    (void)task;
    (void)name;
    (void)stack_size;
    (void)parameters;
    (void)priority;
    *handle = (TaskHandle_t)scenario;
    return pdPASS;
}

void Sampling_Init(void) {}
void Operate_Init(void) {}
void Output_Init(void) {}
RoutePhase_t Operate_GetRoutePhase(void) { return ROUTE_TO_LOAD; }

void Sampling_updateSample(bool track_intersections)
{
    CHECK(stage == 0);
    CHECK(track_intersections);
    stage++;
    sampling_start_ms = clock_ms;
    clock_ms += cycle == 0
        ? scenario->first_sampling_ms : scenario->later_sampling_ms;
}

void Operate_Run(void)
{
    CHECK(stage == 1);
    stage++;
    operate_start_ms = clock_ms;
    if (cycle == 0) clock_ms += scenario->first_operate_ms;
}

void Output_runOutput(void)
{
    CHECK(stage == 2);
    stage++;
    output_start_ms = clock_ms;
    if (cycle == 0) clock_ms += scenario->first_output_ms;
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    for (size_t i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
        if (strcmp(argv[1], scenarios[i].name) == 0) scenario = &scenarios[i];
    }
    CHECK(scenario != NULL);
    clock_ms = scenario->initial_tick;

    for (cycle = 0; cycle < 4; cycle++) {
        stage = 0;
        Scheduler_runCycle();
        const uint64_t end_ms = clock_ms - scenario->initial_tick;
        printf("%s cycle %u: sample=%" PRIu64 " ms, next=%" PRIu64 " ms\n",
               scenario->name, cycle,
               sampling_start_ms - scenario->initial_tick, end_ms);
        CHECK(stage == 3);
        CHECK(end_ms == scenario->expected_end_ms[cycle]);
        CHECK(sampling_start_ms - scenario->initial_tick ==
              (cycle == 0 ? 0 : scenario->expected_end_ms[cycle - 1]));
        if (strcmp(scenario->name, "normal") == 0 ||
            strcmp(scenario->name, "tick_wrap") == 0) {
            CHECK(operate_start_ms == sampling_start_ms + 2);
            CHECK(output_start_ms == sampling_start_ms + 3);
        }
    }
    puts("PASS: scheduler preserves phase and skips expired releases");
    return 0;
}
