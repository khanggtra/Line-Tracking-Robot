#ifndef HOST_FREERTOS_TASK_H
#define HOST_FREERTOS_TASK_H
#include "FreeRTOS.h"
void vTaskDelay(TickType_t ticks);
TickType_t xTaskGetTickCount(void);
void vTaskDelete(TaskHandle_t task);
void vTaskDelayUntil(TickType_t *last_wake_time, TickType_t period);
BaseType_t xTaskCreate(TaskFunction_t task, const char *name, uint32_t stack_size,
                      void *parameters, UBaseType_t priority, TaskHandle_t *handle);
#endif
