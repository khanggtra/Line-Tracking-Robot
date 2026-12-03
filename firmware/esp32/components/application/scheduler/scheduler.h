#ifndef SCHEDULER_H
#define SCHEDULER_H

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void Scheduler_Init(void);
esp_err_t Scheduler_Start(void);
void Scheduler_runCycle(void);

#endif /*SCHEDULER_H*/
