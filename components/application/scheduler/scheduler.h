#ifndef SCHEDULER_H
#define SCHEDULER_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void Scheduler_Init(void);
void Scheduler_runCycle();

#endif /*SCHEDULER_H*/