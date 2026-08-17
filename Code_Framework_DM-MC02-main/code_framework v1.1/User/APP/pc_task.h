#ifndef __PC_TASK_H__
#define __PC_TASK_H__

#include "main.h"
#include "cmsis_os.h"

#define PC_TASK_PERIOD_MS       5       //控制周期

void pc_task(void);

#endif